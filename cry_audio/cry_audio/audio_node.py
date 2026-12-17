"""
audio_node.py  --  the ROS 2 part of the audio cry detector.

    mic driver --(AudioData, 48 kHz)-->  cry_audio_detector  --(Bool True)-->  /audio/cry_detected
                                                             --(Float32)---->  /audio/cry_score

This file only does the "ROS plumbing" (topics, parameters, threads). All the audio and model
logic lives in audio_core.py.

Why a worker thread? The model needs a fraction of a second (more on a Pi) per run. If it ran
inside a ROS callback, new microphone messages (100 per second!) would queue up and get lost.
So the callback only stores audio, and a separate thread runs the model once per `hop_s`.
"""
import threading
import time

import rclpy
from audio_common_msgs.msg import AudioData
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rcl_interfaces.msg import SetParametersResult
from std_msgs.msg import Bool, Float32

from cry_audio.audio_core import (AudioConfig, CryDetector, RollingBuffer, TriggerGate,
                                  evaluate, pcm16_bytes_to_float, resample)


class CryAudioNode(Node):
    def __init__(self):
        super().__init__("cry_audio_detector")

        # ---- parameters (defaults here; real values come from config/audio.yaml) ----
        d = AudioConfig()
        self.declare_parameter("audio_topic", "/audio/mic_audio")
        self.declare_parameter("trigger_topic", "/audio/cry_detected")
        self.declare_parameter("score_topic", "/audio/cry_score")
        self.declare_parameter("audio_format", "wave")     # the driver must run with format:=wave
        self.declare_parameter("model_id", d.model_id)
        self.declare_parameter("input_rate", d.input_rate)
        self.declare_parameter("window_s", d.window_s)
        self.declare_parameter("hop_s", d.hop_s)
        self.declare_parameter("energy_gate", d.energy_gate)
        self.declare_parameter("threshold", d.threshold)
        self.declare_parameter("retrigger_s", d.retrigger_s)
        self.declare_parameter("local_files_only", d.local_files_only)

        p = lambda n: self.get_parameter(n).value          # short helper: read one parameter
        if p("audio_format") != "wave":
            raise RuntimeError("audio_format must be 'wave': start audio_capture with format:=wave "
                               "(mp3 chunks cannot be decoded reliably in this node)")

        self.cfg = AudioConfig(
            model_id=p("model_id"), input_rate=p("input_rate"), window_s=p("window_s"),
            hop_s=p("hop_s"), energy_gate=p("energy_gate"), threshold=p("threshold"),
            retrigger_s=p("retrigger_s"), local_files_only=p("local_files_only"))

        # ---- model (loaded once, takes a few seconds) ----
        self.get_logger().info(f"loading model {self.cfg.model_id} ...")
        self.detector = CryDetector(self.cfg)

        # ---- state shared between the ROS callback and the worker thread ----
        self.buffer = RollingBuffer(self.cfg.input_rate, self.cfg.window_s)
        self.trigger_gate = TriggerGate(self.cfg.retrigger_s)
        self.lock = threading.Lock()
        self.last_audio_time = None

        # ---- topics ----
        # BEST_EFFORT works with both reliable and best-effort publishers; depth 500 = 5 s of messages.
        qos = QoSProfile(depth=500, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(AudioData, p("audio_topic"), self._on_audio, qos)
        self.pub_trigger = self.create_publisher(Bool, p("trigger_topic"), 10)
        self.pub_score = self.create_publisher(Float32, p("score_topic"), 10)

        # Allow tuning the thresholds live:  ros2 param set /cry_audio_detector threshold 0.8
        self.add_on_set_parameters_callback(self._on_param_change)

        self._running = True
        self._worker = threading.Thread(target=self._loop, daemon=True)
        self._worker.start()
        self.get_logger().info(
            f"cry_audio_detector ready: listening on {p('audio_topic')} at {self.cfg.input_rate} Hz, "
            f"window {self.cfg.window_s}s, every {self.cfg.hop_s}s, threshold {self.cfg.threshold}")

    # ---------------- ROS callback: just store the audio, be fast ----------------
    def _on_audio(self, msg: AudioData):
        samples = pcm16_bytes_to_float(bytes(msg.data))
        with self.lock:
            self.buffer.add(samples)
            self.last_audio_time = time.monotonic()

    # ---------------- worker thread: the slow part ----------------
    def _loop(self):
        while self._running and rclpy.ok():
            time.sleep(self.cfg.hop_s)
            try:
                self._step()
            except Exception as e:      # never let the thread die silently
                self.get_logger().error(f"detection step failed: {e}")

    def _step(self):
        with self.lock:
            full = self.buffer.is_full()
            window = self.buffer.get()
            age = None if self.last_audio_time is None else time.monotonic() - self.last_audio_time
        if age is None or age > 3.0:
            self.get_logger().warn("no audio from the microphone driver (is audio_capture running "
                                   "with format:=wave and the right topic?)", throttle_duration_sec=5.0)
            return
        if not full:
            return                                      # still filling the first window

        window_16k = resample(window, self.cfg.input_rate, self.cfg.model_rate)
        decision = evaluate(window_16k, self.cfg, self.detector.crying_score)

        self.pub_score.publish(Float32(data=float(decision.score)))
        self.get_logger().info(
            f"{decision.state:5s} loudness={decision.loudness:.4f} cry_score={decision.score:.3f}")

        if self.trigger_gate.should_fire(decision):
            self.get_logger().warn(f"CRY DETECTED (score {decision.score:.3f}) -> /audio/cry_detected")
            self.pub_trigger.publish(Bool(data=True))

    # ---------------- live parameter changes ----------------
    def _on_param_change(self, params):
        for prm in params:
            if prm.name in ("threshold", "energy_gate", "retrigger_s"):
                setattr(self.cfg, prm.name, float(prm.value))
                if prm.name == "retrigger_s":
                    self.trigger_gate.retrigger_s = float(prm.value)
                self.get_logger().info(f"{prm.name} = {prm.value}")
        return SetParametersResult(successful=True)


def main():
    rclpy.init()
    node = CryAudioNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._running = False
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

"""
verifier_node.py  --  the ROS 2 node that wraps verifier_core
=============================================================

WHAT THIS NODE DOES
-------------------
    /audio/cry_detected  (std_msgs/Bool)  <-- your AUDIO node publishes True when it hears a cry
    /image_raw           (sensor_msgs/Image)  <-- a camera driver node (v4l2_camera, camera_ros ...)

    /visual/verdict      (std_msgs/String) --> "CONFIRMED" | "REJECTED" | "UNKNOWN" | "ERROR" | "COOLDOWN"
    /visual/alert        (std_msgs/Bool)   --> True = raise the alarm, False = no alarm

TWO MODES, chosen by the parameter  audio_trigger
-------------------------------------------------
audio_trigger = true   (default, the real system)
    The node waits for the audio stage. Images arriving in the meantime are ignored (almost no CPU).
    When /audio/cry_detected is True it watches the camera for `window_s` seconds, then answers.
    Here the camera is a SECOND CHECKER: only REJECTED (calm face clearly seen) cancels the alarm.

audio_trigger = false  ("semi-idle": no audio needed, for testing the visual part alone)
    The node does not wait for audio and ignores /audio/cry_detected. It looks at the camera by
    itself at a LOW rate (`idle_fps`, default 1 frame per second) over a sliding window of
    `idle_window_s` seconds, and publishes a verdict whenever it CHANGES (not every frame).
    Without audio there is nothing to double-check, so alert is True only for CONFIRMED
    (a crying face was seen). UNKNOWN/REJECTED give alert=False here.

You can switch between the modes WHILE THE NODE RUNS, no restart and no rebuild:
    ros2 param set /cry_visual_verifier audio_trigger false
    ros2 param set /cry_visual_verifier audio_trigger true
or edit config/verifier.yaml and re-launch (no rebuild with --symlink-install).
NOTE: the camera driver itself keeps streaming in both modes (see the camera power discussion).

HOW IT DIFFERS FROM THE STANDALONE SCRIPT
-----------------------------------------
* The node does NOT open the camera itself. A camera driver publishes images; this node just
  subscribes. That is the ROS way: any camera (laptop, Pi, a recorded rosbag, Gazebo) works unchanged.
* The old blocking verify() loop became a small state machine driven by callbacks:
      IDLE        -> images arrive and are ignored (almost no CPU)
      COLLECTING  -> after an audio trigger, frames are analysed for `window_s` seconds
  A timer ends the window even if images stop arriving (dead camera) -> verdict UNKNOWN -> alert.

SAFETY RULES in audio_trigger = true mode (same as before)
----------------------------------------------------------
1. Only REJECTED sets alert=False. CONFIRMED, UNKNOWN, ERROR and COOLDOWN all alert.
2. Any exception while analysing -> ERROR -> alert (a broken camera must never silence a real cry).
3. Once an alert was raised, new audio triggers within `cooldown_s` seconds are answered with
   COOLDOWN + alert=True without re-checking the camera.
"""

import os
import time
from collections import deque

import rclpy
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, String

from .verifier_core import FrameAnalyzer, VerifierConfig, decide, early_confirm, fuse

# Parameters that, when changed while the node runs, reset the state machine.
_MODE_PARAMS = {"audio_trigger", "idle_fps", "idle_window_s", "idle_min_frames"}


class CryVisualNode(Node):
    def __init__(self):
        super().__init__("cry_visual_verifier")
        share = get_package_share_directory("cry_visual")

        # ---- parameters (defaults here; override in config/verifier.yaml or on the command line) ----
        self.declare_parameter("image_topic", "/image_raw")
        self.declare_parameter("trigger_topic", "/audio/cry_detected")
        self.declare_parameter("yolo_weights", "")          # "" = <package share>/models/best.pt
        self.declare_parameter("landmarker_path", "")       # "" = <package share>/models/face_landmarker.task
        self.declare_parameter("window_s", 6.0)             # how long to watch after a trigger
        self.declare_parameter("target_fps", 5.0)           # analysis rate while collecting
        self.declare_parameter("cooldown_s", 10.0)
        # --- mode switch + semi-idle settings ---
        self.declare_parameter("audio_trigger", True)       # True = wait for audio, False = semi-idle
        self.declare_parameter("idle_fps", 1.0)             # semi-idle analysis rate (frames per second)
        self.declare_parameter("idle_window_s", 6.0)        # semi-idle sliding window length
        self.declare_parameter("idle_min_frames", 3)        # frames needed before a semi-idle verdict
        defaults = VerifierConfig()
        self.declare_parameter("yolo_imgsz", defaults.yolo_imgsz)
        self.declare_parameter("yolo_min_conf", defaults.yolo_min_conf)
        self.declare_parameter("yolo_cry_conf", defaults.yolo_cry_conf)
        self.declare_parameter("frame_cry_threshold", defaults.frame_cry_threshold)
        self.declare_parameter("min_face_fraction", defaults.min_face_fraction)
        self.declare_parameter("confirm_fraction", defaults.confirm_fraction)

        def p(name):
            return self.get_parameter(name).value

        self.cfg = VerifierConfig(
            yolo_imgsz=int(p("yolo_imgsz")),
            yolo_min_conf=float(p("yolo_min_conf")),
            yolo_cry_conf=float(p("yolo_cry_conf")),
            frame_cry_threshold=float(p("frame_cry_threshold")),
            min_face_fraction=float(p("min_face_fraction")),
            confirm_fraction=float(p("confirm_fraction")),
        )
        self.window_s = float(p("window_s"))
        self.target_fps = float(p("target_fps"))
        self.cooldown_s = float(p("cooldown_s"))
        self.audio_trigger = bool(p("audio_trigger"))
        self.idle_fps = max(0.1, float(p("idle_fps")))
        self.idle_window_s = float(p("idle_window_s"))
        self.idle_min_frames = int(p("idle_min_frames"))

        weights = p("yolo_weights") or os.path.join(share, "models", "best.pt")
        landmarker = p("landmarker_path") or os.path.join(share, "models", "face_landmarker.task")

        # ---- models (loaded once at start-up, not per trigger) ----
        self.analyzer = FrameAnalyzer(weights, landmarker, self.cfg, warn=self.get_logger().warn)
        self.bridge = CvBridge()

        # ---- state ----
        self._collecting = False      # audio mode: True while the 6 s window is open
        self._votes = []              # audio mode: votes of the current window
        self._deadline = 0.0
        self._last_analysed = 0.0
        self._last_alert = None       # monotonic time of the last alert (audio mode cooldown)
        self._idle_votes = deque()    # semi-idle mode: sliding window of recent votes
        self._idle_last_verdict = None  # semi-idle mode: last verdict published
        self._rebuild_idle_buffer()

        # ---- topics ----
        # Camera drivers publish with the "sensor data" QoS (best effort). A subscriber using
        # the default reliable QoS would silently receive NOTHING, so we match it here.
        self.create_subscription(Image, p("image_topic"), self._on_image, qos_profile_sensor_data)
        self.create_subscription(Bool, p("trigger_topic"), self._on_trigger, 10)
        self._pub_verdict = self.create_publisher(String, "/visual/verdict", 10)
        self._pub_alert = self.create_publisher(Bool, "/visual/alert", 10)

        # Timer that ends the window even if no images are arriving.
        self.create_timer(0.1, self._on_timer)

        # Lets you flip the mode live with:  ros2 param set /cry_visual_verifier audio_trigger false
        self.add_on_set_parameters_callback(self._on_param_change)
        self.get_logger().info(f"cry_visual_verifier ready: {self._mode_text()}")

    # -------------------------------------------------------------- mode handling
    def _mode_text(self) -> str:
        if self.audio_trigger:
            return "audio_trigger=true, waiting for the audio trigger (camera frames ignored until then)"
        return (f"audio_trigger=false, SEMI-IDLE: watching the camera by itself at {self.idle_fps:g} fps, "
                f"window {self.idle_window_s:g} s, audio trigger ignored")

    def _rebuild_idle_buffer(self):
        """Create the sliding window sized for idle_fps * idle_window_s frames."""
        size = max(1, int(round(self.idle_fps * self.idle_window_s)))
        self._idle_votes = deque(maxlen=size)

    def _on_param_change(self, params):
        """Called by ROS whenever someone changes a parameter while the node is running."""
        changed = False
        for prm in params:
            if prm.name == "audio_trigger":
                self.audio_trigger = bool(prm.value)
            elif prm.name == "idle_fps":
                self.idle_fps = max(0.1, float(prm.value))
            elif prm.name == "idle_window_s":
                self.idle_window_s = float(prm.value)
            elif prm.name == "idle_min_frames":
                self.idle_min_frames = int(prm.value)
            if prm.name in _MODE_PARAMS:
                changed = True
        if changed:
            # Start both modes from a clean slate so old votes / alerts never leak across a switch.
            self._collecting = False
            self._votes = []
            self._last_alert = None
            self._idle_last_verdict = None
            self._last_analysed = 0.0
            self._rebuild_idle_buffer()
            self.get_logger().info(f"mode changed: {self._mode_text()}")
        return SetParametersResult(successful=True)

    # -------------------------------------------------------------- callbacks
    def _on_trigger(self, msg: Bool):
        """The audio stage says 'cry'. Start collecting frames (unless busy or in cooldown)."""
        if not self.audio_trigger:
            return  # semi-idle mode: audio is not needed (and not trusted for decisions)
        if not msg.data or self._collecting:
            return
        now = time.monotonic()
        if self._last_alert is not None and now - self._last_alert < self.cooldown_s:
            self._publish("COOLDOWN", True, "alert already active")
            return
        self._votes = []
        self._deadline = now + self.window_s
        self._last_analysed = 0.0
        self._collecting = True
        self.get_logger().info(f"audio trigger: watching camera for {self.window_s:.0f} s")

    def _on_image(self, msg: Image):
        """Called for every camera frame; routes it to the active mode."""
        if self.audio_trigger:
            self._collect_frame(msg)
        else:
            self._monitor_frame(msg)

    def _collect_frame(self, msg: Image):
        """Audio mode: does real work only while COLLECTING (after a trigger)."""
        if not self._collecting:
            return
        now = time.monotonic()
        if now - self._last_analysed < 1.0 / self.target_fps:
            return  # skip frames to stay near target_fps (saves CPU)
        self._last_analysed = now
        try:
            rgb = self.bridge.imgmsg_to_cv2(msg, desired_encoding="rgb8")
            self._votes.append(fuse(self.analyzer.observe(rgb), self.cfg))
        except Exception as exc:  # safety rule 2
            self.get_logger().error(f"frame analysis failed: {exc!r}")
            self._collecting = False
            self._publish("ERROR", True, repr(exc))
            return
        if early_confirm(self._votes, self.cfg):
            self._finish()

    def _monitor_frame(self, msg: Image):
        """Semi-idle mode: analyse a frame every 1/idle_fps seconds and keep a sliding window."""
        now = time.monotonic()
        if now - self._last_analysed < 1.0 / self.idle_fps:
            return  # most frames are skipped: this is what makes it "semi-idle"
        self._last_analysed = now
        try:
            rgb = self.bridge.imgmsg_to_cv2(msg, desired_encoding="rgb8")
            self._idle_votes.append(fuse(self.analyzer.observe(rgb), self.cfg))
        except Exception as exc:
            self.get_logger().error(f"frame analysis failed: {exc!r}")
            self._publish_on_change("ERROR", False, repr(exc))
            return

        # Wait for a few frames first: one single frame is too little to judge.
        if len(self._idle_votes) < min(self.idle_min_frames, self._idle_votes.maxlen):
            return
        result = decide(list(self._idle_votes), self.cfg)
        # Without audio there is nothing to double-check: only a SEEN cry raises the alert.
        self._publish_on_change(result.verdict, result.verdict == "CONFIRMED", result.reason)

    def _on_timer(self):
        """End the window when time is up (also covers a camera that stopped publishing)."""
        if self._collecting and time.monotonic() >= self._deadline:
            self._finish()

    # -------------------------------------------------------------- helpers
    def _finish(self):
        self._collecting = False
        result = decide(self._votes, self.cfg)
        alert = result.verdict != "REJECTED"   # safety rule 1
        self._publish(result.verdict, alert, result.reason)

    def _publish_on_change(self, verdict: str, alert: bool, reason: str):
        """Semi-idle mode: publish only when the verdict differs from the last one (no spam)."""
        if verdict != self._idle_last_verdict:
            self._idle_last_verdict = verdict
            self._publish(verdict, alert, reason)

    def _publish(self, verdict: str, alert: bool, reason: str):
        if alert:
            self._last_alert = time.monotonic()
        self._pub_verdict.publish(String(data=verdict))
        self._pub_alert.publish(Bool(data=alert))
        self.get_logger().info(f"verdict={verdict} alert={alert} ({reason})")


def main(args=None):
    rclpy.init(args=args)
    node = CryVisualNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

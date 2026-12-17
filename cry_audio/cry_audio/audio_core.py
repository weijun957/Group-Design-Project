"""
audio_core.py  --  everything about the AUDIO cry detector that does NOT need ROS.

Keeping this file free of ROS means we can unit-test it on any machine, and run it on a plain
.wav file from the command line:

    python3 -m cry_audio.audio_core my_recording.wav

Pipeline (same ideas as your live_monitor.py, plus resampling):

    raw bytes from the mic driver (48 kHz, 16-bit)
        -> floats between -1 and 1
        -> keep the last `window_s` seconds (RollingBuffer)
        -> resample 48 kHz -> 16 kHz (DistilHuBERT needs 16 kHz)
        -> noise gate: too quiet? skip the model            (your ENERGY_GATE)
        -> DistilHuBERT: crying score 0..1
        -> score > threshold ?  -> cry heard                (your THRESHOLD)
        -> TriggerGate: do not re-trigger again and again
"""
from __future__ import annotations

import time
from collections import deque
from dataclasses import dataclass
from math import gcd
from typing import Callable, Optional

import numpy as np


# --------------------------------------------------------------------------------------
# Settings. The ROS node fills this from config/audio.yaml; defaults = your live_monitor.py
# --------------------------------------------------------------------------------------
@dataclass
class AudioConfig:
    model_id: str = "Marcos12886/distilhubert-finetuned-cry-detector"
    input_rate: int = 48000      # sample rate of the mic driver (the team launch file uses 48000)
    model_rate: int = 16000      # DistilHuBERT / HuBERT need 16 kHz
    window_s: float = 3.0        # length of audio given to the model (your DURATION)
    hop_s: float = 1.0           # how often we run the model (new answer every hop_s seconds)
    energy_gate: float = 0.015   # RMS below this = quiet room, skip the model (your ENERGY_GATE)
    threshold: float = 0.92      # crying score needed to call it a cry (your THRESHOLD)
    retrigger_s: float = 10.0    # after a trigger, stay quiet this long before triggering again
    local_files_only: bool = False  # True = never go online (use the cached model, e.g. on the Pi)


# --------------------------------------------------------------------------------------
# Small audio helpers
# --------------------------------------------------------------------------------------
def pcm16_bytes_to_float(raw: bytes) -> np.ndarray:
    """Convert the driver's bytes (16-bit little-endian samples) to floats in [-1, 1].

    With format:=wave the very first message starts with a 44-byte WAV header ("RIFF...").
    That header is not sound, so we strip it. All other messages are plain samples.
    """
    if raw[:4] == b"RIFF":
        i = raw.find(b"data")                      # the header ends right after the 'data' + size field
        raw = raw[i + 8:] if i != -1 else raw[44:]
    raw = raw[: len(raw) // 2 * 2]                 # a sample is 2 bytes, drop a stray odd byte
    return np.frombuffer(raw, dtype="<i2").astype(np.float32) / 32768.0


def resample(x: np.ndarray, in_rate: int, out_rate: int) -> np.ndarray:
    """Change the sample rate (48000 -> 16000 means keeping 1 sample in 3, after low-pass filtering).

    The filter matters: just dropping samples would fold high frequencies back into the audible
    range ("aliasing") and distort the sound the model sees. scipy's resample_poly does it properly.
    """
    if in_rate == out_rate:
        return x.astype(np.float32, copy=False)
    g = gcd(in_rate, out_rate)
    up, down = out_rate // g, in_rate // g         # 48000 -> 16000 gives up=1, down=3
    try:
        from scipy.signal import resample_poly
        return resample_poly(x, up, down).astype(np.float32)
    except ImportError:
        # Fallback without scipy: average each group of `down` samples (a crude low-pass), then
        # pick them. Only exact for whole-number ratios like 48000/16000.
        if up != 1:
            raise
        n = len(x) // down * down
        return x[:n].reshape(-1, down).mean(axis=1).astype(np.float32)


def rms(x: np.ndarray) -> float:
    """Root-mean-square loudness of a signal (your noise-gate measurement)."""
    return float(np.sqrt(np.mean(np.square(x)))) if len(x) else 0.0


# --------------------------------------------------------------------------------------
# RollingBuffer: remembers the most recent `window_s` seconds of microphone audio
# --------------------------------------------------------------------------------------
class RollingBuffer:
    def __init__(self, rate: int, window_s: float):
        self.rate = rate
        self.max_samples = int(rate * window_s)
        self._chunks: deque[np.ndarray] = deque()
        self._n = 0

    def add(self, chunk: np.ndarray) -> None:
        self._chunks.append(chunk)
        self._n += len(chunk)
        while self._n - len(self._chunks[0]) >= self.max_samples:   # drop whole old chunks
            self._n -= len(self._chunks.popleft())

    def is_full(self) -> bool:
        return self._n >= self.max_samples

    def get(self) -> np.ndarray:
        """The newest `max_samples` samples (or fewer if not filled yet)."""
        if not self._chunks:
            return np.zeros(0, dtype=np.float32)
        return np.concatenate(self._chunks)[-self.max_samples:]


# --------------------------------------------------------------------------------------
# The DistilHuBERT cry detector
# --------------------------------------------------------------------------------------
class CryDetector:
    """Wraps the Hugging Face pipeline you already use in live_monitor.py."""

    def __init__(self, cfg: AudioConfig):
        # Imported here so the rest of this file (and its unit tests) works without transformers.
        from transformers import pipeline
        kwargs = {"local_files_only": True} if cfg.local_files_only else {}
        self._pipe = pipeline("audio-classification", model=cfg.model_id, model_kwargs=kwargs)

    def crying_score(self, audio_16k: np.ndarray, rate: int = 16000) -> float:
        """Probability (0..1) that this audio is a crying baby."""
        preds = self._pipe(audio_16k, sampling_rate=rate)
        for p in preds:
            if "cry" in p["label"].lower():          # label is "crying" for this model
                return float(p["score"])
        return 0.0


# --------------------------------------------------------------------------------------
# One decision: gate + model + threshold
# --------------------------------------------------------------------------------------
@dataclass
class Decision:
    state: str        # "QUIET" (gate closed, model skipped) | "NOISE" (model said no) | "CRY"
    score: float      # crying score (0.0 when the gate skipped the model)
    loudness: float   # RMS of the window


def evaluate(window_16k: np.ndarray, cfg: AudioConfig,
             score_fn: Callable[[np.ndarray], float]) -> Decision:
    """Run the noise gate, then the model, then the threshold on ONE window of 16 kHz audio."""
    level = rms(window_16k)
    if level < cfg.energy_gate:
        return Decision("QUIET", 0.0, level)         # too quiet: skip the (slow) model entirely
    score = score_fn(window_16k)
    return Decision("CRY" if score > cfg.threshold else "NOISE", score, level)


# --------------------------------------------------------------------------------------
# TriggerGate: a cry lasts many seconds; we want ONE trigger, not one per window
# --------------------------------------------------------------------------------------
class TriggerGate:
    def __init__(self, retrigger_s: float, clock: Callable[[], float] = time.monotonic):
        self.retrigger_s = retrigger_s
        self._clock = clock
        self._last: Optional[float] = None

    def should_fire(self, decision: Decision) -> bool:
        if decision.state != "CRY":
            return False
        now = self._clock()
        if self._last is not None and now - self._last < self.retrigger_s:
            return False                              # still inside the quiet period
        self._last = now
        return True


# --------------------------------------------------------------------------------------
# Command line: test the detector on a .wav file with no ROS and no microphone
# --------------------------------------------------------------------------------------
def _main() -> None:
    import sys
    import wave

    if len(sys.argv) < 2:
        print("usage: python3 -m cry_audio.audio_core file.wav")
        return
    with wave.open(sys.argv[1], "rb") as w:
        rate, ch, width = w.getframerate(), w.getnchannels(), w.getsampwidth()
        assert width == 2, "this test only reads 16-bit wav files"
        x = pcm16_bytes_to_float(w.readframes(w.getnframes()))
    if ch > 1:
        x = x.reshape(-1, ch).mean(axis=1)            # stereo -> mono
    x = resample(x, rate, 16000)

    cfg = AudioConfig()
    print("loading model ...")
    det = CryDetector(cfg)
    win, hop = int(cfg.window_s * 16000), int(cfg.hop_s * 16000)
    print(f"{'time':>6}  {'loudness':>8}  {'score':>6}  state")
    for start in range(0, max(1, len(x) - win + 1), hop):
        d = evaluate(x[start:start + win], cfg, det.crying_score)
        print(f"{start / 16000:5.1f}s  {d.loudness:8.4f}  {d.score:6.3f}  {d.state}")


if __name__ == "__main__":
    _main()

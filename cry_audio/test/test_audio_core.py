"""Unit tests for audio_core.py: no ROS, no microphone, no model download needed."""
import numpy as np

from cry_audio.audio_core import (AudioConfig, Decision, RollingBuffer, TriggerGate, evaluate,
                                  pcm16_bytes_to_float, resample, rms)


def test_pcm_conversion_range():
    raw = np.array([0, 16384, -32768, 32767], dtype="<i2").tobytes()
    x = pcm16_bytes_to_float(raw)
    assert x.dtype == np.float32 and abs(x[1] - 0.5) < 1e-4 and x[2] == -1.0


def test_wav_header_is_stripped():
    header = b"RIFF" + b"\x00" * 4 + b"WAVEfmt " + b"\x10\x00\x00\x00" + b"\x00" * 16 + b"data" + b"\x00" * 4
    samples = np.array([1000, -1000], dtype="<i2").tobytes()
    assert len(pcm16_bytes_to_float(header + samples)) == 2


def test_odd_byte_is_dropped():
    assert len(pcm16_bytes_to_float(b"\x01\x02\x03")) == 1


def test_resample_48k_to_16k_keeps_a_tone():
    t = np.arange(48000) / 48000
    y = resample(np.sin(2 * np.pi * 440 * t).astype(np.float32), 48000, 16000)
    assert abs(len(y) - 16000) <= 2
    assert abs(rms(y) - 0.7071) < 0.02          # a 440 Hz tone keeps its loudness


def test_rolling_buffer_keeps_only_the_window():
    b = RollingBuffer(rate=100, window_s=1.0)   # 100 samples
    for i in range(10):
        b.add(np.full(30, i, dtype=np.float32))
    out = b.get()
    assert b.is_full() and len(out) == 100 and out[-1] == 9


def test_gate_skips_model_when_quiet():
    called = []
    d = evaluate(np.zeros(100, dtype=np.float32), AudioConfig(), lambda w: called.append(1) or 1.0)
    assert d.state == "QUIET" and not called


def test_threshold_decides_cry_or_noise():
    loud = np.full(100, 0.1, dtype=np.float32)
    assert evaluate(loud, AudioConfig(), lambda w: 0.95).state == "CRY"
    assert evaluate(loud, AudioConfig(), lambda w: 0.50).state == "NOISE"


def test_trigger_gate_fires_once_then_rearms():
    now = [0.0]
    g = TriggerGate(10.0, clock=lambda: now[0])
    cry, noise = Decision("CRY", 0.99, 0.1), Decision("NOISE", 0.1, 0.1)
    assert g.should_fire(cry)
    now[0] = 5.0
    assert not g.should_fire(cry)               # inside the quiet period
    assert not g.should_fire(noise)
    now[0] = 11.0
    assert g.should_fire(cry)                   # re-armed

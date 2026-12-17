"""
Unit tests for verifier_core.py. These need NO ROS and NO camera, only pytest + numpy.

Run them either way:
    colcon test --packages-select cry_visual && colcon test-result --verbose
    python -m pytest test/ -v          (from inside the cry_visual package folder)
"""

import numpy as np

from cry_visual.verifier_core import (Detection, FrameObs, VerifierConfig, crop_with_padding,
                                      decide, distress_score, early_confirm, fuse)

CFG = VerifierConfig()


def det(label, conf):
    return Detection(label, conf, (0, 0, 10, 10))


# ---------------------------------------------------------------- fuse()
def test_yolo_cry_votes_cry():
    assert fuse(FrameObs(det("Cry", 0.8), 0.05), CFG) is True


def test_expression_score_alone_votes_cry():
    assert fuse(FrameObs(None, 0.5), CFG) is True


def test_calm_face_votes_calm():
    assert fuse(FrameObs(det("Sleep", 0.9), 0.05), CFG) is False


def test_weak_yolo_cry_is_not_enough():
    assert fuse(FrameObs(det("Cry", 0.30), 0.05), CFG) is False   # below yolo_cry_conf 0.40


def test_no_face_gives_none():
    assert fuse(FrameObs(None, None), CFG) is None


# ---------------------------------------------------------------- decide()
def test_mostly_crying_is_confirmed():
    assert decide([True] * 20 + [False] * 10, CFG).verdict == "CONFIRMED"


def test_calm_is_rejected():
    assert decide([False] * 30, CFG).verdict == "REJECTED"


def test_barely_visible_face_is_unknown():
    assert decide([None] * 28 + [True] * 2, CFG).verdict == "UNKNOWN"


def test_no_frames_is_unknown():
    assert decide([], CFG).verdict == "UNKNOWN"


# ---------------------------------------------------------------- early_confirm()
def test_early_confirm_needs_enough_frames():
    assert early_confirm([True] * 5, CFG) is False        # clear, but too few frames yet
    assert early_confirm([True] * 15, CFG) is True


# ---------------------------------------------------------------- helpers
def test_distress_score_is_weighted_sum():
    shapes = {"jawOpen": 0.8, "browDownLeft": 0.5, "browDownRight": 0.5,
              "eyeSquintLeft": 0.6, "eyeSquintRight": 0.6}
    assert round(distress_score(shapes), 2) == 0.47


def test_crop_is_padded_and_clamped():
    img = np.zeros((480, 640, 3), dtype=np.uint8)
    assert crop_with_padding(img, (100, 100, 200, 200), 0.25).shape[:2] == (150, 150)
    edge = crop_with_padding(img, (600, 440, 700, 520), 0.25)
    assert edge.shape[0] <= 480 and edge.shape[1] <= 640

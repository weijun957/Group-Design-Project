"""
verifier_core.py  --  the ROS-FREE brain of the visual cry verifier
===================================================================

WHY THIS FILE EXISTS
--------------------
In a ROS 2 package it pays to keep the "thinking" separate from the "plumbing":

    verifier_core.py   (this file)  pure Python: YOLO + MediaPipe + voting logic.
                                    No rclpy, no topics. You can unit-test it with plain pytest.
    verifier_node.py                the ROS plumbing: subscribes to topics, calls this file,
                                    publishes the result.

All the tunable numbers that used to be module constants now live in VerifierConfig, so the
node can fill them from ROS parameters (config/verifier.yaml) and the tests can change them.

HOW THE VERDICT IS MADE (same logic as visual_verifier.py)
----------------------------------------------------------
Per frame:   YOLO finds the baby's face and labels it (Cry / Happy / Neutral / Sleep).
             MediaPipe scores the facial expression on the face crop.
             Vote = crying-like if (YOLO says Cry confidently) OR (expression score is high).
Over a window of frames:
             CONFIRMED  enough crying-like frames
             REJECTED   face clearly seen but calm
             UNKNOWN    face barely seen  (the alert must still go through)
"""

from __future__ import annotations

import os
import urllib.request
from dataclasses import dataclass

import numpy as np

# MediaPipe face landmarker model (about 4 MB). Downloaded once if the file is missing.
LANDMARKER_URL = (
    "https://storage.googleapis.com/mediapipe-models/face_landmarker/"
    "face_landmarker/float16/1/face_landmarker.task"
)

# How much each blendshape contributes to the "crying face" score (weights sum to 1.0).
# jawOpen dominates: a wide-open mouth is the strongest visual cue of crying. Brow, eye and
# mouth-corner terms help separate crying from yawning or talking.
BLENDSHAPE_WEIGHTS = {
    "jawOpen": 0.35,
    "mouthStretchLeft": 0.10,
    "mouthStretchRight": 0.10,
    "browDownLeft": 0.10,
    "browDownRight": 0.10,
    "eyeSquintLeft": 0.075,
    "eyeSquintRight": 0.075,
    "mouthFrownLeft": 0.05,
    "mouthFrownRight": 0.05,
}


# ----------------------------------------------------------------------------
# Configuration and data types
# ----------------------------------------------------------------------------

@dataclass
class VerifierConfig:
    """Every tunable number in one place (the node fills this from ROS parameters)."""
    yolo_imgsz: int = 320               # YOLO inference size; must match the training size
    yolo_min_conf: float = 0.25         # ignore YOLO boxes below this confidence entirely
    yolo_cry_conf: float = 0.40         # a "Cry" box needs this confidence to count as a cry vote
    crop_padding: float = 0.25          # grow the face box by 25 % each side before cropping
    frame_cry_threshold: float = 0.30   # expression score above this = crying-like vote
    min_face_fraction: float = 0.25     # face in < 25 % of frames -> UNKNOWN
    confirm_fraction: float = 0.35      # >= 35 % of face-frames crying-like -> CONFIRMED
    early_confirm_fraction: float = 0.60   # stop early when this clear...
    early_confirm_min_face_frames: int = 12  # ...after at least this many face frames
    cry_class_names: tuple = ("cry", "crying")  # lower-case class names meaning "crying"


@dataclass
class Detection:
    """One YOLO box: class label, confidence and pixel box (x1, y1, x2, y2)."""
    label: str
    conf: float
    box: tuple


@dataclass
class FrameObs:
    """Everything learned from ONE frame."""
    det: Detection | None   # best YOLO box, or None
    blend: float | None     # MediaPipe expression score 0..1, or None (no face found)


@dataclass
class VerifyResult:
    verdict: str            # "CONFIRMED" | "REJECTED" | "UNKNOWN"
    cry_fraction: float     # share of face-frames that looked like crying
    face_fraction: float    # share of all frames in which a face was found
    frames_total: int
    frames_with_face: int
    reason: str             # human-readable explanation for the logs


# ----------------------------------------------------------------------------
# Pure logic (no camera, no models: trivially unit-testable)
# ----------------------------------------------------------------------------

def distress_score(blendshapes: dict) -> float:
    """Weighted sum of the facial blendshapes that characterise a crying face."""
    return sum(w * blendshapes.get(name, 0.0) for name, w in BLENDSHAPE_WEIGHTS.items())


def fuse(obs: FrameObs, cfg: VerifierConfig):
    """
    Combine the two stages into ONE vote for this frame.
        None  -> no face evidence (neither stage found a face)
        True  -> crying-like (YOLO says Cry confidently OR expression score is high)
        False -> a face was found but it does not look like crying
    """
    if obs.det is None and obs.blend is None:
        return None
    yolo_cry = (
        obs.det is not None
        and obs.det.label.lower() in cfg.cry_class_names
        and obs.det.conf >= cfg.yolo_cry_conf
    )
    blend_cry = obs.blend is not None and obs.blend >= cfg.frame_cry_threshold
    return yolo_cry or blend_cry


def early_confirm(votes: list, cfg: VerifierConfig) -> bool:
    """True when the cry is already so clear that there is no need to wait for the full window."""
    face_votes = [v for v in votes if v is not None]
    if len(face_votes) < cfg.early_confirm_min_face_frames:
        return False
    return sum(face_votes) / len(face_votes) >= cfg.early_confirm_fraction


def decide(votes: list, cfg: VerifierConfig) -> VerifyResult:
    """Turn the per-frame votes (True / False / None) into a verdict."""
    total = len(votes)
    face_votes = [v for v in votes if v is not None]
    n_face = len(face_votes)

    if total == 0:
        return VerifyResult("UNKNOWN", 0.0, 0.0, 0, 0, "no frames received (camera problem?)")

    face_fraction = n_face / total
    if face_fraction < cfg.min_face_fraction:  # not enough evidence either way
        return VerifyResult("UNKNOWN", 0.0, face_fraction, total, n_face,
                            f"face visible in only {face_fraction:.0%} of frames")

    cry_fraction = sum(face_votes) / n_face    # True counts as 1
    if cry_fraction >= cfg.confirm_fraction:
        verdict, reason = "CONFIRMED", f"crying-like face in {cry_fraction:.0%} of face frames"
    else:
        verdict, reason = "REJECTED", f"only {cry_fraction:.0%} of face frames crying-like"
    return VerifyResult(verdict, cry_fraction, face_fraction, total, n_face, reason)


def crop_with_padding(rgb: np.ndarray, box: tuple, pad: float) -> np.ndarray:
    """Cut the face box out of the frame, grown by `pad` on each side and clamped to the image."""
    h, w = rgb.shape[:2]
    x1, y1, x2, y2 = box
    dx, dy = int((x2 - x1) * pad), int((y2 - y1) * pad)
    x1, y1 = max(0, x1 - dx), max(0, y1 - dy)
    x2, y2 = min(w, x2 + dx), min(h, y2 + dy)
    return rgb[y1:y2, x1:x2]


# ----------------------------------------------------------------------------
# Models (heavy imports happen inside the classes so the logic above stays testable)
# ----------------------------------------------------------------------------

def ensure_landmarker(path: str) -> str:
    """Return the path of the MediaPipe model, downloading it once if it is missing."""
    if not os.path.exists(path):
        print(f"Downloading MediaPipe face landmarker to {path} ...")
        urllib.request.urlretrieve(LANDMARKER_URL, path)
    return path


class BabyFaceDetector:
    """Stage A: your trained Ultralytics YOLO model (Cry / Happy / Neutral / Sleep faces)."""

    def __init__(self, weights: str, cfg: VerifierConfig):
        from ultralytics import YOLO
        # task="detect" lets Ultralytics load exported folders (e.g. NCNN) without guessing.
        self._model = YOLO(weights, task="detect")
        self._cfg = cfg
        self._names = self._model.names  # class id -> class name, read from the model itself

    def detect(self, rgb: np.ndarray):
        """Return the single most confident Detection in the frame, or None."""
        # Ultralytics treats numpy arrays as BGR, our frames are RGB -> flip the channel order.
        bgr = np.ascontiguousarray(rgb[..., ::-1])
        res = self._model.predict(bgr, imgsz=self._cfg.yolo_imgsz,
                                  conf=self._cfg.yolo_min_conf, verbose=False)[0]
        if len(res.boxes) == 0:
            return None
        best = int(res.boxes.conf.argmax())
        x1, y1, x2, y2 = (int(v) for v in res.boxes.xyxy[best].tolist())
        label = str(self._names[int(res.boxes.cls[best])])
        return Detection(label, float(res.boxes.conf[best]), (x1, y1, x2, y2))


class FrameAnalyzer:
    """Stage A (YOLO) + Stage B (MediaPipe expression on the crop) for one frame at a time."""

    def __init__(self, yolo_weights: str, landmarker_path: str, cfg: VerifierConfig, warn=print):
        import mediapipe as mp
        from mediapipe.tasks import python as mp_python
        from mediapipe.tasks.python import vision

        self._mp = mp
        self._cfg = cfg
        options = vision.FaceLandmarkerOptions(
            base_options=mp_python.BaseOptions(model_asset_path=ensure_landmarker(landmarker_path)),
            running_mode=vision.RunningMode.IMAGE,   # each call independent (the crop jumps around)
            num_faces=1,
            output_face_blendshapes=True,            # the expression scores we need
            min_face_detection_confidence=0.4,       # lowered a bit: infant faces score lower
            min_face_presence_confidence=0.4,
        )
        self._landmarker = vision.FaceLandmarker.create_from_options(options)

        # Stage A is optional: no weights file = MediaPipe on the whole frame only.
        self._yolo = None
        if yolo_weights and os.path.exists(yolo_weights):
            self._yolo = BabyFaceDetector(yolo_weights, cfg)
        else:
            warn(f"YOLO weights '{yolo_weights}' not found: running MediaPipe-only mode.")

    def _blend_score(self, region: np.ndarray):
        """MediaPipe expression score (0..1) for an RGB region, or None if no face is found."""
        if region.size == 0:
            return None
        mp_image = self._mp.Image(image_format=self._mp.ImageFormat.SRGB,
                                  data=np.ascontiguousarray(region))
        result = self._landmarker.detect(mp_image)
        if not result.face_blendshapes:
            return None
        shapes = {c.category_name: c.score for c in result.face_blendshapes[0]}
        return distress_score(shapes)

    def observe(self, rgb: np.ndarray) -> FrameObs:
        """Analyse one RGB frame with both stages."""
        det = self._yolo.detect(rgb) if self._yolo else None
        # If YOLO found a face, give MediaPipe just that crop; otherwise try the whole frame.
        region = crop_with_padding(rgb, det.box, self._cfg.crop_padding) if det else rgb
        return FrameObs(det, self._blend_score(region))

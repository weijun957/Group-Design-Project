Put your model files here. setup.py installs everything in this folder into the package:

  best.pt                  your trained YOLO weights (about 5 MB)  -> default yolo_weights
  face_landmarker.task     MediaPipe model (about 4 MB, optional: it is downloaded
                           automatically on first run if missing, which needs internet)

Large models (for example your audio DistilHuBERT weights) should NOT live here. Keep them
outside the package and point to them with a ROS parameter (an absolute path), so the package
stays small and easy to copy to the Pi.

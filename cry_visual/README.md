# cry_visual

Visual second-stage verifier for the infant cry detection system. When the audio stage thinks it
heard a cry, this ROS 2 node looks at the camera and answers: **is the baby really crying?**
It is meant to remove false alarms from the audio stage without ever silencing a real cry.

Target: ROS 2 Humble, Ubuntu 22.04, Python 3.10 (`ament_python` package).

> **Status:** tested on a laptop with a USB webcam (own face and pictures of babies shown on a
> screen). **Not yet tested on the Raspberry Pi, with a real baby, or with the real audio node.**
> The thresholds in `config/verifier.yaml` are starting values, not tuned ones.

## How it works

```
 audio node ──(Bool: cry heard)──►  cry_visual_verifier  ──► /visual/verdict (String)
                                          ▲                  /visual/alert   (Bool)
 camera driver ──(Image frames)───────────┘
```

For every analysed camera frame two models look at the picture:

1. **YOLO** (`models/best.pt`) finds the baby's face and labels it `Cry`, `Happy`, `Neutral` or `Sleep`.
2. **MediaPipe Face Landmarker** (`models/face_landmarker.task`) scores the facial expression
   (mouth open, brows lowered, eyes squeezed) on the face crop that YOLO found.

Each frame then gets one vote:

| Vote | Meaning |
|---|---|
| crying-like | YOLO says `Cry` with confidence >= `yolo_cry_conf`, **or** the expression score >= `frame_cry_threshold` |
| calm | a face was found but neither signal fired |
| no face | neither model found a face |

The votes of a time window are turned into a verdict:

| Verdict | Meaning |
|---|---|
| `CONFIRMED` | a face was seen and it looked like crying in >= `confirm_fraction` of the face frames |
| `REJECTED` | a face was clearly seen and it was calm |
| `UNKNOWN` | the face was visible in fewer than `min_face_fraction` of the frames (turned away, covered, dark) |
| `ERROR` | the analysis crashed (audio mode only: treated as an alert) |
| `COOLDOWN` | audio mode only: an alert was raised less than `cooldown_s` ago, camera not re-checked |

## Modes (parameter `audio_trigger`)

### `audio_trigger: true` (default, the real system)

The node waits for the audio stage. Camera frames that arrive in the meantime are ignored.

1. Audio node publishes `std_msgs/Bool` `True` on `/audio/cry_detected`.
2. The node analyses the camera for up to `window_s` seconds (at `target_fps` frames per second).
   It stops early if the cry is already very clear (about 2-3 s).
3. It publishes the verdict and `/visual/alert`.

Safety rules in this mode: **only `REJECTED` gives `alert = False`**. `CONFIRMED`, `UNKNOWN`,
`ERROR` and `COOLDOWN` all give `alert = True`. The camera may only cancel an alarm when it has
real evidence that the baby is calm; if it cannot see the face, or anything fails, the audio alarm goes through.

### `audio_trigger: false` ("semi-idle", visual-only)

For testing the visual part without the audio node. The audio trigger is ignored. The node looks
at the camera by itself at a low rate (`idle_fps`, default 1 frame per second) over a sliding window
of `idle_window_s` seconds, and publishes a verdict only when it **changes**. Without audio there is
nothing to double-check, so `alert = True` **only for `CONFIRMED`**.

### Switching modes

While the node is running (no restart, no rebuild):

```bash
ros2 param set /cry_visual_verifier audio_trigger false
ros2 param set /cry_visual_verifier audio_trigger true
```

The live change is lost when the node stops. For a permanent change edit `audio_trigger` in
`config/verifier.yaml` and launch again (no rebuild needed if built with `--symlink-install`).

## Topics

| Topic | Type | Direction | Notes |
|---|---|---|---|
| `/audio/cry_detected` (`trigger_topic`) | `std_msgs/Bool` | in | audio stage publishes `True` when it hears a cry |
| `/image_raw` (`image_topic`) | `sensor_msgs/Image` | in | from the camera driver; best-effort QoS |
| `/visual/verdict` | `std_msgs/String` | out | `CONFIRMED` / `REJECTED` / `UNKNOWN` / `ERROR` / `COOLDOWN` |
| `/visual/alert` | `std_msgs/Bool` | out | `True` = raise the alarm |

**For the audio package:** publish `True` on `/audio/cry_detected` when the audio model detects a
cry, and use `/visual/alert` as the final decision.

## The output signal: how other packages use it

**Subscribe to `/visual/alert` (`std_msgs/Bool`). This is the final decision of the whole cry system.**

| `/visual/alert` | Meaning | What to do |
|---|---|---|
| `True` | Raise the alarm: the baby is crying, or the camera could not rule it out | notify the parent, play a sound, move the robot, ... |
| `False` | The audio stage heard something, but the camera clearly saw a calm baby | do nothing |

`/visual/verdict` (`std_msgs/String`) carries the reason as text, for logging or a display:
`CONFIRMED`, `REJECTED`, `UNKNOWN`, `ERROR` or `COOLDOWN` (see the verdict table above).
Both topics are published together, verdict first, then alert.

Things to know when using it:

- **One message per verification, not a continuous stream.** In audio mode, one verification takes
  up to `window_s` seconds (about 2-6 s) after the audio trigger. Do not wait for a steady heartbeat.
- **Not latched.** A node that starts after the message was sent will not receive it. Start your
  subscriber before the cry system, and do not rely on reading the "last" alert.
- **Do not use `/audio/cry_detected` as the alarm.** That is only the first stage (it can be a
  false alarm). It is the trigger for this package.
- **Safe by design:** `alert = False` only when the camera clearly saw a calm face. Faces that
  cannot be seen, errors and cooldowns all give `True`, so a real cry is never silenced.
- In semi-idle mode (`audio_trigger: false`) `alert` is `True` only for `CONFIRMED` and messages are
  sent only when the verdict changes. That mode is for testing the camera alone.

Try it from a terminal:

```bash
ros2 topic echo /visual/alert      # prints "data: true" or "data: false"
ros2 topic echo /visual/verdict    # prints the reason text
```

Minimal Python node that reacts to the alarm (`rclpy`, in any other package):

```python
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool


class AlarmListener(Node):
    def __init__(self):
        super().__init__("alarm_listener")
        # Call self.on_alert every time the cry system sends its final decision.
        self.create_subscription(Bool, "/visual/alert", self.on_alert, 10)

    def on_alert(self, msg: Bool):
        if msg.data:
            self.get_logger().warn("Baby is crying -> do something here (sound, motor, notification)")
        else:
            self.get_logger().info("False alarm ruled out by the camera")


def main():
    rclpy.init()
    rclpy.spin(AlarmListener())
```

If another team member needs a different signal (another message type, a GPIO pin, a service),
it is a few lines in `_publish()` in `cry_visual/verifier_node.py`.

**Camera topic:** `/image_raw` is what the `v4l2_camera` driver (laptop webcam) publishes.
The team launch file uses `camera_ros`, which probably publishes `/camera/image_raw`; to be
confirmed with `ros2 topic list` on the robot. If so, set `image_topic` accordingly.

## Parameters (`config/verifier.yaml`)

| Parameter | Default | Meaning |
|---|---|---|
| `audio_trigger` | `true` | mode switch, see above |
| `image_topic` | `/image_raw` | camera image topic |
| `trigger_topic` | `/audio/cry_detected` | audio trigger topic |
| `yolo_weights` | `""` | `""` = `models/best.pt`; or an absolute path / NCNN folder |
| `landmarker_path` | `""` | `""` = `models/face_landmarker.task` |
| `window_s` | `6.0` | audio mode: how long the camera is watched after a trigger |
| `target_fps` | `5.0` | audio mode: analysis rate (raise only after measuring speed on the Pi) |
| `cooldown_s` | `10.0` | audio mode: no camera re-check this long after an alert |
| `idle_fps` | `1.0` | semi-idle: analysis rate |
| `idle_window_s` | `6.0` | semi-idle: sliding window length |
| `idle_min_frames` | `3` | semi-idle: frames needed before the first verdict |
| `yolo_imgsz` | `320` | YOLO input size, must match the training size |
| `yolo_min_conf` | `0.25` | ignore YOLO boxes below this confidence |
| `yolo_cry_conf` | `0.40` | a `Cry` box needs this confidence to count as a cry vote |
| `frame_cry_threshold` | `0.30` | expression score needed for a crying-like vote |
| `min_face_fraction` | `0.25` | below this share of frames with a face -> `UNKNOWN` |
| `confirm_fraction` | `0.35` | share of crying-like face frames needed for `CONFIRMED` |

## Install (Ubuntu 22.04, ROS 2 Humble)

```bash
# 1. put the package in a workspace (it sits next to the other team packages)
mkdir -p ~/group_ws/src && cd ~/group_ws/src
git clone https://github.com/weijun957/Group-Design-Project.git

# 2. ROS dependencies (v4l2_camera is only needed for webcam testing)
sudo apt install ros-humble-cv-bridge ros-humble-v4l2-camera

# 3. Python dependencies: pip packages, NOT installed by rosdep (PyTorch is a big download)
pip install -r Group-Design-Project/cry_visual/requirements.txt
```

Known issues with step 3:

- `numpy<2` is pinned because Humble's `cv_bridge` was built against NumPy 1.x.
- pip may install a `setuptools` newer than `colcon` accepts (`colcon-core requires setuptools<80`).
  If `colcon` complains, run `python3 -m pip install --user "setuptools==58.2.0"`.
  pip will then warn that PyTorch wants a newer setuptools; that warning can be ignored for inference.
- ROS starts nodes with the system Python, so the pip packages must be visible to it. Check with
  `/usr/bin/python3 -c "import numpy, mediapipe, ultralytics"`.

Models: `models/best.pt` (YOLO) and `models/face_landmarker.task` (MediaPipe) must be present.
If `face_landmarker.task` is missing it is downloaded on first start (needs internet):
`https://storage.googleapis.com/mediapipe-models/face_landmarker/face_landmarker/float16/1/face_landmarker.task`

## Build and run

```bash
cd ~/group_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select cry_visual --symlink-install
source install/setup.bash

ros2 launch cry_visual verifier.launch.py                    # webcam driver + verifier
ros2 launch cry_visual verifier.launch.py use_camera:=false  # verifier only (camera started elsewhere / rosbag)
```

The node is ready when it prints `cry_visual_verifier ready: ...`.

## Testing

```bash
# unit tests of the voting logic (no ROS, no camera needed): expect 12 passed
colcon test --packages-select cry_visual && colcon test-result --verbose

# audio mode: fake the audio stage from a second terminal (source ROS + install/setup.bash there too)
ros2 topic pub --once /audio/cry_detected std_msgs/msg/Bool "{data: true}"
#   -> look at the camera for ~6 s; the launch terminal prints verdict=... alert=...
#   neutral face -> REJECTED alert=False | crying picture -> CONFIRMED alert=True | camera covered -> UNKNOWN alert=True

# semi-idle mode: no trigger needed
ros2 param set /cry_visual_verifier audio_trigger false
```

Useful tools: `ros2 topic list`, `ros2 topic hz /image_raw`, `ros2 topic echo /visual/verdict`,
`ros2 node info /cry_visual_verifier`, `ros2 param list`, `rqt_graph`.

## Known limitations / TODO

- **The camera driver streams continuously** (the camera light stays on). Only the AI processing is
  idle until triggered. The plan is to start the camera driver on demand, after a cry is detected,
  to save power and for privacy. This needs agreement on the team launch file.
- Not tested on the Raspberry Pi: speed (`target_fps`), power and the exported (NCNN) model are unmeasured.
- Tested only with a laptop webcam and pictures on a screen. Accuracy on real infants, a crib camera and
  night vision is unknown. Thresholds need tuning with real footage.
- MediaPipe was trained mostly on adult faces, so infant faces may be detected less reliably. This is
  why `UNKNOWN` exists and always keeps the audio alert.

## Package layout

```
cry_visual/
  cry_visual/verifier_core.py   models + voting logic, no ROS (unit-tested)
  cry_visual/verifier_node.py   ROS 2 node: topics, parameters, mode switch
  config/verifier.yaml          parameters
  launch/verifier.launch.py     starts the webcam driver and the node
  models/                       best.pt, face_landmarker.task
  test/test_verifier_core.py    unit tests
  requirements.txt              pip dependencies
```

## Credits and licenses

- Face/emotion detector trained on the Roboflow Universe dataset
  [baby emotions detection](https://universe.roboflow.com/baby-analysis/baby-emotions-detection-12af7)
  by *baby analysis*, licensed **CC BY 4.0**, using Ultralytics YOLO.
- Expression scoring uses Google MediaPipe Face Landmarker.
- Package code: MIT, like the rest of this repository.

# cry_audio

First-stage infant cry detector for ROS 2 Humble. Listens to the microphone topic, runs the
DistilHuBERT model `Marcos12886/distilhubert-finetuned-cry-detector`, and publishes
`True` on `/audio/cry_detected` when a cry is heard. The `cry_visual` package then checks the camera.

```
audio_capture --(AudioData, wave, 48 kHz)--> cry_audio_detector --> /audio/cry_detected (Bool)
                                                              \--> /audio/cry_score   (Float32)
```

## How it works
1. Keeps the last `window_s` (3 s) of microphone audio.
2. Every `hop_s` (1 s): resamples 48 kHz -> 16 kHz, then measures loudness (RMS).
3. Quieter than `energy_gate` -> the model is skipped (saves CPU on a quiet room).
4. Otherwise the model gives a crying score; `score > threshold` (0.92) = cry.
5. At most one trigger per `retrigger_s` (10 s), so one long cry gives one trigger.

## The output signal

| Topic | Type | Meaning |
|---|---|---|
| `/audio/cry_detected` | `std_msgs/Bool` | `True` once when a cry is heard (at most one per `retrigger_s`). **First stage only: it can be a false alarm.** |
| `/audio/cry_score` | `std_msgs/Float32` | live crying probability, every `hop_s` seconds, for tuning/debugging |

This is the **trigger** for the `cry_visual` package. Other packages that need the **final** decision
should subscribe to `/visual/alert` (see the `cry_visual` README), not to `/audio/cry_detected`.

## IMPORTANT: the microphone driver must use `format:=wave`
`audio_capture` defaults to `mp3`, which this node cannot decode. In `rpi_robot.launch.py` add
`'format': 'wave'` to the `audio_capture` launch_arguments:
`{'sample_rate': 48000, 'audio_topic': 'mic_audio', 'format': 'wave'}`.
(`audio.launch.py` in this package already does this.) The driver publishes on `/audio/mic_audio`.

## Install
```bash
sudo apt install ros-humble-audio-common
pip install -r requirements.txt     # torch is a big download; the model downloads on first run
```
The model is downloaded from Hugging Face on first start (internet needed once), then cached in
`~/.cache/huggingface`. Afterwards set `local_files_only: true` to run offline.
Check the pip packages are visible to ROS: `/usr/bin/python3 -c "import torch, transformers, scipy"`.

## Build and run
```bash
cd ~/group_ws && source /opt/ros/humble/setup.bash
colcon build --packages-select cry_audio --symlink-install
source install/setup.bash
ros2 launch cry_audio audio.launch.py                  # mic driver + detector
ros2 launch cry_audio audio.launch.py use_mic:=false   # detector only
```
Ready when it prints `cry_audio_detector ready`. Then one line per second: `QUIET`, `NOISE` or `CRY`.

## Testing
```bash
colcon test --packages-select cry_audio && colcon test-result --verbose   # 8 tests, no model needed
python3 -m cry_audio.audio_core recording.wav          # model on a wav file, no ROS
ros2 topic echo /audio/cry_detected                    # see the triggers
ros2 topic echo /audio/cry_score                       # see the live score
ros2 param set /cry_audio_detector threshold 0.8       # live tuning (also energy_gate, retrigger_s)
```

## Parameters (`config/audio.yaml`)
`audio_topic`, `trigger_topic`, `score_topic`, `audio_format` (wave), `model_id`, `input_rate` (48000),
`window_s` 3.0, `hop_s` 1.0, `energy_gate` 0.015, `threshold` 0.92, `retrigger_s` 10.0, `local_files_only`.

## Limitations
- Not tested on the Raspberry Pi: model speed per run is unmeasured (raise `hop_s` if it is too slow).
- `energy_gate` 0.015 was tuned on a laptop microphone; the robot's mic needs its own value.
- Cry detector only (cry / no cry). The cry-type classifier is not part of this package.

## Credits
Model: Marcos12886/distilhubert-finetuned-cry-detector (Hugging Face), based on DistilHuBERT.
Package code: MIT.

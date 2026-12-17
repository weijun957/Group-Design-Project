"""
audio.launch.py  --  start the microphone driver and the cry detector

    ros2 launch cry_audio audio.launch.py                  # driver (wave, 48 kHz) + detector
    ros2 launch cry_audio audio.launch.py use_mic:=false   # detector only (driver started elsewhere)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("cry_audio")
    params = os.path.join(share, "config", "audio.yaml")
    capture = os.path.join(get_package_share_directory("audio_capture"), "launch", "capture.launch.py")

    return LaunchDescription([
        DeclareLaunchArgument("use_mic", default_value="true",
                              description="also start the audio_capture microphone driver"),

        # The same driver the team launch file uses, but with format:=wave (raw samples, not mp3).
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(capture),
            launch_arguments={"format": "wave", "sample_rate": "48000",
                              "audio_topic": "mic_audio"}.items(),
            condition=IfCondition(LaunchConfiguration("use_mic")),
        ),

        Node(
            package="cry_audio",
            executable="audio_node",
            name="cry_audio_detector",     # must match the top-level key in audio.yaml
            output="screen",
            parameters=[params],
        ),
    ])

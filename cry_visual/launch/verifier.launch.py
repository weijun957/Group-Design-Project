"""
verifier.launch.py  --  start everything for the visual verifier with one command

    ros2 launch cry_visual verifier.launch.py                    # camera driver + verifier node
    ros2 launch cry_visual verifier.launch.py use_camera:=false  # verifier only (camera started elsewhere,
                                                                 # or images come from a rosbag)
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # Path of the parameter file installed by setup.py (share/cry_visual/config/verifier.yaml).
    params = os.path.join(get_package_share_directory("cry_visual"), "config", "verifier.yaml")

    return LaunchDescription([
        DeclareLaunchArgument("use_camera", default_value="true",
                              description="also start the v4l2_camera driver (USB / laptop webcam)"),

        # Camera driver: publishes sensor_msgs/Image on /image_raw.
        Node(
            package="v4l2_camera",
            executable="v4l2_camera_node",
            name="camera",
            output="screen",
            parameters=[{"image_size": [640, 480]}],
            condition=IfCondition(LaunchConfiguration("use_camera")),
        ),

        # The verifier node, with its parameters loaded from the YAML file.
        Node(
            package="cry_visual",
            executable="verifier_node",
            name="cry_visual_verifier",   # must match the top-level key in verifier.yaml
            output="screen",
            parameters=[params],
        ),
    ])

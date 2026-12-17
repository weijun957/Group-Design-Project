import os
from glob import glob

from setuptools import find_packages, setup

package_name = "cry_audio"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    # data_files = non-Python files copied into install/cry_audio/share/cry_audio/ at build time.
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.py")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="your-name",
    maintainer_email="you@example.com",
    description="Audio first-stage infant cry detector (DistilHuBERT) for ROS 2.",
    license="MIT",
    tests_require=["pytest"],
    # creates the executable started by "ros2 run cry_audio audio_node"
    entry_points={"console_scripts": ["audio_node = cry_audio.audio_node:main"]},
)

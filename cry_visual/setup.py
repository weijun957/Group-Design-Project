import os
from glob import glob

from setuptools import find_packages, setup

package_name = "cry_visual"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    # data_files = non-Python files copied into install/cry_visual/share/cry_visual/ at build time.
    # This is how the launch file, the parameter YAML and the model weights become part of the package.
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.py")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
        (os.path.join("share", package_name, "models"), glob("models/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="your-name",
    maintainer_email="you@example.com",
    description="Visual second-stage verifier for infant cry detection.",
    license="MIT",
    tests_require=["pytest"],
    # entry_points creates the executable that "ros2 run cry_visual verifier_node" starts.
    entry_points={
        "console_scripts": [
            "verifier_node = cry_visual.verifier_node:main",
        ],
    },
)

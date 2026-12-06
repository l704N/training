import os
from glob import glob

from setuptools import setup

package_name = "patrol_node"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        (
            "share/ament_index/resource_index/packages",
            ["resource/" + package_name],
        ),
        ("share/" + package_name, ["package.xml"]),
        (
            os.path.join("share", package_name, "config"),
            glob("config/*.yaml"),
        ),
        (
            os.path.join("share", package_name, "launch"),
            glob("launch/*.launch.py"),
        ),
    ],
    install_requires=["setuptools", "PyYAML"],
    zip_safe=True,
    maintainer="ljq",
    maintainer_email="ljq@example.com",
    description=(
        "Sequential Nav2 patrol node using the native rclpy ActionClient."
    ),
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "patrol_node = patrol_node.patrol_node:main",
        ],
    },
)

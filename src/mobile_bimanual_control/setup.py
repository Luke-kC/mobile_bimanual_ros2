import os
from glob import glob

from setuptools import find_packages, setup

package_name = "mobile_bimanual_control"

setup(
    name=package_name,
    version="0.0.1",
    packages=find_packages(),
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
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Lab Maintainer",
    maintainer_email="maintainer@example.com",
    description="Python command and safety nodes for a mobile bimanual robot.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "joint_state_watch = mobile_bimanual_control.ros.joint_state_watch_node:main",
            "command_bridge = mobile_bimanual_control.ros.command_bridge_node:main",
            "sinusoid_position_request = mobile_bimanual_control.ros.sinusoid_position_request_node:main",
            "named_joint_state_publisher = mobile_bimanual_control.ros.named_joint_state_publisher_node:main",
            "supervisor = mobile_bimanual_control.ros.supervisor_node:main",
            "openarm_joint_watcher_node = mobile_bimanual_control.ros.openarm_joint_watcher_node:main",
            "command_gate = mobile_bimanual_control.ros.command_gate_node:main",
            "park_robot = mobile_bimanual_control.ros.park_robot_node:main",
        ],
    },
)

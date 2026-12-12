# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 Xaloqi
"""Bridge for the three joint controllers of EDS examples/robot_arm_three_joints.

One node serves the three ECUs on one interface (0x7E1/0x7E9, 0x7E2/0x7EA,
0x7E3/0x7EB). Each publishes its own status: eds/RobotArmJoint1..3, and one per
listed DTC under it.

    ros2 launch eds_ros2_diagnostics robot_arm_three_joints.launch.py interface:=can0

The descriptions in config/ are `codegen --description` of the example's
joint1..3/diagnostics_config.yaml. For your own arm, pass yours:
descriptions:="['/path/j1.json', '/path/j2.json', '/path/j3.json']".
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode

JOINT_DESCRIPTIONS = [
    "robot_arm_joint1.eds_description.json",
    "robot_arm_joint2.eds_description.json",
    "robot_arm_joint3.eds_description.json",
]
# Resolved in every description that has them: the three joints share their DID names.
DATA_DIDS = ["Axis0Position", "Axis0MotorTemperature", "Axis0StatusBitmask"]


def _node(context, *_args, **_kwargs):
    raw = LaunchConfiguration("descriptions").perform(context).strip()
    if raw:
        descriptions = [p.strip(" '\"") for p in raw.strip("[]").split(",") if p.strip(" '\"")]
    else:
        share = get_package_share_directory("eds_ros2_diagnostics")
        descriptions = [os.path.join(share, "config", name) for name in JOINT_DESCRIPTIONS]
    return [LifecycleNode(
        package="eds_ros2_diagnostics",
        executable="eds_diagnostics",
        name="eds_diagnostics",
        namespace="",
        output="screen",
        parameters=[{
            "descriptions": descriptions,
            "interface": LaunchConfiguration("interface"),
            "data_dids": DATA_DIDS,
            "autostart": True,
        }],
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("interface", default_value="can0"),
        DeclareLaunchArgument("descriptions", default_value="",
                              description="list of eds_description.json paths; default: the three joints in config/"),
        OpaqueFunction(function=_node),
    ])

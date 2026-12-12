# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 Xaloqi
"""Bridge for one robot_joint_controller_ecu (EDS example).

    ros2 launch eds_ros2_diagnostics robot_joint_controller.launch.py interface:=can0
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode


def generate_launch_description():
    share = get_package_share_directory("eds_ros2_diagnostics")
    desc = os.path.join(share, "config", "robot_joint_controller_ecu.eds_description.json")
    return LaunchDescription([
        DeclareLaunchArgument("interface", default_value="can0"),
        DeclareLaunchArgument("description", default_value=desc),
        LifecycleNode(
            package="eds_ros2_diagnostics",
            executable="eds_diagnostics",
            name="eds_diagnostics",
            namespace="",
            output="screen",
            parameters=[{
                "descriptions": [LaunchConfiguration("description")],
                "interface": LaunchConfiguration("interface"),
                "data_dids": ["Axis0Position", "Axis0Velocity", "Axis0Torque",
                              "Axis0MotorTemperature", "Axis0StatusBitmask"],
                "autostart": True,
            }],
        ),
    ])

#!/usr/bin/env python3

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    package_share = get_package_share_directory("scara_ros2_sim")
    urdf_path = os.path.join(package_share, "urdf", "scara.urdf")
    rviz_config_path = os.path.join(package_share, "rviz", "scara.rviz")
    params_path = os.path.join(package_share, "config", "scara_assignment_parameters.yaml")

    with open(urdf_path, "r", encoding="utf-8") as urdf_file:
        robot_description = urdf_file.read()

    return LaunchDescription(
        [
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                name="robot_state_publisher",
                output="screen",
                parameters=[{"robot_description": robot_description}],
            ),
            Node(
                package="scara_ros2_sim",
                executable="scara_sim_node",
                name="scara_sim_node",
                output="screen",
                parameters=[params_path],
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                output="screen",
                arguments=["-d", rviz_config_path],
            ),
        ]
    )

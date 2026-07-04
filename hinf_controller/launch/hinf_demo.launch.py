# Copyright (c) 2026 Rahgir Rafi
# Licensed under the MIT License.
"""Bring up the cart-double-inverted-pendulum on mock hardware and run the
H-infinity balancing controller from an exported artifact.

    ros2 launch hinf_controller hinf_demo.launch.py

Plumbing demo (mock hardware, no physics): proves the compensator artifact
loads, discretizes, claims interfaces, and activates. Robustness under
disturbance/uncertainty is validated against Isaac Sim (Phase 2)."""

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node


def generate_launch_description():
    robots_share = get_package_share_directory("kontrolem_example_robots")
    hinf_share = get_package_share_directory("hinf_controller")

    urdf_path = os.path.join(
        robots_share, "urdf", "cart_double_inverted_pendulum.urdf")
    with open(urdf_path, "r") as f:
        robot_description = f.read()

    controllers_yaml = os.path.join(hinf_share, "config", "hinf_controllers.yaml")

    control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[
            {"robot_description": robot_description},
            controllers_yaml,
        ],
        output="screen",
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_description}],
    )

    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster",
                   "--controller-manager", "/controller_manager"],
    )

    hinf_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["hinf_controller",
                   "--controller-manager", "/controller_manager"],
    )

    delay_hinf = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[hinf_controller_spawner],
        )
    )

    return LaunchDescription([
        control_node,
        robot_state_publisher,
        joint_state_broadcaster_spawner,
        delay_hinf,
    ])

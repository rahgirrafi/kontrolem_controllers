# Copyright (c) 2026 Rahgir Rafi
# Licensed under the MIT License.
"""Bring up the cart-double-inverted-pendulum on mock hardware and run the
LQR balancing controller from an exported artifact.

    ros2 launch lqr_controller lqr_demo.launch.py

This is the plumbing demo (mock hardware, no physics): it proves the artifact
loads, the controller claims its interfaces, activates, and emits commands.
The physics-stabilization milestone runs the same controller against Isaac Sim
(see Phase 2)."""

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node


def generate_launch_description():
    robots_share = get_package_share_directory("kontrolem_example_robots")
    lqr_share = get_package_share_directory("lqr_controller")

    urdf_path = os.path.join(
        robots_share, "urdf", "cart_double_inverted_pendulum.urdf")
    with open(urdf_path, "r") as f:
        robot_description = f.read()

    controllers_yaml = os.path.join(lqr_share, "config", "lqr_controllers.yaml")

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

    lqr_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["lqr_controller",
                   "--controller-manager", "/controller_manager"],
    )

    # Start the LQR controller only after the broadcaster is up.
    delay_lqr = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[lqr_controller_spawner],
        )
    )

    return LaunchDescription([
        control_node,
        robot_state_publisher,
        joint_state_broadcaster_spawner,
        delay_lqr,
    ])

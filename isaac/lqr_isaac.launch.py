# Copyright (c) 2026 Rahgir Rafi
# Licensed under the MIT License.
"""Run the LQR controller against a running Isaac Sim instance.

Two terminals:

  1) Start Isaac and the ROS 2 bridge:
       cd isaac && ./run_isaac_sim.sh

  2) Start the controller stack (a sourced ROS 2 workspace); the default urdf
     arg already points at the topic_based variant next to this file:
       ros2 launch isaac/lqr_isaac.launch.py

The URDF passed here is the topic_based_ros2_control variant, so the
controller manager exchanges joint states/commands with Isaac over
/isaac_joint_states and /isaac_joint_commands. use_sim_time is on, so the
controllers run on Isaac's /clock.

This launch lives outside the colcon packages (it points at loose files under
isaac/); it is the local physics-validation entry point, not a CI test."""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    here = os.path.dirname(os.path.abspath(__file__))
    default_urdf = os.path.join(
        here, "cart_double_inverted_pendulum.isaac.urdf")
    controllers_yaml = os.path.join(here, "lqr_isaac_controllers.yaml")

    urdf_arg = DeclareLaunchArgument("urdf", default_value=default_urdf)
    urdf = LaunchConfiguration("urdf")

    def robot_description(context):
        with open(urdf.perform(context), "r") as f:
            return f.read()

    # robot_description must be read at launch time (the URDF path is an arg),
    # so wrap the control + state-publisher nodes in an OpaqueFunction-free
    # pattern by resolving through a small parameter dict factory.
    from launch.actions import OpaqueFunction

    def spawn(context):
        desc = robot_description(context)
        control_node = Node(
            package="controller_manager",
            executable="ros2_control_node",
            parameters=[
                {"robot_description": desc, "use_sim_time": True},
                controllers_yaml,
            ],
            output="screen",
        )
        rsp = Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            output="screen",
            parameters=[{"robot_description": desc, "use_sim_time": True}],
        )
        jsb = Node(
            package="controller_manager",
            executable="spawner",
            arguments=["joint_state_broadcaster",
                       "--controller-manager", "/controller_manager"],
        )
        lqr = Node(
            package="controller_manager",
            executable="spawner",
            arguments=["lqr_controller",
                       "--controller-manager", "/controller_manager"],
        )
        chain = RegisterEventHandler(
            event_handler=OnProcessExit(target_action=jsb, on_exit=[lqr]))
        return [control_node, rsp, jsb, chain]

    return LaunchDescription([urdf_arg, OpaqueFunction(function=spawn)])

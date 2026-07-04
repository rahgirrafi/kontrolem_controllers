# Copyright (c) 2026 Rahgir Rafi
# Licensed under the MIT License.
"""Bring up the cart-double-inverted-pendulum in Gazebo Fortress and stabilize
it with an exported Kontrol'Em controller.

    ros2 launch kontrolem_gazebo gz_bringup.launch.py            # LQR (default)
    ros2 launch kontrolem_gazebo gz_bringup.launch.py controller:=lqg
    ros2 launch kontrolem_gazebo gz_bringup.launch.py controller:=hinf gui:=true

Pieces:
  * ign gazebo server on the pendulum world (headless by default);
  * the robot spawned from the gz_ros2_control URDF variant, whose embedded
    system plugin starts the controller manager on sim time;
  * a /clock bridge so the ROS 2 side uses sim time;
  * spawners for joint_state_broadcaster and the selected controller.

Unlike the mock-hardware launch tests, this runs real physics — it actually
stabilizes the plant.
"""

import os

from ament_index_python.packages import (
    get_package_prefix, get_package_share_directory)

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler,
    SetEnvironmentVariable)
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


CONTROLLERS = {
    "lqr": ("lqr_gz_controllers.yaml", "lqr_controller"),
    "lqg": ("lqg_gz_controllers.yaml", "lqg_controller"),
    "hinf": ("hinf_gz_controllers.yaml", "hinf_controller"),
}


def _setup(context, *args, **kwargs):
    pkg = get_package_share_directory("kontrolem_gazebo")
    controller = LaunchConfiguration("controller").perform(context)
    gui = LaunchConfiguration("gui").perform(context).lower() in ("1", "true")

    if controller not in CONTROLLERS:
        raise RuntimeError(
            f"unknown controller '{controller}'; choose one of {list(CONTROLLERS)}")
    controllers_file, controller_name = CONTROLLERS[controller]
    controllers_yaml = os.path.join(pkg, "config", controllers_file)

    world = os.path.join(pkg, "worlds", "pendulum.sdf")
    urdf_path = os.path.join(
        pkg, "urdf", "cart_double_inverted_pendulum.gazebo.urdf")
    with open(urdf_path, "r") as f:
        robot_description = f.read().replace("@CONTROLLERS_YAML@", controllers_yaml)

    # Gazebo server (headless). The gz_ros2_control plugin embedded in the
    # spawned model brings up the controller manager on sim time.
    #
    # Fortress finds *system* plugins on IGN_GAZEBO_SYSTEM_PLUGIN_PATH (not
    # LD_LIBRARY_PATH), and sourcing ROS does not set it. A top-level
    # SetEnvironmentVariable does not reliably reach this subprocess, so inject
    # it directly via additional_env pointing at the dir holding
    # libgz_ros2_control-system.so.
    gz_plugin_path = os.pathsep.join(
        p for p in [
            os.path.join(get_package_prefix("gz_ros2_control"), "lib"),
            os.environ.get("IGN_GAZEBO_SYSTEM_PLUGIN_PATH", ""),
            os.environ.get("LD_LIBRARY_PATH", ""),
        ] if p)
    gz_flags = "-r -s -v 3" if not gui else "-r -v 3"
    gz_server = ExecuteProcess(
        cmd=["ign", "gazebo", *gz_flags.split(), world],
        output="screen",
        additional_env={"IGN_GAZEBO_SYSTEM_PLUGIN_PATH": gz_plugin_path},
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_description, "use_sim_time": True}],
    )

    # Bridge sim time so robot_state_publisher and the spawners agree with the
    # in-process controller manager.
    clock_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=["/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock"],
        output="screen",
    )

    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-world", "pendulum",
            "-topic", "robot_description",
            "-name", "cart_double_inverted_pendulum",
            "-z", "0.1",
        ],
        output="screen",
    )

    jsb_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster",
                   "--controller-manager", "/controller_manager"],
    )
    controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[controller_name, "--controller-manager", "/controller_manager"],
    )

    # Order: spawn the model (which starts the CM) -> broadcaster -> controller.
    after_spawn = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=spawn_robot, on_exit=[jsb_spawner]))
    after_jsb = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=jsb_spawner, on_exit=[controller_spawner]))

    return [
        gz_server,
        robot_state_publisher,
        clock_bridge,
        spawn_robot,
        after_spawn,
        after_jsb,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "controller", default_value="lqr",
            description="which controller to run: lqr | lqg | hinf"),
        DeclareLaunchArgument(
            "gui", default_value="false",
            description="run the Gazebo GUI (default headless server only)"),
        # Make the pendulum world's resources discoverable by name. (The gz
        # server's IGN_GAZEBO_SYSTEM_PLUGIN_PATH is injected via additional_env
        # on the ExecuteProcess in _setup, which reliably reaches the subprocess
        # where a top-level SetEnvironmentVariable does not.)
        SetEnvironmentVariable(
            "IGN_GAZEBO_RESOURCE_PATH",
            os.path.join(
                get_package_share_directory("kontrolem_gazebo"), "worlds")),
        OpaqueFunction(function=_setup),
    ])

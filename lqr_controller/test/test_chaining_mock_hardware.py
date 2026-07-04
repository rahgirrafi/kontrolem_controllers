# Copyright (c) 2026 Rahgir Rafi
# Licensed under the MIT License.
#
# Cascade integration test: a stock forward_command_controller (upstream)
# claims the LQR controller's exported position reference interfaces, so the
# controller manager runs the LQR controller in chained mode. The chain is
# declared purely in YAML — no custom upstream code. Each spawner exits 0
# only if its controller loads, configures, and activates; the upstream can
# activate only if the downstream's reference interfaces resolved, so all
# three exiting cleanly proves the chain is wired correctly.

import os
import unittest

from ament_index_python.packages import get_package_share_directory

import launch
import launch_ros
import launch_testing
import launch_testing.actions
import launch_testing.asserts

import pytest


@pytest.mark.launch_test
def generate_test_description():
    # Hermetic ROS domain so this test never shares a /controller_manager with
    # an adjacent launch test. Set on the whole process (before any node or the
    # launch_testing harness resolves it) rather than via a launch action, so
    # the harness and the launched nodes agree on the domain.
    os.environ["ROS_DOMAIN_ID"] = "142"

    robots_share = get_package_share_directory("kontrolem_example_robots")
    lqr_share = get_package_share_directory("lqr_controller")

    urdf_path = os.path.join(
        robots_share, "urdf", "cart_double_inverted_pendulum.urdf")
    with open(urdf_path, "r") as f:
        robot_description = f.read()

    controllers_yaml = os.path.join(
        lqr_share, "config", "lqr_chained_controllers.yaml")

    control_node = launch_ros.actions.Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[
            {"robot_description": robot_description},
            controllers_yaml,
        ],
        output="screen",
    )

    jsb_spawner = launch_ros.actions.Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster",
                   "--controller-manager", "/controller_manager"],
    )

    # The downstream (chainable) LQR controller must be active before the
    # upstream can claim its reference interfaces, so spawn it first, then
    # chain the upstream on its clean exit.
    lqr_spawner = launch_ros.actions.Node(
        package="controller_manager",
        executable="spawner",
        arguments=["lqr_controller",
                   "--controller-manager", "/controller_manager"],
    )

    reference_spawner = launch_ros.actions.Node(
        package="controller_manager",
        executable="spawner",
        arguments=["reference_generator",
                   "--controller-manager", "/controller_manager"],
    )

    chain_after_lqr = launch.actions.RegisterEventHandler(
        event_handler=launch.event_handlers.OnProcessExit(
            target_action=lqr_spawner,
            on_exit=[reference_spawner],
        )
    )

    return launch.LaunchDescription([
        control_node,
        jsb_spawner,
        lqr_spawner,
        chain_after_lqr,
        launch_testing.actions.ReadyToTest(),
    ]), {
        "jsb_spawner": jsb_spawner,
        "lqr_spawner": lqr_spawner,
        "reference_spawner": reference_spawner,
    }


class TestCascadeActivates(unittest.TestCase):

    def test_chain_spawners_exit_cleanly(
            self, proc_info, jsb_spawner, lqr_spawner, reference_spawner):
        proc_info.assertWaitForShutdown(process=jsb_spawner, timeout=60)
        proc_info.assertWaitForShutdown(process=lqr_spawner, timeout=60)
        proc_info.assertWaitForShutdown(process=reference_spawner, timeout=60)
        launch_testing.asserts.assertExitCodes(
            proc_info, allowable_exit_codes=[0], process=jsb_spawner)
        launch_testing.asserts.assertExitCodes(
            proc_info, allowable_exit_codes=[0], process=lqr_spawner)
        launch_testing.asserts.assertExitCodes(
            proc_info, allowable_exit_codes=[0], process=reference_spawner)

# Copyright (c) 2026 Rahgir Rafi
# Licensed under the MIT License.
#
# End-to-end launch test on mock hardware: bring up the cart-double-pendulum
# with mock_components/GenericSystem, then spawn the H-infinity controller and
# assert it loads, discretizes the compensator, and activates (the spawner
# exits 0 only then). CI-runnable plumbing proof; robustness is validated in
# Isaac.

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
    # Hermetic ROS domain so adjacent launch tests never share a
    # /controller_manager. Set on the whole process before the harness or any
    # node resolves it.
    os.environ["ROS_DOMAIN_ID"] = "144"

    robots_share = get_package_share_directory("kontrolem_example_robots")
    hinf_share = get_package_share_directory("hinf_controller")

    urdf_path = os.path.join(
        robots_share, "urdf", "cart_double_inverted_pendulum.urdf")
    with open(urdf_path, "r") as f:
        robot_description = f.read()

    controllers_yaml = os.path.join(hinf_share, "config", "hinf_controllers.yaml")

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

    hinf_spawner = launch_ros.actions.Node(
        package="controller_manager",
        executable="spawner",
        arguments=["hinf_controller",
                   "--controller-manager", "/controller_manager"],
    )

    return launch.LaunchDescription([
        control_node,
        jsb_spawner,
        hinf_spawner,
        launch_testing.actions.ReadyToTest(),
    ]), {"hinf_spawner": hinf_spawner, "jsb_spawner": jsb_spawner}


class TestControllerActivates(unittest.TestCase):

    def test_spawners_exit_cleanly(self, proc_info, jsb_spawner, hinf_spawner):
        # A spawner exits 0 only after the controller is loaded, configured,
        # and activated; a non-zero exit means one of those steps failed.
        proc_info.assertWaitForShutdown(process=jsb_spawner, timeout=60)
        proc_info.assertWaitForShutdown(process=hinf_spawner, timeout=60)
        launch_testing.asserts.assertExitCodes(
            proc_info, allowable_exit_codes=[0], process=jsb_spawner)
        launch_testing.asserts.assertExitCodes(
            proc_info, allowable_exit_codes=[0], process=hinf_spawner)

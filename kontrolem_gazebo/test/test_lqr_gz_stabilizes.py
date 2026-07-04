# Copyright (c) 2026 Rahgir Rafi
# Licensed under the MIT License.
#
# Physics validation in Gazebo Fortress: bring up the pendulum with
# gz_ros2_control and the LQR controller, confirm the controller activates
# against real (simulated) hardware, then confirm the plant stays upright.
# Mock-hardware tests can't do this — here the unstable cart-double-pendulum
# would topple within a couple of seconds if the controller were absent or
# wrong, so bounded joint angles over several seconds is a genuine
# stabilization check.

import os
import unittest

from ament_index_python.packages import get_package_share_directory

import launch
import launch_testing
import launch_testing.actions
import launch_testing.asserts

import pytest

import rclpy
from sensor_msgs.msg import JointState


@pytest.mark.launch_test
def generate_test_description():
    # Hermetic domain so the test never collides with another controller_manager.
    os.environ["ROS_DOMAIN_ID"] = "151"
    # Plain logs: ANSI bold otherwise splits "activated <name>", so the
    # assertWaitFor substring below would never match a colorized line.
    os.environ["RCUTILS_COLORIZED_OUTPUT"] = "0"

    pkg = get_package_share_directory("kontrolem_gazebo")
    bringup = os.path.join(pkg, "launch", "gz_bringup.launch.py")

    included = launch.actions.IncludeLaunchDescription(
        launch.launch_description_sources.PythonLaunchDescriptionSource(bringup),
        launch_arguments={"controller": "lqr", "gui": "false"}.items(),
    )

    return launch.LaunchDescription([
        included,
        launch_testing.actions.ReadyToTest(),
    ])


class TestLqrStabilizes(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("gz_stabilize_test")

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def test_pendulum_stays_upright(self, proc_output):
        # Wait for the LQR controller's own on_configure log (emitted by the
        # controller running inside the gz_ros2_control controller manager) —
        # proof the plugin instantiated and parsed its exported artifact. We key
        # on this rather than the ros2_control spawner's "Configured and
        # activated" banner because the spawner hardcodes ANSI color around the
        # controller name, which splits that substring. Activation follows
        # immediately; the bounded-joint and exit-code checks below confirm it.
        # No stream= filter: rcutils logs to stderr, so restricting to stdout
        # would never see this line.
        proc_output.assertWaitFor("loaded lqr artifact", timeout=90)

        # Collect joint states for a while of wall time. Once the sim is
        # stepping and the controller is holding, positions stay bounded.
        samples = []

        def on_joint_state(msg):
            samples.append(dict(zip(msg.name, msg.position)))

        sub = self.node.create_subscription(
            JointState, "/joint_states", on_joint_state, 10)
        try:
            end = self.node.get_clock().now().nanoseconds + int(12e9)
            while self.node.get_clock().now().nanoseconds < end:
                rclpy.spin_once(self.node, timeout_sec=0.1)
        finally:
            self.node.destroy_subscription(sub)

        self.assertGreater(
            len(samples), 20, "did not receive joint states from Gazebo")

        # Ignore the first second of settling, then require the pendulum to
        # stay well inside the validity region on every joint.
        steady = samples[len(samples) // 4:]
        bound = 0.30  # rad / m
        worst = {}
        for frame in steady:
            for joint, q in frame.items():
                worst[joint] = max(worst.get(joint, 0.0), abs(q))
        for joint, mx in worst.items():
            self.assertLess(
                mx, bound,
                f"joint '{joint}' reached |q|={mx:.3f} (> {bound}); "
                f"the pendulum toppled — controller not stabilizing")


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_no_crash(self, proc_info):
        # The Gazebo server is killed on shutdown (SIGTERM/-2/-9 are fine);
        # only flag an unexpected nonzero exit from the spawners.
        launch_testing.asserts.assertExitCodes(
            proc_info,
            allowable_exit_codes=[0, -2, -6, -9, -15, 255],
        )

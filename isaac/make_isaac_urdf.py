#!/usr/bin/env python3
# Copyright (c) 2026 Rahgir Rafi
# Licensed under the MIT License.
"""Generate the Isaac Sim URDF variant from the canonical example robot.

The Isaac variant is byte-identical to
``kontrolem_example_robots/urdf/cart_double_inverted_pendulum.urdf`` except
that its ``<ros2_control>`` hardware plugin is swapped from
``mock_components/GenericSystem`` to ``topic_based_ros2_control/TopicBasedSystem``,
so the controller manager exchanges joint states/commands with Isaac Sim over
ROS 2 topics instead of a mock. Deriving it here (rather than duplicating the
geometry) keeps the two robots from drifting apart.

    python3 make_isaac_urdf.py
"""

import pathlib

HERE = pathlib.Path(__file__).resolve().parent
SRC = HERE.parents[1] / "kontrolem_example_robots" / "urdf" / \
    "cart_double_inverted_pendulum.urdf"
OUT = HERE / "cart_double_inverted_pendulum.isaac.urdf"

OLD_HW = (
    "    <hardware>\n"
    "      <plugin>mock_components/GenericSystem</plugin>\n"
    "    </hardware>"
)
NEW_HW = (
    "    <hardware>\n"
    "      <plugin>topic_based_ros2_control/TopicBasedSystem</plugin>\n"
    "      <param name=\"joint_commands_topic\">/isaac_joint_commands</param>\n"
    "      <param name=\"joint_states_topic\">/isaac_joint_states</param>\n"
    "      <param name=\"sum_wrapped_joint_states\">true</param>\n"
    "    </hardware>"
)
HEADER = (
    '<robot name="cart_double_inverted_pendulum">\n'
    '  <!-- Isaac Sim variant: identical geometry to kontrolem_example_robots,\n'
    '       ros2_control hardware swapped to topic_based_ros2_control so the\n'
    '       controller manager exchanges joint states/commands with Isaac Sim\n'
    '       over ROS 2 topics. Regenerate with isaac/make_isaac_urdf.py. -->'
)


def main():
    txt = SRC.read_text()
    if OLD_HW not in txt:
        raise SystemExit(f"hardware block not found verbatim in {SRC}")
    txt = txt.replace(OLD_HW, NEW_HW)
    txt = txt.replace('<robot name="cart_double_inverted_pendulum">', HEADER, 1)
    OUT.write_text(txt)
    print("wrote", OUT)


if __name__ == "__main__":
    main()

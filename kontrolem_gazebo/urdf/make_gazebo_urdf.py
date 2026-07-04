#!/usr/bin/env python3
# Copyright (c) 2026 Rahgir Rafi
# Licensed under the MIT License.
"""Generate the Gazebo Fortress URDF variant from the canonical example robot.

Byte-identical geometry to
``kontrolem_example_robots/urdf/cart_double_inverted_pendulum.urdf``, with the
``<ros2_control>`` hardware swapped to ``gz_ros2_control/GazeboSimSystem`` and a
``gz_ros2_control`` system plugin appended. The plugin's ``<parameters>`` path
is left as the token ``@CONTROLLERS_YAML@``; the launch file replaces it with
the installed controllers config at runtime so this file stays independent of
the install prefix. Deriving it here keeps geometry from drifting.

    python3 make_gazebo_urdf.py
"""

import pathlib

HERE = pathlib.Path(__file__).resolve().parent
SRC = HERE.parents[2] / "kontrolem_example_robots" / "urdf" / \
    "cart_double_inverted_pendulum.urdf"
OUT = HERE / "cart_double_inverted_pendulum.gazebo.urdf"

OLD_HW = (
    "    <hardware>\n"
    "      <plugin>mock_components/GenericSystem</plugin>\n"
    "    </hardware>"
)
NEW_HW = (
    "    <hardware>\n"
    "      <plugin>gz_ros2_control/GazeboSimSystem</plugin>\n"
    "    </hardware>"
)
GZ_PLUGIN = (
    "\n  <!-- Gazebo (Fortress) ros2_control system plugin. It embeds the\n"
    "       controller manager in the sim process with sim time; @CONTROLLERS_YAML@\n"
    "       is replaced with the installed controllers config by the launch file. -->\n"
    "  <gazebo>\n"
    "    <plugin filename=\"gz_ros2_control-system\"\n"
    "            name=\"gz_ros2_control::GazeboSimROS2ControlPlugin\">\n"
    "      <parameters>@CONTROLLERS_YAML@</parameters>\n"
    "    </plugin>\n"
    "  </gazebo>\n\n"
)
HEADER = (
    '<robot name="cart_double_inverted_pendulum">\n'
    '  <!-- Gazebo Fortress variant: identical geometry to kontrolem_example_robots,\n'
    '       ros2_control hardware swapped to gz_ros2_control/GazeboSimSystem plus a\n'
    '       gz_ros2_control system plugin. Regenerate with make_gazebo_urdf.py. -->'
)


def main():
    txt = SRC.read_text()
    if OLD_HW not in txt:
        raise SystemExit(f"hardware block not found verbatim in {SRC}")
    txt = txt.replace(OLD_HW, NEW_HW)
    txt = txt.replace("</robot>", GZ_PLUGIN + "</robot>")
    txt = txt.replace('<robot name="cart_double_inverted_pendulum">', HEADER, 1)
    OUT.write_text(txt)
    print("wrote", OUT)


if __name__ == "__main__":
    main()

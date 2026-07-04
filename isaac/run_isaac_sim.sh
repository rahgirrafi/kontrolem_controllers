#!/usr/bin/env bash
# Copyright (c) 2026 Rahgir Rafi
# Licensed under the MIT License.
#
# Launch setup_pendulum_isaac.py with the environment the Isaac ROS 2 bridge
# needs. Isaac Sim runs Python 3.11, but system ROS 2 Humble is built for
# Python 3.10, so the bridge must use Isaac's OWN bundled Humble libraries
# rather than /opt/ros/humble. Do NOT `source /opt/ros/humble/setup.bash`
# before this — that puts the incompatible system rclpy on the path.
#
# The bridge talks to the system-side controller_manager over DDS, which is
# wire-compatible across the bundled/system split as long as both use
# rmw_fastrtps_cpp and the same ROS_DOMAIN_ID.
#
# Usage:
#   ./run_isaac_sim.sh [--headless] [extra args passed to setup_pendulum_isaac.py]
set -euo pipefail

ISAAC_DIR="${ISAAC_SIM_PATH:-$HOME/isaacsim}"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if [[ ! -x "$ISAAC_DIR/python.sh" ]]; then
  echo "error: Isaac Sim not found at '$ISAAC_DIR'." >&2
  echo "Set ISAAC_SIM_PATH to your install (the dir containing python.sh)." >&2
  exit 1
fi

BRIDGE_LIB="$ISAAC_DIR/exts/isaacsim.ros2.bridge/humble/lib"

# If /opt/ros/humble is sourced in this shell, its Python 3.10 rclpy shadows
# Isaac's bundled 3.11 rclpy and the bridge fails to import rclpy. Strip every
# ROS/ament path element that leaked in so Isaac uses its own libraries.
strip_ros() {
  local out="" part
  local IFS=':'
  for part in $1; do
    case "$part" in
      */opt/ros/*|*/ros/humble/*) ;;      # drop system-ROS entries
      "") ;;
      *) out="${out:+$out:}$part" ;;
    esac
  done
  printf '%s' "$out"
}

export PYTHONPATH="$(strip_ros "${PYTHONPATH:-}")"
export LD_LIBRARY_PATH="$(strip_ros "${LD_LIBRARY_PATH:-}")"
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH ROS_PACKAGE_PATH || true

export ROS_DISTRO=humble
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export LD_LIBRARY_PATH="${LD_LIBRARY_PATH:+$LD_LIBRARY_PATH:}$BRIDGE_LIB"
# Keep this in sync with the controller stack (lqr_isaac.launch.py etc.).
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"

echo "[run_isaac_sim] using Isaac at $ISAAC_DIR; system ROS scrubbed from env"
echo "[run_isaac_sim] URDF: $HERE/cart_double_inverted_pendulum.isaac.urdf"

exec "$ISAAC_DIR/python.sh" "$HERE/setup_pendulum_isaac.py" \
  --urdf "$HERE/cart_double_inverted_pendulum.isaac.urdf" \
  "$@"

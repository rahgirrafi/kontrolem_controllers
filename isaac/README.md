# Isaac Sim physics validation

The colcon tests validate the controllers on `mock_components` hardware — they
prove the artifact loads, the interfaces bind, the law computes the right
command, and the chain wires up. They do **not** prove the controller
*stabilizes* anything, because mock hardware has no dynamics.

This directory is the physics milestone: the same exported artifact balancing
the real (simulated) cart–double-inverted-pendulum in NVIDIA Isaac Sim. It runs
locally against a GPU + Isaac install and is intentionally outside the colcon
build and CI.

## Pieces

| File | Role |
|------|------|
| `setup_pendulum_isaac.py` | Isaac-side script: imports the URDF as a physics articulation, zeroes the actuated-joint drives for pure effort control, and builds the ROS 2 bridge (publish `/isaac_joint_states` + `/clock`, subscribe `/isaac_joint_commands`). |
| `cart_double_inverted_pendulum.isaac.urdf` | Robot with the `<ros2_control>` hardware swapped to `topic_based_ros2_control/TopicBasedSystem` (talks to the two Isaac topics). Geometry is identical to `kontrolem_example_robots`; regenerate with `make_isaac_urdf.py`. |
| `make_isaac_urdf.py` | Derives the URDF variant from the canonical robot so the two never drift. |
| `lqr_isaac_controllers.yaml` | Controller manager config with `use_sim_time: true`; same LQR config as the mock demo. |
| `lqr_isaac.launch.py` | Brings up the controller stack against the running Isaac bridge. |

## Prerequisites

- Isaac Sim 5.1 (this was written against `~/isaacsim`) on an RTX GPU.
- `topic_based_ros2_control` (`sudo apt install ros-humble-topic-based-ros2-control`).
- The workspace built and sourced, so `package://lqr_controller/...` resolves.

## Run it (two terminals)

**Terminal 1 — Isaac + bridge.** Use the wrapper; it sets the environment the
ROS 2 bridge needs and never sources system ROS (see the rclpy note below):

```bash
cd .../kontrolem_controllers/isaac
./run_isaac_sim.sh            # add --headless to run without the GUI
# ISAAC_SIM_PATH=/path/to/isaacsim ./run_isaac_sim.sh   # if not at ~/isaacsim
```

Wait for `ROS 2 ActionGraph created` and for `/isaac_joint_states` to appear
(`ros2 topic hz /isaac_joint_states`).

> **Why not just `~/isaacsim/python.sh setup_pendulum_isaac.py`?** Isaac Sim
> runs Python 3.11, but system ROS 2 Humble (`/opt/ros/humble`) is built for
> Python 3.10, so `import rclpy` fails with `No module named
> 'rclpy._rclpy_pybind11'`. The bridge ships its own Humble libraries; the
> wrapper points `LD_LIBRARY_PATH` at
> `isaacsim/exts/isaacsim.ros2.bridge/humble/lib` and sets `ROS_DISTRO=humble`
> and `RMW_IMPLEMENTATION=rmw_fastrtps_cpp` so Isaac uses them. Do **not**
> source `/opt/ros/humble/setup.bash` in this terminal — that puts the
> incompatible 3.10 rclpy back on the path. The bridge and the system-side
> controller_manager still meet over DDS (same RMW + `ROS_DOMAIN_ID`).

**Terminal 2 — controller stack** (a sourced ROS 2 workspace):

```bash
ros2 launch .../kontrolem_controllers/isaac/lqr_isaac.launch.py
```

The spawner reports `Configured and activated lqr_controller`, and the pendulum
holds upright. Perturb it in the Isaac viewport and watch the cart recover.

## Gotchas encoded here

- **Effort-only joints.** The importer's default drive is set to *none* and the
  script zeroes any residual stiffness/damping on the actuated `cart_joint`. A
  non-zero position/velocity drive silently fights the effort command and masks
  instability. The passive `joint1`/`joint2` keep their URDF damping and get no
  drive.
- **Physics rate ≥ 2× controller rate.** Physics steps at 200 Hz for the 100 Hz
  controller; the plant's unstable poles (≈ +3.25, +7.43 rad/s) leave little
  margin, and coarse stepping destabilizes an otherwise-good design.
- **`use_sim_time`.** The controllers run on Isaac's `/clock`; the dynamic
  compensators' discretization rate still comes from the `update_rate`
  parameter, so keep it equal to `controller_manager.update_rate`.
- **Topic names.** The URDF's `joint_states_topic`/`joint_commands_topic` params
  must match the `ROS2Publish/SubscribeJointState` topic names in the script
  (`/isaac_joint_states`, `/isaac_joint_commands`).

## LQG / H∞ in Isaac

Swap the artifact and controller type: point `lqr_isaac_controllers.yaml` at the
`lqg`/`hinf` package's config artifact, change the controller `type`, and (for
the dynamic compensators) set `update_rate: 100` on the controller. LQG is where
position-only feedback under Isaac's measurement noise visibly beats bare LQR.

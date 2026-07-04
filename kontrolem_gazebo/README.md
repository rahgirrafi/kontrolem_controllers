# kontrolem_gazebo

Gazebo **Fortress** (Ignition Gazebo 6) physics-validation bringup for the
Kontrol'Em controllers. Where the mock-hardware tests only prove the plumbing,
this package runs real physics: the cart–double-inverted-pendulum is genuinely
unstable, so a controller that loads but computes the wrong command lets it
topple within a couple of seconds.

## What's here

| Path | Role |
|------|------|
| `urdf/cart_double_inverted_pendulum.gazebo.urdf` | robot with `gz_ros2_control/GazeboSimSystem` hardware + the `gz_ros2_control` system plugin (geometry identical to `kontrolem_example_robots`; regenerate with `urdf/make_gazebo_urdf.py`) |
| `worlds/pendulum.sdf` | minimal world (physics @ 1 kHz, ground, light) |
| `config/{lqr,lqg,hinf}_gz_controllers.yaml` | controller manager configs |
| `launch/gz_bringup.launch.py` | starts the sim, spawns the robot, bridges `/clock`, spawns the controllers |
| `test/test_lqr_gz_stabilizes.py` | headless launch test asserting the LQR controller activates and holds the pendulum upright |

## Run it

```bash
colcon build --packages-up-to kontrolem_gazebo
source install/setup.bash

# LQR (default), headless server:
ros2 launch kontrolem_gazebo gz_bringup.launch.py

# with the Gazebo GUI:
ros2 launch kontrolem_gazebo gz_bringup.launch.py gui:=true

# LQG / H-infinity:
ros2 launch kontrolem_gazebo gz_bringup.launch.py controller:=lqg
ros2 launch kontrolem_gazebo gz_bringup.launch.py controller:=hinf
```

The `gz_ros2_control` system plugin embedded in the robot starts the controller
manager **inside the sim process** on sim time, so there is no separate
`ros2_control_node`. The launch spawns `joint_state_broadcaster` then the
selected controller once the model is up. Watch it hold with:

```bash
ros2 topic echo /joint_states
```

## How this maps to the rest of the repo

The controller configs point at the **same exported artifacts** the mock-hardware
demos use (`package://lqr_controller/config/...`), so nothing controller-side
changes between mock, Gazebo, and Isaac — only the URDF hardware plugin and
`use_sim_time` differ. The Gazebo variant swaps `mock_components/GenericSystem`
→ `gz_ros2_control/GazeboSimSystem`; the plugin filename/name are
`gz_ros2_control-system` / `gz_ros2_control::GazeboSimROS2ControlPlugin`.

## Test

```bash
colcon test --packages-select kontrolem_gazebo
colcon test-result --verbose
```

The launch test runs Gazebo headless, waits for `lqr_controller` to reach the
active state, then samples `/joint_states` for several seconds and asserts every
joint stays inside the linearization validity region (|q| < 0.3) — i.e. the
plant is being stabilized, not toppling.

## Notes / gotchas

- **Fortress binary.** The launch calls `ign gazebo` (Ignition 6). On systems
  where only `gz sim` exists, adjust `launch/gz_bringup.launch.py`.
- **Effort command interface.** The robot's actuated joints expose `effort`
  command interfaces; `gz_ros2_control` applies them directly, matching the
  controllers' `command_interface: effort`.
- **Dynamic compensators.** As everywhere, LQG/H∞ set `update_rate` explicitly
  equal to `controller_manager.update_rate` (the Tustin discretization rate).
- **System-plugin path.** Fortress locates *system* plugins via
  `IGN_GAZEBO_SYSTEM_PLUGIN_PATH` (not `LD_LIBRARY_PATH`), and sourcing ROS does
  not set it, so `libgz_ros2_control-system.so` (in `<gz_ros2_control>/lib`,
  i.e. `/opt/ros/$ROS_DISTRO/lib`) is not found by default. The launch injects
  it via `additional_env` on the `ign gazebo` `ExecuteProcess` — a top-level
  `SetEnvironmentVariable` does **not** reliably reach that subprocess.
- **Log-scraping the activation.** The launch test waits on the controller's own
  `on_configure` line (`loaded lqr artifact …`), not the ros2_control spawner's
  `Configured and activated <name>` banner: the spawner hardcodes ANSI color
  around the controller name (ignoring `RCUTILS_COLORIZED_OUTPUT`), which splits
  that substring. It also uses no `stream=` filter on `assertWaitFor` because
  rcutils logs to **stderr**, not stdout.

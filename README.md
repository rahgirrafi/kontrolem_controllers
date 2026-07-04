# kontrolem_controllers

[![CI](https://github.com/rahgirrafi/kontrolem_controllers/actions/workflows/ci.yml/badge.svg)](https://github.com/rahgirrafi/kontrolem_controllers/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)

Runtime consumer of the [Kontrol'Em](https://github.com/rahgirrafi/kontrolem)
design pipeline: **chainable `ros2_control` controller plugins** that load
linear state-space controllers (LQR, LQG, H∞) exported by
`state_space_setup_assistant` and run them on a robot — no synthesis at
runtime, just realtime-safe matrix–vector math.

| Design-time (Kontrol'Em, Python)  | Runtime (this repo, C++)               |
| --------------------------------- | -------------------------------------- |
| URDF → LTI plant → Riccati / H∞   | load `<name>_ros2_control.yaml`        |
| runs once, offline                | runs at the controller rate, on-robot  |

📖 **Documentation** is part of the unified Kontrol'Em docs — see the
[Runtime & deployment](https://rahgirrafi.github.io/kontrolem/runtime/index.html)
section (sources under `docs/runtime/` in the [kontrolem](https://github.com/rahgirrafi/kontrolem) repo).

## Packages

| Package | Description |
| ------- | ----------- |
| `kontrolem_controllers` | umbrella metapackage |
| `kontrolem_controllers_base` | shared library: artifact loader ([export contract](https://rahgirrafi.github.io/kontrolem/runtime/export_contract.html)), static-gain & dynamic-compensator cores (Tustin discretization), validity guard, chainable controller base |
| `lqr_controller` | static state feedback `u = u_eq − K·x` |
| `lqg_controller` | LQG output-feedback compensator (Kalman + LQR as one LTI), runs from position-only measurements |
| `hinf_controller` | H∞ output-feedback compensator (`hinf` / `hinf_mixsyn` designs) |

## Quick start

```bash
# in a ROS 2 Humble workspace containing this repo and kontrolem_example_robots
colcon build --packages-up-to kontrolem_controllers
source install/setup.bash

# demo: LQR balancing the cart–double-inverted-pendulum (mock hardware)
ros2 launch lqr_controller lqr_demo.launch.py
```

Every controller is a `controller_interface::ChainableControllerInterface`
plugin: it works standalone (writing effort commands to hardware) and
chained (exposing per-joint `position`/`velocity` reference interfaces that
a stock upstream controller can claim). Cascades are wired purely in
controller-manager YAML — see `lqr_controller/config/*_chained.yaml`.

Physics validation runs headless in **Gazebo Fortress** (see
[`kontrolem_gazebo/README.md`](kontrolem_gazebo/README.md)) — LQR/LQG/H∞ all
balance the pendulum in CI — and, with a GPU, in **Isaac Sim** via
`topic_based_ros2_control` (see [`isaac/README.md`](isaac/README.md)).

## Safety: the validity guard

The exported gains are only valid near the linearization point. Every
controller enforces per-joint bounds on `|q − q_eq|` (and optionally
velocity) and takes a configurable safe action (`hold_u_eq`,
`zero_command`, or `deactivate`) when the state leaves the region. Bounds
come from ROS parameters, with optional defaults from the artifact's
`validity_region` field.

## License

MIT © Rahgir Rafi

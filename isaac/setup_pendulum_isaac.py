# Copyright (c) 2026 Rahgir Rafi
# Licensed under the MIT License.
"""Stand up the cart-double-inverted-pendulum in Isaac Sim 5.1 and bridge it
to ROS 2 for ros2_control.

Prefer the wrapper `run_isaac_sim.sh`, which sets the ROS 2 bridge environment
(Isaac's bundled Humble rclpy) and passes the correct URDF path:

    ./run_isaac_sim.sh [--headless]

Running this script directly needs Isaac's own Python AND the bridge env
(ROS_DISTRO, RMW_IMPLEMENTATION, LD_LIBRARY_PATH) set, with system ROS NOT
sourced — see run_isaac_sim.sh / isaac/README.md.

What it does:
  * imports the URDF as a physics articulation (effort-controllable),
  * zeroes the drive stiffness/damping on the actuated joints so the joints
    take pure effort commands (position/velocity drives would fight the
    controller),
  * builds a ROS 2 ActionGraph that
      - publishes /isaac_joint_states  (sensor_msgs/JointState),
      - publishes /clock               (for use_sim_time),
      - subscribes /isaac_joint_commands and feeds the effort command to the
        articulation,
  * steps physics at 2x the 100 Hz controller rate (200 Hz) to keep the
    unstable plant well inside its stability margin.

Bring the controller up on the ROS 2 side with isaac/lqr_isaac.launch.py; the
topic_based_ros2_control hardware in the Isaac URDF variant talks to the two
topics above. Topic names match ROS2Publish/SubscribeJointState below.

This script is run locally against a GPU + Isaac install; it is intentionally
outside the colcon build and CI (which cover the controllers on mock hardware).
"""

import argparse

parser = argparse.ArgumentParser()
parser.add_argument(
    "--urdf", required=True, help="absolute path to the robot URDF")
parser.add_argument("--headless", action="store_true")
parser.add_argument(
    "--physics-hz", type=float, default=200.0,
    help="physics stepping rate; keep >= 2x the controller rate")
parser.add_argument(
    "--robot-prim", default="/cart_double_inverted_pendulum",
    help="stage path the importer creates for the articulation root")
args = parser.parse_args()

# SimulationApp must be created before importing any other Isaac/omni module.
from isaacsim import SimulationApp  # noqa: E402

simulation_app = SimulationApp(
    {"renderer": "RaytracedLighting", "headless": args.headless})

import omni.graph.core as og  # noqa: E402
import omni.kit.commands  # noqa: E402
import omni.usd  # noqa: E402
import usdrt.Sdf  # noqa: E402
from isaacsim.asset.importer.urdf._urdf import UrdfJointTargetType  # noqa: E402
from isaacsim.core.api import SimulationContext  # noqa: E402
from isaacsim.core.utils import extensions, stage  # noqa: E402
from pxr import Gf, PhysicsSchemaTools, PhysxSchema, Sdf, UsdLux, UsdPhysics  # noqa: E402

# The ROS 2 bridge ships as an extension; enable it before building the graph.
extensions.enable_extension("isaacsim.ros2.bridge")
simulation_app.update()

# Only the cart is driven; joint1/joint2 are passive (matches the URDF's
# ros2_control block and the exported controller artifacts).
ACTUATED_JOINTS = ["cart_joint"]
PHYSICS_DT = 1.0 / args.physics_hz

# --- import the URDF as a physics articulation ---------------------------
_, import_config = omni.kit.commands.execute("URDFCreateImportConfig")
import_config.merge_fixed_joints = False
import_config.convex_decomp = False
import_config.import_inertia_tensor = True
import_config.fix_base = True              # the cart rides a fixed world frame
import_config.distance_scale = 1.0
# No implicit joint drive: we command raw effort via ros2_control. A position
# or velocity drive would silently fight the controller.
import_config.default_drive_type = UrdfJointTargetType.JOINT_DRIVE_NONE

_, robot_prim_path = omni.kit.commands.execute(
    "URDFParseAndImportFile",
    urdf_path=args.urdf,
    import_config=import_config,
    get_articulation_root=True,
)
print(f"[setup] imported articulation at {robot_prim_path}")

usd_stage = omni.usd.get_context().get_stage()

# --- physics scene -------------------------------------------------------
scene = UsdPhysics.Scene.Define(usd_stage, Sdf.Path("/physicsScene"))
scene.CreateGravityDirectionAttr().Set(Gf.Vec3f(0.0, 0.0, -1.0))
scene.CreateGravityMagnitudeAttr().Set(9.81)
PhysxSchema.PhysxSceneAPI.Apply(usd_stage.GetPrimAtPath("/physicsScene"))
physx_scene = PhysxSchema.PhysxSceneAPI.Get(usd_stage, "/physicsScene")
physx_scene.CreateEnableCCDAttr(True)
physx_scene.CreateEnableStabilizationAttr(True)
physx_scene.CreateSolverTypeAttr("TGS")

PhysicsSchemaTools.addGroundPlane(
    usd_stage, "/groundPlane", "Z", 20.0, Gf.Vec3f(0, 0, -0.5), Gf.Vec3f(0.5))
distant_light = UsdLux.DistantLight.Define(usd_stage, Sdf.Path("/DistantLight"))
distant_light.CreateIntensityAttr(500)

# Zero the drive gains on the actuated joints so they accept pure effort.
# A non-zero position/velocity drive stiffness would silently fight the
# ros2_control effort command and mask instability.
for joint in ACTUATED_JOINTS:
    for prim in usd_stage.Traverse():
        if prim.GetName() != joint:
            continue
        for drive_type in ("angular", "linear"):
            drive = UsdPhysics.DriveAPI.Get(prim, drive_type)
            if drive:
                drive.CreateStiffnessAttr().Set(0.0)
                drive.CreateDampingAttr().Set(0.0)

# --- ROS 2 ActionGraph: joint-state pub, command sub, clock pub ----------
og.Controller.edit(
    {"graph_path": "/ActionGraph", "evaluator_name": "execution"},
    {
        og.Controller.Keys.CREATE_NODES: [
            ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
            ("ReadSimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
            ("Context", "isaacsim.ros2.bridge.ROS2Context"),
            ("PublishJointState", "isaacsim.ros2.bridge.ROS2PublishJointState"),
            ("SubscribeJointState", "isaacsim.ros2.bridge.ROS2SubscribeJointState"),
            ("ArticulationController", "isaacsim.core.nodes.IsaacArticulationController"),
            ("PublishClock", "isaacsim.ros2.bridge.ROS2PublishClock"),
        ],
        og.Controller.Keys.CONNECT: [
            ("OnPlaybackTick.outputs:tick", "PublishJointState.inputs:execIn"),
            ("OnPlaybackTick.outputs:tick", "SubscribeJointState.inputs:execIn"),
            ("OnPlaybackTick.outputs:tick", "PublishClock.inputs:execIn"),
            ("OnPlaybackTick.outputs:tick", "ArticulationController.inputs:execIn"),
            ("Context.outputs:context", "PublishJointState.inputs:context"),
            ("Context.outputs:context", "SubscribeJointState.inputs:context"),
            ("Context.outputs:context", "PublishClock.inputs:context"),
            ("ReadSimTime.outputs:simulationTime", "PublishJointState.inputs:timeStamp"),
            ("ReadSimTime.outputs:simulationTime", "PublishClock.inputs:timeStamp"),
            ("SubscribeJointState.outputs:jointNames", "ArticulationController.inputs:jointNames"),
            ("SubscribeJointState.outputs:effortCommand", "ArticulationController.inputs:effortCommand"),
        ],
        og.Controller.Keys.SET_VALUES: [
            ("ArticulationController.inputs:robotPath", robot_prim_path),
            ("PublishJointState.inputs:topicName", "isaac_joint_states"),
            ("PublishJointState.inputs:targetPrim", [usdrt.Sdf.Path(robot_prim_path)]),
            ("SubscribeJointState.inputs:topicName", "isaac_joint_commands"),
        ],
    },
)
print("[setup] ROS 2 ActionGraph created: /isaac_joint_states, "
      "/isaac_joint_commands, /clock")

# --- run -----------------------------------------------------------------
simulation_context = SimulationContext(
    physics_dt=PHYSICS_DT, rendering_dt=1.0 / 60.0, stage_units_in_meters=1.0)
simulation_context.initialize_physics()
simulation_context.play()

print(f"[setup] stepping physics at {args.physics_hz} Hz; Ctrl-C to stop")
try:
    while simulation_app.is_running():
        simulation_context.step(render=not args.headless)
except KeyboardInterrupt:
    pass
finally:
    simulation_context.stop()
    simulation_app.close()

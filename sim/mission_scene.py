"""Isaac Sim scene for the whole simulation part (R1, R2, R3, R6).

Builds: floor, black line (straight -> left arc -> straight), red stop line, SO-101 on a 0.10 m stand,
red cube on a pedestal, Duckiebot (front camera, LED, cargo bin).
ROS 2 (domain from setup/env.sh):
  OmniGraph  /clock, /duckie/camera/image_raw (+camera_info), /so101/joint_states, /so101/joint_command
  in-process rclpy node "duckie_driver":
    sub  /duckie/cmd_vel (Twist: linear.x m/s, angular.z rad/s)      high level
    sub  /duckie/wheel_left_cmd, /duckie/wheel_right_cmd (Float64 rad/s)  low level
    srv  /duckie_led_control (final_interfaces/SetLed: red|green|blue|off)
    pub  /duckie/wheel_states (JointState), /sim/ground_truth/duckie_pose, /sim/ground_truth/cube_pose
         (ground truth is for evaluation only: no driving node subscribes to it)

Run:  setup/isaac_python.sh sim/mission_scene.py [--gui] [--start A] [--duration 60] [--capture-dir captures/x]
"""
import argparse
import math
import os
import sys
import time

parser = argparse.ArgumentParser()
parser.add_argument("--gui", action="store_true", help="open the Isaac Sim window (DISPLAY=:0)")
parser.add_argument("--start", default="A", help="Duckiebot start condition A|B|C|D|E|DOCK (see START_POSES)")
parser.add_argument("--duration", type=float, default=0.0, help="wall-clock seconds, 0 = run until closed")
parser.add_argument("--render-hz", type=int, default=60, choices=(30, 60),
                    help="render rate (sim time). The front camera stays at 30 Hz either way; 30 = faster live demo")
parser.add_argument("--no-vsync", action="store_true", help="GUI: no vsync, no main-loop rate limit (faster live demo)")
parser.add_argument("--viewport", default="1600x900", help="GUI render resolution WxH; 960x540 = faster live demo")
parser.add_argument("--hide-ui", action="store_true", help="GUI: hide Kit menus/panels, viewport only (faster live demo)")
parser.add_argument("--capture-dir", default="", help="save overview PNGs here")
parser.add_argument("--capture-every", type=float, default=2.0, help="sim seconds between overview PNGs")
parser.add_argument("--video-fps", type=float, default=0.0, help="also save overview frames at this sim-rate for a video")
parser.add_argument("--line-gap", default="", help="x0:x1 (world m): remove the second straight's line between x0 and x1 "
                                                    "(R2 line-lost test)")
parser.add_argument("--video-cam", default="over", help="over|cell|top|grasp|duckcam, comma list: cameras for --video-fps frames "
                                                       "(first -> video/, others -> video_<cam>/)")
parser.add_argument("--light", action="store_true", help="R4 runs: no Duckiebot camera stream and no sensor cameras "
                                                            "(the arm runs near real time on a laptop GPU)")
parser.add_argument("--save-usd", default="", help="save the built stage to this .usd and continue")
args, _ = parser.parse_known_args()

from isaacsim import SimulationApp

app = SimulationApp({"headless": not args.gui, "width": int(args.viewport.split("x")[0]), "height": int(args.viewport.split("x")[1]), "hide_ui": bool(args.hide_ui)})
if args.no_vsync:
    import carb
    _st = carb.settings.get_settings()
    _st.set("/app/vsync", False)
    _st.set("/app/runLoops/main/rateLimitEnabled", False)

from isaacsim.core.utils.extensions import enable_extension

enable_extension("isaacsim.ros2.bridge")
app.update()

import numpy as np
import omni.graph.core as og
import omni.usd
import isaacsim.core.utils.numpy.rotations as rot
from isaacsim.core.api import World
from isaacsim.core.api.materials import PhysicsMaterial
from isaacsim.core.api.objects import DynamicCuboid, FixedCuboid, GroundPlane, VisualCuboid
from isaacsim.core.prims import SingleArticulation, SingleXFormPrim
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.core.utils.types import ArticulationAction
from isaacsim.sensors.camera import Camera
from pxr import Gf, Sdf, UsdGeom, UsdLux, UsdPhysics, UsdShade

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))

# ---------------------------------------------------------------- layout (metres, world frame, z up)
STAND_H = 0.10                      # SO-101 stand height
PAN_AXIS_IN_BASE = 0.0388           # URDF: shoulder_pan axis is 3.88 cm in front of base_link origin
ARM_BASE = np.array([-PAN_AXIS_IN_BASE, 0.0, STAND_H])   # puts the pan axis at world (0, 0)
REACH_R = 0.20
CUBE_SIZE = 0.025
CUBE_XY = np.array([REACH_R * math.cos(math.radians(70)), REACH_R * math.sin(math.radians(70))])
BIN_XY = np.array([REACH_R * math.cos(math.radians(-70)), REACH_R * math.sin(math.radians(-70))])
BIN_OFFSET = 0.055                  # cargo bin centre is 5.5 cm behind duckiebot base_link
LINE_Y = BIN_XY[1]                  # final straight runs along +x at this y
DOCK_X = BIN_XY[0] + BIN_OFFSET     # base_link x when docked
LINE_W = 0.03
ARC_R = 0.39
ARC_START = np.array([-1.0, LINE_Y + ARC_R])        # first straight ends here (heading -y)
ARC_CENTER = ARC_START + np.array([ARC_R, 0.0])
LINE_START = ARC_START + np.array([0.0, 0.30])      # first straight: 0.30 m
LINE_END_X = DOCK_X + 0.30
STOP_X = DOCK_X + 0.135             # red stop line; tuned so the camera sees it at the stop row when docked
WHEEL_R, TRACK = 0.0318, 0.102
# Duckiebot start conditions (x, y, yaw deg): A on line, B heading +12 deg, C 2.5 cm lateral + heading -10 deg,
# D off the line facing away (line not in view: tests "no line -> do not drive forward, search")
START_POSES = {
    "A": (LINE_START[0], LINE_START[1], -90.0),
    "B": (LINE_START[0], LINE_START[1] - 0.05, -78.0),
    "C": (LINE_START[0] + 0.025, LINE_START[1], -100.0),
    "D": (LINE_START[0] + 0.12, LINE_START[1] - 0.05, 0.0),
    "E": (LINE_START[0] - 0.45, LINE_START[1] + 0.30, 90.0),  # failure test: 0.45 m off the line, facing away -> never found
    "DOCK": (DOCK_X, LINE_Y, 0.0),   # R3 stand-alone: Duckiebot already docked
}
CUBE_YAW = math.degrees(math.atan2(CUBE_XY[1], CUBE_XY[0]))   # cube faces the arm: jaws close on two faces
LAYOUT = dict(stand_h=STAND_H, arm_base=ARM_BASE.tolist(), cube_xy=CUBE_XY.tolist(), cube_size=CUBE_SIZE, cube_yaw_deg=CUBE_YAW,
              bin_xy=BIN_XY.tolist(), bin_offset=BIN_OFFSET, bin_inner=0.064, bin_floor_z=WHEEL_R + 0.034,
              line_y=LINE_Y, dock_x=DOCK_X, stop_x=STOP_X, line_w=LINE_W, arc_r=ARC_R, arc_start=ARC_START.tolist(),
              arc_center=ARC_CENTER.tolist(), line_start=LINE_START.tolist(), line_end_x=LINE_END_X,
              wheel_r=WHEEL_R, track=TRACK)
SO101_HOME = {"shoulder_pan": 0.0, "shoulder_lift": -1.70, "elbow_flex": 1.60, "wrist_flex": 1.0, "wrist_roll": 0.0, "gripper": 0.0}

world = World(stage_units_in_meters=1.0, physics_dt=1.0 / 120.0, rendering_dt=1.0 / args.render_hz)
CAM_SKIP = args.render_hz // 30 - 1   # frames skipped between camera publishes: front camera at 30 Hz sim time
stage = omni.usd.get_context().get_stage()

# ---------------------------------------------------------------- lights, floor
UsdLux.DomeLight.Define(stage, "/World/Lights/dome").CreateIntensityAttr(500.0)
sun = UsdLux.DistantLight.Define(stage, "/World/Lights/sun")
sun.CreateIntensityAttr(1500.0)
sun.CreateAngleAttr(2.0)
UsdGeom.Xformable(sun).AddRotateXYZOp().Set(Gf.Vec3f(-35.0, 20.0, 0.0))
floor_mat = PhysicsMaterial("/World/Physics/floor", static_friction=0.9, dynamic_friction=0.8, restitution=0.0)
GroundPlane("/World/floor", size=6.0, color=np.array([0.70, 0.70, 0.66]), physics_material=floor_mat)


def flat(path, center_xy, size_xy, yaw, color):
    """Visual-only floor marking (no collider, so wheels never catch on it)."""
    return VisualCuboid(path, position=np.array([center_xy[0], center_xy[1], 0.0006]),
                        orientation=rot.euler_angles_to_quats(np.array([0.0, 0.0, yaw])),
                        scale=np.array([size_xy[0], size_xy[1], 0.001]), size=1.0, color=np.array(color))


BLACK, RED = [0.03, 0.03, 0.03], [0.85, 0.05, 0.05]
# straight 1 (heading -y)
flat("/World/Track/s1", (LINE_START + ARC_START) / 2, (LINE_W, abs(LINE_START[1] - ARC_START[1]) + LINE_W), 0.0, BLACK)
# arc: centre ARC_CENTER, from angle 180 deg (point ARC_START) to 270 deg (point heading +x), 3 deg segments
n_seg = 30
for i in range(n_seg):
    a0 = math.pi + (math.pi / 2) * i / n_seg
    a1 = math.pi + (math.pi / 2) * (i + 1) / n_seg
    am = (a0 + a1) / 2
    c = ARC_CENTER + ARC_R * np.array([math.cos(am), math.sin(am)])
    seg_len = ARC_R * (a1 - a0) + 0.004
    flat(f"/World/Track/arc_{i:02d}", c, (LINE_W, seg_len), am, BLACK)  # segment long side is tangent
# straight 2 (heading +x)
s2_start = np.array([ARC_CENTER[0], LINE_Y])
gap = [float(v) for v in args.line_gap.split(":")] if args.line_gap else None
pieces = [(s2_start[0], gap[0]), (gap[1], LINE_END_X)] if gap else [(s2_start[0], LINE_END_X)]
for k, (x0, x1) in enumerate(pieces):
    flat(f"/World/Track/s2_{k}", ((x0 + x1) / 2, LINE_Y), (x1 - x0, LINE_W), 0.0, BLACK)
LAYOUT["line_gap"] = gap
flat("/World/Track/stop_line", (STOP_X, LINE_Y), (0.03, 0.14), 0.0, RED)

# ---------------------------------------------------------------- SO-101 on its stand, cube on a pedestal
FixedCuboid("/World/Cell/arm_stand", position=np.array([0.0, 0.0, STAND_H / 2]), scale=np.array([0.14, 0.12, STAND_H]),
            size=1.0, color=np.array([0.86, 0.80, 0.68]))
FixedCuboid("/World/Cell/cube_pedestal", position=np.array([CUBE_XY[0], CUBE_XY[1], STAND_H / 2]),
            scale=np.array([0.06, 0.06, STAND_H]), size=1.0, color=np.array([0.86, 0.80, 0.68]))
cube_mat = PhysicsMaterial("/World/Physics/cube", static_friction=1.5, dynamic_friction=1.2, restitution=0.0)
cube = DynamicCuboid("/World/Cell/red_cube", position=np.array([CUBE_XY[0], CUBE_XY[1], STAND_H + CUBE_SIZE / 2 + 0.001]),
                     orientation=rot.euler_angles_to_quats(np.array([0.0, 0.0, CUBE_YAW]), degrees=True),
                     scale=np.array([CUBE_SIZE] * 3), size=1.0, mass=0.03, color=np.array(RED), physics_material=cube_mat)
# friction combine "max": the cube's high friction wins against any jaw material
from pxr import PhysxSchema
PhysxSchema.PhysxMaterialAPI.Apply(stage.GetPrimAtPath("/World/Physics/cube")).CreateFrictionCombineModeAttr().Set("max")

add_reference_to_stage(os.path.join(ROOT, "assets/so101/so101.usd"), "/World/so101")
SingleXFormPrim("/World/so101", position=ARM_BASE)
# fixed-base root joint: its world-side frame must sit where the base is, or PhysX pulls the arm back to the origin
root_joint = UsdPhysics.FixedJoint(stage.GetPrimAtPath("/World/so101/root_joint"))
root_joint.CreateLocalPos0Attr().Set(Gf.Vec3f(*ARM_BASE.tolist()))
root_joint.CreateLocalRot0Attr().Set(Gf.Quatf(1, 0, 0, 0))

# ---------------------------------------------------------------- Duckiebot
add_reference_to_stage(os.path.join(ROOT, "assets/duckiebot/duckiebot.usd"), "/World/duckiebot")
sx, sy, syaw = START_POSES[args.start]
# place the robot at its start pose BEFORE physics starts: spawning at the origin overlaps the arm stand,
# and the depenetration spin survives a later set_world_pose (seen in run t02: yaw -90 -> -178 with no command)
SingleXFormPrim("/World/duckiebot", position=np.array([sx, sy, WHEEL_R + 0.002]),
                orientation=rot.euler_angles_to_quats(np.array([0.0, 0.0, syaw]), degrees=True))
caster_mat = PhysicsMaterial("/World/Physics/caster", static_friction=0.0, dynamic_friction=0.0, restitution=0.0)
PhysxSchema.PhysxMaterialAPI.Apply(caster_mat.prim).CreateFrictionCombineModeAttr().Set("min")
for prim in stage.GetPrimAtPath("/World/duckiebot/caster/collisions").GetAllChildren() or [stage.GetPrimAtPath("/World/duckiebot/caster/collisions")]:
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(UsdShade.Material(caster_mat.prim), UsdShade.Tokens.weakerThanDescendants, "physics")
wheel_mat = PhysicsMaterial("/World/Physics/wheel", static_friction=1.2, dynamic_friction=1.0, restitution=0.0)
for w in ("left_wheel", "right_wheel"):
    UsdShade.MaterialBindingAPI.Apply(stage.GetPrimAtPath(f"/World/duckiebot/{w}/collisions")).Bind(
        UsdShade.Material(wheel_mat.prim), UsdShade.Tokens.strongerThanDescendants, "physics")

# LED materials (emissive so the colour is obvious in captures)
LED_COLORS = {"off": (0.15, 0.15, 0.15), "red": (1.0, 0.0, 0.0), "green": (0.0, 1.0, 0.0), "blue": (0.0, 0.03, 1.0)}
led_mats = {}
for name, rgb in LED_COLORS.items():
    mat = UsdShade.Material.Define(stage, f"/World/Looks/led_{name}")
    sh = UsdShade.Shader.Define(stage, f"/World/Looks/led_{name}/shader")
    sh.CreateIdAttr("UsdPreviewSurface")
    sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
    sh.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*[c * (0.0 if name == "off" else 4.0) for c in rgb]))
    mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
    led_mats[name] = mat
# The URDF LED visual is an instanceable mesh: a material bound from outside did not render (run r1, captures showed no colour).
# Use our own sphere under base_link instead (moves with the robot, no collider), and hide the URDF one.
UsdGeom.Imageable(stage.GetPrimAtPath("/World/duckiebot/led/visuals")).MakeInvisible()
led_sphere = UsdGeom.Sphere.Define(stage, "/World/duckiebot/base_link/led_lamp")
led_sphere.CreateRadiusAttr(0.012)
UsdGeom.XformCommonAPI(led_sphere).SetTranslate(Gf.Vec3d(0.02, 0.0, 0.042))
led_visual = led_sphere.GetPrim()


def set_led(color):
    UsdShade.MaterialBindingAPI.Apply(led_visual).Bind(led_mats[color], UsdShade.Tokens.strongerThanDescendants)


set_led("off")

# front camera: 0.10 m above the axle, pitched 35 deg down, ~87 deg horizontal FOV, 320x240
CAM_PITCH = 35.0
duck_cam = Camera("/World/duckiebot/camera_link/front_cam", translation=np.array([0.012, 0.0, 0.0]),
                  orientation=rot.euler_angles_to_quats(np.array([0.0, CAM_PITCH, 0.0]), degrees=True), resolution=(320, 240))
UsdGeom.Camera(stage.GetPrimAtPath("/World/duckiebot/camera_link/front_cam")).GetFocalLengthAttr().Set(11.0)
UsdGeom.Camera(stage.GetPrimAtPath("/World/duckiebot/camera_link/front_cam")).GetClippingRangeAttr().Set(Gf.Vec2f(0.01, 50.0))

# documentation cameras: an angled overview and a top-down map view


def look_at(eye, target):
    d = np.asarray(target, float) - np.asarray(eye, float)
    yaw = math.degrees(math.atan2(d[1], d[0]))
    pitch = math.degrees(math.atan2(-d[2], math.hypot(d[0], d[1])))
    return rot.euler_angles_to_quats(np.array([0.0, pitch, yaw]), degrees=True)


SCENE_C = np.array([-0.40, 0.12, 0.0])
OVER_EYE = np.array([0.75, -1.35, 1.05])
over_cam = Camera("/World/overview_cam", position=OVER_EYE, orientation=look_at(OVER_EYE, SCENE_C), resolution=(1280, 720))
top_cam = Camera("/World/top_cam", position=SCENE_C + np.array([0.0, 0.0, 2.3]),
                 orientation=rot.euler_angles_to_quats(np.array([0.0, 89.9, 90.0]), degrees=True), resolution=(960, 720))
CELL_EYE = np.array([0.42, -0.02, 0.36])     # close-up of the work cell: cube pedestal, arm, docked cargo bin
cell_cam = Camera("/World/cell_cam", position=CELL_EYE, orientation=look_at(CELL_EYE, np.array([0.03, 0.0, 0.10])), resolution=(1280, 720))
# grasp close-up: looks at the cube along the tangent of the pan circle, so the gap between the jaws is visible
_tan = np.array([-math.sin(math.radians(70)), math.cos(math.radians(70)), 0.0])
GRASP_EYE = np.array([CUBE_XY[0], CUBE_XY[1], STAND_H + 0.06]) + 0.22 * _tan
grasp_cam = Camera("/World/grasp_cam", position=GRASP_EYE, resolution=(960, 720),
                   orientation=look_at(GRASP_EYE, np.array([CUBE_XY[0], CUBE_XY[1], STAND_H + 0.02])))
for path, f in (("/World/overview_cam", 14.0), ("/World/top_cam", 14.0), ("/World/cell_cam", 12.0), ("/World/grasp_cam", 16.0)):
    UsdGeom.Camera(stage.GetPrimAtPath(path)).GetFocalLengthAttr().Set(f)
    # default near clip cut away everything in the work cell (run tune-B1: cell_cam showed only a grey plane)
    UsdGeom.Camera(stage.GetPrimAtPath(path)).GetClippingRangeAttr().Set(Gf.Vec2f(0.01, 100.0))

# ---------------------------------------------------------------- OmniGraph ROS 2 bridge
keys = og.Controller.Keys
og.Controller.edit({"graph_path": "/World/ROS/clock", "evaluator_name": "execution"}, {
    keys.CREATE_NODES: [("tick", "omni.graph.action.OnPlaybackTick"),
                        ("simtime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                        ("clock", "isaacsim.ros2.bridge.ROS2PublishClock")],
    keys.CONNECT: [("tick.outputs:tick", "clock.inputs:execIn"), ("simtime.outputs:simulationTime", "clock.inputs:timeStamp")],
})
if not args.light:
  og.Controller.edit({"graph_path": "/World/ROS/duckie_camera", "evaluator_name": "execution"}, {
    keys.CREATE_NODES: [("tick", "omni.graph.action.OnPlaybackTick"),
                        ("rp", "isaacsim.core.nodes.IsaacCreateRenderProduct"),
                        ("rgb", "isaacsim.ros2.bridge.ROS2CameraHelper"),
                        ("info", "isaacsim.ros2.bridge.ROS2CameraInfoHelper")],
    keys.SET_VALUES: [("rp.inputs:cameraPrim", [Sdf.Path("/World/duckiebot/camera_link/front_cam")]),
                      ("rp.inputs:width", 320), ("rp.inputs:height", 240),
                      ("rgb.inputs:topicName", "/duckie/camera/image_raw"), ("rgb.inputs:type", "rgb"),
                      ("rgb.inputs:frameId", "duckie_camera"), ("rgb.inputs:frameSkipCount", CAM_SKIP),
                      ("info.inputs:topicName", "/duckie/camera/camera_info"), ("info.inputs:frameId", "duckie_camera"),
                      ("info.inputs:frameSkipCount", CAM_SKIP)],
    keys.CONNECT: [("tick.outputs:tick", "rp.inputs:execIn"),
                   ("rp.outputs:execOut", "rgb.inputs:execIn"), ("rp.outputs:renderProductPath", "rgb.inputs:renderProductPath"),
                   ("rp.outputs:execOut", "info.inputs:execIn"), ("rp.outputs:renderProductPath", "info.inputs:renderProductPath")],
})
og.Controller.edit({"graph_path": "/World/ROS/so101", "evaluator_name": "execution"}, {
    keys.CREATE_NODES: [("tick", "omni.graph.action.OnPlaybackTick"),
                        ("simtime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                        ("pub", "isaacsim.ros2.bridge.ROS2PublishJointState"),
                        ("sub", "isaacsim.ros2.bridge.ROS2SubscribeJointState"),
                        ("ctl", "isaacsim.core.nodes.IsaacArticulationController")],
    keys.SET_VALUES: [("pub.inputs:targetPrim", [Sdf.Path("/World/so101/root_joint")]), ("pub.inputs:topicName", "/so101/joint_states"),
                      ("sub.inputs:topicName", "/so101/joint_command"),
                      ("ctl.inputs:targetPrim", [Sdf.Path("/World/so101/root_joint")])],
    keys.CONNECT: [("tick.outputs:tick", "pub.inputs:execIn"), ("tick.outputs:tick", "sub.inputs:execIn"),
                   ("tick.outputs:tick", "ctl.inputs:execIn"), ("simtime.outputs:simulationTime", "pub.inputs:timeStamp"),
                   ("sub.outputs:jointNames", "ctl.inputs:jointNames"), ("sub.outputs:positionCommand", "ctl.inputs:positionCommand"),
                   ("sub.outputs:velocityCommand", "ctl.inputs:velocityCommand"), ("sub.outputs:effortCommand", "ctl.inputs:effortCommand")],
})

if args.save_usd:
    omni.usd.get_context().save_as_stage(os.path.abspath(args.save_usd))
    print("SAVED_USD", args.save_usd, flush=True)

# ---------------------------------------------------------------- start physics
world.reset()
duck = SingleArticulation("/World/duckiebot/base_link", name="duckiebot")
duck.initialize()
duck.set_joint_velocities(np.zeros(duck.num_dof))
wheel_idx = [duck.get_dof_index("left_wheel_joint"), duck.get_dof_index("right_wheel_joint")]
arm = SingleArticulation("/World/so101/root_joint", name="so101")
arm.initialize()
home = np.array([SO101_HOME[n] for n in arm.dof_names])
arm.set_joint_positions(home)
arm.apply_action(ArticulationAction(joint_positions=home))
if not args.light and args.capture_dir:  # doc cameras only when saving frames (NOCAP: GUI + ROS front camera only)
    duck_cam.initialize()
    over_cam.initialize()
if args.gui:  # GUI viewport looks through the overview camera instead of the far-away default perspective
    from omni.kit.viewport.utility import get_active_viewport
    get_active_viewport().camera_path = "/World/overview_cam"
if not args.light and args.capture_dir:
    top_cam.initialize()
    cell_cam.initialize()
    grasp_cam.initialize()
import json
LAYOUT.update(start=args.start, start_pose=[sx, sy, syaw], so101_home=SO101_HOME)
with open(os.path.join(ROOT, "sim", "layout.json"), "w") as f:
    json.dump(LAYOUT, f, indent=1)
print("ARM_DOFS", arm.dof_names, "DUCK_DOFS", duck.dof_names, flush=True)

# ---------------------------------------------------------------- in-process ROS 2 driver node
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
try:
    from final_interfaces.srv import SetLed
except ImportError:  # Isaac Sim 5.x (Python 3.11) cannot load our Humble 3.10 build: LED service off (R4 runs need only the arm)
    SetLed = None
    print("WARNING: final_interfaces not importable: /duckie_led_control disabled", flush=True)
from builtin_interfaces.msg import Time as TimeMsg


def stamp(t):
    m = TimeMsg()
    m.sec, m.nanosec = int(t), int((t - int(t)) * 1e9)
    return m


class DuckieDriver(Node):
    CMD_TIMEOUT = 0.5  # sim seconds without a command -> wheels stop

    def __init__(self):
        super().__init__("duckie_driver")
        self.mode, self.v, self.w, self.wl, self.wr, self.last_cmd = "high", 0.0, 0.0, 0.0, 0.0, -1e9
        self.led = "off"
        self.create_subscription(Twist, "/duckie/cmd_vel", self.on_twist, 10)
        self.create_subscription(Float64, "/duckie/wheel_left_cmd", lambda m: self.on_wheel(m, 0), 10)
        self.create_subscription(Float64, "/duckie/wheel_right_cmd", lambda m: self.on_wheel(m, 1), 10)
        if SetLed is not None:
            self.create_service(SetLed, "/duckie_led_control", self.on_led)
        else:  # Isaac Sim 5.x: tools/led_relay.py (system Python 3.10) serves the service and forwards the colour here
            from std_msgs.msg import String
            self.create_subscription(String, "/duckie/led_color", self.on_led_color, 10)
        self.pub_ws = self.create_publisher(JointState, "/duckie/wheel_states", 10)
        self.pub_gt = self.create_publisher(PoseStamped, "/sim/ground_truth/duckie_pose", 10)
        self.pub_cube = self.create_publisher(PoseStamped, "/sim/ground_truth/cube_pose", 10)

    def on_twist(self, m):
        self.mode, self.v, self.w, self.last_cmd = "high", m.linear.x, m.angular.z, world.current_time

    def on_wheel(self, m, i):
        if self.mode != "low":
            self.wl = self.wr = 0.0
        self.mode = "low"
        if i == 0:
            self.wl = m.data
        else:
            self.wr = m.data
        self.last_cmd = world.current_time

    def on_led_color(self, m):
        c = m.data.strip().lower()
        if c in LED_COLORS:
            set_led(c)
            self.led = c
            self.get_logger().info(f"LED -> {c} (relay)")

    def on_led(self, req, res):
        c = req.color.strip().lower()
        res.success = c in LED_COLORS
        if res.success:
            set_led(c)
            self.led = c
            res.message = f"LED -> {c}"
        else:
            res.message = f"unknown colour '{req.color}', use red|green|blue|off"
        self.get_logger().info(res.message)
        return res

    def wheel_targets(self):
        if world.current_time - self.last_cmd > self.CMD_TIMEOUT:
            return 0.0, 0.0
        if self.mode == "high":  # differential drive: wL = (v - L w / 2) / r, wR = (v + L w / 2) / r
            return (self.v - TRACK * self.w / 2) / WHEEL_R, (self.v + TRACK * self.w / 2) / WHEEL_R
        return self.wl, self.wr

    def publish_state(self, t):
        js = JointState()
        js.header.stamp = stamp(t)
        js.name = ["left_wheel_joint", "right_wheel_joint"]
        js.position = [float(duck.get_joint_positions()[i]) for i in wheel_idx]
        js.velocity = [float(duck.get_joint_velocities()[i]) for i in wheel_idx]
        self.pub_ws.publish(js)
        for pub, (p, q) in ((self.pub_gt, duck.get_world_pose()), (self.pub_cube, cube.get_world_pose())):
            ps = PoseStamped()
            ps.header.stamp, ps.header.frame_id = stamp(t), "world"
            ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = (float(v) for v in p)
            ps.pose.orientation.w, ps.pose.orientation.x, ps.pose.orientation.y, ps.pose.orientation.z = (float(v) for v in q)
            pub.publish(ps)


if not rclpy.ok():
    rclpy.init()
driver = DuckieDriver()

# ---------------------------------------------------------------- main loop
from PIL import Image

if args.capture_dir:
    os.makedirs(args.capture_dir, exist_ok=True)
next_cap, next_vid, next_pub, n_vid = 0.0, 0.0, 0.0, 0
t_wall0 = time.time()
print("SCENE_READY start=%s pose=(%.3f, %.3f, %.1f) dock_x=%.3f stop_x=%.3f line_y=%.3f" % (args.start, sx, sy, syaw, DOCK_X, STOP_X, LINE_Y), flush=True)
# Brake: with a pure velocity drive (kd only) a stopped Duckiebot crept forward ~0.4 mm/s, wheels rolling (probe_creep:
# +0.024 rad on both wheels in 10 s). When both targets are 0 we hold the wheel angle with a position gain, like a motor
# driver in brake mode; any non-zero command releases it.
ctl = duck.get_articulation_controller()
kps0, kds0 = (np.array(g, dtype=float).reshape(-1) for g in ctl.get_gains())
BRAKE_KP = 2.0
brake_q = None
while app.is_running():
    wl, wr = driver.wheel_targets()
    if wl == 0.0 and wr == 0.0:
        if brake_q is None:
            brake_q = duck.get_joint_positions()[wheel_idx]
            kps = kps0.copy(); kps[wheel_idx] = BRAKE_KP
            ctl.set_gains(kps=kps, kds=kds0)
        duck.apply_action(ArticulationAction(joint_positions=brake_q, joint_velocities=np.zeros(2), joint_indices=np.array(wheel_idx)))
    else:
        if brake_q is not None:
            brake_q = None
            ctl.set_gains(kps=kps0, kds=kds0)
        duck.apply_action(ArticulationAction(joint_velocities=np.array([wl, wr]), joint_indices=np.array(wheel_idx)))
    world.step(render=True)
    for _ in range(4):
        rclpy.spin_once(driver, timeout_sec=0.0)
    t = world.current_time
    if t >= next_pub:
        driver.publish_state(t)
        next_pub = t + 0.05
    if args.capture_dir and t >= next_cap:
        for tag, cam in (("over", over_cam), ("top", top_cam), ("cell", cell_cam), ("grasp", grasp_cam), ("duckcam", duck_cam)):
            rgba = cam.get_rgba()
            if rgba is not None and rgba.size:
                Image.fromarray(rgba[:, :, :3]).save(os.path.join(args.capture_dir, f"{tag}_{t:07.2f}.png"), compress_level=1)
        p, q = duck.get_world_pose()
        print("GT t=%.2f duck=(%.3f, %.3f, z %.3f, yaw %.1f) led=%s cube=%s" % (
            t, p[0], p[1], p[2], math.degrees(rot.quats_to_euler_angles(q)[2]), driver.led, np.round(cube.get_world_pose()[0], 3)), flush=True)
        next_cap = t + args.capture_every
    if args.capture_dir and args.video_fps > 0 and t >= next_vid:
        cams = {"over": over_cam, "cell": cell_cam, "top": top_cam, "grasp": grasp_cam, "duckcam": duck_cam}
        for k, tag in enumerate(args.video_cam.split(",")):
            rgba = cams[tag].get_rgba()
            if rgba is not None and rgba.size:
                vdir = os.path.join(args.capture_dir, "video" if k == 0 else f"video_{tag}")
                os.makedirs(vdir, exist_ok=True)
                Image.fromarray(rgba[:, :, :3]).save(os.path.join(vdir, f"{n_vid:05d}.png"), compress_level=1)
        n_vid += 1
        next_vid = t + 1.0 / args.video_fps
    if args.duration and time.time() - t_wall0 > args.duration:
        break
print("SCENE_DONE sim_time=%.2f" % world.current_time, flush=True)
sys.stdout.flush()
os._exit(0)  # app.close() can hang with the ROS 2 bridge loaded

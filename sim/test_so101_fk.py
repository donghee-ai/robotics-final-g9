"""Check our numpy FK (so101_kinematics.py) against Isaac Sim, and see which gripper angle is open/closed.
Run: setup/isaac_python.sh sim/test_so101_fk.py   -> prints FK vs sim errors, saves captures/fk_test/*.png
"""
import math
import os
import sys

from isaacsim import SimulationApp

app = SimulationApp({"headless": True})
import numpy as np
import isaacsim.core.utils.numpy.rotations as rot
from isaacsim.core.api import World
from isaacsim.core.api.objects import FixedCuboid, GroundPlane
from isaacsim.core.prims import SingleArticulation, SingleRigidPrim, SingleXFormPrim
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.sensors.camera import Camera
from PIL import Image
from pxr import Gf, UsdGeom, UsdLux, UsdPhysics
import omni.usd

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(ROOT, "ros2_ws/src/final_mission/final_mission"))
from so101_kinematics import SO101Kinematics  # noqa: E402

BASE = np.array([-0.0388, 0.0, 0.10])
world = World(stage_units_in_meters=1.0)
stage = omni.usd.get_context().get_stage()
UsdLux.DomeLight.Define(stage, "/World/dome").CreateIntensityAttr(800.0)
GroundPlane("/World/floor", size=4.0, color=np.array([0.7, 0.7, 0.66]))
FixedCuboid("/World/stand", position=np.array([0.0, 0.0, 0.05]), scale=np.array([0.14, 0.12, 0.10]), size=1.0, color=np.array([0.86, 0.8, 0.68]))
add_reference_to_stage(os.path.join(ROOT, "assets/so101/so101.usd"), "/World/so101")
SingleXFormPrim("/World/so101", position=BASE)
UsdPhysics.FixedJoint(stage.GetPrimAtPath("/World/so101/root_joint")).CreateLocalPos0Attr().Set(Gf.Vec3f(*BASE.tolist()))
for p in stage.Traverse():  # no gravity sag / drive lag: we teleport joints and only read kinematics
    if p.HasAPI(UsdPhysics.RigidBodyAPI):
        from pxr import PhysxSchema
        PhysxSchema.PhysxRigidBodyAPI.Apply(p).CreateDisableGravityAttr().Set(True)
eye = np.array([0.30, -0.30, 0.30])
cam = Camera("/World/cam", position=eye, resolution=(800, 600),
             orientation=rot.euler_angles_to_quats(np.array([0.0, 30.0, 135.0]), degrees=True))
UsdGeom.Camera(stage.GetPrimAtPath("/World/cam")).GetClippingRangeAttr().Set(Gf.Vec2f(0.01, 100.0))
world.reset()
arm = SingleArticulation("/World/so101/root_joint")
arm.initialize()
cam.initialize()
kin = SO101Kinematics(os.path.join(ROOT, "third_party/SO-ARM100/Simulation/SO101/so101_new_calib.urdf"))
tip = SingleRigidPrim("/World/so101/gripper_frame_link")  # physics pose (USD xform is not updated by joint teleports)
tip.initialize()
names = arm.dof_names
print("DOFS", names, flush=True)
tests = [
    {},
    {"shoulder_pan": 0.5},
    {"shoulder_pan": -1.2217, "shoulder_lift": 0.218, "elbow_flex": 0.173, "wrist_flex": 1.185},  # 'grasp' waypoint
    {"shoulder_lift": -0.6, "elbow_flex": 0.9, "wrist_flex": 0.4, "wrist_roll": 0.7},
]
os.makedirs(os.path.join(ROOT, "captures/fk_test"), exist_ok=True)
for i, q in enumerate(tests):
    qv = np.array([q.get(n, 0.0) for n in names])
    arm.set_joint_positions(qv)
    for _ in range(5):
        world.step(render=True)
    p_sim, _ = tip.get_world_pose()
    p_fk = kin.fk(q)[:3, 3] + BASE
    print("FK test %d q=%s sim=%s fk=%s err_mm=%.2f" % (i, {k: round(v, 3) for k, v in q.items()}, np.round(p_sim, 4), np.round(p_fk, 4),
                                                         1000 * np.linalg.norm(p_sim - p_fk)), flush=True)
# gripper sweep: aim the camera at the jaw from FK, then step through gripper angles
qg = {"shoulder_pan": 0.0, "shoulder_lift": -0.2, "elbow_flex": 0.5, "wrist_flex": 1.2, "gripper": 0.0}
target = kin.fk(qg)[:3, 3] + BASE
for vi, off in enumerate((np.array([0.0, -0.28, 0.06]), np.array([0.28, 0.0, 0.06]), np.array([0.2, -0.2, 0.15]))):
    eye = target + off
    d = target - eye
    cam.set_world_pose(position=eye, orientation=rot.euler_angles_to_quats(
        np.array([0.0, math.degrees(math.atan2(-d[2], math.hypot(d[0], d[1]))), math.degrees(math.atan2(d[1], d[0]))]), degrees=True))
    for g in (-10, 0, 45, 90):
        qg["gripper"] = math.radians(g)
        arm.set_joint_positions(np.array([qg.get(n, 0.0) for n in names]))
        for _ in range(10):
            world.step(render=True)
        Image.fromarray(cam.get_rgba()[:, :, :3]).save(os.path.join(ROOT, f"captures/fk_test/v{vi}_gripper_{g:+d}deg.png"))
print("GRIPPER views saved", flush=True)
sys.stdout.flush()
os._exit(0)

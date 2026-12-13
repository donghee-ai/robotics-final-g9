"""Convert the two URDFs to USD once: assets/duckiebot/duckiebot.usd, assets/so101/so101.usd.
Run: setup/isaac_python.sh assets/build_assets.py
"""
import math
import os
import sys

from isaacsim import SimulationApp

app = SimulationApp({"headless": True})

from isaacsim.core.utils.extensions import enable_extension

enable_extension("isaacsim.asset.importer.urdf")
app.update()

import omni.kit.commands
from isaacsim.asset.importer.urdf import _urdf
from pxr import Usd, UsdPhysics

ROOT = os.path.dirname(os.path.abspath(__file__))
SO101_URDF = os.path.join(ROOT, "..", "third_party", "SO-ARM100", "Simulation", "SO101", "so101_new_calib.urdf")


def import_urdf(urdf, dest, fix_base, convex_decomp, drives):
    """drives: {joint_name: ("position"|"velocity", stiffness, damping)} applied in the parsed robot before import."""
    _, cfg = omni.kit.commands.execute("URDFCreateImportConfig")
    cfg.set_merge_fixed_joints(False)  # keep camera_link / led / gripper_frame_link as their own prims
    cfg.set_fix_base(fix_base)
    cfg.set_make_default_prim(True)
    cfg.set_create_physics_scene(False)
    cfg.set_self_collision(False)
    cfg.set_import_inertia_tensor(True)
    cfg.set_convex_decomp(convex_decomp)
    cfg.set_distance_scale(1.0)
    _, robot = omni.kit.commands.execute("URDFParseFile", urdf_path=urdf, import_config=cfg)
    for name, (mode, kp, kd) in drives.items():
        d = robot.joints[name].drive
        d.set_target_type(_urdf.UrdfJointTargetType.JOINT_DRIVE_POSITION if mode == "position" else _urdf.UrdfJointTargetType.JOINT_DRIVE_VELOCITY)
        d.set_drive_type(_urdf.UrdfJointDriveType.JOINT_DRIVE_FORCE)
        d.set_strength(kp)
        d.set_damping(kd)
    if os.path.exists(dest):
        os.remove(dest)
    _, path = omni.kit.commands.execute("URDFImportRobot", urdf_path=urdf, urdf_robot=robot, import_config=cfg, dest_path=dest)
    print("IMPORTED", urdf, "->", dest, "prim", path, flush=True)


def report_and_fix_drives(dest, overrides):
    """Print every joint drive in the saved USD and force the values we want (USD angular gains are per degree)."""
    stage = Usd.Stage.Open(dest)
    for prim in stage.Traverse():
        if not prim.IsA(UsdPhysics.RevoluteJoint):
            continue
        name = prim.GetName()
        drive = UsdPhysics.DriveAPI.Get(prim, "angular")
        if name in overrides:
            kp_rad, kd_rad, fmax = overrides[name]
            drive = UsdPhysics.DriveAPI.Apply(prim, "angular")
            drive.CreateTypeAttr().Set("force")
            drive.CreateStiffnessAttr().Set(kp_rad * math.pi / 180.0)  # N·m/rad -> N·m/deg
            drive.CreateDampingAttr().Set(kd_rad * math.pi / 180.0)
            drive.CreateMaxForceAttr().Set(fmax)
        j = UsdPhysics.RevoluteJoint(prim)
        print("JOINT", name, prim.GetPath(), "limits(deg)", j.GetLowerLimitAttr().Get(), j.GetUpperLimitAttr().Get(),
              "kp/deg", drive.GetStiffnessAttr().Get(), "kd/deg", drive.GetDampingAttr().Get(), "fmax", drive.GetMaxForceAttr().Get(), flush=True)
    stage.Save()


# Duckiebot: wheel velocity drives. kd = 1.0 N·m·s/rad (1 rad/s error -> 1 N·m), fmax 0.5 N·m (small DC gear motor)
duck = os.path.join(ROOT, "duckiebot", "duckiebot.usd")
import_urdf(os.path.join(ROOT, "duckiebot", "duckiebot.urdf"), duck, False, False,
            {"left_wheel_joint": ("velocity", 0.0, 1.0), "right_wheel_joint": ("velocity", 0.0, 1.0)})
report_and_fix_drives(duck, {"left_wheel_joint": (0.0, 1.0, 0.5), "right_wheel_joint": (0.0, 1.0, 0.5)})

# SO-101: position drives. STS3215 stall torque ~3 N·m -> fmax 3. kp 30 N·m/rad, kd 1.5 (critically damped enough for light links)
so = os.path.join(ROOT, "so101", "so101.usd")
os.makedirs(os.path.dirname(so), exist_ok=True)
arm = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
import_urdf(SO101_URDF, so, True, True, {j: ("position", 30.0, 1.5) for j in arm})
report_and_fix_drives(so, {j: (30.0, 1.5, 3.0) for j in arm})

sys.stdout.flush()
os._exit(0)  # app.close() can hang after the importer in headless mode

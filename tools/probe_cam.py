import os, sys
from isaacsim import SimulationApp
app = SimulationApp({"headless": True})
import numpy as np
import isaacsim.core.utils.numpy.rotations as rot
from isaacsim.core.api import World
from isaacsim.sensors.camera import Camera
from pxr import UsdGeom
import omni.usd, inspect
world = World()
for label, kw in [("init_orient", dict(position=np.array([0, 0, 1.0]), orientation=rot.euler_angles_to_quats(np.array([0, 35, 0]), degrees=True)))]:
    c = Camera("/World/c1", resolution=(64, 48), **kw)
    world.reset(); c.initialize()
    M = UsdGeom.Xformable(omni.usd.get_context().get_stage().GetPrimAtPath("/World/c1")).ComputeLocalToWorldTransform(0)
    fwd = -np.array(M.GetRow(2))[:3]; up = np.array(M.GetRow(1))[:3]
    print("CAM", label, "look", np.round(fwd, 3), "up", np.round(up, 3), flush=True)
    c.set_world_pose(position=np.array([0, 0, 1.0]), orientation=rot.euler_angles_to_quats(np.array([0, 35, 0]), degrees=True), camera_axes="world")
    M = UsdGeom.Xformable(omni.usd.get_context().get_stage().GetPrimAtPath("/World/c1")).ComputeLocalToWorldTransform(0)
    print("CAM set_world_pose(world axes) look", np.round(-np.array(M.GetRow(2))[:3], 3), "up", np.round(np.array(M.GetRow(1))[:3], 3), flush=True)
print("SIG", inspect.signature(Camera.set_local_pose), flush=True)
sys.stdout.flush(); os._exit(0)

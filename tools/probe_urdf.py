import os
from isaacsim import SimulationApp
app = SimulationApp({"headless": True})
from isaacsim.core.utils.extensions import enable_extension
enable_extension("isaacsim.asset.importer.urdf")
app.update()
import omni.kit.commands
from isaacsim.asset.importer.urdf import _urdf
_, cfg = omni.kit.commands.execute("URDFCreateImportConfig")
print("CFG", [a for a in dir(cfg) if not a.startswith("_")])
_, robot = omni.kit.commands.execute("URDFParseFile", urdf_path=os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "assets/duckiebot/duckiebot.urdf"), import_config=cfg)
j = robot.joints["left_wheel_joint"]
print("JOINT", [a for a in dir(j) if not a.startswith("_")])
print("DRIVE", [a for a in dir(j.drive) if not a.startswith("_")])
print("TYPES", [a for a in dir(_urdf.UrdfJointTargetType) if not a.startswith("_")], [a for a in dir(_urdf.UrdfJointDriveType) if not a.startswith("_")])
print("DRIVE_NOW", j.drive.target_type, j.drive.drive_type, j.drive.strength, j.drive.damping)
import os, sys; sys.stdout.flush(); os._exit(0)

"""Step 0: headless Isaac Sim + ROS 2 bridge publishes /clock. Check with: ros2 topic echo /clock --once"""
import sys
from isaacsim import SimulationApp

app = SimulationApp({"headless": True})

from isaacsim.core.utils.extensions import enable_extension
enable_extension("isaacsim.ros2.bridge")
app.update()

import omni.graph.core as og
from isaacsim.core.api import World

world = World(stage_units_in_meters=1.0)
world.scene.add_default_ground_plane()
og.Controller.edit(
    {"graph_path": "/ClockGraph", "evaluator_name": "execution"},
    {
        og.Controller.Keys.CREATE_NODES: [
            ("tick", "omni.graph.action.OnPlaybackTick"),
            ("simtime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
            ("clock", "isaacsim.ros2.bridge.ROS2PublishClock"),
        ],
        og.Controller.Keys.CONNECT: [
            ("tick.outputs:tick", "clock.inputs:execIn"),
            ("simtime.outputs:simulationTime", "clock.inputs:timeStamp"),
        ],
    },
)
world.reset()
import time
seconds = float(sys.argv[1]) if len(sys.argv) > 1 else 30.0  # wall-clock seconds
t0 = time.time()
while time.time() - t0 < seconds:
    world.step(render=True)  # render=True runs app.update, which is what evaluates OmniGraph (the /clock graph)
print("SMOKE_DONE sim_time=%.2f" % world.current_time, flush=True)
app.close()

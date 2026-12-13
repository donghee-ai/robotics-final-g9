#!/usr/bin/env bash
# Kill our ROS 2 nodes left from earlier runs. `kill <pid of ros2 run>` does NOT stop the node child (seen in tune-A2:
# a FAILED line_follower from tune-A1 kept publishing zero cmd_vel). Bracket patterns never match this script itself.
pkill -f "[l]ib/final_mission/" ; pkill -f "[s]ave_debug_frames.py"
for i in $(seq 1 10); do pgrep -f "[l]ib/final_mission/|[s]ave_debug_frames.py" >/dev/null || exit 0; sleep 0.3; done
pkill -9 -f "[l]ib/final_mission/|[s]ave_debug_frames.py"; exit 0

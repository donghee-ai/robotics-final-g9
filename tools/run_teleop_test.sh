#!/usr/bin/env bash
# R4 sim test without the real arm: fake leader (UDP) -> so101_teleop -> Isaac SO-101, plus the mode switch.
#  0-3 s   so101_waypoints idle (mode waypoint)          3 s  so101_teleop starts -> mode teleop
#  3-25 s  fake leader streams, pause 13-16 s (leader lost -> hold)
#  20 s    /mission/load_cmd sent while in teleop -> must be ignored
#  27 s    so101_teleop stops -> mode waypoint            29 s /mission/load_cmd -> waypoint pick-and-place runs
# usage: tools/run_teleop_test.sh <id> [scene args, e.g. --capture-dir captures/<id> --video-fps 10 --video-cam cell]
# (captures slow the sim to ~0.3x real time; the teleop node runs on wall time -> measure tracking without captures)
cd "$(dirname "$0")/.."
mkdir -p results captures
id=$1; shift; source setup/env.sh
tools/cleanup_nodes.sh
tools/start_scene.sh "$id" --start DOCK "$@" || exit 1
python3 tools/record_joints.py "results/${id}_joints.csv" 90 > /dev/null 2>&1 &
rec=$!
ros2 run final_mission so101_waypoints --ros-args -p use_sim_time:=true > "results/${id}_waypoints.log" 2>&1 &
sleep 3
ros2 run final_mission so101_teleop > "results/${id}_teleop.log" 2>&1 &
python3 tools/fake_leader_udp.py "results/${id}_leader.csv" 22 10 13 &
sleep 17; ros2 topic pub --once /mission/load_cmd std_msgs/msg/Bool "{data: true}" > /dev/null
sleep 7; pkill -INT -f "[l]ib/final_mission/so101_teleop"
sleep 2; ros2 topic pub --once /mission/load_cmd std_msgs/msg/Bool "{data: true}" > /dev/null
wait $rec
grep -h -E "mode ->|ignored|aborted|started|finished|grasp check" "results/${id}_waypoints.log" | cut -d] -f3- | cut -c1-120
grep -h -E "waiting|no leader|back" "results/${id}_teleop.log" | cut -d] -f3- | cut -c1-120
tools/cleanup_nodes.sh
tools/stop_scene.sh

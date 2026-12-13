#!/usr/bin/env bash
# R3 trial: scene with the Duckiebot docked + so101_waypoints (run_on_start) + trial_logger(mode=arm).
# usage: tools/run_arm_trial.sh <trial_id> [extra so101_waypoints ros-args...]
cd "$(dirname "$0")/.."
mkdir -p results captures   # a fresh clone has neither (README test: the launch log redirect failed)
trial=$1; shift
source setup/env.sh
tools/cleanup_nodes.sh
tools/start_scene.sh "$trial" --start DOCK --capture-dir "captures/$trial" --capture-every 1.0 --video-fps 10 --video-cam cell || exit 1
ros2 run final_mission so101_waypoints --ros-args -p use_sim_time:=true -p run_on_start:=true "$@" > "results/${trial}_arm.log" 2>&1 &
timeout 900 ros2 run final_mission trial_logger --ros-args -p use_sim_time:=true -p trial_id:="$trial" -p mode:=arm -p timeout:=90.0 2>&1 | tee "results/${trial}_logger.log" | grep -E "RESULT" | cut -c1-500
tools/cleanup_nodes.sh
tools/stop_scene.sh

#!/usr/bin/env bash
# R2 trial: scene (start condition) + line_follower (autostart) + trial_logger(mode=drive) + debug frame saver.
# usage: [SCENE_ARGS="--line-gap -0.40:0.00"] tools/run_drive_trial.sh <trial_id> <start A|B|C|D|E> [extra line_follower ros-args...]
cd "$(dirname "$0")/.."
mkdir -p results captures   # a fresh clone has neither (README test: the launch log redirect failed)
trial=$1; start=$2; shift 2
source setup/env.sh
tools/cleanup_nodes.sh
tools/start_scene.sh "$trial" --start "$start" --capture-dir "captures/$trial" --capture-every 1.0 --video-fps 10 $SCENE_ARGS || exit 1
python3 tools/save_debug_frames.py "captures/$trial/debug" 0.5 > /dev/null 2>&1 &
saver=$!
ros2 run final_mission line_follower --ros-args -p use_sim_time:=true -p autostart:=true "$@" > "results/${trial}_follower.log" 2>&1 &
fol=$!
timeout 900 ros2 run final_mission trial_logger --ros-args -p use_sim_time:=true -p trial_id:="$trial" -p mode:=drive -p timeout:=150.0 2>&1 | tee "results/${trial}_logger.log" | grep -E "RESULT|line_status" | cut -c1-600
tools/cleanup_nodes.sh
tools/stop_scene.sh

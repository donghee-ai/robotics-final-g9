#!/usr/bin/env bash
# R6 trial: scene (start condition) + `ros2 launch final_mission mission.launch.py` (follower, waypoints, manager, logger).
# The launch is the only command after the scene: the mission manager starts driving by itself.
# usage: [LAUNCH_ARGS="grasp_inset:=0.0"] tools/run_mission_trial.sh <trial_id> <start A|B|C|D|E> [scene args...]
cd "$(dirname "$0")/.."
mkdir -p results captures   # a fresh clone has neither (README test: the launch log redirect failed)
trial=$1; start=$2; shift 2
source setup/env.sh
tools/cleanup_nodes.sh
t0=$(date +%s)   # wait for a results/<id>.json written after this moment
tools/start_scene.sh "$trial" --start "$start" --capture-dir "captures/$trial" --capture-every 1.0 --video-fps 10 "$@" || exit 1
python3 tools/save_debug_frames.py "captures/$trial/debug" 0.5 > /dev/null 2>&1 &
ros2 launch final_mission mission.launch.py trial_id:="$trial" $LAUNCH_ARGS > "results/${trial}_launch.log" 2>&1 &
launch=$!
for i in $(seq 1 1200); do
  [ -f "results/$trial.json" ] && [ "$(stat -c %Y "results/$trial.json")" -ge "$t0" ] && break
  kill -0 $launch 2>/dev/null || { echo "ros2 launch exited early, see results/${trial}_launch.log"; break; }
  sleep 1
done
grep -E "RESULT" "results/${trial}_launch.log" | cut -c1-700
grep -E "mission_manager.*(->|STOP|DONE)" "results/${trial}_launch.log" | cut -c1-160
kill -INT $launch 2>/dev/null; sleep 3
tools/cleanup_nodes.sh
tools/stop_scene.sh

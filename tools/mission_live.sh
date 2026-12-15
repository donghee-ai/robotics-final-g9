#!/usr/bin/env bash
# Live demo: run the integrated mission (R6) on the scene that is ALREADY running (no scene restart, so the
# Isaac window stays open). Prints the mission state changes as they happen and the RESULT line at the end.
# usage (inside the container, tools/omen.sh go does this): tools/mission_live.sh <trial_id> [launch args...]
cd "$(dirname "$0")/.."
id=${1:-LIVE}; shift
pgrep -f "[m]ission_scene.py" >/dev/null || { echo "no scene running: start one first (tools/omen.sh scene A)"; exit 1; }
tools/cleanup_nodes.sh
rm -f "results/$id.json"
ros2 launch final_mission mission.launch.py trial_id:="$id" "$@" > "results/${id}_launch.log" 2>&1 &
launch=$!
( tail -n +1 -F "results/${id}_launch.log" 2>/dev/null | grep --line-buffered -E "mission_manager.*(->|STOP)|RESULT" \
    | stdbuf -oL cut -c1-220 ) &
tailer=$!
for i in $(seq 1 600); do
  [ -f "results/$id.json" ] && break
  kill -0 $launch 2>/dev/null || { echo "ros2 launch exited early, see results/${id}_launch.log"; break; }
  sleep 1
done
sleep 2; kill $tailer 2>/dev/null; pkill -f "[t]ail -n +1 -F results/${id}_launch.log"
kill -INT $launch 2>/dev/null; sleep 3
tools/cleanup_nodes.sh
[ -f "results/$id.json" ] && echo "saved results/$id.json"

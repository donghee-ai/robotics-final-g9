#!/usr/bin/env bash
# Start sim/mission_scene.py in the background (one instance only) and wait for SCENE_READY.
# usage: tools/start_scene.sh <log-name> [mission_scene.py args...]
cd "$(dirname "$0")/.."
if pgrep -f "[m]ission_scene.py" >/dev/null; then echo "a scene is already running:"; pgrep -af "[m]ission_scene.py"; exit 1; fi
name=$1; shift
nohup setup/isaac_python.sh sim/mission_scene.py "$@" > "sim/$name.log" 2>&1 < /dev/null &
for i in $(seq 1 ${SCENE_WAIT:-120}); do   # SCENE_WAIT: seconds (GUI start takes longer)
  grep -q SCENE_READY "sim/$name.log" && { grep SCENE_READY "sim/$name.log"; exit 0; }
  grep -q Traceback "sim/$name.log" && { grep -A15 Traceback "sim/$name.log"; exit 2; }
  sleep 1
done
echo "timeout waiting for SCENE_READY"; exit 3

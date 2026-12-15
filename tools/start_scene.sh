#!/usr/bin/env bash
# Start sim/mission_scene.py in the background (one instance only) and wait for SCENE_READY.
# usage: tools/start_scene.sh <log-name> [mission_scene.py args...]
cd "$(dirname "$0")/.."
if pgrep -f "[m]ission_scene.py" >/dev/null; then echo "a scene is already running:"; pgrep -af "[m]ission_scene.py"; exit 1; fi
name=$1; shift
# GUI=1: Isaac window; NOCAP=1: drop frame capture (argparse keeps the last value)
[ -n "$GUI" ] && { set -- "$@" --gui; SCENE_WAIT=${SCENE_WAIT:-600}; }
[ -n "$NOCAP" ] && set -- "$@" --capture-dir "" --video-fps 0
[ -n "$ISAAC_PY" ] && SCENE_WAIT=${SCENE_WAIT:-600}   # OMEN container: first start compiles shaders
nohup setup/isaac_python.sh sim/mission_scene.py "$@" > "sim/$name.log" 2>&1 < /dev/null &
for i in $(seq 1 ${SCENE_WAIT:-120}); do   # SCENE_WAIT: seconds (GUI start takes longer)
  if grep -q SCENE_READY "sim/$name.log"; then
    grep SCENE_READY "sim/$name.log"
    # Isaac Sim 5.x cannot serve /duckie_led_control itself (final_interfaces is a Python 3.10 build): relay node
    if grep -q "final_interfaces not importable" "sim/$name.log" && ! pgrep -f "[t]ools/led_relay.py" >/dev/null; then
      nohup python3 tools/led_relay.py > "sim/led_relay.log" 2>&1 < /dev/null &
      sleep 2
    fi
    exit 0
  fi
  grep -q Traceback "sim/$name.log" && { grep -A15 Traceback "sim/$name.log"; exit 2; }
  sleep 1
done
echo "timeout waiting for SCENE_READY"; exit 3

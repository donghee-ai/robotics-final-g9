#!/usr/bin/env bash
# Stop the running scene (by PID; the [m] pattern never matches this script itself)
pids=$(pgrep -f "[m]ission_scene.py"); [ -z "$pids" ] && { echo "no scene running"; exit 0; }
kill $pids; for i in $(seq 1 20); do pgrep -f "[m]ission_scene.py" >/dev/null || { echo "stopped $pids"; exit 0; }; sleep 0.5; done
kill -9 $pids; echo "killed -9 $pids"

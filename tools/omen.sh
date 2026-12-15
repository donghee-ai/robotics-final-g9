#!/usr/bin/env bash
# Every Isaac Sim part of the final project (R1, R2, R3, R4, R6) on the OMEN laptop.
# Isaac Sim 5.1 + ROS 2 Humble run inside the container g9-r4 (image rospider-env:isaac, already on this PC);
# the same tools/run_*_trial.sh scripts as on the class PC (fm) run inside it unchanged.
#
#   tools/omen.sh gui [A|DOCK]            live demo 1: Isaac window up (default DOCK), Ctrl+C closes everything
#   tools/omen.sh tele [port] [calib]     live demo 2: teleop + USB leader (port auto-detected), Ctrl+C stops it
#   tools/omen.sh up                      start container g9-r4 + build ros2_ws (no scene yet)
#   tools/omen.sh scene <A|B|C|D|E|DOCK>  start a scene and leave it running (manual / live demo). GUI=1 opens the window
#   tools/omen.sh r1                      R1 check on the running scene (LED, wheels, camera) -> results/R1_check.json
#   tools/omen.sh go [ID]                 R6 live: run the mission on the scene that is already open (scene A first)
#   tools/omen.sh mission <ID> <A|E> [grasp_inset:=0.0]   R6 trial: fresh scene + launch -> results/<ID>.json
#   tools/omen.sh drive <ID> <A|B|C|D|E> [x0:x1]          R2 line following (x0:x1 = remove that part of the line)
#   tools/omen.sh arm <ID>                R3 waypoint pick-and-place with the Duckiebot docked
#   tools/omen.sh teleop | leader | fake | measure ...    R4: passed to tools/omen_r4.sh (scene must run: scene DOCK)
#   tools/omen.sh stop                    stop the scene and our nodes (container stays)
#   tools/omen.sh down                    remove the container (frees the GPU)
#   tools/omen.sh shell                   bash inside the container with ROS 2 sourced (ros2 topic list, ...)
# Env: GUI=1 Isaac window on this screen (slow start, first time a few minutes)
#      NOCAP=1 no frame capture (sim runs near real time; use for the live demo)
set -e
cd "$(dirname "$0")/.."
ROOT=$(pwd)
C=g9-r4
ROSENV="unset LD_LIBRARY_PATH && source /opt/ros/humble/setup.bash && cd /home/dev/g9 && source setup/env.sh"
PASS="-e GUI=${GUI:-} -e NOCAP=${NOCAP:-} -e SCENE_WAIT=${SCENE_WAIT:-} -e DISPLAY=${DISPLAY:-:0}"
mkdir -p results captures

running() { docker ps --format '{{.Names}}' | grep -qx "$C"; }
in_c() { docker exec $PASS "$C" bash -c "$ROSENV && $1"; }
in_c_it() { if [ -t 0 ]; then docker exec -it $PASS "$C" bash -c "$ROSENV && $1"; else in_c "$1"; fi; }

up() {
  if running; then return 0; fi
  docker ps --format '{{.Names}}' | grep -qx rospider-env-isaac && { echo "rospider Isaac container is running: one Isaac at a time"; exit 1; }
  docker rm -f "$C" >/dev/null 2>&1 || true
  docker run -d --name "$C" --gpus all --network host --ipc host --entrypoint /bin/bash \
    -e OMNI_KIT_ACCEPT_EULA=YES -e ACCEPT_EULA=Y -e PYTHONUNBUFFERED=1 -e PYTHONDONTWRITEBYTECODE=1 \
    -e DISPLAY="${DISPLAY:-:0}" -e QT_X11_NO_MITSHM=1 -e NVIDIA_DRIVER_CAPABILITIES=all \
    -v /tmp/.X11-unix:/tmp/.X11-unix:rw -v /dev:/dev --device-cgroup-rule='c 166:* rmw' --group-add 20 \
    -v rospider_isaac-cache-ov:/home/dev/.cache/ov -v rospider_isaac-cache-nv:/home/dev/.nv \
    -v rospider_isaac-logs:/home/dev/.nvidia-omniverse -v rospider_isaac-data:/home/dev/.local/share/ov \
    -v "$ROOT:/home/dev/g9" rospider-env:isaac -c "sleep infinity" >/dev/null
  echo "container $C started, building ros2_ws ..."
  in_c "cd ros2_ws && colcon build --symlink-install 2>&1 | tail -1"
}

case "${1:-}" in
  up) up ;;
  scene)
    start=${2:?usage: scene <A|B|C|D|E|DOCK>}; shift 2; up
    in_c "tools/cleanup_nodes.sh; tools/stop_scene.sh >/dev/null; tools/start_scene.sh scene_$start --start $start $*" ;;
  r1) in_c "timeout 300 ros2 run final_mission r1_check --ros-args -p use_sim_time:=true 2>&1 | grep -E 'LED|step|RESULT' | cut -c1-200" ;;
  mission)
    id=${2:?usage: mission <ID> <A|E> [grasp_inset:=0.0]}; start=${3:-A}; up
    in_c "tools/stop_scene.sh >/dev/null; LAUNCH_ARGS='${4:-}' tools/run_mission_trial.sh $id $start" ;;
  go) in_c "tools/mission_live.sh ${2:-LIVE} ${3:-}" ;;
  drive)
    id=${2:?usage: drive <ID> <A|B|C|D|E> [x0:x1]}; start=${3:-A}; gap=${4:+--line-gap=$4}; up
    in_c "tools/stop_scene.sh >/dev/null; SCENE_ARGS='$gap' tools/run_drive_trial.sh $id $start" ;;
  arm)
    id=${2:?usage: arm <ID>}; up
    in_c "tools/stop_scene.sh >/dev/null; tools/run_arm_trial.sh $id" ;;
  gui)
    # one command for the live demo: Isaac window up, stays in the foreground; Ctrl+C closes everything
    start=${2:-DOCK}; up
    trap 'echo; echo "closing ..."; docker exec "$C" bash -c "pkill -f [l]ib/final_mission/; pkill -f [t]ools/leader_direct_udp.py; pkill -f [t]ools/led_relay.py; pkill -f [m]ission_scene.py" >/dev/null 2>&1; docker rm -f "$C" >/dev/null 2>&1; echo "stopped (GPU free)"; exit 0' INT TERM
    GUI=1; NOCAP=1; PASS="-e GUI=1 -e NOCAP=1 -e SCENE_WAIT=${SCENE_WAIT:-} -e DISPLAY=${DISPLAY:-:0}"
    in_c "tools/cleanup_nodes.sh; tools/stop_scene.sh >/dev/null; tools/start_scene.sh scene_$start --start $start" || exit 1
    echo ">>> Isaac Sim ready ($start). Other terminal: tools/omen.sh tele   |   Ctrl+C here = close all"
    while docker exec "$C" pgrep -f "[m]ission_scene.py" >/dev/null 2>&1; do sleep 2; done
    echo "Isaac Sim window was closed"; docker rm -f "$C" >/dev/null 2>&1 ;;
  tele)
    # teleop node + USB leader in the foreground; Ctrl+C stops both (the Isaac window stays)
    running && docker exec "$C" pgrep -f "[m]ission_scene.py" >/dev/null || { echo "no scene: run tools/omen.sh gui first"; exit 1; }
    port=${2:-$(ls /dev/serial/by-id/* 2>/dev/null | head -1)}; port=${port:-$(ls /dev/ttyACM* 2>/dev/null | head -1)}
    [ -n "$port" ] || { echo "leader USB not found (ls /dev/serial/by-id/): plug it in and run again"; exit 1; }
    calib=${3:-calibration_g9/leader_g9.json}
    # so101_waypoints stays up (it holds the arm and takes the mode back); only so101_teleop + the leader reader stop
    tele_off() { docker exec "$C" bash -c "pkill -f [t]ools/leader_direct_udp.py; pkill -INT -f [l]ib/final_mission/so101_teleop" >/dev/null 2>&1; echo "teleop stopped"; }
    trap 'echo; tele_off; exit 0' INT TERM
    docker exec "$C" pgrep -f "[l]ib/final_mission/so101_waypoints" >/dev/null || \
      docker exec -d "$C" bash -c "$ROSENV && exec ros2 run final_mission so101_waypoints --ros-args -p use_sim_time:=true > results/r4_waypoints.log 2>&1"
    docker exec "$C" pgrep -f "[l]ib/final_mission/so101_teleop" >/dev/null || \
      { sleep 2; docker exec -d "$C" bash -c "$ROSENV && exec ros2 run final_mission so101_teleop > results/r4_teleop.log 2>&1"; sleep 3; }
    echo ">>> leader $port -> Isaac SO-101. Move the leader arm. Ctrl+C = stop teleop"
    docker exec -it "$C" bash -c "cd /home/dev/g9 && exec python3 tools/leader_direct_udp.py --port $port --calib $calib" || true
    tele_off ;;
  teleop|leader|fake|record|measure|stop-teleop) exec tools/omen_r4.sh "$@" ;;
  stop) running && in_c "tools/cleanup_nodes.sh; tools/stop_scene.sh; pkill -f '[t]ools/led_relay.py'; true" ;;
  down) docker rm -f "$C" >/dev/null 2>&1 && echo "stopped $C" ;;
  shell) up; docker exec -it $PASS "$C" bash -c "$ROSENV && exec bash" ;;
  *) sed -n 2,22p "$0"; exit 1 ;;
esac

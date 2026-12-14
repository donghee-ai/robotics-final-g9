#!/usr/bin/env bash
# R4 on the OMEN laptop: Isaac Sim 5.1 container (image rospider-env:isaac, already on this PC) + our ROS 2 nodes.
# The leader can be plugged into this laptop's USB (leader_direct_udp.py, no LeRobot needed) or stay on the Jetson
# (leader_udp_sender.py --host <this laptop's IP>): so101_teleop takes the same UDP packets either way.
#
#   tools/omen_r4.sh up [--gui]        start container g9-r4, build ros2_ws, start the scene (Duckiebot docked)
#   tools/omen_r4.sh teleop            start so101_waypoints + so101_teleop (mode -> teleop)
#   tools/omen_r4.sh leader <port> [calib.json]   read the USB leader here and stream it to so101_teleop
#   tools/omen_r4.sh fake [seconds]    no hardware: emulated leader bus (one joint at a time, +-25 deg)
#   tools/omen_r4.sh record <csv> <seconds>       log /so101/joint_states + commands (tools/record_joints.py)
#   tools/omen_r4.sh measure [seconds] [tag]      teleop + leader + packet tap, record and analyze (results/r4_<tag>_*)
#   tools/omen_r4.sh stop-teleop       Ctrl+C the teleop node -> mode waypoint
#   tools/omen_r4.sh down              stop everything
# Logs: results/r4_*.log. Domain 9, Fast DDS on this machine only (host network, other teams use other domains).
set -e
cd "$(dirname "$0")/.."
ROOT=$(pwd)
C=g9-r4
ISAAC_ROS=/opt/rospider/isaac-env/lib/python3.11/site-packages/isaacsim/exts/isaacsim.ros2.bridge/humble
ROSENV="unset LD_LIBRARY_PATH && source /opt/ros/humble/setup.bash && cd /home/dev/g9 && source setup/env.sh"
mkdir -p results

in_c() { docker exec "$C" bash -c "$1"; }

case "${1:-}" in
  up)
    gui=""; [ "${2:-}" = "--gui" ] && gui="--gui"
    if docker ps -a --format '{{.Names}}' | grep -qx rospider-env-isaac; then
      docker ps --format '{{.Names}}' | grep -qx rospider-env-isaac && { echo "rospider Isaac container is running: one Isaac at a time"; exit 1; }
    fi
    docker rm -f "$C" >/dev/null 2>&1 || true
    # /dev bind + cgroup rule 166 (ttyACM): the leader can be plugged in after the container starts
    docker run -d --name "$C" --gpus all --network host --ipc host --entrypoint /bin/bash \
      -e OMNI_KIT_ACCEPT_EULA=YES -e ACCEPT_EULA=Y -e PYTHONUNBUFFERED=1 -e PYTHONDONTWRITEBYTECODE=1 \
      -e DISPLAY="${DISPLAY:-:0}" -e QT_X11_NO_MITSHM=1 -e NVIDIA_DRIVER_CAPABILITIES=all \
      -v /tmp/.X11-unix:/tmp/.X11-unix:rw -v /dev:/dev --device-cgroup-rule='c 166:* rmw' --group-add 20 \
      -v rospider_isaac-cache-ov:/home/dev/.cache/ov -v rospider_isaac-cache-nv:/home/dev/.nv \
      -v rospider_isaac-logs:/home/dev/.nvidia-omniverse -v rospider_isaac-data:/home/dev/.local/share/ov \
      -v "$ROOT:/home/dev/g9" rospider-env:isaac -c "sleep infinity" >/dev/null
    echo "building ros2_ws ..."
    in_c "$ROSENV && cd ros2_ws && colcon build --symlink-install 2>&1 | tail -3" > results/r4_build.log
    tail -1 results/r4_build.log
    echo "starting Isaac Sim 5.1 scene $gui (first start compiles shaders: a few minutes)"
    docker exec -d "$C" bash -c "cd /home/dev/g9 && env LD_LIBRARY_PATH=$ISAAC_ROS/lib ROS_DISTRO=humble ROS_DOMAIN_ID=9 \
      RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROBOTICS_FINAL_ROOT=/home/dev/g9 \
      \$ISAAC_PY sim/mission_scene.py --start DOCK $gui ${SCENE_ARGS:-} > results/r4_scene.log 2>&1"
    for i in $(seq 1 ${SCENE_WAIT:-600}); do
      grep -q SCENE_READY results/r4_scene.log 2>/dev/null && { grep SCENE_READY results/r4_scene.log; exit 0; }
      grep -q Traceback results/r4_scene.log 2>/dev/null && { grep -A20 Traceback results/r4_scene.log; exit 2; }
      sleep 1
    done
    echo "timeout: see results/r4_scene.log"; exit 3 ;;
  teleop)
    docker exec -d "$C" bash -c "$ROSENV && ros2 run final_mission so101_waypoints --ros-args -p use_sim_time:=true > results/r4_waypoints.log 2>&1"
    sleep 2
    docker exec -d "$C" bash -c "$ROSENV && exec ros2 run final_mission so101_teleop ${TELEOP_ARGS:-} > results/r4_teleop.log 2>&1"
    sleep 3; grep -h -E "waiting|mode" results/r4_teleop.log results/r4_waypoints.log | tail -3 ;;
  leader)
    port=${2:?usage: leader /dev/ttyACM0 [calib.json]}; calib=${3:+--calib /home/dev/g9/$3}
    docker exec -it "$C" bash -c "cd /home/dev/g9 && python3 tools/leader_direct_udp.py --port $port $calib" ;;
  fake)
    dur=${2:-40}
    docker exec -d "$C" bash -c "cd /home/dev/g9 && python3 tools/fake_servo_bus.py /tmp/fake_leader tests/leader_calib_example.json $((dur + 2)) results/r4_fake_truth.csv > results/r4_fakebus.log 2>&1"
    sleep 1
    in_c "cd /home/dev/g9 && timeout $dur python3 tools/leader_direct_udp.py --port /tmp/fake_leader --calib tests/leader_calib_example.json > results/r4_leader.log 2>&1 || true"
    tail -2 results/r4_leader.log ;;
  record)
    in_c "$ROSENV && timeout $(( ${3:-30} + 5 )) python3 tools/record_joints.py $2 ${3:-30} > /dev/null 2>&1 || true" ;;
  measure)
    # one shot: teleop (if not running) + packet tap + USB leader -> record + analyze. Streaming stays on afterwards.
    dur=${2:-60}; tag=${3:-real}; port=${LEADER:-/dev/serial/by-id/usb-1a86_USB_Single_Serial_5AAF220055-if00}
    in_c "pgrep -f '[l]ib/final_mission/so101_teleop' >/dev/null" || "$0" teleop
    in_c "pkill -f '[t]ools/udp_tap.py'; pkill -f '[t]ools/leader_direct_udp.py'; true"; sleep 0.5
    rm -f results/r4_${tag}_leader.csv results/r4_${tag}_joints.csv results/r4_${tag}_record.log
    # tap log window is closed with SIGUSR1 when the joint recorder is done (its start waits for DDS discovery)
    docker exec -d "$C" bash -c "cd /home/dev/g9 && exec python3 tools/udp_tap.py results/r4_${tag}_leader.csv 3600 > results/r4_${tag}_tap.log 2>&1"
    sleep 0.5
    docker exec -d "$C" bash -c "cd /home/dev/g9 && exec python3 tools/leader_direct_udp.py --port $port --calib calibration_g9/leader_g9.json --udp-port 9871 > results/r4_${tag}_sender.log 2>&1"
    sleep 1.5
    grep -q -E "no reply|Error|Traceback" results/r4_${tag}_sender.log && { tail -1 results/r4_${tag}_sender.log; echo "leader not answering (USB plugged in? LEADER=<by-id path>): see results/r4_${tag}_sender.log"; exit 4; }
    docker exec -d "$C" bash -c "$ROSENV && exec python3 tools/record_joints.py results/r4_${tag}_joints.csv $dur > results/r4_${tag}_record.log 2>&1"
    echo "leader streaming. waiting for the joint recorder (ROS 2 discovery) ..."
    for i in $(seq 1 240); do grep -q -E "RECORDING|no /so101" results/r4_${tag}_record.log 2>/dev/null && break; sleep 0.5; done
    grep -q RECORDING results/r4_${tag}_record.log || { echo "recorder got no data: results/r4_${tag}_record.log"; exit 5; }
    echo ">>> GO ($dur s): move each joint widely, one at a time (pan, lift, elbow, wrist_flex, wrist_roll, gripper)"
    until grep -q "^rows" results/r4_${tag}_record.log 2>/dev/null; do sleep 0.5; done
    in_c "pkill -USR1 -f '[t]ools/udp_tap.py'"
    echo ">>> done"
    for i in $(seq 1 20); do [ -s results/r4_${tag}_leader.csv ] && break; sleep 0.5; done
    python3 tools/analyze_r4.py "results/r4_${tag}_joints.csv" --leader "results/r4_${tag}_leader.csv" | tee "results/r4_${tag}_analysis.txt"
    echo "saved results/r4_${tag}_{joints,leader}.csv, results/r4_${tag}_analysis.txt; teleop still on (stop: $0 stop-teleop)" ;;
  stop-teleop)
    in_c "pkill -INT -f '[l]ib/final_mission/so101_teleop' || true"; sleep 2; grep -h "mode" results/r4_teleop.log | tail -1 ;;
  down)
    docker rm -f "$C" >/dev/null 2>&1 && echo "stopped $C" ;;
  *)
    sed -n 2,14p "$0"; exit 1 ;;
esac

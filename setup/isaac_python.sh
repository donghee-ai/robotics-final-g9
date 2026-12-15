#!/usr/bin/env bash
# Run a script with the Isaac Sim python: ROS 2 env + conda env, without ~/.local user packages leaking in
if [ -n "$ISAAC_PY" ]; then
  # OMEN: Isaac Sim 5.1 container (tools/omen.sh). Its Python 3.11 must not see the Humble (3.10) paths from env.sh;
  # it uses the bundled ROS 2 bridge libraries instead.
  ISAAC_ROS=/opt/rospider/isaac-env/lib/python3.11/site-packages/isaacsim/exts/isaacsim.ros2.bridge/humble
  export ROBOTICS_FINAL_ROOT="$(cd "$(dirname "$(readlink -f "$0")")/.." && pwd)"
  exec env -u PYTHONPATH -u AMENT_PREFIX_PATH -u CMAKE_PREFIX_PATH -u COLCON_PREFIX_PATH \
    LD_LIBRARY_PATH="$ISAAC_ROS/lib" ROS_DISTRO=humble ROS_DOMAIN_ID=9 RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    "$ISAAC_PY" "$@"
fi
source "$(dirname "$(readlink -f "$0")")/env.sh"
source ~/miniconda3/etc/profile.d/conda.sh
conda activate robotics_final
export PYTHONNOUSERSITE=1
exec python "$@"

# source this in every terminal (Isaac Sim and ROS 2 nodes)
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=9            # team g9: keeps our topics apart from other teams on the same LAN
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
# repo root, read by the nodes (layout.json, results/): works wherever the repo was cloned
export ROBOTICS_FINAL_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# our workspace (final_interfaces, final_mission) if built
# (if-form, not `[ -f ] && source`: that returned 1 on a fresh clone and stopped `source setup/env.sh && colcon build`)
if [ -f "$ROBOTICS_FINAL_ROOT/ros2_ws/install/setup.bash" ]; then source "$ROBOTICS_FINAL_ROOT/ros2_ws/install/setup.bash"; fi

#!/usr/bin/env bash
# Source after installing ROS 2 Jazzy.
source /opt/ros/jazzy/setup.bash
_arm_project="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export GZ_SIM_SYSTEM_PLUGIN_PATH="$_arm_project/.deps/plugins:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}"
if [[ -f "$_arm_project/ros2_ws/install/setup.bash" ]]; then
  source "$_arm_project/ros2_ws/install/setup.bash"
  export GZ_SIM_RESOURCE_PATH="$_arm_project/ros2_ws/install/modular_arm_sim/share:${GZ_SIM_RESOURCE_PATH:-}"
fi
unset _arm_project

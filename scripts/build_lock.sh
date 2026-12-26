#!/usr/bin/env bash
set -e
cd "$(dirname "$0")/.."
source env.sh
flags=()
for dir in /tmp/modular-arm-ros-$(id -u)/opt/* /opt/ros/jazzy/opt/*; do
  for inc in "$dir"/include/gz/*; do flags+=("-I$inc"); done
  flags+=("-L$dir/lib")
done
mkdir -p .deps/plugins
g++ -std=c++17 -shared -fPIC -O1 -I.deps/root/usr/include -I/usr/include/eigen3 "${flags[@]}" ros2_ws/src/modular_arm_sim/tools/Lock.cc -lgz-sim8 -lgz-transport13 -lgz-msgs10 -lgz-plugin2 -o .deps/plugins/libCellLock.so

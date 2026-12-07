#!/usr/bin/env bash
# Installs everything needed to build and run GRASP on Ubuntu 22.04 with ROS 2 Humble.
#   ./install_dependencies.sh            simulation + hardware dependencies
#   ./install_dependencies.sh --microros also builds the micro-ROS agent (real robot only)
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if [ ! -f /opt/ros/humble/setup.bash ]; then
  echo "ROS 2 Humble not found. Install it first: https://docs.ros.org/en/humble/Installation.html" >&2
  exit 1
fi
source /opt/ros/humble/setup.bash

echo "==> apt packages"
sudo apt-get update
grep -vE '^\s*(#|$)' "$HERE/apt-packages.txt" | xargs sudo apt-get install -y

echo "==> Python packages"
python3 -m pip install --user -r "$HERE/requirements.txt"

echo "==> rosdep (anything declared in the package.xml files)"
[ -f /etc/ros/rosdep/sources.list.d/20-default.list ] || sudo rosdep init
rosdep update
rosdep install --from-paths "$HERE/simulation" "$HERE/hardware" --ignore-src -y

if [ "${1:-}" = "--microros" ]; then
  echo "==> micro-ROS agent (talks to the ESP32 on the real robot)"
  WS="$HOME/microros_ws"
  mkdir -p "$WS/src" && cd "$WS"
  [ -d src/micro_ros_setup ] || git clone -b humble https://github.com/micro-ROS/micro_ros_setup.git src/micro_ros_setup
  rosdep install --from-paths src --ignore-src -y
  colcon build && source install/local_setup.bash
  ros2 run micro_ros_setup create_agent_ws.sh
  ros2 run micro_ros_setup build_agent.sh
  echo "Agent built in $WS. Source $WS/install/local_setup.bash before launching the hardware."
fi

echo "Done. Build with: colcon build && source install/setup.bash"

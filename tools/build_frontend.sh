#!/usr/bin/env bash
# Build a Jazzy-compatible copy, keeping upstream and system ROS packages intact.
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash
base="$PWD/build/frontend"
mkdir -p "$base/src/fast_lio"
cp -r third_party/FAST_LIO/. "$base/src/fast_lio/"
cd "$base"
# ROS 2 Jazzy requires C++17. The sources use pcl_conversions and tf2_ros directly.
sed -i -e 's/c++14/c++17/g' -e 's/c++0x/c++17/g' -e 's/STANDARD 14/STANDARD 17/g' -e 's/pcl_ros/tf2_ros/g' src/fast_lio/CMakeLists.txt
sed -i 's/pcl_ros/tf2_ros/g' src/fast_lio/package.xml
packages=(src/fast_lio)
driver=$(ros2 pkg prefix livox_ros_driver2 2>/dev/null || true)
if [[ -z "$driver" || "$driver" == "$base/install/livox_ros_driver2" ]]; then
  echo 'Building Livox message definitions for offline replay only.'
  packages+=(../../third_party/livox_interfaces)
fi
colcon build --base-paths "${packages[@]}" --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3 -DPYTHON_EXECUTABLE=/usr/bin/python3 -DPYTHON_INCLUDE_DIR=/usr/include/python3.12 -DPYTHON_LIBRARY=/usr/lib/x86_64-linux-gnu/libpython3.12.so

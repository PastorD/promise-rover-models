#!/usr/bin/env bash
# Invoked inside the official ros:jazzy-ros-base container with a read-only checkout.
set -eo pipefail
export DEBIAN_FRONTEND=noninteractive LIBGL_ALWAYS_SOFTWARE=1
apt-get -o Acquire::Retries=3 update
apt-get -o Acquire::Retries=3 install -y --no-install-recommends \
  ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-ros2-controllers \
  ros-jazzy-xacro ros-jazzy-robot-state-publisher ros-jazzy-ros2controlcli \
  python3-colcon-common-extensions python3-numpy liburdfdom-tools \
  libgl1-mesa-dri libegl1 mesa-utils procps
source /opt/ros/jazzy/setup.bash
mkdir -p /tmp/ws/src
cd /tmp/ws
ln -s /repo/ros2/promise_description src/
colcon build --packages-select promise_description --symlink-install
source install/setup.bash
share=$(ros2 pkg prefix --share promise_description)
check_urdf "$share/urdf/promise.urdf"
xacro "$share/urdf/promise.gazebo.urdf.xacro" > /results/expanded.urdf
check_urdf /results/expanded.urdf
gz sdf -k "$share/worlds/moon.sdf"
# The full sensor configuration can run considerably slower than real time on Mesa.
PROMISE_DRIVE_SECONDS=3 bash /repo/scripts/gazebo_runtime_test.sh "$PWD" /results

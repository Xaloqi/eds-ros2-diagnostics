#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 Xaloqi
#
# Build and test inside a ros:<distro> container. Used by CI and locally.
#
#   scripts/container_test.sh unit
#       colcon build + colcon test (unit tests; the integration test skips)
#   scripts/container_test.sh integration <path/to/zephyr.exe>
#       also creates vcan zcan0 in the container's network namespace and runs
#       the native_sim integration test (needs --cap-add NET_ADMIN and the
#       vcan + can-isotp modules loaded on the host)
#   scripts/container_test.sh three-joints <joint1.exe> <joint2.exe> <joint3.exe>
#       the same, with the three ECUs of EDS examples/robot_arm_three_joints
#       (needs EDS with -joint_fault_file, EDS#755)
#
# Run from the repository root mounted at /src, e.g.:
#   docker run --rm --cap-add NET_ADMIN -v "$PWD":/src:ro -v /path/to/zephyr.exe:/ecu/zephyr.exe:ro \
#     ros:jazzy-ros-base /src/scripts/container_test.sh integration /ecu/zephyr.exe
set -eo pipefail
mode="${1:-unit}"
# ROS setup scripts read unset variables, so -u stays off around them.
source /opt/ros/"${ROS_DISTRO}"/setup.bash
export DEBIAN_FRONTEND=noninteractive
apt-get update -qq
rosdep update -q --rosdistro "${ROS_DISTRO}" >/dev/null
mkdir -p /ws/src
cp -r /src/eds_ros2_diagnostics /src/eds_ros2_diagnostics_interfaces /ws/src/
cd /ws
rosdep install -q -y --from-paths src --ignore-src --rosdistro "${ROS_DISTRO}"
colcon build --event-handlers console_cohesion- 2>&1 | tail -5
source install/setup.bash
colcon test --packages-select eds_ros2_diagnostics --event-handlers console_direct+ \
  --pytest-args -q
colcon test-result --verbose

if [ "$mode" = "integration" ]; then
  exe="${2:?path to zephyr.exe}"
  apt-get install -y -qq --no-install-recommends iproute2 >/dev/null
  ip link add zcan0 type vcan
  ip link set zcan0 up
  cd /ws/src/eds_ros2_diagnostics
  EDS_ECU_EXE="$exe" EDS_CAN_IFACE=zcan0 EDS_BUS_LOAD_OUT=/tmp/bus_load.json \
    python3 -m pytest -s -q test/test_integration_native_sim.py
  cat /tmp/bus_load.json
fi

if [ "$mode" = "three-joints" ]; then
  apt-get install -y -qq --no-install-recommends iproute2 >/dev/null
  ip link add zcan0 type vcan
  ip link set zcan0 up
  cd /ws/src/eds_ros2_diagnostics
  EDS_JOINT_EXES="${2:?joint1 exe}:${3:?joint2 exe}:${4:?joint3 exe}" EDS_CAN_IFACE=zcan0 \
    python3 -m pytest -s -q test/test_integration_three_joints.py
fi

#!/usr/bin/env bash
set -euo pipefail

cd "${WORKSPACE:-$HOME/ros2_ws}"
source /opt/ros/${ROS_DISTRO_NAME:-jazzy}/setup.bash
source install/setup.bash

# Minimal MPC SITL path:
#   [0, 0, 0] -> [0, 0, 0.5] -> [0.5, 0, 0.5]
# This does not use control.cpp. It runs mpc_axis_sitl_node and records a bag.
TEST_MODE=axis \
SELECTED_CASE=+x \
OFFSET_M=0.5 \
HOLD_Z=0.5 \
TAKEOFF_S=10.0 \
CASE_DURATION_S=10.0 \
SETTLE_S=1.0 \
RECORD_BAG=true \
HOVER_THRUST_NORM=0.728 \
MAX_THRUST_NORM=0.82 \
RATE_LIMIT=0.2 \
src/trajectory_generator/scripts/run_mpc_axis_sitl_test.sh

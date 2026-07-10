#!/usr/bin/env bash
set -euo pipefail

ROS_DISTRO_NAME="${ROS_DISTRO_NAME:-jazzy}"
PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"
PX4_MODEL="${PX4_MODEL:-gz_x500}"
WORKSPACE="${WORKSPACE:-$HOME/ros2_ws}"
FCU_URL="${FCU_URL:-udp://:14540@127.0.0.1:14557}"
OFFSET_M="${OFFSET_M:-0.2}"
HOLD_Z="${HOLD_Z:-0.5}"
CASE_DURATION_S="${CASE_DURATION_S:-10.0}"
SETTLE_S="${SETTLE_S:-1.0}"
TEST_MODE="${TEST_MODE:-axis}"
TAKEOFF_S="${TAKEOFF_S:-4.0}"
HOVER_EVAL_S="${HOVER_EVAL_S:-5.0}"
HOVER_Z_TOLERANCE_M="${HOVER_Z_TOLERANCE_M:-0.10}"
HOVER_XY_TOLERANCE_M="${HOVER_XY_TOLERANCE_M:-0.20}"
DISABLE_SITL_ARM_CHECKS="${DISABLE_SITL_ARM_CHECKS:-true}"
PARAM_SET_TIMEOUT_S="${PARAM_SET_TIMEOUT_S:-5}"
PARAM_SET_ATTEMPTS="${PARAM_SET_ATTEMPTS:-3}"
TRY_MAVROS_PARAM_SET="${TRY_MAVROS_PARAM_SET:-false}"
FLIP_BODY_RATE_X="${FLIP_BODY_RATE_X:-false}"
FLIP_BODY_RATE_Y="${FLIP_BODY_RATE_Y:-false}"
FLIP_BODY_RATE_Z="${FLIP_BODY_RATE_Z:-false}"
COMPLEX_CASES="${COMPLEX_CASES:-false}"
INCLUDE_NEGATIVE_CASES="${INCLUDE_NEGATIVE_CASES:-false}"
SELECTED_CASE="${SELECTED_CASE:-}"
HOVER_THRUST_NORM="${HOVER_THRUST_NORM:-0.728}"
MAX_THRUST_NORM="${MAX_THRUST_NORM:-0.82}"
RATE_LIMIT="${RATE_LIMIT:-0.05}"
MIN_DIRECTION_SCORE="${MIN_DIRECTION_SCORE:-0.01}"
TEST_NODE_LOG_LEVEL="${TEST_NODE_LOG_LEVEL:-info}"
RECORD_BAG="${RECORD_BAG:-true}"
LOG_DIR="${LOG_DIR:-${WORKSPACE}/logs/mpc_axis_sitl_$(date +%Y%m%d_%H%M%S)}"
PX4_LOG="${LOG_DIR}/px4.log"
MAVROS_LOG="${LOG_DIR}/mavros.log"
PX4_STDIN="${LOG_DIR}/px4_stdin.fifo"
BAG_DIR="${LOG_DIR}/bag"

PX4_PID=""
MAVROS_PID=""
BAG_PID=""

cleanup() {
  set +e
  if [[ -n "${BAG_PID}" ]] && kill -0 "${BAG_PID}" 2>/dev/null; then
    kill -- "-${BAG_PID}" 2>/dev/null || kill "${BAG_PID}" 2>/dev/null
  fi
  if [[ -n "${MAVROS_PID}" ]] && kill -0 "${MAVROS_PID}" 2>/dev/null; then
    kill -- "-${MAVROS_PID}" 2>/dev/null || kill "${MAVROS_PID}" 2>/dev/null
  fi
  if [[ -n "${PX4_PID}" ]] && kill -0 "${PX4_PID}" 2>/dev/null; then
    kill -- "-${PX4_PID}" 2>/dev/null || kill "${PX4_PID}" 2>/dev/null
  fi
  exec 9>&- 2>/dev/null || true
}
trap cleanup EXIT

print_clean_tail() {
  local file="$1"
  if [[ -f "${file}" ]]; then
    tr '\r' '\n' <"${file}" | sed -r 's/\x1B\[[0-9;]*[A-Za-z]//g' | grep -v '^pxh>' | tail -n 80
  fi
}

set_px4_param_int() {
  local name="$1"
  local value="$2"
  timeout "${PARAM_SET_TIMEOUT_S}s" ros2 service call /mavros/param/set mavros_msgs/srv/ParamSet \
    "{param_id: '${name}', value: {integer: ${value}, real: 0.0}}" >/dev/null || return 1
}

px4_cmd() {
  local command="$1"
  printf '%s\n' "${command}" >&9
}

if [[ ! -d "${PX4_DIR}" ]]; then
  echo "PX4_DIR does not exist: ${PX4_DIR}" >&2
  exit 2
fi

pkill -f "ros2 run trajectory_generator mpc_axis_sitl_node" 2>/dev/null || true
pkill -f "ros2 launch trajectory_generator mavros_px4_no_home.launch.xml" 2>/dev/null || true
pkill -f "ros2 bag record .*mpc_axis_sitl" 2>/dev/null || true

mkdir -p "${LOG_DIR}"
mkfifo "${PX4_STDIN}"
exec 9<>"${PX4_STDIN}"

cd "${WORKSPACE}"
set +u
source "/opt/ros/${ROS_DISTRO_NAME}/setup.bash"
source install/setup.bash
set -u

echo "[sitl-test] Starting PX4 SITL: make -C ${PX4_DIR} px4_sitl ${PX4_MODEL}"
echo "[sitl-test] PX4 log: ${PX4_LOG}"
setsid make -C "${PX4_DIR}" px4_sitl "${PX4_MODEL}" >"${PX4_LOG}" 2>&1 <"${PX4_STDIN}" &
PX4_PID=$!

echo "[sitl-test] Waiting for PX4/GZ startup..."
sleep 12

if [[ "${DISABLE_SITL_ARM_CHECKS}" == "true" ]]; then
  echo "[sitl-test] SITL only: setting PX4 arming-check params through pxh"
  px4_cmd "param set COM_ARM_WO_GPS 1"
  px4_cmd "param set CBRK_SUPPLY_CHK 894281"
  px4_cmd "param set NAV_DLL_ACT 0"
  sleep 1
fi

echo "[sitl-test] Starting MAVROS with FCU_URL=${FCU_URL}"
echo "[sitl-test] MAVROS log: ${MAVROS_LOG}"
setsid ros2 launch trajectory_generator mavros_px4_no_home.launch.xml \
  fcu_url:="${FCU_URL}" \
  namespace:=mavros \
  log_output:=screen >"${MAVROS_LOG}" 2>&1 &
MAVROS_PID=$!

echo "[sitl-test] Waiting for MAVROS state topic..."
for _ in $(seq 1 40); do
  if ros2 topic list 2>/dev/null | grep -q '^/mavros/state$'; then
    break
  fi
  sleep 0.5
done

if ! ros2 topic list 2>/dev/null | grep -q '^/mavros/state$'; then
  echo "[sitl-test] WARN: /mavros/state was not visible from ros2 topic list yet; continuing and letting the test node wait for it" >&2
fi

if [[ "${RECORD_BAG}" == "true" ]]; then
  echo "[sitl-test] Starting rosbag record: ${BAG_DIR}"
  setsid ros2 bag record -o "${BAG_DIR}" \
    /mpc_minimal/target_trajectory \
    /mpc_minimal/real_trajectory \
    /mpc_minimal/real_vel \
    /mpc_minimal/thrust \
    /mpc_minimal/control_input \
    /mavros/setpoint_raw/attitude \
    /mavros/local_position/odom \
    /mavros/state >"${LOG_DIR}/rosbag.log" 2>&1 &
  BAG_PID=$!
  sleep 1
fi

if [[ "${DISABLE_SITL_ARM_CHECKS}" == "true" && "${TRY_MAVROS_PARAM_SET}" == "true" ]]; then
  echo "[sitl-test] SITL only: trying MAVROS param service as a secondary path"
  PARAM_SET_OK=false
  for _ in $(seq 1 "${PARAM_SET_ATTEMPTS}"); do
    if set_px4_param_int NAV_DLL_ACT 0; then
      PARAM_SET_OK=true
      break
    fi
    sleep 0.5
  done
  if [[ "${PARAM_SET_OK}" != "true" ]]; then
    echo "[sitl-test] WARN: could not set NAV_DLL_ACT=0 through MAVROS service; continuing so the test can report the actual failure point" >&2
  fi
fi

echo "[sitl-test] Running MPC axis SITL node"
TEST_NODE_ARGS=(
  --ros-args
  --log-level "${TEST_NODE_LOG_LEVEL}"
  -p offset_m:="${OFFSET_M}"
  -p hold_z:="${HOLD_Z}"
  -p test_mode:="${TEST_MODE}"
  -p takeoff_s:="${TAKEOFF_S}"
  -p hover_eval_s:="${HOVER_EVAL_S}"
  -p hover_z_tolerance_m:="${HOVER_Z_TOLERANCE_M}"
  -p hover_xy_tolerance_m:="${HOVER_XY_TOLERANCE_M}"
  -p case_duration_s:="${CASE_DURATION_S}"
  -p settle_s:="${SETTLE_S}"
  -p flip_body_rate_x:="${FLIP_BODY_RATE_X}"
  -p flip_body_rate_y:="${FLIP_BODY_RATE_Y}"
  -p flip_body_rate_z:="${FLIP_BODY_RATE_Z}"
  -p complex_cases:="${COMPLEX_CASES}"
  -p include_negative_cases:="${INCLUDE_NEGATIVE_CASES}"
  -p hover_thrust_norm:="${HOVER_THRUST_NORM}"
  -p max_thrust_norm:="${MAX_THRUST_NORM}"
  -p rate_limit:="${RATE_LIMIT}"
  -p min_direction_score:="${MIN_DIRECTION_SCORE}"
)
if [[ -n "${SELECTED_CASE}" ]]; then
  TEST_NODE_ARGS+=(-p selected_case:="${SELECTED_CASE}")
fi

set +e
ros2 run trajectory_generator mpc_axis_sitl_node "${TEST_NODE_ARGS[@]}"
RET=$?
set -e

if [[ "${RET}" -ne 0 ]]; then
  echo "[sitl-test] mpc_axis_sitl_node failed with code ${RET}." >&2
  echo "[sitl-test] Last 80 lines of MAVROS log:" >&2
  print_clean_tail "${MAVROS_LOG}" >&2 || true
  echo "[sitl-test] Last 80 lines of PX4 log:" >&2
  print_clean_tail "${PX4_LOG}" >&2 || true
fi

echo "[sitl-test] Log directory: ${LOG_DIR}"
if [[ "${RECORD_BAG}" == "true" ]]; then
  echo "[sitl-test] Bag directory: ${BAG_DIR}"
fi

exit "${RET}"

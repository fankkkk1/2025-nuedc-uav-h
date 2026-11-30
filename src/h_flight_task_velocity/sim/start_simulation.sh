#!/usr/bin/env bash
set -euo pipefail

PACKAGE_NAME="h_flight_task_velocity"
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
PACKAGE_ROOT="$(cd -- "${SCRIPT_DIR}/.." && pwd)"
WS_ROOT="$(cd -- "${PACKAGE_ROOT}/../.." && pwd)"
WORLD_FILE="${PACKAGE_ROOT}/worlds/h_grid.sdf"
PX4_ROOT="${PX4_ROOT:-${HOME}/PX4-Autopilot}"
ROS_DISTRO="${ROS_DISTRO:-humble}"
HEADLESS="${HEADLESS:-0}"

die() {
  printf 'ERROR: %s\n' "$*" >&2
  exit 1
}

command -v gz >/dev/null 2>&1 || die "Gazebo Sim command 'gz' was not found."
command -v ros2 >/dev/null 2>&1 || die "ROS 2 command 'ros2' was not found."
command -v make >/dev/null 2>&1 || die "Build tool 'make' was not found."
[[ -d "${PX4_ROOT}" ]] || die "PX4 was not found at ${PX4_ROOT}. Set PX4_ROOT."
[[ -f "${WORLD_FILE}" ]] || die "World file was not found: ${WORLD_FILE}"
[[ -f "/opt/ros/${ROS_DISTRO}/setup.bash" ]] || die "ROS ${ROS_DISTRO} is missing."

source "/opt/ros/${ROS_DISTRO}/setup.bash"
if [[ -f "${WS_ROOT}/install/setup.bash" ]]; then
  source "${WS_ROOT}/install/setup.bash"
else
  die "Build the workspace first: cd ${WS_ROOT} && colcon build --symlink-install"
fi

if ! ros2 pkg prefix mavros >/dev/null 2>&1; then
  die "ROS package 'mavros' is missing. Install ros-${ROS_DISTRO}-mavros."
fi
if ! ros2 pkg prefix "${PACKAGE_NAME}" >/dev/null 2>&1; then
  die "${PACKAGE_NAME} is not installed in ${WS_ROOT}. Rebuild the workspace."
fi

PIDS=()
cleanup() {
  trap - EXIT INT TERM
  for pid in "${PIDS[@]:-}"; do
    kill "${pid}" 2>/dev/null || true
  done
  wait 2>/dev/null || true
}
trap cleanup EXIT INT TERM

wait_for_process() {
  local pattern="$1"
  local timeout_sec="$2"
  local elapsed=0
  until pgrep -f "${pattern}" >/dev/null 2>&1; do
    ((elapsed += 1))
    if ((elapsed >= timeout_sec)); then
      return 1
    fi
    sleep 1
  done
}

printf 'Starting Gazebo world: %s\n' "${WORLD_FILE}"
if [[ "${HEADLESS}" == "1" ]]; then
  gz sim -r -s -v 3 "${WORLD_FILE}" &
else
  gz sim -r -v 3 "${WORLD_FILE}" &
fi
PIDS+=("$!")
wait_for_process "gz sim" 15 || die "Gazebo did not start."

printf 'Starting PX4 gz_x500 in standalone Gazebo mode...\n'
(
  cd "${PX4_ROOT}"
  PX4_GZ_STANDALONE=1 \
  PX4_GZ_WORLD="h_grid" \
  PX4_GZ_MODEL_POSE="0,0,0.15,0,0,0" \
  make px4_sitl gz_x500
) &
PIDS+=("$!")

sleep 8
printf 'Starting MAVROS...\n'
ros2 launch mavros px4.launch \
  fcu_url:="udp://:14540@127.0.0.1:14557" &
PIDS+=("$!")

sleep 5
printf 'Starting velocity mission in paused state...\n'
ros2 launch "${PACKAGE_NAME}" h_flight_task_velocity.launch.py \
  start_paused:=true \
  position_source:=mavros_local \
  publish_vision_pose_from_odom:=false \
  wait_for_mavros_local_position:=true &
PIDS+=("$!")

cat <<'EOF'

Simulation is running with the mission paused.

In another WSL terminal:
  source /opt/ros/humble/setup.bash
  source ~/h_velocity_ws/install/setup.bash
  ros2 topic echo /h_flight_task_velocity/status
  ros2 topic echo /mavros/setpoint_velocity/cmd_vel
  ros2 service call /h_flight_task_velocity/resume std_srvs/srv/Trigger {}

Press Ctrl+C here to stop Gazebo, PX4, MAVROS, and the mission node.
EOF

wait

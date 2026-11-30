#!/usr/bin/env bash
set -u

status=0
check_command() {
  local name="$1"
  if command -v "${name}" >/dev/null 2>&1; then
    printf '[OK] %-10s %s\n' "${name}" "$(command -v "${name}")"
  else
    printf '[MISSING] %s\n' "${name}"
    status=1
  fi
}

printf 'Ubuntu: '
source /etc/os-release
printf '%s %s\n' "${NAME}" "${VERSION_ID}"

check_command ros2
check_command colcon
check_command gz
check_command make

if [[ -d "${PX4_ROOT:-${HOME}/PX4-Autopilot}" ]]; then
  printf '[OK] PX4        %s\n' "${PX4_ROOT:-${HOME}/PX4-Autopilot}"
else
  printf '[MISSING] PX4 expected at %s\n' "${PX4_ROOT:-${HOME}/PX4-Autopilot}"
  status=1
fi

if command -v ros2 >/dev/null 2>&1; then
  source "/opt/ros/${ROS_DISTRO:-humble}/setup.bash" 2>/dev/null || true
  for package in mavros mavros_msgs; do
    if ros2 pkg prefix "${package}" >/dev/null 2>&1; then
      printf '[OK] ROS package %s\n' "${package}"
    else
      printf '[MISSING] ROS package %s\n' "${package}"
      status=1
    fi
  done
fi

exit "${status}"

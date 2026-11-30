#!/usr/bin/env bash
set -euo pipefail

if [[ "${EUID}" -eq 0 ]]; then
  echo "Run this script as a normal WSL user; it will call sudo when required." >&2
  exit 1
fi

source /etc/os-release
if [[ "${ID}" != "ubuntu" || "${VERSION_ID}" != "22.04" ]]; then
  echo "This installer targets Ubuntu 22.04. Detected ${ID} ${VERSION_ID}." >&2
  exit 1
fi

ROS_DISTRO="${ROS_DISTRO:-humble}"
PX4_ROOT="${PX4_ROOT:-${HOME}/PX4-Autopilot}"
WS_ROOT="${WS_ROOT:-${HOME}/h_velocity_ws}"

sudo apt-get update
sudo apt-get install -y \
  curl \
  git \
  gnupg \
  lsb-release \
  python3-colcon-common-extensions \
  python3-pip \
  python3-rosdep \
  software-properties-common

if [[ ! -f "/opt/ros/${ROS_DISTRO}/setup.bash" ]]; then
  sudo add-apt-repository -y universe
  sudo curl -sSL \
    https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
    -o /usr/share/keyrings/ros-archive-keyring.gpg
  echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo "${UBUNTU_CODENAME}") main" |
    sudo tee /etc/apt/sources.list.d/ros2.list >/dev/null
  sudo apt-get update
  sudo apt-get install -y "ros-${ROS_DISTRO}-desktop"
fi

sudo apt-get install -y \
  "ros-${ROS_DISTRO}-mavros" \
  "ros-${ROS_DISTRO}-mavros-extras"

if [[ ! -f /opt/ros/mavros/install_geographiclib_datasets.sh ]]; then
  echo "MAVROS GeographicLib installer was not found." >&2
  exit 1
fi
sudo /opt/ros/mavros/install_geographiclib_datasets.sh

if [[ ! -d "${PX4_ROOT}" ]]; then
  git clone https://github.com/PX4/PX4-Autopilot.git --recursive "${PX4_ROOT}"
else
  git -C "${PX4_ROOT}" submodule update --init --recursive
fi
bash "${PX4_ROOT}/Tools/setup/ubuntu.sh"

source "/opt/ros/${ROS_DISTRO}/setup.bash"
if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
  sudo rosdep init
fi
rosdep update
cd "${WS_ROOT}"
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-select h_flight_task_velocity

cat <<EOF

Dependencies and workspace build completed.
Start a new WSL terminal, then run:
  cd ${WS_ROOT}/src/h_flight_task_velocity
  ./sim/check_environment.sh
  ./sim/start_simulation.sh
EOF

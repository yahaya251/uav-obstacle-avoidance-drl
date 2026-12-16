#!/usr/bin/env bash
set -euo pipefail

setup_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
# shellcheck source=versions.env
source "$setup_dir/versions.env"
mode="${1:-help}"
usage() {
  printf '%s\n' 'Usage: bash setup/bootstrap-ubuntu.sh {fetch|install|check}'
  printf '%s\n' 'Optional fetch downloads the pinned Git sources only.'
  printf '%s\n' 'Use a dedicated Ubuntu 24.04 machine or VM and a fresh shell (no Python venv).'
  printf '%s\n' 'Overrides: UAV_SIM_DEPS, UAV_BUILD_JOBS, PX4_ROOT, PX4_MSGS_SETUP, XRCE_AGENT, XRCE_LIB_DIR, ROS_SETUP, UAV_XRCE_SOURCE.'
}
die() { printf '%s\n' "$*" >&2; exit 1; }
[[ $# -le 1 ]] || { usage >&2; exit 2; }
case "$mode" in
  help|-h|--help) usage; exit 0;;
  fetch|install|check) ;;
  *) usage >&2; exit 2;;
esac
[[ "$(uname -s)" == Linux && -r /etc/os-release ]] || die 'Use Ubuntu 24.04 directly or inside a VM.'
# shellcheck disable=SC1091
source /etc/os-release
[[ "${ID:-}" == ubuntu && "${VERSION_ID:-}" == "$UAV_UBUNTU_VERSION" ]] || die "Expected Ubuntu $UAV_UBUNTU_VERSION."
[[ -z "${VIRTUAL_ENV:-}" && -z "${CONDA_PREFIX:-}" ]] || die 'Open a fresh shell outside Python virtual environments.'

deps="${UAV_SIM_DEPS:-$HOME/.local/share/uav-nav-sim}"
case "$deps" in /*) ;; *) deps="$PWD/$deps";; esac
px4="${PX4_ROOT:-$deps/PX4-Autopilot}"
ros_ws="$deps/ros_ws"
msgs="$ros_ws/src/px4_msgs"
ros="${ROS_SETUP:-/opt/ros/$UAV_ROS_DISTRO/setup.bash}"
overlay="${PX4_MSGS_SETUP:-$ros_ws/install/setup.bash}"
agent="${XRCE_AGENT:-$deps/xrce/bin/MicroXRCEAgent}"
agent_lib="${XRCE_LIB_DIR:-$deps/xrce/lib}"
xrce_source="${UAV_XRCE_SOURCE:-$deps/Micro-XRCE-DDS-Agent}"
jobs="${UAV_BUILD_JOBS:-2}"
[[ "$jobs" =~ ^[1-9][0-9]*$ ]] || die 'UAV_BUILD_JOBS must be a positive integer.'

validate_tag() {
  local dir="$1" tag="$2" actual
  actual="$(git -C "$dir" describe --tags --exact-match HEAD 2>/dev/null || true)"
  [[ "$actual" == "$tag" ]] || die "Expected tag $tag at $dir; found ${actual:-no exact tag}. Use a fresh prefix or select the correct checkout."
}

ensure_checkout() {
  local url="$1" tag="$2" dir="$3"
  if [[ ! -e "$dir" ]]; then
    git clone --depth 1 --branch "$tag" "$url" "$dir"
  fi
  validate_tag "$dir" "$tag"
  [[ "$(git -C "$dir" config --get remote.origin.url)" == "$url" ]] ||
    die "Unexpected Git origin for $dir. Select a fresh UAV_SIM_DEPS prefix."
}

version_report() (
  [[ -x "$px4/build/px4_sitl_default/bin/px4" ]] || die "Missing PX4 SITL: $px4"
  [[ -x "$agent" ]] || die "Missing Micro XRCE-DDS Agent: $agent"
  [[ -r "$px4/Tools/simulation/gz/models/x500/model.sdf" ]] || die "Missing the x500 Gazebo model; initialize PX4 submodules."
  [[ -r "$ros" && -r "$overlay" ]] || die "Missing ROS 2 setup or px4_msgs overlay: $ros ; $overlay"
  validate_tag "$px4" "$UAV_PX4_TAG"
  # Resolve the source workspace from the overlay when using an existing install.
  local overlay_ws agent_version
  overlay_ws="$(cd -- "$(dirname -- "$overlay")/.." && pwd -P)"
  validate_tag "$overlay_ws/src/px4_msgs" "$UAV_PX4_MSGS_TAG"
  # Agent 2.4.3 has no --version and prints valid -h usage with exit status 1.
  # Verify both source and CLI so a missing shared library cannot pass the tag check.
  if [[ "$agent" -ef "$deps/xrce/bin/MicroXRCEAgent" || -n "${UAV_XRCE_SOURCE:-}" ]]; then
    validate_tag "$xrce_source" "$UAV_XRCE_TAG"
    # The help text contains NUL bytes in the transport examples. Strip them before Bash captures it.
    agent_version="$(LD_LIBRARY_PATH="$agent_lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" \
      timeout 15s "$agent" -h 2>&1 | tr -d '\000' || true)"
    [[ "$agent_version" == *MicroXRCEAgent*udp4* ]] || die "XRCE agent did not return its usage: $agent_version"
  else
    agent_version="$(LD_LIBRARY_PATH="$agent_lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" timeout 15s "$agent" --version 2>&1 || true)"
    [[ "$agent_version" == *"${UAV_XRCE_TAG#v}"* ]] ||
      die 'Set UAV_XRCE_SOURCE to the pinned source tree for an agent without --version.'
  fi
  set +u
  # shellcheck disable=SC1090
  source "$ros"
  # shellcheck disable=SC1090
  source "$overlay"
  set -u
  [[ "${ROS_DISTRO:-}" == "$UAV_ROS_DISTRO" ]] || die "Expected ROS 2 $UAV_ROS_DISTRO."
  command -v xvfb-run >/dev/null || die 'Missing xvfb-run.'
  command -v xauth >/dev/null || die 'Missing xauth.'
  command -v setsid >/dev/null || die 'Missing setsid (util-linux).'
  gz_versions="$(gz sim --versions)"
  printf '%s\n' "$gz_versions" | grep -Eq "(^|[^0-9])$UAV_GAZEBO_SIM_MAJOR\." ||
    die "Expected Gazebo Sim $UAV_GAZEBO_SIM_MAJOR ($UAV_GAZEBO_RELEASE); found: $gz_versions"
  ros2 pkg prefix ros_gz_bridge
  PYTHONNOUSERSITE=1 /usr/bin/python3 - <<'PY'
import rclpy
from rclpy.type_support import check_for_type_support
from px4_msgs.msg import VehicleOdometry, VehicleStatus
from sensor_msgs.msg import LaserScan

for message in (VehicleOdometry, VehicleStatus, LaserScan):
    check_for_type_support(message)
print("ROS 2 message type support passed.")
PY
  printf 'Environment ready: Ubuntu %s, ROS 2 %s, Gazebo Sim %s, PX4 %s, px4_msgs %s, XRCE-DDS Agent %s\n' \
    "$VERSION_ID" "$ROS_DISTRO" "$gz_versions" "$UAV_PX4_TAG" "$UAV_PX4_MSGS_TAG" "$UAV_XRCE_TAG"
)

fetch_sources() {
  ensure_checkout https://github.com/eProsima/Micro-XRCE-DDS-Agent.git "$UAV_XRCE_TAG" "$xrce_source"
  ensure_checkout https://github.com/PX4/px4_msgs.git "$UAV_PX4_MSGS_TAG" "$msgs"
  ensure_checkout https://github.com/PX4/PX4-Autopilot.git "$UAV_PX4_TAG" "$px4"
  git -C "$px4" submodule update --init --recursive --depth 1 --jobs "$jobs"
}

install_packages() {
  # Propagate the managed service's noninteractive settings through sudo.
  # Interactive installations keep their usual frontend and restart policy.
  sudo --preserve-env=DEBIAN_FRONTEND,NEEDRESTART_MODE \
    apt-get -o DPkg::Lock::Timeout=3600 install -y "$@"
}

if [[ "$mode" == install || "$mode" == fetch ]]; then
  [[ "$EUID" -ne 0 ]] || die 'Run as a regular user with sudo access.'
  for var in PX4_ROOT PX4_MSGS_SETUP XRCE_AGENT XRCE_LIB_DIR ROS_SETUP UAV_XRCE_SOURCE; do
    [[ -z "${!var:-}" ]] || die "Unset $var for install. Use it only to check an existing installation."
  done
  mkdir -p "$deps" "$ros_ws/src"
  if [[ "$mode" == fetch ]]; then
    fetch_sources
    exit 0
  fi
  sudo apt-get update
  install_packages curl ca-certificates locales software-properties-common lsb-release wget git
  sudo locale-gen en_US.UTF-8
  export LANG=en_US.UTF-8
  if ! apt-cache policy | grep -E 'c=universe([, ]|$)' >/dev/null; then
    sudo add-apt-repository -y universe
  fi
  if ! dpkg-query -W -f='${Status}' ros2-apt-source 2>/dev/null | grep -q '^install ok installed$'; then
    apt_tag=1.3.0
    apt_tmp="$(mktemp -d)"
    trap 'rm -f -- "$apt_tmp/ros2-apt-source.deb"; rmdir -- "$apt_tmp"' EXIT
    curl -fsSL --retry 3 "https://github.com/ros-infrastructure/ros-apt-source/releases/download/$apt_tag/ros2-apt-source_${apt_tag}.noble_all.deb" -o "$apt_tmp/ros2-apt-source.deb"
    printf '%s  %s\n' 'f31d84adf5054c7d60ded0e82c0f776a77ea33af53d08f40b9ad7c94cca55296' \
      "$apt_tmp/ros2-apt-source.deb" | sha256sum -c -
    chmod 755 "$apt_tmp"
    install_packages "$apt_tmp/ros2-apt-source.deb"
  fi
  sudo apt-get update
  install_packages "ros-$UAV_ROS_DISTRO-desktop" "ros-$UAV_ROS_DISTRO-ros-gz" ros-dev-tools \
    "ros-$UAV_ROS_DISTRO-fastrtps" "ros-$UAV_ROS_DISTRO-fastcdr" \
    python3-pip python3-venv python3-numpy cmake build-essential bc cppzmq-dev libunwind-dev \
    xvfb xauth libgl1-mesa-dri

  fetch_sources
  export PATH="$HOME/.local/bin:$PATH"
  (
    # PX4's broad pandas requirement otherwise selects NumPy 2, which breaks
    # Noble's SciPy and compiled ROS/Gazebo Python extensions.
    constraints="$(mktemp)"
    trap 'rm -f -- "$constraints"' EXIT
    printf '%s\n' 'numpy==1.26.4' 'pandas==2.2.3' 'pyulog==1.4.0' > "$constraints"
    PIP_CONSTRAINT="$constraints" bash "$px4/Tools/setup/ubuntu.sh" --no-nuttx
  )
  python3 -c 'import numpy, pandas; assert numpy.__version__ == "1.26.4" and pandas.__version__ == "2.2.3"'
  make -C "$px4" px4_sitl_default -j "$jobs"

  (
    set +u
    # shellcheck disable=SC1090
    source "$ros"
    # Jazzy already provides the Fast DDS 2.14 and Fast CDR 2.2 APIs used by this agent.
    # Keep the agent's own spdlog 1.9.2. Noble's fmt 9 rejects the XRCE endpoint formatters.
    cmake -S "$xrce_source" -B "$deps/agent-build" -DCMAKE_BUILD_TYPE=Release \
      -DCMAKE_INSTALL_PREFIX="$deps/xrce" -DCMAKE_PREFIX_PATH="/opt/ros/$UAV_ROS_DISTRO" \
      -DCMAKE_INSTALL_RPATH="/opt/ros/$UAV_ROS_DISTRO/lib" -DUAGENT_USE_SYSTEM_FASTDDS=ON \
      -DUAGENT_USE_SYSTEM_FASTCDR=ON -DUAGENT_USE_SYSTEM_LOGGER=OFF
    cmake --build "$deps/agent-build" --parallel "$jobs"
    cmake --install "$deps/agent-build"
    cd -- "$ros_ws"
    PYTHONNOUSERSITE=1 CMAKE_BUILD_PARALLEL_LEVEL="$jobs" MAKEFLAGS="-j$jobs" \
      colcon build --symlink-install
  )
fi
version_report

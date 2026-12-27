#!/usr/bin/env bash
# Prepare only the dedicated Ubuntu ARM QEMU guest for the local flight study.
set -euo pipefail
usage() {
    printf '%s\n' 'Usage: bash setup/flight-guest/bootstrap.sh check | link | install' \
        'check     Inspect the existing managed guest and its dependencies.' \
        'link      Link an existing setup/bootstrap-ubuntu.sh installation into this guest.' \
        'install   Install the pinned simulator stack and desktop dependencies, then link.' \
        'Run as uav in an Ubuntu 24.04 ARM QEMU desktop. SSH access is configured separately.'
}
die() { printf '%s\n' "$*" >&2; exit 1; }
mode="${1:-help}"
[[ $# -le 1 ]] || { usage >&2; exit 2; }
case "$mode" in
    help|-h|--help) usage; exit 0 ;;
    check|link|install) ;;
    *) usage >&2; exit 2 ;;
esac
[[ "$(uname -m)" == aarch64 && "$HOME" == /home/uav && "$(id -un)" == uav ]] ||
    die 'Use the uav account on the dedicated local ARM QEMU guest.'
grep -qa 'linux,dummy-virt' /sys/firmware/devicetree/base/compatible || die 'Expected the QEMU virt machine.'
# shellcheck disable=SC1091
source /etc/os-release
[[ "${ID:-}" == ubuntu && "${VERSION_ID:-}" == 24.04 ]] || die 'Ubuntu 24.04 is required.'
[[ -z "${VIRTUAL_ENV:-}" && -z "${CONDA_PREFIX:-}" ]] || die 'Use a fresh guest shell.'
setup="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
base="$HOME/uav-nav-runtime"
project="$HOME/uav_project"
deps="${UAV_SIM_DEPS:-$HOME/.local/share/uav-nav-sim}"
[[ "$deps" == /* ]] || deps="$PWD/$deps"
if [[ "$mode" != check ]]; then
    for name in PX4_ROOT PX4_MSGS_SETUP XRCE_AGENT XRCE_LIB_DIR ROS_SETUP UAV_XRCE_SOURCE; do
        [[ -z "${!name:-}" ]] || die "Unset $name and use UAV_SIM_DEPS for the pinned installation."
    done
    [[ ! -L "$base" && ! -L "$project" && ! -L "$base/python" ]] || die 'A project root is a symbolic link. Preserving it.'
    sources=("$deps/PX4-Autopilot" "$deps/ros_ws" "$deps/xrce")
    targets=("$project/src/PX4-Autopilot" "$project/ros2_ws" "$project/install/xrce")
    for i in "${!targets[@]}"; do
        target="${targets[i]}"
        [[ ! -e "$target" && ! -L "$target" ]] || [[ "$target" -ef "${sources[i]}" ]] ||
            die "Existing guest path preserved: $target. Use check for a configured VM."
    done
    if [[ "$mode" == install ]]; then
        bash "$setup/bootstrap-ubuntu.sh" install
        sudo --preserve-env=DEBIAN_FRONTEND,NEEDRESTART_MODE apt-get install -y \
            build-essential pkg-config python3-venv python3-numpy \
            libgz-gui8-dev libgz-rendering8-dev qtbase5-dev-tools qtdeclarative5-dev qtquickcontrols2-5-dev \
            python3-gi python3-gi-cairo python3-cairo gir1.2-gtk-3.0 fonts-dejavu-core \
            xdg-utils xdg-user-dirs desktop-file-utils libglib2.0-bin dbus-user-session \
            libgl1-mesa-dri util-linux procps
        if [[ ! -x "$base/python/bin/python3" ]]; then
            [[ ! -e "$base/python" ]] || die 'Existing Python directory preserved.'
            /usr/bin/python3 -m venv --system-site-packages "$base/python"
        fi
        "$base/python/bin/python3" -m pip install numpy==1.26.4 pyulog==1.4.0 pymavlink
    else
        bash "$setup/bootstrap-ubuntu.sh" check
    fi
    mkdir -p "$base" "$project/src" "$project/install"
    for i in "${!targets[@]}"; do
        target="${targets[i]}"
        [[ "$target" -ef "${sources[i]}" ]] || ln -sT -- "${sources[i]}" "$target"
    done
fi
export PATH="$base/python/bin:$PATH"
export PYTHONDONTWRITEBYTECODE=1
[[ -d "$base" && ! -L "$base" ]] || die 'Missing local guest runtime directory.'
[[ -x "$project/src/PX4-Autopilot/build/px4_sitl_default/bin/px4" ]] || die 'Missing PX4 SITL.'
[[ -x "$project/install/xrce/bin/MicroXRCEAgent" ]] || die 'Missing Micro XRCE-DDS Agent.'
[[ -r "$project/ros2_ws/install/setup.bash" ]] || die 'Missing px4_msgs overlay.'
[[ -r /usr/share/gz/gz-sim8/worlds/multicopter_velocity_control.sdf ]] || die 'Missing Gazebo Harmonic examples.'
for tool in gz g++ moc rcc pkg-config xdg-open xdg-user-dir gio desktop-file-validate flock systemd-run pgrep; do
    command -v "$tool" >/dev/null || die "Missing $tool."
done
pkg-config --print-errors --exists gz-transport13 gz-msgs10 gz-sim8 gz-plugin2
pkg-config --print-errors --exists gz-gui8 gz-rendering8 Qt5Core Qt5Qml Qt5Quick Qt5QuickControls2
python3 -B -c 'from pyulog import ULog; import numpy; from pymavlink import mavutil'
/usr/bin/python3 -B -c 'import cairo,gi,gz.transport13; gi.require_version("Gtk","3.0"); from gi.repository import Gtk'
(
    set +u
    source /opt/ros/jazzy/setup.bash
    source "$project/ros2_ws/install/setup.bash"
    python3 -B -c 'import rclpy,px4_msgs.msg,gz.sim8,gz.math7; from gz.msgs10.contacts_pb2 import Contacts'
)
printf '%s\n' 'Guest dependencies ready. Sign in to the graphical desktop before running the viewer.'

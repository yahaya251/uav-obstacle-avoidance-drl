#!/usr/bin/env bash
# Locked to the managed, local ARM QEMU guest. Does not target other installations.
set -eo pipefail
cd "$(dirname "$0")"
test "$HOME" = /home/uav
grep -qa 'linux,dummy-virt' /sys/firmware/devicetree/base/compatible
test -d "$HOME/uav-nav-runtime"
source /opt/ros/jazzy/setup.bash
source "$HOME/uav_project/ros2_ws/install/setup.bash"
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export GZ_IP=127.0.0.1 GZ_PARTITION="wia_sitl_$$_local" ROS_DOMAIN_ID=76
export ROS_LOG_DIR="$PWD/ros-log" RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/local.xml"
export FASTDDS_DEFAULT_PROFILES_FILE="$PWD/local.xml"
export PX4_UXRCE_DDS_NS="wia_sitl_$$" PX4_UXRCE_DDS_PORT=8891
ulimit -c 0
exec flock -n "$HOME/uav-nav-runtime/wia-sitl.lock" python3 -B -u harness.py

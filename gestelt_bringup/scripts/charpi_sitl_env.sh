#!/bin/bash
# Environment for running PX4 SITL (Gazebo Classic) with the Charpi drone.
#
# Usage (after building PX4 and the catkin workspace):
#   source <ws>/src/gestelt/gestelt_bringup/scripts/charpi_sitl_env.sh [PX4_DIR]
#
# PX4_DIR defaults to <ws>/PX4-Autopilot, where <ws> is the catkin workspace
# that contains this repo at <ws>/src/gestelt.

_CHARPI_SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
_CHARPI_BRINGUP_DIR="$(cd "${_CHARPI_SCRIPT_DIR}/.." && pwd)"
_CHARPI_WS_DIR="$(cd "${_CHARPI_BRINGUP_DIR}/../../.." && pwd)"

PX4_DIR="${1:-${_CHARPI_WS_DIR}/PX4-Autopilot}"
PX4_BUILD_DIR="${PX4_DIR}/build/px4_sitl_default"
PX4_GAZEBO_DIR="${PX4_DIR}/Tools/simulation/gazebo-classic/sitl_gazebo-classic"

if [ ! -d "${PX4_BUILD_DIR}/build_gazebo-classic" ]; then
    echo "[charpi_sitl_env] WARNING: ${PX4_BUILD_DIR}/build_gazebo-classic not found."
    echo "  Build PX4 first:  cd ${PX4_DIR} && DONT_RUN=1 make px4_sitl gazebo-classic"
fi

source /opt/ros/noetic/setup.bash
[ -f /usr/share/gazebo-11/setup.sh ] && source /usr/share/gazebo-11/setup.sh
[ -f "${_CHARPI_WS_DIR}/devel/setup.bash" ] && source "${_CHARPI_WS_DIR}/devel/setup.bash"

# Gazebo plugins built by PX4 (mavlink_interface, motor_model, imu, gps, ...)
export GAZEBO_PLUGIN_PATH="${GAZEBO_PLUGIN_PATH}:${PX4_BUILD_DIR}/build_gazebo-classic"
export LD_LIBRARY_PATH="${LD_LIBRARY_PATH}:${PX4_BUILD_DIR}/build_gazebo-classic"
# Models: gestelt models (raynor/charpi) first, then PX4 models (gps, realsense_camera, ...)
export GAZEBO_MODEL_PATH="${GAZEBO_MODEL_PATH}:${_CHARPI_BRINGUP_DIR}/simulation/models:${PX4_GAZEBO_DIR}/models"
export GAZEBO_RESOURCE_PATH="${GAZEBO_RESOURCE_PATH}:${PX4_GAZEBO_DIR}/worlds"
# Lets roslaunch resolve $(find px4) and $(find mavlink_sitl_gazebo)
export ROS_PACKAGE_PATH="${ROS_PACKAGE_PATH}:${PX4_DIR}:${PX4_GAZEBO_DIR}"

echo "[charpi_sitl_env] Workspace: ${_CHARPI_WS_DIR}"
echo "[charpi_sitl_env] PX4:       ${PX4_DIR}"

unset _CHARPI_SCRIPT_DIR _CHARPI_BRINGUP_DIR _CHARPI_WS_DIR

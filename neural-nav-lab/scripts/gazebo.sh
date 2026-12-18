#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/lyrical/setup.bash
export ROS_LOG_DIR="$PWD/results/ros_logs"
export GZ_PARTITION="${GZ_PARTITION:-echorescue_neural_lab}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-73}"
export LIBGL_ALWAYS_SOFTWARE="${LIBGL_ALWAYS_SOFTWARE:-1}"
export GZ_HOMEDIR="$PWD/results/gz_home"
mkdir -p "$ROS_LOG_DIR" "$GZ_HOMEDIR"
exec gz sim "$@"

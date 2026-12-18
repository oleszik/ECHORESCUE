#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/lyrical/setup.bash
export ROS_LOG_DIR="$PWD/results/ros_logs"
export GZ_PARTITION="${GZ_PARTITION:-echorescue_neural_lab}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-73}"
export PYTHONPATH="$PWD${PYTHONPATH:+:$PYTHONPATH}"
exec /usr/bin/python3 -m echorescue_nav.ros_acoustic "$@"

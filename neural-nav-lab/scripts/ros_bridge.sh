#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/lyrical/setup.bash
export ROS_LOG_DIR="$PWD/results/ros_logs"
export GZ_PARTITION="${GZ_PARTITION:-echorescue_neural_lab}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-73}"
mkdir -p "$ROS_LOG_DIR"
exec ros2 run ros_gz_bridge parameter_bridge \
 '/neural/lidar@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan' \
 '/neural/lidar/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked' \
 '/neural/imu@sensor_msgs/msg/Imu[gz.msgs.IMU' \
 '/neural/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry' \
 '/neural/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist' \
 '/world/neural_lab/model/drone/link/base_link/sensor/contact/contact@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts' \
 '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'

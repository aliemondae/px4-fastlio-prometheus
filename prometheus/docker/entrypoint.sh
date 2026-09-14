#!/usr/bin/env bash
set -euo pipefail
: "${ROS_MASTER_URI:=http://127.0.0.1:11311}"
export ROS_MASTER_URI
source /opt/ros/noetic/setup.bash
exec "$@"

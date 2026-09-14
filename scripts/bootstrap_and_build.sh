#!/usr/bin/env bash
# Run inside prometheus_dev. The source mount is read-only; this script copies
# only the required sibling source trees into persistent /root/prometheus_ws.
set -euo pipefail

source /opt/ros/noetic/setup.bash
workspace_root=/root/prometheus_ws
source_root=/opt/prometheus-source

test -d "$source_root/Modules/common/prometheus_msgs"
test -d "$source_root/Modules/communication/include"
test -d "$source_root/Modules/uav_control"

install -d "$workspace_root/src/Modules"
rsync -a --delete "$source_root/Modules/common/" "$workspace_root/src/Modules/common/"
rsync -a --delete "$source_root/Modules/communication/" "$workspace_root/src/Modules/communication/"
rsync -a --delete "$source_root/Modules/uav_control/" "$workspace_root/src/Modules/uav_control/"

cd "$workspace_root"
# The upstream control package names prometheus_msgs in CMake but does not
# declare it in package.xml, so catkin cannot derive this ordering itself.
# Build the exact upstream message package first, then expose its devel prefix
# to the separately selected control-package build.
catkin_make --only prometheus_msgs
source "$workspace_root/devel/setup.bash"
catkin_make --only prometheus_uav_control

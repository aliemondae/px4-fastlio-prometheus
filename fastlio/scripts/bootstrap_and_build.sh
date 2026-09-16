#!/usr/bin/env bash
# Populate and build a fresh catkin workspace from pinned, non-vendored sources.
set -euo pipefail

readonly DEPLOYMENT_ROOT=/opt/fastlio-deployment
readonly WORKSPACE_ROOT=/root/catkin_ws
readonly SOURCE_ROOT="$WORKSPACE_ROOT/src"
readonly FASTLIO_REVISION=7cc4175de6f8ba2edf34bab02a42195b141027e9
readonly LIVOX_DRIVER_REVISION=87ea65b394e1d75365f404a5bf2db8dce5e1e4b4
readonly LIVOX_SDK_REVISION=7cf759a760ac674b7032c48b46ef8aaadab90383

require_file() {
  [[ -f "$1" ]] || { printf 'Required deployment file is missing: %s\n' "$1" >&2; exit 1; }
}

clone_at_revision() {
  local url=$1
  local directory=$2
  local ref=$3
  if [[ -e "$directory" ]]; then
    printf 'Refusing to overwrite existing source directory: %s\n' "$directory" >&2
    exit 1
  fi
  git clone --filter=blob:none --depth 1 --branch "$ref" --no-checkout "$url" "$directory"
}

checkout_revision() {
  local directory=$1
  local revision=$2
  git -C "$directory" checkout --detach "$revision"
}

require_file "$DEPLOYMENT_ROOT/fastlio/package/CMakeLists.txt"
require_file "$DEPLOYMENT_ROOT/bridge/fastlio_to_mavros.py"
require_file "$DEPLOYMENT_ROOT/config/fastlio_gazebo.yaml"
mkdir -p "$SOURCE_ROOT"

clone_at_revision https://github.com/hku-mars/FAST_LIO.git "$SOURCE_ROOT/FAST_LIO" main
git -C "$SOURCE_ROOT/FAST_LIO" sparse-checkout init --no-cone
git -C "$SOURCE_ROOT/FAST_LIO" sparse-checkout set \
  .gitmodules CMakeLists.txt package.xml config include launch msg src
checkout_revision "$SOURCE_ROOT/FAST_LIO" "$FASTLIO_REVISION"
git -C "$SOURCE_ROOT/FAST_LIO" submodule update --init --recursive
[[ "$(git -C "$SOURCE_ROOT/FAST_LIO" rev-parse HEAD)" == "$FASTLIO_REVISION" ]]

# FAST-LIO declares livox_ros_driver even though the supported Gazebo launch
# consumes PointCloud2. Pin its official v2.0.1 package and build the matching
# Livox SDK v2.3.0 before catkin configuration.
clone_at_revision https://github.com/Livox-SDK/Livox-SDK.git "$SOURCE_ROOT/Livox-SDK" v2.3.0
checkout_revision "$SOURCE_ROOT/Livox-SDK" "$LIVOX_SDK_REVISION"
cmake -S "$SOURCE_ROOT/Livox-SDK" -B "$SOURCE_ROOT/Livox-SDK/build" -DCMAKE_BUILD_TYPE=Release
cmake --build "$SOURCE_ROOT/Livox-SDK/build" --parallel
cmake --install "$SOURCE_ROOT/Livox-SDK/build"
ldconfig

clone_at_revision https://github.com/Livox-SDK/livox_ros_driver.git "$SOURCE_ROOT/livox_ros_driver" v2.0.1
checkout_revision "$SOURCE_ROOT/livox_ros_driver" "$LIVOX_DRIVER_REVISION"
git -C "$SOURCE_ROOT/livox_ros_driver" submodule update --init --recursive

install -d "$SOURCE_ROOT/fastlio_px4_bridge/scripts" \
  "$SOURCE_ROOT/FAST_LIO/config" "$SOURCE_ROOT/FAST_LIO/launch"
install -m 0644 "$DEPLOYMENT_ROOT/fastlio/package/CMakeLists.txt" "$SOURCE_ROOT/fastlio_px4_bridge/CMakeLists.txt"
install -m 0644 "$DEPLOYMENT_ROOT/fastlio/package/package.xml" "$SOURCE_ROOT/fastlio_px4_bridge/package.xml"
install -m 0755 "$DEPLOYMENT_ROOT/bridge/fastlio_to_mavros.py" "$SOURCE_ROOT/fastlio_px4_bridge/scripts/fastlio_to_mavros.py"
install -m 0755 "$DEPLOYMENT_ROOT/gazebo_bridge/gazebo_ros1_receiver.py" "$SOURCE_ROOT/fastlio_px4_bridge/scripts/gazebo_ros1_receiver.py"
install -m 0755 "$DEPLOYMENT_ROOT/scripts/gazebo_fastlio_motion_probe.py" "$SOURCE_ROOT/fastlio_px4_bridge/scripts/gazebo_fastlio_motion_probe.py"
install -m 0755 "$DEPLOYMENT_ROOT/scripts/gazebo_px4_offboard_step.py" "$SOURCE_ROOT/fastlio_px4_bridge/scripts/gazebo_px4_offboard_step.py"
install -m 0755 "$DEPLOYMENT_ROOT/scripts/gazebo_px4_offboard_motion_validation.py" "$SOURCE_ROOT/fastlio_px4_bridge/scripts/gazebo_px4_offboard_motion_validation.py"
install -m 0644 "$DEPLOYMENT_ROOT/config/fastlio_gazebo.yaml" "$SOURCE_ROOT/FAST_LIO/config/fastlio_gazebo.yaml"
install -m 0644 "$DEPLOYMENT_ROOT/launch/mapping_gazebo_fastlio.launch" "$SOURCE_ROOT/FAST_LIO/launch/mapping_gazebo_fastlio.launch"
install -m 0644 "$DEPLOYMENT_ROOT/launch/gazebo_fastlio_sensor_tf.launch" "$SOURCE_ROOT/FAST_LIO/launch/gazebo_fastlio_sensor_tf.launch"

source /opt/ros/noetic/setup.bash
cd "$WORKSPACE_ROOT"
catkin_make

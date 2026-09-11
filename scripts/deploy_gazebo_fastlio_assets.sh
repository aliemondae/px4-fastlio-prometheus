#!/usr/bin/env bash
# Check or explicitly deploy project-owned Gazebo FAST-LIO ROS assets.
# The MARSIM configuration and launch files are deliberately not touched.
set -euo pipefail

usage() {
  cat <<'EOF'
Usage: deploy_gazebo_fastlio_assets.sh --check|--apply [--fastlio-dir PATH] [--bridge-dir PATH]

--check verifies whether the live bind-mounted ROS workspace matches this
repository. --apply makes timestamped backups before copying the new Gazebo
FAST-LIO YAML, launch file, and ROS1 receiver. It never starts ROS nodes.
EOF
}

MODE=""
FASTLIO_DIR="${FASTLIO_DIR:-$HOME/ros1_fastlio_ws/src/FAST_LIO}"
BRIDGE_DIR="${BRIDGE_DIR:-$HOME/ros1_fastlio_ws/src/fastlio_px4_bridge/scripts}"
while (($#)); do
  case "$1" in
    --check|--apply) MODE="${1#--}" ;;
    --fastlio-dir) FASTLIO_DIR="$2"; shift ;;
    --bridge-dir) BRIDGE_DIR="$2"; shift ;;
    -h|--help) usage; exit 0 ;;
    *) echo "unknown option: $1" >&2; usage >&2; exit 2 ;;
  esac
  shift
done
[[ -n "$MODE" ]] || { usage >&2; exit 2; }

REPO_ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
declare -a SOURCES=(
  "$REPO_ROOT/config/fastlio_gazebo.yaml"
  "$REPO_ROOT/launch/mapping_gazebo_fastlio.launch"
  "$REPO_ROOT/gazebo_bridge/gazebo_ros1_receiver.py"
  "$REPO_ROOT/scripts/gazebo_fastlio_motion_probe.py"
)
declare -a TARGETS=(
  "$FASTLIO_DIR/config/fastlio_gazebo.yaml"
  "$FASTLIO_DIR/launch/mapping_gazebo_fastlio.launch"
  "$BRIDGE_DIR/gazebo_ros1_receiver.py"
  "$BRIDGE_DIR/gazebo_fastlio_motion_probe.py"
)

for index in "${!SOURCES[@]}"; do
  source_file=${SOURCES[$index]}
  target_file=${TARGETS[$index]}
  [[ -f "$source_file" ]] || { echo "missing canonical file: $source_file" >&2; exit 1; }
  if [[ "$MODE" == check ]]; then
    if [[ -f "$target_file" ]] && cmp -s "$source_file" "$target_file"; then
      echo "MATCH $target_file"
    else
      echo "DIFF  $target_file"
    fi
    continue
  fi
  mkdir -p "$(dirname "$target_file")"
  if [[ -e "$target_file" ]]; then
    backup="${target_file}.pre-gazebo-fastlio.$(date -u +%Y%m%dT%H%M%SZ)"
    cp -a "$target_file" "$backup"
    echo "BACKUP $backup"
  fi
  install -m 0644 "$source_file" "$target_file"
  echo "DEPLOY $target_file"
done

if [[ "$MODE" == apply ]]; then
  chmod 0755 "$BRIDGE_DIR/gazebo_ros1_receiver.py"
  chmod 0755 "$BRIDGE_DIR/gazebo_fastlio_motion_probe.py"
fi

#!/usr/bin/env bash
# Explicitly deploy project-owned Gazebo FAST-LIO model/world assets to PX4.
# This leaves upstream assets untouched and preserves any prior project assets
# as timestamped backups before replacement.
set -euo pipefail

usage() {
  cat <<'EOF'
Usage: deploy_gazebo_fastlio_world.sh --check|--apply [--px4-dir PATH]

The canonical sources remain gazebo_models/x500_fastlio and
gazebo_worlds/fastlio_test.sdf in this repository. --apply copies only those
assets into PX4's Gazebo resource directories; it does not build PX4, start
Gazebo, or change a PX4 parameter.
EOF
}

MODE=""
PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"
while (($#)); do
  case "$1" in
    --check|--apply) MODE="${1#--}" ;;
    --px4-dir) PX4_DIR="$2"; shift ;;
    -h|--help) usage; exit 0 ;;
    *) echo "unknown option: $1" >&2; usage >&2; exit 2 ;;
  esac
  shift
done
[[ -n "$MODE" ]] || { usage >&2; exit 2; }

REPO_ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
SOURCE="$REPO_ROOT/gazebo_worlds/fastlio_test.sdf"
TARGET="$PX4_DIR/Tools/simulation/gz/worlds/fastlio_test.sdf"
MODEL_SOURCE="$REPO_ROOT/gazebo_models/x500_fastlio"
MODEL_TARGET="$PX4_DIR/Tools/simulation/gz/models/x500_fastlio"
[[ -f "$SOURCE" ]] || { echo "missing canonical world: $SOURCE" >&2; exit 1; }
[[ -f "$MODEL_SOURCE/model.sdf" && -f "$MODEL_SOURCE/model.config" ]] || {
  echo "missing canonical model assets: $MODEL_SOURCE" >&2; exit 1;
}

if [[ "$MODE" == check ]]; then
  status=0
  for pair in "$SOURCE:$TARGET" "$MODEL_SOURCE/model.sdf:$MODEL_TARGET/model.sdf" "$MODEL_SOURCE/model.config:$MODEL_TARGET/model.config"; do
    source_file=${pair%%:*}
    target_file=${pair#*:}
    if [[ -f "$target_file" ]] && cmp -s "$source_file" "$target_file"; then
      echo "MATCH $target_file"
    else
      echo "DIFF  $target_file"
      status=1
    fi
  done
  exit "$status"
fi

mkdir -p "$(dirname "$TARGET")"
if [[ -e "$TARGET" ]]; then
  BACKUP="${TARGET}.pre-gazebo-fastlio.$(date -u +%Y%m%dT%H%M%SZ)"
  cp -a "$TARGET" "$BACKUP"
  echo "BACKUP $BACKUP"
fi
install -m 0644 "$SOURCE" "$TARGET"
echo "DEPLOY $TARGET"
if [[ -e "$MODEL_TARGET" ]]; then
  BACKUP="${MODEL_TARGET}.pre-gazebo-fastlio.$(date -u +%Y%m%dT%H%M%SZ)"
  mv "$MODEL_TARGET" "$BACKUP"
  echo "BACKUP $BACKUP"
fi
mkdir -p "$MODEL_TARGET"
install -m 0644 "$MODEL_SOURCE/model.sdf" "$MODEL_TARGET/model.sdf"
install -m 0644 "$MODEL_SOURCE/model.config" "$MODEL_TARGET/model.config"
echo "DEPLOY $MODEL_TARGET"

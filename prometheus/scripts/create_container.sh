#!/usr/bin/env bash
# Creates (but never replaces) the idle build container. No ROS node is started.
set -euo pipefail

container_name=prometheus_dev
image_tag=prometheus-mission-control-noetic:5dcd8cfa
script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
deployment_root=$(cd -- "$script_dir/.." && pwd)
: "${PROMETHEUS_SOURCE_ROOT:?set PROMETHEUS_SOURCE_ROOT to the pinned upstream Prometheus checkout}"
source_root=$PROMETHEUS_SOURCE_ROOT

test -d "$source_root"

if docker container inspect "$container_name" >/dev/null 2>&1; then
  printf '%s already exists; refusing to replace it.\n' "$container_name" >&2
  exit 1
fi

mkdir -p "$deployment_root/workspace"
docker run -d --name "$container_name" --network=host \
  --env ROS_MASTER_URI=http://127.0.0.1:11311 \
  --mount "type=bind,src=$source_root,dst=/opt/prometheus-source,readonly" \
  --mount "type=bind,src=$deployment_root/workspace,dst=/root/prometheus_ws" \
  --mount "type=bind,src=$deployment_root,dst=/opt/prometheus-deployment,readonly" \
  "$image_tag"

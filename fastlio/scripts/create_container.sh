#!/usr/bin/env bash
# Create an idle, host-networked FAST-LIO development container. It starts no
# ROS node and never replaces or removes an existing container.
set -euo pipefail

deployment_root=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
image=${FASTLIO_IMAGE:-fastlio-px4-noetic:local}
container=${FASTLIO_CONTAINER:-fastlio_dev}
workspace=${FASTLIO_WORKSPACE:-"$deployment_root/fastlio/workspace"}

if docker container inspect "$container" >/dev/null 2>&1; then
  printf 'Container already exists: %s\nRefusing to replace it. Set FASTLIO_CONTAINER to a new name.\n' "$container" >&2
  exit 1
fi

mkdir -p "$workspace"
docker run --detach \
  --name "$container" \
  --network host \
  --mount "type=bind,src=$deployment_root,dst=/opt/fastlio-deployment,readonly" \
  --mount "type=bind,src=$workspace,dst=/root/catkin_ws" \
  "$image" sleep infinity

printf 'Created %s with workspace %s\n' "$container" "$workspace"

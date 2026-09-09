#!/usr/bin/env bash
# Compare or deliberately deploy the version-controlled bridge to the catkin
# workspace bind-mounted at /root/catkin_ws by fastlio_dev.
set -euo pipefail

repo_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
source_file="$repo_dir/bridge/fastlio_to_mavros.py"
target_file="${FASTLIO_WS:-$HOME/ros1_fastlio_ws}/src/fastlio_px4_bridge/scripts/fastlio_to_mavros.py"
container="${FASTLIO_CONTAINER:-fastlio_dev}"
container_target="${FASTLIO_CONTAINER_WS:-/root/catkin_ws}/src/fastlio_px4_bridge/scripts/fastlio_to_mavros.py"

case "${1:---check}" in
  --check)
    cmp -- "$source_file" "$target_file"
    printf 'Bridge matches repository source of truth: %s\n' "$source_file"
    ;;
  --apply)
    if cmp -s -- "$source_file" "$target_file"; then
      printf 'Bridge already matches repository source of truth. No copy made.\n'
      exit 0
    fi
    backup_file="$target_file.pre-deploy.$(date +%Y%m%dT%H%M%S)"
    container_backup="$container_target.pre-deploy.${backup_file##*.pre-deploy.}"
    # The live workspace is typically owned by the container's root user.
    # Use the already-running container so ownership and bind-mount semantics
    # are preserved; do not require a host-wide permission change.
    docker exec "$container" cp --preserve=mode,timestamps -- "$container_target" "$container_backup"
    docker cp "$source_file" "$container:$container_target"
    docker exec "$container" chmod 0755 "$container_target"
    printf 'Deployed bridge; preserved previous file at %s\n' "$backup_file"
    ;;
  *)
    printf 'Usage: %s [--check|--apply]\n' "$0" >&2
    exit 2
    ;;
esac

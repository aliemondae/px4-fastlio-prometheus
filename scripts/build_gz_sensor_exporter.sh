#!/usr/bin/env bash
# Build the host-side Gazebo Harmonic Transport 13 exporter without touching PX4.
set -euo pipefail

REPO_ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
SOURCE="$REPO_ROOT/gazebo_bridge/gz_sensor_exporter.cpp"
OUTPUT_DIR="$REPO_ROOT/build/gazebo_bridge"
OUTPUT="$OUTPUT_DIR/gz_sensor_exporter"

mkdir -p "$OUTPUT_DIR"
# pkg-config deliberately emits separate compiler/linker arguments here.
# shellcheck disable=SC2046
g++ -std=c++17 -O2 -Wall -Wextra -Wpedantic "$SOURCE" \
  $(pkg-config --cflags --libs gz-transport13 gz-msgs10) \
  -o "$OUTPUT"
printf 'Built %s\n' "$OUTPUT"

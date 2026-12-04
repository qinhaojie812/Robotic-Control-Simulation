#!/usr/bin/env bash
set -Eeuo pipefail

if [[ $# -ne 1 ]]; then
  printf 'Usage: %s BAG_DIRECTORY\n' "$0" >&2
  exit 2
fi
# The bag already contains the original Gazebo /clock stream.
exec ros2 bag play "$1"

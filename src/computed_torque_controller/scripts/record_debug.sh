#!/usr/bin/env bash
set -Eeuo pipefail

output_directory="${1:-ctc_bags/ctc_$(date +%Y%m%d_%H%M%S)}"
mkdir -p -- "$(dirname -- "${output_directory}")"
exec ros2 bag record \
  --output "${output_directory}" \
  --storage mcap \
  --use-sim-time \
  --topics \
  /computed_torque_controller/debug \
  /joint_states \
  /clock \
  /tf \
  /tf_static

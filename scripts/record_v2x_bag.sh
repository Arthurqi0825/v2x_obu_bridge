#!/usr/bin/env bash
set -euo pipefail

output_dir="${1:-${V2X_LOG_DIR:-${PWD}/v2x_logs/bags}}"
split_duration="${2:-5m}"
mkdir -p "$output_dir"

host_name="$(hostname)"
started="$(date +%Y%m%d_%H%M%S)"
output_prefix="${output_dir}/v2x_${host_name}_${started}"

echo "Recording V2X/GNSS/time-sync topics to ${output_prefix}_*.bag"
exec rosbag record \
  --split \
  --duration="$split_duration" \
  -O "$output_prefix" \
  /rosout \
  /rosout_agg \
  /rtcm \
  /ublox_driver/ephem \
  /ublox_driver/glo_ephem \
  /ublox_driver/gnssephemarray \
  /ublox_driver/iono_params \
  /ublox_driver/range_meas \
  /ublox_driver/receiver_lla \
  /ublox_driver/receiver_pvt \
  /ublox_driver/time_pulse_info \
  /v2x/identity_status \
  /v2x/latency \
  /v2x/time_sync_status \
  /v2x/remote/ublox_driver/ephem \
  /v2x/remote/ublox_driver/glo_ephem \
  /v2x/remote/ublox_driver/iono_params \
  /v2x/remote/ublox_driver/time_pulse_info \
  /v2x/rx/gnss_raw \
  /v2x/rx/position \
  /v2x/rx/raw \
  /v2x/rx/serialized_ros \
  /v2x/tx/gnss_raw \
  /v2x/tx/position \
  /v2x/tx/raw \
  /v2x/tx/serialized_ros

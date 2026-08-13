#!/usr/bin/env bash
set -euo pipefail

usage() {
  echo "usage: $0 BAG MODE OUTPUT_DIR [PLAYBACK_DURATION_S]" >&2
  echo "MODE: v2_lidar_only | v2_fixed_fusion | v2_infinite_wheel" >&2
  exit 2
}

[[ $# -ge 3 && $# -le 4 ]] || usage
BAG=$1
MODE=$2
OUTPUT_DIR=$3
DURATION=${4:-}
ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
SPLIT="$ROOT/filter_dev/docs/final_pipeline/DATASET_SPLIT.json"

PYTHONPATH="$ROOT${PYTHONPATH:+:$PYTHONPATH}" python3 -m tuning.dataset_guard "$BAG" --split "$SPLIT"
[[ -f "$BAG/metadata.yaml" ]] || { echo "bag metadata not found: $BAG" >&2; exit 1; }
[[ -f "$SPLIT" ]] || { echo "dataset split manifest not found: $SPLIT" >&2; exit 1; }
[[ ! -e "$OUTPUT_DIR" ]] || { echo "refusing to overwrite existing immutable result root: $OUTPUT_DIR" >&2; exit 1; }

set +u
source /opt/ros/jazzy/setup.bash
if [[ -n "${V2_INSTALL_PREFIX:-}" && -f "${V2_INSTALL_PREFIX}/setup.bash" ]]; then
  source "${V2_INSTALL_PREFIX}/setup.bash"
elif [[ -n "${V2_INSTALL_PREFIX:-}" && -f "${V2_INSTALL_PREFIX}/share/adaptive_odom_filter/local_setup.bash" ]]; then
  source "${V2_INSTALL_PREFIX}/share/adaptive_odom_filter/local_setup.bash"
elif [[ -f "$ROOT/install/setup.bash" ]]; then
  source "$ROOT/install/setup.bash"
fi
set -u

mkdir -p "$OUTPUT_DIR"
CONFIG="$ROOT/config/final_indoor_filter_v2_development.yaml"
USE_WHEEL=true
USE_IMU=true
USE_LIDAR=true
SOURCE_ANCHORED=false
case "$MODE" in
  v2_lidar_only|v2_source_anchor) USE_WHEEL=false; USE_IMU=false; USE_LIDAR=true; SOURCE_ANCHORED=true ;;
  v2_lidar_statistical|v2_no_wheel) USE_WHEEL=false; USE_IMU=false; USE_LIDAR=true; SOURCE_ANCHORED=false ;;
  v2_fixed_fusion) USE_WHEEL=true; USE_IMU=false; USE_LIDAR=true ;;
  v2_infinite_wheel) USE_WHEEL=true; USE_IMU=false; USE_LIDAR=true ;;
esac

CONFIG_FILE_HASH=$(sha256sum "$CONFIG" | awk '{print $1}')
BUILD_BINARY="${V2_INSTALL_PREFIX:-$ROOT/install}/lib/adaptive_odom_filter/adaptive_odom_filter_node"
[[ -x "$BUILD_BINARY" ]] || BUILD_BINARY="$ROOT/build_prompt3_r2/adaptive_odom_filter_node"
[[ -x "$BUILD_BINARY" ]] || { echo "v2_build_binary_missing: $BUILD_BINARY" >&2; exit 1; }
BUILD_IDENTITY=$(sha256sum "$BUILD_BINARY" | cut -d" " -f1)
LAUNCH_OVERRIDE="replay_final_pipeline.sh:mode=$MODE:playback_rate=${V2_PLAYBACK_RATE:-5}:config_sha256=$CONFIG_FILE_HASH"
DIAGNOSTICS="$OUTPUT_DIR/diagnostics.jsonl"
LAUNCH_LOG="$OUTPUT_DIR/launch.log"
BAG_LOG="$OUTPUT_DIR/bag.log"

cleanup() {
  if [[ -n "${LAUNCH_PID:-}" ]] && kill -0 "$LAUNCH_PID" 2>/dev/null; then
    kill -TERM -- -"$LAUNCH_PID" 2>/dev/null || kill -TERM "$LAUNCH_PID" 2>/dev/null || true
    wait "$LAUNCH_PID" 2>/dev/null || true
  fi
}
trap cleanup EXIT INT TERM

setsid ros2 launch adaptive_odom_filter final_replay.launch.py \
  mode:="$MODE" config_path:="$CONFIG" \
  use_wheel:="$USE_WHEEL" use_imu:="$USE_IMU" use_lidar:="$USE_LIDAR" \
  source_anchored_mode:="$SOURCE_ANCHORED" source_anchor_on_conflict:=true \
  diagnostics_path:="$DIAGNOSTICS" build_identity:="$BUILD_IDENTITY" launch_override:="$LAUNCH_OVERRIDE" \
  >"$LAUNCH_LOG" 2>&1 &
LAUNCH_PID=$!

sleep 2
wait_for_service() {
  local service_name=$1
  for _ in $(seq 1 50); do
    if ros2 service list 2>/dev/null | grep -qx "$service_name"; then return 0; fi
    sleep 0.2
  done
  return 1
}
wait_for_service /adaptive_odom_filter/finish_stream || { echo "filter_finish_service_missing_before_play" >&2; exit 1; }
if [[ "$USE_WHEEL" == true ]]; then
  sleep 3
  wait_for_service /corrected_wheel_odometry/finish_stream || { echo "wheel_finish_service_missing_before_play" >&2; exit 1; }
fi
PLAYBACK_RATE="${V2_PLAYBACK_RATE:-5}"
PLAY_ARGS=("$BAG" --clock --rate "$PLAYBACK_RATE" --exclude-topics /odom)
[[ -n "$DURATION" ]] && PLAY_ARGS+=(--playback-duration "$DURATION")
ros2 bag play "${PLAY_ARGS[@]}" >"$BAG_LOG" 2>&1

wait_for_service() {
  local service_name=$1
  for _ in $(seq 1 50); do
    if ros2 service list 2>/dev/null | grep -qx "$service_name"; then
      return 0
    fi
    sleep 0.2
  done
  return 1
}

if [[ "$USE_WHEEL" == true ]]; then
  sleep 3
  wait_for_service /corrected_wheel_odometry/finish_stream || { echo "wheel_finish_service_missing" >&2; exit 1; }
  ros2 service call /corrected_wheel_odometry/finish_stream std_srvs/srv/Trigger "{}" >"$OUTPUT_DIR/wheel_finish.log" 2>&1
fi
wait_for_service /adaptive_odom_filter/finish_stream || { echo "filter_finish_service_missing" >&2; exit 1; }
ros2 service call /adaptive_odom_filter/finish_stream std_srvs/srv/Trigger "{}" >"$OUTPUT_DIR/filter_finish.log" 2>&1
sleep 1
EFFECTIVE_CONFIG_HASH=$(grep -o 'effective_config_sha256=[0-9a-f]*' "$LAUNCH_LOG" | tail -n 1 | cut -d= -f2 || true)
[[ -n "$EFFECTIVE_CONFIG_HASH" ]] || { echo "effective_config_hash_missing" >&2; exit 1; }

echo "replay_complete=true"
echo "mode=$MODE"
echo "filter_version=v2_planar_direct_pose"
echo "bag=$BAG"
echo "source_hash=$(sha256sum "$ROOT/src/ekf_adaptive_tools.cpp" | awk '{print $1}')"
echo "config_file_hash=$CONFIG_FILE_HASH"
echo "effective_config_hash=$EFFECTIVE_CONFIG_HASH"
echo "recorded_odom_suppressed=true"
echo "corrected_wheel_topic=/corrected_wheel/odom"
echo "filter_output=/filter_odom"
echo "diagnostics=$DIAGNOSTICS"

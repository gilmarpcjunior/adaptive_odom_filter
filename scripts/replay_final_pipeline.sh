#!/usr/bin/env bash
set -euo pipefail

usage() {
  echo "usage: $0 BAG MODE OUTPUT_DIR [PLAYBACK_DURATION_S]" >&2
  echo "MODE: lidar_only | corrected_wheel_only | fixed_fusion | adaptive_fusion" >&2
  exit 2
}

[[ $# -ge 3 && $# -le 4 ]] || usage
BAG=$1
MODE=$2
OUTPUT_DIR=$3
DURATION=${4:-}
ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
SPLIT="$ROOT/filter_dev/docs/final_pipeline/DATASET_SPLIT.json"

[[ -f "$BAG/metadata.yaml" ]] || { echo "bag metadata not found: $BAG" >&2; exit 1; }
[[ -f "$SPLIT" ]] || { echo "dataset split manifest not found: $SPLIT" >&2; exit 1; }
python3 - "$BAG" "$MODE" "$SPLIT" <<'PY'
import json, pathlib, sys
bag = pathlib.Path(sys.argv[1]).resolve()
mode = sys.argv[2]
split = json.loads(pathlib.Path(sys.argv[3]).read_text())
allowed = {entry["absolute_path"] for group in split["groups"].values() for entry in group}
if str(bag) not in allowed:
    raise SystemExit(f"bag is not in DATASET_SPLIT.json: {bag}")
if mode not in {"lidar_only", "corrected_wheel_only", "fixed_fusion", "adaptive_fusion"}:
    raise SystemExit(f"unsupported mode: {mode}")
PY

set +u
source /opt/ros/jazzy/setup.bash
[[ -f "$ROOT/install/setup.bash" ]] && source "$ROOT/install/setup.bash"
set -u

mkdir -p "$OUTPUT_DIR"
CONFIG="$ROOT/config/adaptive_odom_filter_espeleo_stage1_base.yaml"
USE_WHEEL=true
USE_IMU=true
USE_LIDAR=true
case "$MODE" in
  lidar_only) USE_WHEEL=false; USE_IMU=false; USE_LIDAR=true ;;
  corrected_wheel_only) USE_WHEEL=true; USE_IMU=false; USE_LIDAR=false ;;
  fixed_fusion)
    CONFIG="$ROOT/config/lars2026_empirical_fixed.yaml"
    USE_WHEEL=true; USE_IMU=false; USE_LIDAR=true
    ;;
  adaptive_fusion) USE_WHEEL=true; USE_IMU=true; USE_LIDAR=true ;;
esac

CONFIG_HASH=$(sha256sum "$CONFIG" | awk '{print $1}')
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
  diagnostics_path:="$DIAGNOSTICS" diagnostics_configuration_hash:="$CONFIG_HASH" \
  >"$LAUNCH_LOG" 2>&1 &
LAUNCH_PID=$!

sleep 2
PLAY_ARGS=("$BAG" --clock --exclude-topics /odom)
[[ -n "$DURATION" ]] && PLAY_ARGS+=(--playback-duration "$DURATION")
ros2 bag play "${PLAY_ARGS[@]}" >"$BAG_LOG" 2>&1

echo "replay_complete=true"
echo "mode=$MODE"
echo "bag=$BAG"
echo "recorded_odom_suppressed=true"
echo "corrected_wheel_topic=/corrected_wheel/odom"
echo "filter_output=/filter_odom"
echo "diagnostics=$DIAGNOSTICS"

#!/usr/bin/env bash
set -euo pipefail
ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
BAG=/media/diogo/SSD_CORO/bags_espeleo_diogo/100826_lars_gt_rec_01
OUT=${1:-$ROOT/filter_dev/docs/final_pipeline/smoke_gt_rec_01}
mkdir -p "$OUT"
"$ROOT/scripts/replay_final_pipeline.sh" "$BAG" adaptive_fusion "$OUT" 8
python3 - "$OUT/diagnostics.jsonl" <<'PY2'
import json, math, pathlib, sys
p=pathlib.Path(sys.argv[1])
rows=[json.loads(line) for line in p.read_text().splitlines() if line.strip()]
assert rows, 'diagnostics are empty'
def finite(x):
    if isinstance(x,float): return math.isfinite(x)
    if isinstance(x,list): return all(finite(v) for v in x)
    if isinstance(x,dict): return all(finite(v) for v in x.values())
    return True
assert all(finite(row) for row in rows), 'nonfinite diagnostic value'
assert any(row.get('source')=='wheel' and row.get('decision')=='processed' for row in rows)
assert any(row.get('source')=='lidar' and row.get('decision')=='processed' for row in rows)
assert any(row.get('source')=='imu' for row in rows), 'IMU stream was not observed'
print('diagnostics_finite=true')
print('diagnostic_records=%d' % len(rows))
print('wheel_processed=true')
print('lidar_processed=true')
print('imu_stream_observed=true')
PY2

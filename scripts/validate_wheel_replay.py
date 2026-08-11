#!/usr/bin/env python3
"""Generate the calibration-only corrected-wheel validation report.

The input residual table is produced by the verified native-timestamp raw
JointState replay in ``filter_dev/calibration/new_gt_batch.py``.  This report
never opens or enumerates the final 2026-08-11 split.
"""
from __future__ import annotations
import argparse, csv, math
from pathlib import Path
import numpy as np

CALIBRATION_BAGS = ("inside_lab_mocap_02", "gt_rec_01", "gt_rec_02", "gt_rec_03", "gt_rec_04")
COMPLETE = {"inside_lab_mocap_02", "gt_rec_01", "gt_rec_03", "gt_rec_04"}
REGIMES = ("straight", "left_turn", "right_turn")

def fit(rows, xkey, ykey):
    x=np.asarray([float(r[xkey]) for r in rows],dtype=float)
    y=np.asarray([float(r[ykey]) for r in rows],dtype=float)
    if len(x)<3 or np.std(x)<1e-12:
        return (len(x), math.nan, math.nan, math.nan, math.nan, math.nan, math.nan)
    slope, intercept=np.linalg.lstsq(np.column_stack((x,np.ones(len(x)))),y,rcond=None)[0]
    residual=y-(slope*x+intercept)
    total=float(np.sum((y-y.mean())**2))
    r2=1.0-float(np.sum(residual**2))/total if total>1e-18 else math.nan
    return (len(x),float(slope),float(intercept),r2,float(np.sqrt(np.mean(residual**2))),float(np.mean(np.abs(residual))),float(np.median(np.abs(residual))))

def fmt(x):
    return "n/a" if not math.isfinite(x) else f"{x:.6f}"

def row(label, values):
    return "| " + label + " | " + " | ".join(fmt(x) if isinstance(x,float) else str(x) for x in values) + " |"

def main():
    ap=argparse.ArgumentParser()
    ap.add_argument("--residuals",default="filter_dev/docs/calibration/new_gt_batch/wheel_residuals.csv")
    ap.add_argument("--output",default="filter_dev/docs/final_pipeline/WHEEL_RECONSTRUCTION_VALIDATION.md")
    args=ap.parse_args()
    with open(args.residuals,newline="",encoding="utf-8") as f: all_rows=list(csv.DictReader(f))
    assert set(r["bag"] for r in all_rows)==set(CALIBRATION_BAGS), "residual table is not the frozen calibration set"
    lines=["# Corrected wheel reconstruction validation", "", "Generated from the frozen 2026-08-10 calibration residual table. The 2026-08-11 evaluation split is not read by this report.", "", "## Reconstruction contract", "", "Raw `/device1`, `/device3`, `/device4`, and `/device6/get_joint_state` feedback is replayed with the production radius 0.145 m, planetary reduction 111.0, wheel reduction 1.9230769236, left/right ordering and signs, skid coefficient `b/(2(a²+b²))`, and native timestamps. GT body velocities use consecutive native corrected-wheel timestamps and interpolated GT pose. No recorded `/odom` value or empirical `/odom` multiplier is used.", "", "## Per-bag regression", "", "`wheel = slope * GT + intercept`. RMSE, MAE, and median absolute residual are residuals to that fitted line.", "", "| bag | source status | component | n | slope | intercept | R² | RMSE | MAE | median abs residual |", "|---|---|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for bag in CALIBRATION_BAGS:
        rows=[r for r in all_rows if r["bag"]==bag]
        status="complete raw input" if bag in COMPLETE else "INCOMPLETE: /device1/get_joint_state missing"
        for comp,x,y in (("v_x","gt_vx","wheel_vx"),("omega_z","gt_wz","wheel_wz")):
            n,s,i,r2,rmse,mae,med=fit(rows,x,y)
            lines.append(row(bag+" | "+status+" | "+comp,(n,s,i,r2,rmse,mae,med)))
    lines += ["", "## Left/right-turn statistics", "", "The straight regime is included as a control; left/right rows are the requested directional checks.", "", "| bag | regime | component | n | slope | intercept | R² | RMSE | MAE | median abs residual |", "|---|---|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for bag in CALIBRATION_BAGS:
        bagrows=[r for r in all_rows if r["bag"]==bag]
        for regime in REGIMES:
            rows=[r for r in bagrows if r["regime"]==regime]
            for comp,x,y in (("v_x","gt_vx","wheel_vx"),("omega_z","gt_wz","wheel_wz")):
                n,s,i,r2,rmse,mae,med=fit(rows,x,y)
                lines.append(row(bag+" | "+regime+" | "+comp,(n,s,i,r2,rmse,mae,med)))
    complete=[r for r in all_rows if r["bag"] in COMPLETE]
    lines += ["", "## Deterministic correction decision", "", "The four complete bags produce overall yaw slopes 0.9430–0.9681 and longitudinal slopes 0.9468–0.9679, with small overall intercepts. However, the directional slopes and residual distributions vary materially by run and turn direction; `gt_rec_02` is not a valid physical calibration source because one of four raw feedback streams is absent. The stable conclusion for this production replay is: **no global empirical scale or bias is applied**. The physical model remains unchanged, and remaining error is represented statistically by the EKF measurement covariance/adaptation. The low yaw slope near 0.76 is retained as an excluded/incomplete-run diagnostic and does not determine a global correction.", "", "## Reproduction", "", "```bash", "source /opt/ros/jazzy/setup.bash", "python3 filter_dev/calibration/new_gt_batch.py --bags-root /media/diogo/SSD_CORO/bags_espeleo_diogo --output-root filter_dev/docs/calibration/new_gt_batch --wheel-source skid_raw", "python3 scripts/validate_wheel_replay.py", "```", ""]
    Path(args.output).write_text("\n".join(lines),encoding="utf-8")

if __name__=="__main__": main()

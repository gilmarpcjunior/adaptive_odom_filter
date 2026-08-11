# Final replay smoke-test report

Run date: 2026-08-11. No tuning or Optuna was run.

## Input and command

- Calibration bag only: `100826_lars_gt_rec_01`
- Playback limit: 8 seconds
- Mode: `adaptive_fusion`
- Command: `scripts/smoke_test_final_replay.sh filter_dev/docs/final_pipeline/smoke_gt_rec_01`
- Recorded `/odom`: suppressed with `ros2 bag play --exclude-topics /odom`

## Results

- corrected wheel input: finite; 2,180 wheel updates were processed in the production diagnostics, with one stale/duplicate rejection;
- EKF state/covariance: finite for all 3,185 diagnostic records; minimum covariance eigenvalue checks remained positive in the sampled records;
- FAST-LIO2: 12 lidar updates were processed;
- IMU: 984 timestamped IMU events were observed. The existing verified raw-Livox attitude safety gate forced the EKF IMU correction branch off for this bag; this is logged as a verified activation policy, not changed by replay;
- GT interpolation: 49/49 sampled native wheel timestamps interpolated successfully with finite positions;
- duplicate publishers: the clean graph check reported exactly one corrected-wheel publisher and one EKF publisher; recorded `/odom` was excluded;
- diagnostics: `R`, `S`, `K`, `K_r`, `r`, and `P` records were generated, with configuration hash `598767c748f4c750af25d7f99f8b69da67d2ae9fd3f701ae97372e695cd834a5`;
- configuration: the adaptive development YAML was used and its hash was passed to the node.

The smoke test did not modify any parameters and did not read any 2026-08-11 evaluation bag.

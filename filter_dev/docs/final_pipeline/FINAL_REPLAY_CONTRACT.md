# Final replay contract

Status: production replay interface frozen on 2026-08-11. This contract is the single entry point for the next calibration/optimization agent.

## Data path

```text
ros2 bag (GT, FAST-LIO2 /Odometry, IMU, raw motor feedback)
  ├── /espeleo/Odom                         GT only; never an estimator input
  ├── /Odometry                             FAST-LIO2 input
  ├── /livox/imu                            independent IMU input
  ├── /device{1,3,4,6}/get_joint_state      raw wheel input
  │       └── corrected_wheel_odometry.py
  │             └── /corrected_wheel/odom   corrected wheel measurement + baseline
  │                   └── adaptive_odom_filter_node
  │                         └── /filter_odom
  └── recorded /odom                         excluded before playback
```

The recorded `/odom` is the known differential-drive-yaw stream and is never subscribed to by the corrected replay node or the EKF. `replay_final_pipeline.sh` always passes `--exclude-topics /odom` to `ros2 bag play`. This prevents a competing recorded publisher. If a downstream component must consume `/odom`, set the corrected-wheel output remap in the launch invocation to `/odom`; the corrected node is then the sole `/odom` publisher.

## Physical wheel model

The corrected node uses the production values and signs:

- radius `r = 0.145 m`;
- planetary reduction `111.0` and wheel reduction `1.9230769236`;
- left channels `/device4` and `/device6`; right channels `/device1` and `/device3`;
- the right motor sign is reversed;
- the smallest-magnitude current wheel on each side is selected, matching the verified deployed semantics;
- skid yaw coefficient `b / (2(a²+b²))`, with `a = 0.2125 m` and `b = 0.171 m`;
- message header timestamps are used; nonfinite, zero, duplicate, or decreasing timestamps are rejected.

There is no empirical `/odom` correction factor. The standalone corrected-wheel baseline is the pose/twist stream published by the same corrected node, anchored at its first sample. Its twist is body-frame `(v_x, v_y, omega_z) = (v_x, 0, omega_z)`.

## Frame and measurement contract

GT is `/espeleo/Odom` in `map`. FAST-LIO2 `/Odometry` is transformed/declared consistently with the frozen global frame contract before it reaches the EKF. The filter publishes the global pose frame `chassis_init` and body child frame `ekf_odom_frame`; the established contract treats `map`, `chassis_init`, and FAST-LIO2's global pose reference as the same planar global origin for these bags. Wheel and LiDAR twist measurements remain body-frame quantities. A twist is never transformed to map and rotated again during prediction. Covariance follows the same source convention.

This replay does not reopen the already verified EKF ordering, stale/duplicate policy, atomic snapshots, elapsed-time process covariance, or FAST-LIO2 covariance publication ordering.

## Modes

| mode | wheel | IMU | FAST-LIO2 | config |
|---|---:|---:|---:|---|
| `lidar_only` | off | off | on | supplied config, activation overridden |
| `corrected_wheel_only` | corrected on | off | off | supplied config, activation overridden |
| `fixed_fusion` | corrected on | off | on | `config/lars2026_empirical_fixed.yaml` |
| `adaptive_fusion` | corrected on | on | on | `config/adaptive_odom_filter_espeleo_stage1_base.yaml` |

The fixed/adaptive config files are explicit inputs to replay; this task does not tune either one. The adaptive mode is the pre-optimization development configuration, not a claim of final optimized parameters.

## Authoritative commands

Build once after checkout:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select adaptive_odom_filter --symlink-install
source install/setup.bash
```

Run a bag with one authoritative interface:

```bash
scripts/replay_final_pipeline.sh \
  /media/diogo/SSD_CORO/bags_espeleo_diogo/100826_lars_gt_rec_01 \
  adaptive_fusion \
  filter_dev/docs/final_pipeline/runs/gt_rec_01_adaptive
```

Replace `adaptive_fusion` with any mode in the table. An optional fourth argument limits playback duration in seconds and is used by the smoke test. Every run writes `launch.log`, `bag.log`, and `diagnostics.jsonl`; cleanup is deterministic on exit.

## Publication ownership

One corrected-wheel node owns `/corrected_wheel/odom` and one EKF node owns `/filter_odom`. The bag owns neither output. The recorded `/odom` topic is suppressed. No `ros2 topic relay`, duplicate filter launch, or second odometry publisher is part of this contract.

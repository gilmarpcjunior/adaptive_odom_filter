# Final inside-lab comparison: selected v2 Filter Odom condition

## Result

Both authorized inside-lab bags were replayed once at canonical 1x playback with the frozen selected v2 condition. The final comparison uses mocap Ground Truth and one common fixed-grid support per sequence. The selected Filter Odom condition is suitable for the final comparison, but these results do not prove it superior to LiDAR Odom.

## Method

Wheel Odom was regenerated from the four raw joint-state topics using the fixed-grid wheel reconstruction contract. LiDAR Odom is the recorded `/Odometry` stream. Filter Odom is the regenerated `/filter_odom` stream from the frozen v2 condition. Recorded `/odom` and other recorded estimator outputs were suppressed. The association table is the intersection of Ground Truth, LiDAR Odom, Wheel Odom, and Filter Odom on a 20 Hz grid. A single initial SE(2) alignment was determined from the first valid pose and shared by all three estimators; no scale, whole-trajectory fit, or estimator-specific alignment was used. RPE intervals were 1 s and 5 s in time, and 1 m and 5 m in distance.

## Accuracy findings

| Sequence | Common support | Filter position RMSE | LiDAR position RMSE | Filter yaw RMSE | LiDAR yaw RMSE | Filter vs LiDAR |
|---|---:|---:|---:|---:|---:|---|
| 1 | 3,822 | 0.04175 m | 0.04093 m | 0.02603 rad | 0.00496 rad | position +2.0%; yaw +424.8% |
| 2 | 3,854 | 0.04610 m | 0.04536 m | 0.02207 rad | 0.00646 rad | position +1.6%; yaw +241.9% |

The positional Filter/LiDAR values are practical near-ties under the declared 5% ranking rule. LiDAR Odom is better on yaw RMSE, yaw median, yaw p95, yaw p99, maximum, final wrapped error, and the reported yaw RPE measures in both sequences. Filter Odom is therefore a comparable positional condition in these two sequences but degrades relative to LiDAR Odom in yaw accuracy. Wheel Odom has substantially larger absolute position error and is the weakest of the three on trajectory position accuracy. The full mean, median, p95, p99, maximum, final-error, duration, path-length, and all fixed-interval RPE values are in the per-sequence and aggregate JSON/CSV files.

## Filter diagnostics

The native 5x5 posterior covariance in the diagnostic trace was finite and PSD for 5,615/5,615 state results in Sequence 1 and 4,945/4,945 in Sequence 2. Covariance-trace summaries were: Sequence 1 mean 0.0121504, median 0.00243782, p95 0.00824603, maximum 2.00000046; Sequence 2 mean 0.00802898, median 0.00236572, p95 0.00609864, maximum 2.00000048. Terminal accounting completed without publish, non-finite, stale, duplicate, merger, or writer failures. Update acceptance/rejection counts were 5,339/191 in Sequence 1 and 4,710/192 in Sequence 2; recovered counts were 1,568 and 1,578. The ROS output covariance fields were zero-filled, so the native diagnostic covariance—not those message fields—was used for the covariance/PSD assessment.

## Reproducibility and provenance

The frozen configuration and metadata hashes were verified before execution. The active v2 implementation was built into the isolated build/install directories under this result root; the installed node and core archive hashes are recorded in `provenance/binary_hashes.sha256`. All six isolated CTest checks passed. Bag metadata and MCAP hashes are in `provenance/bag_hashes.sha256`. The raw Wheel Odom timestamp/topic/frame contract is recorded in each per-sequence `provenance.json`; it uses the four joint-state topics and the generated corrected-wheel stream, not recorded `/odom`.

The existing MATLAB project tree was resolved to `/home/diogo/CORO/adaptive_odom_filter_analysis/Matlab` because the requested `/home/diogo/CORO/adaptive_filter_analysis/Matlab` path was absent. The existing loaders, metrics helpers, plotting functions, style helper, and established blue histogram/red CDF styling were reused. The exact MATLAB commands and run log are in `provenance/matlab_command.txt`, `provenance/analysis_commands.txt`, and `provenance/matlab_run.log`; MATLAB produced PDF and PNG figures for both sequences.

## Limitations and infrastructure notes

The table source is complete. No LaTeX engine (`pdflatex`, `xelatex`, `lualatex`, `tectonic`, or `latex`) was available in the execution environment, so a rendered table PDF could not be produced; this is recorded as an infrastructure limitation rather than substituted with a different table design. The first MATLAB invocation omitted the output analysis directory from the MATLAB path and failed before plotting; the corrected invocation succeeded and is the authoritative run. A bag-1 recorder process required termination after the successful finish handshakes to flush its output; the captured output, terminal diagnostics, and replay status were valid.

## Appendix: technical provenance

- Selected condition: frozen v2 candidate, Optuna trial 152, completed development-study selection; not retuned or selected from either reserved bag.
- Frozen input snapshots and expected hashes: `provenance/final_indoor_filter_v2_frozen.yaml`, `provenance/final_indoor_filter_v2_frozen.metadata.json`, `provenance/frozen_input_hashes.sha256`.
- Per-sequence replay contracts, launch logs, finish handshakes, diagnostics, and output-bag metadata are under `runs/reserved/`.
- Per-sequence standardized residuals and common-support association tables are under `analysis/reserved/`; aggregate metrics are under `analysis/aggregate/`.
- The artifact manifest hashes every final artifact except the manifest file itself, as stated in the manifest header.

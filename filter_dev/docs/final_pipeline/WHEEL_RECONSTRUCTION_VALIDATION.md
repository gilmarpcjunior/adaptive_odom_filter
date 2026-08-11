# Corrected wheel reconstruction validation

Generated from the frozen 2026-08-10 calibration residual table. The 2026-08-11 evaluation split is not read by this report.

## Reconstruction contract

Raw `/device1`, `/device3`, `/device4`, and `/device6/get_joint_state` feedback is replayed with the production radius 0.145 m, planetary reduction 111.0, wheel reduction 1.9230769236, left/right ordering and signs, skid coefficient `b/(2(a²+b²))`, and native timestamps. GT body velocities use consecutive native corrected-wheel timestamps and interpolated GT pose. No recorded `/odom` value or empirical `/odom` multiplier is used.

## Per-bag regression

`wheel = slope * GT + intercept`. RMSE, MAE, and median absolute residual are residuals to that fitted line.

| bag | source status | component | n | slope | intercept | R² | RMSE | MAE | median abs residual |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| inside_lab_mocap_02 | complete raw input | v_x | 12856 | 0.959844 | 0.001726 | 0.980542 | 0.020256 | 0.011957 | 0.006869 |
| inside_lab_mocap_02 | complete raw input | omega_z | 12856 | 0.957273 | -0.000179 | 0.961682 | 0.055128 | 0.029503 | 0.015006 |
| gt_rec_01 | complete raw input | v_x | 6735 | 0.946774 | 0.002467 | 0.982938 | 0.020964 | 0.012018 | 0.005742 |
| gt_rec_01 | complete raw input | omega_z | 6735 | 0.968147 | -0.001802 | 0.967185 | 0.048722 | 0.024813 | 0.011773 |
| gt_rec_02 | INCOMPLETE: /device1/get_joint_state missing | v_x | 5644 | 0.508620 | -0.000374 | 0.938475 | 0.026215 | 0.015013 | 0.000926 |
| gt_rec_02 | INCOMPLETE: /device1/get_joint_state missing | omega_z | 5644 | 0.766787 | -0.048849 | 0.178340 | 0.220194 | 0.132134 | 0.049689 |
| gt_rec_03 | complete raw input | v_x | 10020 | 0.967916 | 0.001747 | 0.990380 | 0.019819 | 0.011600 | 0.006720 |
| gt_rec_03 | complete raw input | omega_z | 10020 | 0.959929 | -0.000771 | 0.973940 | 0.043703 | 0.025530 | 0.015138 |
| gt_rec_04 | complete raw input | v_x | 7155 | 0.954609 | -0.000017 | 0.971925 | 0.036407 | 0.022664 | 0.011628 |
| gt_rec_04 | complete raw input | omega_z | 7155 | 0.943036 | -0.003516 | 0.937350 | 0.076920 | 0.039762 | 0.020169 |

## Left/right-turn statistics

The straight regime is included as a control; left/right rows are the requested directional checks.

| bag | regime | component | n | slope | intercept | R² | RMSE | MAE | median abs residual |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| inside_lab_mocap_02 | straight | v_x | 3883 | 0.963312 | 0.001359 | 0.993218 | 0.012597 | 0.005892 | 0.002169 |
| inside_lab_mocap_02 | straight | omega_z | 3883 | 0.430945 | 0.000105 | 0.039728 | 0.033292 | 0.009567 | 0.002882 |
| inside_lab_mocap_02 | left_turn | v_x | 4898 | 0.953871 | 0.006319 | 0.975394 | 0.021654 | 0.013646 | 0.008288 |
| inside_lab_mocap_02 | left_turn | omega_z | 4898 | 0.866844 | 0.032077 | 0.708202 | 0.062958 | 0.038193 | 0.020746 |
| inside_lab_mocap_02 | right_turn | v_x | 4075 | 0.965634 | -0.003645 | 0.969090 | 0.023391 | 0.013578 | 0.007647 |
| inside_lab_mocap_02 | right_turn | omega_z | 4075 | 0.943307 | -0.007157 | 0.753129 | 0.059684 | 0.034159 | 0.018624 |
| gt_rec_01 | straight | v_x | 2645 | 0.956965 | 0.000817 | 0.985036 | 0.014073 | 0.005256 | 0.001272 |
| gt_rec_01 | straight | omega_z | 2645 | 0.468868 | -0.001105 | 0.033873 | 0.035953 | 0.010102 | 0.002167 |
| gt_rec_01 | left_turn | v_x | 1590 | 0.927913 | 0.014547 | 0.962335 | 0.023728 | 0.015189 | 0.009223 |
| gt_rec_01 | left_turn | omega_z | 1590 | 0.736716 | 0.083195 | 0.571219 | 0.060438 | 0.034089 | 0.015002 |
| gt_rec_01 | right_turn | v_x | 2500 | 0.933246 | 0.002628 | 0.971608 | 0.023761 | 0.014351 | 0.008528 |
| gt_rec_01 | right_turn | omega_z | 2500 | 0.795123 | -0.065661 | 0.677086 | 0.045817 | 0.026230 | 0.013300 |
| gt_rec_02 | straight | v_x | 3999 | 0.484148 | 0.000364 | 0.988463 | 0.011303 | 0.003764 | 0.000509 |
| gt_rec_02 | straight | omega_z | 3999 | 4.468641 | -0.050486 | 0.056914 | 0.234885 | 0.143436 | 0.054095 |
| gt_rec_02 | left_turn | v_x | 806 | 0.516812 | -0.038047 | 0.924401 | 0.020503 | 0.015406 | 0.012049 |
| gt_rec_02 | left_turn | omega_z | 806 | 0.549897 | 0.029304 | 0.102853 | 0.162340 | 0.078483 | 0.024583 |
| gt_rec_02 | right_turn | v_x | 839 | 0.448774 | 0.045030 | 0.871623 | 0.022369 | 0.015024 | 0.009113 |
| gt_rec_02 | right_turn | omega_z | 839 | -0.027827 | -0.221469 | 0.000301 | 0.143473 | 0.073484 | 0.019719 |
| gt_rec_03 | straight | v_x | 4355 | 0.965813 | 0.000432 | 0.995923 | 0.017122 | 0.007764 | 0.003846 |
| gt_rec_03 | straight | omega_z | 4355 | 0.188479 | -0.000998 | 0.019695 | 0.026330 | 0.007544 | 0.002551 |
| gt_rec_03 | left_turn | v_x | 3167 | 0.959327 | 0.007694 | 0.965720 | 0.016913 | 0.010451 | 0.006009 |
| gt_rec_03 | left_turn | omega_z | 3167 | 0.842841 | 0.044858 | 0.741999 | 0.053233 | 0.033694 | 0.017239 |
| gt_rec_03 | right_turn | v_x | 2498 | 1.010190 | -0.004529 | 0.969552 | 0.024452 | 0.014691 | 0.007530 |
| gt_rec_03 | right_turn | omega_z | 2498 | 0.967255 | -0.000924 | 0.852062 | 0.047293 | 0.030276 | 0.019002 |
| gt_rec_04 | straight | v_x | 1163 | 0.960282 | 0.001238 | 0.986493 | 0.023388 | 0.010922 | 0.001828 |
| gt_rec_04 | straight | omega_z | 1163 | 0.949383 | 0.002053 | 0.061626 | 0.059749 | 0.023099 | 0.004776 |
| gt_rec_04 | left_turn | v_x | 2519 | 0.954534 | 0.005381 | 0.970202 | 0.036887 | 0.023903 | 0.012316 |
| gt_rec_04 | left_turn | omega_z | 2519 | 0.445000 | 0.174960 | 0.375543 | 0.066586 | 0.041630 | 0.028651 |
| gt_rec_04 | right_turn | v_x | 3473 | 0.957008 | -0.005229 | 0.966993 | 0.038946 | 0.024315 | 0.011335 |
| gt_rec_04 | right_turn | omega_z | 3473 | 0.595820 | -0.131947 | 0.336905 | 0.065881 | 0.031166 | 0.018771 |

## Deterministic correction decision

The four complete bags produce overall yaw slopes 0.9430–0.9681 and longitudinal slopes 0.9468–0.9679, with small overall intercepts. However, the directional slopes and residual distributions vary materially by run and turn direction; `gt_rec_02` is not a valid physical calibration source because one of four raw feedback streams is absent. The stable conclusion for this production replay is: **no global empirical scale or bias is applied**. The physical model remains unchanged, and remaining error is represented statistically by the EKF measurement covariance/adaptation. The low yaw slope near 0.76 is retained as an excluded/incomplete-run diagnostic and does not determine a global correction.

## Reproduction

```bash
source /opt/ros/jazzy/setup.bash
python3 filter_dev/calibration/new_gt_batch.py --bags-root /media/diogo/SSD_CORO/bags_espeleo_diogo --output-root filter_dev/docs/calibration/new_gt_batch --wheel-source skid_raw
python3 scripts/validate_wheel_replay.py
```

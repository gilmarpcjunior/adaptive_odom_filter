# Frozen v2 snapshot for the LARS 2026 paper

This branch is a **separate git worktree**. It does not replace `ros2-dev`.

- Live evaluation tree (do not checkout away from this while outdoor AMCL is running): `/home/diogo/adaptive_odom_filter` on `ros2-dev`
- This snapshot: `/home/diogo/adaptive_odom_filter_lars_paper` on `final_lars_paper_branch`

## What this branch is

The frozen indoor v2 condition used for the reserved-bag results (Optuna trial 152):

- Config: `config/final_indoor_filter_v2_frozen.yaml`
- Metadata / hashes: `config/final_indoor_filter_v2_frozen.metadata.json`
- Source revision at freeze: `c00ae05`, plus the v2 filter sources needed to replay that condition
- Indoor reserved metrics/figures: `filter_dev/docs/final_results/v2_trial_152_reserved_inside_lab_20260812_r1/`
- Paper snapshot: `paper/` (Overleaf `conference_101719.tex`, bibliography, figures)

## What was left on `ros2-dev`

Build trees, sanitizer installs, Optuna databases, outdoor AMCL runs, and other evaluation clutter stay in `/home/diogo/adaptive_odom_filter`. They were **not** deleted or stashed there, so the outdoor-lab agent can keep writing results.

## How to run the filter from this worktree

```bash
cd /home/diogo/adaptive_odom_filter_lars_paper
# colcon build --packages-select adaptive_odom_filter
# source install/setup.bash
# ros2 launch adaptive_odom_filter final_replay.launch.py \
#   params_file:=$(pwd)/config/final_indoor_filter_v2_frozen.yaml
```

Do not run evaluation jobs from this worktree while the outdoor campaign is using ROS domain IDs and bags on `ros2-dev`.

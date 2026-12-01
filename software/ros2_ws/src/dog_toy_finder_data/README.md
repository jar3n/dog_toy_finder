# Data collection

`dog_toy_finder_data` records a structured dataset during a test run for offline
analysis and vision-pipeline benchmarking.

## Record

```bash
ros2 launch dog_toy_finder_data collect.launch.py \
    output_dir:=/tmp/dog_toy_dataset run_id:=run1 image_every:=5
```

Writes `poses.csv`, `vision.jsonl`, `images/`, and `manifest.json` under
`<output_dir>/<run_id>/`.

## Summarize

```bash
ros2 run dog_toy_finder_data dataset_summary /tmp/dog_toy_dataset/run1
```

## Shared helpers

`dog_toy_finder_data/toy_geometry.py` holds the bearing convention used by
mapping, homing, and the experiment harness. `depth_map.py` defines the compact,
JSON-safe depth-map payload that `vision_node` attaches to `/vision/result` and
the occupancy mapper decodes. Both are pure Python so they can be unit-tested
without ROS, cameras, or models.

## LLM comparison trials

Vision and planning comparisons share one CSV schema and one scoring tool, so
vision-pipeline answers and a planner can be judged with the same fields. Vision
rows contain automated answers first (including a `method` column:
`triangulation` for new vision rows, `open_vocab` in older pilot rows, and `ml`
only for the retired ML path), then `gt_*` ground-truth fields, then metrics
computed by `score`.

Trial data lives in the repository's `data/` folder, next to `hardware/` and
`software/`: `data/vision/captures/`, a fresh
`data/vision/vision_eval_<timestamp>_seed_<seed>/` folder per evaluation, and
`data/planning/<run_id>/`. Inside the ROS 2 container the same paths are under
`/workspace/data`.

### Vision trials (capture-first)

`dog_toy_finder_vision` owns the capture and replay commands; this package owns
the shared CSV schema, scoring, and statistics. Save several fresh rectified
left/right shots per scene with operator-entered ground truth, then replay all
shots offline:

```bash
cd /workspace

ros2 run dog_toy_finder_vision vision_capture \
    --target "red ball" \
    --shots "3" \
    --run-id "capture_run1" \
    --output-dir "/workspace/data/vision/captures" --config "/workspace/software/ros2_ws/src/dog_toy_finder_vision/config/vision_detectors.yaml"

ros2 run dog_toy_finder_vision vision_eval \
    --captures-dir "/workspace/data/vision/captures" \
    --tolerance "0.25" \
    --bearing-tolerance "5.0"
```

The capture command is interactive: it prompts for
`center_offset_m along optical plane (+left)` and `distance_m along optical
axis (normal)`, computes `lateral_bearing_deg`, then suggests a `capture_id`
from the toy name and measurements (for example `red_ball_d1p15_op0p244`).
Press Enter to accept it or type a custom ID. `--capture-id` is not a
command-line flag; non-interactive callers get the same generated ID and must
pass `--depth-m` and `--center-offset-m` explicitly. `--bearing-deg` is still
accepted for older scripts.

With `--shots "3"`, each scene stores `scene.json` plus `shot_01/` through
`shot_03/` under `/workspace/data/vision/captures/capture_run1/<capture_id>/`;
each shot directory contains `left.jpg`, `right.jpg`, and `meta.json`. All shots
of a scene share the same ground truth. `--shots "1"` keeps the older flat
layout with the three files directly in `<capture_id>/`. The `gt_*` columns in
`/workspace/data/vision/vision_eval_<timestamp>_seed_<seed>/vision_eval_all_trials.csv` are copied from each shot's
`meta.json`, including `gt_center_offset_m` and `gt_lateral_bearing_deg`; no
spreadsheet annotation is required. Both pipelines also emit `distance_m`,
`center_offset_m`, and `lateral_bearing_deg` on every live answer. Lateral offset
and bearing are positive to the robot's left (ROS `+y`); no coarse side label is
emitted or accepted.

`vision_eval` writes one scored row per model per object per shot in each
matrix run's CSV, with the columns already filled. One invocation creates a
fresh output folder, runs every detector for `triangulation` and every
detector/depth pair for `stereo-net`, and writes `vision_eval_all_trials.csv`
with all runs' rows for paired statistics in that same folder. Every object in a
scene is scored: the primary toy plus
each `additional_objects` entry, using that object's own ground truth. The
primary object keeps the historic `ask_id` (`<capture_id>_shot_NN`, or
`<capture_id>` for flat captures); additional objects append `__additional_NN`,
so paired statistics compare the same object in the same shot across models
without changing the CSV schema. The `model` column is the detector name for
`triangulation` or the dense depth model name for `stereo-net`. Each summary
manifest records its pipeline, the shared `shuffle_seed`, the randomized
`scene_order`, the `shot_order` within each scene, `shots_per_scene`, and
`objects_per_scene`, so the same shots are replayed in the same order by both
pipelines. `vision_eval` also writes annotated detection JPEGs under
`vision_eval_overlays/` unless `--no-overlays` is passed, so the selected box
and centre can be compared with the saved image.

A live `/vision/ask` path remains available for robot control, but it does not
record comparison trials. Use `vision_capture` and `vision_eval` for measured,
repeatable comparisons.

### Planning trials

`rosa_agent` appends one row per prompt and model, including the reply, the
wall-clock time, and the tools the model called. Its six tools are `forward`,
`reverse`, `turn_left`, `turn_right`, `check_for_toy`, and
`find_farthest_frontier`; `check_for_toy` is information only and reports whether
the toy is visible, with its distance and bearing relative to the robot, without
turning or driving. The model approaches with the motion primitives and checks
again to refresh the relative position; there is no separate path-planning or
approach tool. If no toy is visible, the model can turn in place and check
again, or call `find_farthest_frontier()` to record the farthest safe `/map`
boundary target, drive to it, and then check again. The agent publishes the
chosen coordinate on `/frontier_target` so the live map viewer can display it.
Comparison models are loaded and unloaded one at a time so each gets all the
available VRAM:

```bash
cd /workspace/software/rosa_agent
python3 -m rosa_agent --compare "llama3.2,mistral,qwen2.5" \
    --prompt "Drive forward 1 meter." \
    --output-csv /workspace/data/planning/plan1/planning_trials.csv \
    --run-id plan1 --gt-json gt_planning.json
```

`--gt-json` is optional. A flat object applies to every model; use
`{"default": {...}, "models": {"mistral": {...}}, "prompts": [...]}` to vary
the expectation by model or prompt (see `software/rosa_agent/README.md`).

### Fill and score

Create an empty template when the automated data is collected another way:

```bash
ros2 run dog_toy_finder_data llm_trials template --kind vision \
    --models yolov8s-world --target "red ball" --run-id capture_run1 \
    --output /workspace/data/vision/manual_vision_trials.csv
ros2 run dog_toy_finder_data llm_trials template --kind planning \
    --models llama3.2,mistral --prompt "Drive forward 1 meter." \
    --run-id plan1 \
    --output /workspace/data/planning/plan1/planning_trials.csv
```

Score after entering the ground truth (offline `vision_eval` output is already
scored, but re-scoring is safe after manual annotation):

```bash
ros2 run dog_toy_finder_data llm_trials score "/workspace/data/vision/vision_eval_<timestamp>_seed_<seed>/vision_eval_all_trials.csv"
ros2 run dog_toy_finder_data llm_trials score \
    /workspace/data/planning/plan1/planning_trials.csv --tolerance 0.3
ros2 run dog_toy_finder_data llm_trials aggregate \
    /workspace/data/planning/plan1/planning_trials.csv --json
```

`score` writes `<name>_scored.csv` and prints a per-model summary: latency,
errors, ground-truthed row count, accuracy for each field, distance/bearing
mean absolute error, and a mean score. `aggregate` prints the summary without
writing a file.

After collection and annotation, run statistical analysis:

```bash
ros2 run dog_toy_finder_data llm_trials analyze "/workspace/data/vision/vision_eval_<timestamp>_seed_<seed>/vision_eval_all_trials.csv" \
    --tolerance "0.25" \
    --bearing-tolerance "5.0" \
    --output "/workspace/data/vision/vision_eval_<timestamp>_seed_<seed>/vision_eval_analysis.json"
```

This writes `<name>_analysis.json` with per-model mean/median/std/confidence
intervals and paired model comparisons on matched `ask_id` (the per-shot ID for
`vision_eval`) or `prompt` (planning) values. Comparisons include a paired
t-test, Holm-adjusted p-value, effect size, and win/tie/loss counts. Use
`--confidence 0.99` to change the interval level or `--pair-field run_id,scene`
to override matching.

Vision metrics: `visible_correct`, `lateral_bearing_deg`, `bearing_error_deg`,
`bearing_within_tolerance`, `distance_error_m`, `distance_within_tolerance`,
`obstacle_correct`, `score`, per-process CPU/RAM/GPU columns,
`resource_efficiency`, and `overall_score`. The resource columns are prefixed
`detector_` or `depth_` and include average/peak CPU percent (0–100% of total
logical CPU capacity), resident RAM MB, GPU process memory MB, and GPU-wide
utilization percent. Planning metrics are
`action_mentioned`, `args_mentioned`, and `score` (from `gt_success` when
recorded).

### Scoring rubric

`score` and `analyze` use the same detection-only rubric. Defaults are 0.25 m
distance tolerance and 5° bearing tolerance, overridable with `--tolerance` and
`--bearing-tolerance`. Each applicable check is binary (0 or 1); the row's
`score` is the mean of those checks, rounded to three decimals. Blank or
not-applicable checks are excluded, not counted as failures.

- `visible_correct` is always included once ground truth exists: reported
  `target_visible` must equal `gt_target_visible`.
- If the target is absent, only `visible_correct` applies, plus
  `obstacle_correct` when `gt_obstacle_ahead` is filled. A correct
  non-detection scores 1.0 and a false positive scores 0 for visibility.
  `vision_eval` forces captures labelled `none` into this case and clears their
  distance, offset, and bearing.
- If the target is visible, add `distance_within_tolerance` when both answer
  and truth have distance (`abs(predicted - truth) <= tolerance`),
  `bearing_within_tolerance` when both have lateral bearing
  (`abs(predicted - truth) <= bearing tolerance`), and `obstacle_correct` when
  `gt_obstacle_ahead` is filled.
- `distance_error_m` and `bearing_error_deg` are absolute errors. MAE and RMSE
  exclude rows with blank errors; RMSE is the square root of the mean squared
  error over the same subset.

| Check | When it applies | Pass condition | Contribution |
| --- | --- | --- | --- |
| `visible_correct` | ground truth visibility is present | reported `target_visible` equals `gt_target_visible` | 1 or 0 |
| `distance_within_tolerance` | target visible and both distances present | `abs(predicted - truth) <= 0.25 m` | 1 or 0 |
| `bearing_within_tolerance` | target visible and both bearings present | `abs(predicted - truth) <= 5°` | 1 or 0 |
| `obstacle_correct` | `gt_obstacle_ahead` is filled | reported obstacle equals ground truth | 1 or 0 |

Worked examples (`n/a` means the check is blank and excluded from the mean):

| Case | Visible | Distance | Bearing | Obstacle | Checks used | Detection `score` |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Visible target, every check passes | 1 | 1 | 1 | 1 | 4 | `(1+1+1+1)/4 = 1.000` |
| Visible target, distance outside tolerance | 1 | 0 | 1 | 1 | 4 | `3/4 = 0.750` |
| Visible target, no bearing reported | 1 | 1 | n/a | 1 | 3 | `3/3 = 1.000` |
| Correct non-detection, no obstacle truth | 1 | n/a | n/a | n/a | 1 | `1/1 = 1.000` |
| False positive on a `none` capture | 0 | n/a | n/a | n/a | 1 | `0/1 = 0.000` |
| Correct non-detection with obstacle truth | 1 | n/a | n/a | 1 | 2 | `2/2 = 1.000` |

`vision_eval` also writes per-configuration resource columns and a resource
score. Efficiency is the unweighted mean of the available low-is-better
components: detector CPU average, detector RAM RSS peak, detector GPU
process-memory peak, depth CPU average, depth RAM RSS peak, depth GPU
process-memory peak, and device-wide GPU utilization average. Each component is
min-max normalized across the configurations in the same evaluation (lowest
usage 1.0, highest 0.0, linear between); missing components are skipped, and a
run with none usable has blank efficiency. Then
`overall_score = 0.65 × score + 0.35 × resource_efficiency`, falling back to
`score` when efficiency is blank. The `score` column remains detection-only;
`overall_score` is the resource-aware value.

| Layer | Formula | Range | CSV column |
| --- | --- | --- | --- |
| Detection | mean of applicable binary checks | 0–1 | `score` |
| Resource efficiency | mean of normalized CPU/RAM/GPU components across configs | 0–1 | `resource_efficiency` |
| Overall | `0.65 × score + 0.35 × resource_efficiency` | 0–1 | `overall_score` |

If efficiency is blank, `overall_score` copies `score`; it never penalizes a
run for unavailable resource telemetry.

`analyze` reports descriptive statistics over nonblank numeric values and pairs
vision rows by `run_id` + `ask_id` (planning by `run_id` + `prompt`). Comparisons
keep only matched IDs where both models have the metric, report
`model_a - model_b`, use two-sided paired t-tests with Holm-adjusted p-values
and Cohen's dz, and count strictly positive/equal/negative differences. Its
`score` metric is detection-only, not resource-aware `overall_score`.

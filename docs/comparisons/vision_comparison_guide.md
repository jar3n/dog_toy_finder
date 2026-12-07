# Vision pipeline comparison guide

This guide covers **capture-first** comparison of the two vision pipelines.
Save rectified left/right images with operator-entered ground truth once, then
replay every saved capture offline through the full model matrix in one command:
all detectors for `triangulation` and all detector/depth pairs for `stereo-net`.
Planning model comparison is separate; see the
[planning comparison guide](planning_comparison_guide.md) (not tested).

Live `/vision/ask` requests use the pipeline selected with
`pipeline:=triangulation|stereo-net` on the launch command, the
`VISION_PIPELINE` environment variable, or the top-level `pipeline` key in
`vision_detectors.yaml`. `vision_eval` defaults to the full model matrix; pass
`--pipeline NAME` to evaluate one pipeline's matrix, or repeatable
`--detector` / `--depth-model` flags to restrict it:

- `triangulation`: one host-side open-vocabulary detector (YOLO-World, YOLOE-26,
  or Grounding DINO) runs on both rectified images, matching detections are
  paired, and distance comes from stereo triangulation using `fx` and the stereo
  baseline.
- `stereo-net`: the same detector runs on the left image only and a host dense-stereo
  model (Lite Any Stereo, Fast Foundation Stereo, or RT-IGEV++) supplies depth
  from a disparity map, sampled over the object's mask pixels (YOLOE-26) or a
  small box-centre window (box-only detectors).

One `vision_eval` invocation runs `triangulation` first and `stereo-net` second on
the same captures in the same shuffled order. It writes separate outputs for
each pipeline, so rows stay comparable without a second command.

Vision answers report three numeric measurements: `distance_m` along the
optical axis, `center_offset_m` as the signed lateral distance from the
optical-axis center (positive = robot-left / ROS `+y`), and
`lateral_bearing_deg` in degrees from the optical axis. They satisfy
`center_offset_m = distance_m * tan(lateral_bearing_deg)`. No coarse side label
is emitted or accepted. The same convention is used by live control, mapping,
and the offline evaluator.

| Tool | Purpose |
|---|---|
| `vision_capture` | Runs interactively through as many scenes as needed, saving several fresh rectified stereo shots per scene with operator-entered depth and center offset; computes bearing and exits on `q`. |
| `vision_eval` | Replays every saved shot through both vision pipelines in one command, then writes one scored CSV per pipeline. |
| `llm_trials` CLI | `template`, `score`, `aggregate`, and `analyze` for vision CSVs. |

The capture/eval commands write the automated columns and copy the ground truth
from each capture's `meta.json` into the `gt_*` columns. `score` fills the metric
columns when a CSV is annotated later.

## Where vision trial data lives

Generated data lives under the repository's `data/` folder, next to `hardware/`
and `software/`:

```text
data/
  vision/
    captures/<run_id>/<capture_id>/scene.json       # shot_count and shared ground truth
    captures/<run_id>/<capture_id>/shot_01/left.jpg
    captures/<run_id>/<capture_id>/shot_01/right.jpg
    captures/<run_id>/<capture_id>/shot_01/meta.json
    captures/<run_id>/<capture_id>/shot_02/...       # one directory per shot
    captures/<run_id>/<capture_id>/shot_03/...
    vision_eval_<timestamp>_seed_<seed>/
      vision_eval_triangulation__yolo_world_trials.csv      # one trio per matrix run
      vision_eval_triangulation__yolo_world_results.jsonl
      vision_eval_triangulation__yolo_world_summary.json
      vision_eval_stereo-net__yolo_world__lite_any_stereo_trials.csv
      vision_eval_stereo-net__yolo_world__lite_any_stereo_results.jsonl
      vision_eval_stereo-net__yolo_world__lite_any_stereo_summary.json
      ...                                          # all 12 combinations
      vision_eval_all_trials.csv                 # rows from every run
      vision_eval_all_summary.json               # index of all runs
      vision_eval_analysis.json
      vision_eval_overlays/<run_key>/...         # annotated review images
      vision_eval_plots/                         # plots and report
      labels/<run_key>.csv                       # manual overlay review, one per model
      labels/summary.csv
      labels/summary_by_target.csv
    accuracy.png                                 # manual-accuracy chart from labels/
    weights.json                                 # optional weighted-ranking weights
    ranking.csv                                  # weighted significant-only ranking
```

A scene captured with `--shots 1` keeps the older flat layout with `left.jpg`,
`right.jpg`, and `meta.json` directly in `<capture_id>/`; `vision_eval` discovers
both layouts.

Inside the ROS 2 container the repository is mounted at `/workspace`, so the
commands below use `/workspace/data/...`. On the host the same files appear
under `<repo>/data/...`. The `vision/` folder is tracked, but its generated
contents are ignored by git.

## One-time setup

Inside the ROS 2 container:

```bash
cd /workspace/software/ros2_ws
colcon build --symlink-install
source /opt/ros/humble/setup.bash
source install/setup.bash
```

The `ros2` image ships Pillow for JPEG conversion. Open-vocabulary detection
and dense stereo run on the computer: `./scripts/start_host_vision_services.sh`
starts both background services and creates a host venv with CPU
torch/ultralytics/transformers, preparing all supported detector weights and
depth repositories under `software/host_vision/models/`
(`yolov8s-world.pt`, `yoloe-26s-seg.pt`, `IDEA-Research/grounding-dino-tiny`, and
the three depth checkpoints). The detector listens on `YOLO_SERVICE_URL`
(default `http://localhost:5006`) and the depth service on `STEREO_SERVICE_URL`
(default `http://localhost:5007`). One detector and one depth model run at a
time. The live node selects each backend with `POST /configure` from
`open_vocab.detector` (`yolo_world`, `yoloe_26`, or `grounding_dino`) and
`stereo-net.model` (`lite_any_stereo`, `fast_foundation_stereo`, or `rt_igevpp`)
in the vision YAML; offline `vision_eval` cycles through every backend unless
filtered. The container sends rectified JPEGs to those services. For
`stereo-net`, the depth model name, not the detector name, is recorded in the
`model` column so runs can be compared. Device and checkpoint overrides belong
in the vision YAML (or in the service process environment), not in the start
command. Stop both services with `./scripts/stop_host_vision_services.sh`.

No vision Ollama server is needed. Ollama is only used by the
[planning comparison guide](planning_comparison_guide.md) (not tested); see
[`software/rosa_agent/README.md`](../../software/rosa_agent/README.md) for its
setup.

Confirm the data package is available:

```bash
ros2 run dog_toy_finder_data llm_trials --help
```

## Set the physical measurements and bearing convention

Edit
`/workspace/software/ros2_ws/src/dog_toy_finder_vision/config/vision_detectors.yaml`
(or pass `config_path:=...` on the launch command, or set
`VISION_DETECTOR_CONFIG`). At minimum, set the calibrated `camera.left.fx/fy/cx/cy`,
`camera.right.fx/fy/cx/cy`, `camera.baseline_m`, and the valid
`camera.depth_min_m`/`depth_max_m`. The top-level `pipeline` key selects the
vision pipeline for the live `/vision/ask` node (`stereo-net` by default, with
`grounding_dino` and `fast_foundation_stereo` in the committed YAML);
`open_vocab.detector` selects the host detector backend and `open_vocab.name` is
the fallback model name recorded in results and trial CSVs. The
`stereo-net.model` key selects the host depth backend; `stereo-net.service_url`,
`stereo-net.window_radius_px`, and `stereo-net.max_disparity` tune the
dense-depth path. `vision_node` sends those backends to the already-running
host services with `POST /configure`, so changing the live backend is a YAML
edit rather than a service restart. `vision_eval` uses the same configuration
keys for intrinsics and filtering, but overrides the two backend selections for
each matrix run. The left eye's `fx` and the shared
`baseline_m` drive both triangulation and dense depth, and the left eye's
`cx`/`fx` set the bearing. Because the rectified principal points differ,
both pipelines use `disparity = (u_left - u_right) - (left.cx - right.cx)` before
computing `distance = left.fx * baseline_m / disparity`. Use
[camera_calibration.md](../setup/camera_calibration.md) to measure these
values and the stereo baseline for your rig before starting capture. That
procedure also saves both eyes' `K` matrices and the solved rotation to a
calibration JSON; pass it as `calibration_file:=` (or set
`STEREO_CALIBRATION_FILE`) so the rectified pair uses the real per-eye geometry
instead of the identity-rectification fallback.

`lateral_bearing_deg` is measured from the camera's optical axis in degrees:

```text
bearing = atan((left.cx - u) / left.fx)
```

where `u` is the target's horizontal pixel centre in the rectified left image.
For **YOLOE-26-seg** that is
the mean of the instance-mask pixels (`center_source: "mask_centroid"`); for
**YOLO-World** and **Grounding DINO**, which are box-only models, it is the
detected box centre (`center_source: "box_center"`). Only centroid/box/area
numbers cross HTTP; full masks stay on the computer. The same centre drives
disparity and depth.

Positive bearing means the toy is to the robot's **left** (image column less
than `left.cx`, ROS `+y`), negative means right, and zero means centred. The
pipeline also reports the lateral distance from the optical-axis center:

```text
center_offset_m = distance_m * (left.cx - u) / left.fx
```

These three values are consistent by construction:
`lateral_bearing_deg = atan(center_offset_m / distance_m)`. `center_offset_m`
is signed, positive to the robot's left; there is no coarse side label.

## Capture a vision dataset (step by step)

Capture is offline data collection, not the robot's live vision processing. Use
two shells inside the ROS 2 container: one runs the capture-only stereo
publisher below, the other runs `vision_capture`. Do not use the live robot
vision stack for dataset capture. No host detector or depth service is needed or
started for capture; those are started later for `vision_eval`.

### Step 1 - Use the default settings in both shells

```bash
cd /workspace
source /opt/ros/humble/setup.bash
source /workspace/software/ros2_ws/install/setup.bash
```

The default capture settings used below are:

```text
captures=/workspace/data/vision/captures
config=/workspace/software/ros2_ws/src/dog_toy_finder_vision/config/vision_detectors.yaml
run=capture_run1
target=red ball
```

For a pilot run, add `--pilot` to both `vision_capture` and `vision_eval`. That
uses `/workspace/data/vision/pilot_captures` as the capture root. Every
`vision_eval` invocation creates a new folder under `/workspace/data/vision/`
and puts all of its generated files there; pilot folders are named
`pilot_vision_eval_*`. No generated data is placed in a capture folder. An
explicit `--output-dir`, `--captures-dir`, `--output-csv`, `--results-json`, or
`--summary-json` still wins.

`vision_capture` and `vision_eval` use the YAML at `config` for these defaults.
That must be the same file whose per-eye intrinsics and baseline you checked
above; `vision_capture` copies those values into each `meta.json`.
`stereo_vision.launch.py` reads `camera.width`, `height`, `baseline_m`, and both
eyes' `fx/fy/cx/cy` from that YAML into its launch arguments, so the live
pipeline and the capture metadata share one set of numbers. If the calibration JSON from
[camera_calibration.md](../setup/camera_calibration.md) exists, use the same
`calibration_file` below so the saved JPEGs are rectified with the solved
`K2`/`R` instead of the identity-rectification fallback.

### Step 2 - Start a capture-only stereo pipeline (first shell)

```bash
ros2 launch dog_toy_finder_vision stereo_vision.launch.py \
    left_url:="http://esp32cam-left.local/capture" \
    right_url:="http://esp32cam-right.local/capture" \
    rate:="2.0" \
    width:="320" \
    height:="240" \
    baseline:="0.0496" \
    left_fx:="346.89" \
    left_fy:="346.89" \
    left_cx:="165.98" \
    left_cy:="121.07" \
    right_fx:="346.89" \
    right_fy:="346.89" \
    right_cx:="136.94" \
    right_cy:="121.07" \
    calibration_file:="/workspace/software/ros2_ws/src/dog_toy_finder_vision/config/stereo_calibration.json" \
    config_path:="/workspace/software/ros2_ws/src/dog_toy_finder_vision/config/vision_detectors.yaml" \
    stereo_proc:=false \
    vision:=false
```

The `width`/`height`/`baseline` and per-eye `*_fx`/`*_fy`/`*_cx`/`*_cy`
arguments are shown for clarity; the launch file reads the same values from
`config_path` when they are omitted, and an explicit argument still wins. Omit
`calibration_file` only when the JSON has not been generated yet; then the
camera node publishes each eye's configured rectified intrinsics with identity
rectification. With the file set, the two `CameraInfo` messages may show
different `k` matrices and non-identity `r`, which is expected.

`vision:=false` skips the live detector node, and `stereo_proc:=false` skips
disparity/point-cloud generation. Capture only needs the rectified colour
topics. Leave this launch running. `vision_capture` never publishes
`/vision/ask`, never calls a detector or depth model, and is not part of the
live robot processing stack; keep dataset capture separate from the full stack.

### Step 3 - Confirm both rectified topics are publishing (second shell)

```bash
ros2 topic hz /stereo/left/image_rect_color
ros2 topic hz /stereo/right/image_rect_color
```

Each should report roughly `2.0` Hz. Press Ctrl+C after each check.
If either topic is silent, fix the camera URL or rectification before
capturing; `vision_capture` will otherwise time out.

### Step 4 - Start one interactive capture session for the whole run

Put the toy where you want the first scene and leave it still, then run the
command below **once** in the second shell. Leave out `--depth-m` and
`--center-offset-m`; the tool asks for a toy, how many scenes contain that toy,
and each scene's ground truth, including distance, center offset, notes, optional
additional objects, and occlusion, as described in Step 5. After that toy's
scenes are saved, it asks for another toy. Type `q`, `quit`, `done`, or `exit`
at any prompt to finish.
The session keeps one stereo subscriber open for the whole run. Scripted
invocations that pass the measurement flags still capture one scene and exit.

```bash
ros2 run dog_toy_finder_vision vision_capture \
    --target "red ball" \
    --shots "3" \
    --run-id "capture_run1" \
    --output-dir "/workspace/data/vision/captures" \
    --config "/workspace/software/ros2_ws/src/dog_toy_finder_vision/config/vision_detectors.yaml" \
    --timeout "20.0"
```

Each scene in the session saves `--shots "3"` distinct fresh matched stereo
pairs, so the same measured ground truth is used for all three shots. Each shot
must contain camera frames newer than the previous shot, including across
scene boundaries; the tool waits up to `--timeout` seconds for each pair. Use a
different generated or custom `capture_id` for every scene; reusing an ID
overwrites that scene directory. When each scene finishes, the command prints a
tab-indented ground-truth recap instead of a JSON dump. Use `--shots "1"` for
the older flat layout if a script needs exactly one pair.

If it times out, return to Step 3 and check the two rectified topics.

### Step 5 - Enter the ground truth for each scene in the run

After the Step 4 command starts, it first asks which toy to capture and how
many scenes contain that toy. Each scene then becomes one directory containing
several shots. The tool asks for that scene's ground truth once and reuses it
for every shot of the scene:

```text
Describe a toy and how many scenes to capture with it (q to finish):
toy [red ball]: red ball
scenes with this toy [1]: 3
Scene 1/3 for red ball
Enter ground truth measured for this scene (q to finish):
distance_m along optical axis (normal): 1.15
center_offset_m along optical plane (+left): 0.244
Add in brief notes on the scene (q to finish): white bottle on the mat
additional_objects (comma-separated, blank for none, q to finish): blue cube, yellow duck
Enter ground truth for additional object blue cube (q to finish):
distance_m along optical axis (normal): 0.95
center_offset_m along optical plane (+left): -0.10
Enter ground truth for additional object yellow duck (q to finish):
distance_m along optical axis (normal): 1.20
center_offset_m along optical plane (+left): 0.05
occlusion_percent (0-100) [0.00]: 40
visible_side (left/right) [left]: right
capture_id [red_ball_d1p15_op0p244_occ40_right_plus_blue_cube_yellow_duck]:
Press Enter to capture stereo pair (q to finish):
Recap red_ball_d1p15_op0p244_occ40_right_plus_blue_cube_yellow_duck (red ball):
	target_visible: true
	distance_m: 1.150
	center_offset_m: 0.244
	lateral_bearing_deg: +11.98
	obstacle_ahead: none
	additional_objects[1].label: blue cube
	additional_objects[1].distance_m: 0.950
	additional_objects[1].center_offset_m: -0.1
	additional_objects[1].lateral_bearing_deg: -6.01
	additional_objects[2].label: yellow duck
	additional_objects[2].distance_m: 1.200
	additional_objects[2].center_offset_m: 0.05
	additional_objects[2].lateral_bearing_deg: +2.39
	occlusion_percent: 40.0
	visible_side: right
	notes: white bottle on the mat



--- Next scene ---
Scene 2/3 for red ball
```

The suggested `capture_id` gains `_occ<pct>_<side>` when occlusion is present
and `_plus_<objects>` when additional objects are present. Press Enter at the
`additional_objects` prompt for a single-object scene; comma-separated labels
record other objects in a multi-object scene, and each one is then measured with
its own distance and signed center offset. Occlusion applies to the primary toy
for the scene. The session prints three blank lines and a `--- Next scene ---`
separator before each subsequent scene and finishes each scene with that
tab-indented, one-field-per-line recap; it does not print the run JSON.
`--target` supplies the default toy for the first group, `--notes` supplies the
default scene notes, `--additional-objects` supplies the default object list,
repeatable `--additional-object-gt "LABEL:DISTANCE_M:CENTER_OFFSET_M"`
pre-fills per-object measurements (and is required for scripted multi-object
runs), and `--occlusion-percent` / `--visible-side` supply the default occlusion
values. Occlusion defaults to `0`, in which case the `visible_side (left/right)`
prompt is skipped. Interactive groups assume the toy is visible in every scene;
use the scripted `--not-visible` command below for an absent-target scene. Type
`q`, `quit`, `done`, or `exit` at any prompt to finish without saving another
scene.

Enter these operator-measured values, never an estimate from the pipeline under
test:

1. Measure `distance_m` along the optical axis (the normal to the optical
   plane) from the camera baseline to the toy's depth plane.
2. Measure `center_offset_m`: the signed lateral distance from the optical-axis
   center in that plane. Positive means the toy is to the robot's left (ROS
   `+y`); negative means the opposite side; zero means on the optical axis.
   `vision_capture` computes `lateral_bearing_deg = atan(center_offset_m /
   distance_m)` using the convention above.
3. The toy comes from the group prompt and is reused for every scene in that
   group. Additional objects come from the optional object prompt and are each
   measured with the same two fields; the tool computes each object's
   `lateral_bearing_deg`. The tool suggests a `capture_id` from the toy name,
   these measurements, occlusion, and additional-object labels, which you can
   accept or replace.

Type each measurement and press Enter. At the `capture_id` prompt, press Enter
again to accept the generated ID or type a custom one. In the generated ID, `d`
marks distance, `o` marks the signed lateral offset, `p` replaces the decimal
point, `m` marks a negative offset, `occ` marks occlusion, and `plus` marks
additional-object labels. The tool computes and stores `lateral_bearing_deg`
(about +12° for the primary toy here). `--obstacle`, `--notes`,
`--additional-objects`, and `--additional-object-gt` provide defaults on the
command line; notes, additional-object labels, and their measurements are also
prompted for. For a script or other non-interactive shell, `--capture-id` is not
accepted; the generated ID is used automatically, and `--depth-m` plus
`--center-offset-m` are required for a visible target (unless using
`--not-visible`). Scripted additional objects require one
`--additional-object-gt` flag per label.

### Step 6 - Verify the saved scene

```bash
scene=/workspace/data/vision/captures/capture_run1/red_ball_d1p15_op0p244_occ40_right_plus_blue_cube_yellow_duck
ls -l "$scene"
cat "$scene/scene.json"
cat "$scene/shot_01/meta.json"
```

You should see `scene.json` plus `shot_01`, `shot_02`, and `shot_03`; each shot
directory has `left.jpg`, `right.jpg`, and `meta.json`. The metadata records the
target, camera intrinsics, image topics/timestamps, and the operator's ground
truth:

```json
{
  "target": "red ball",
  "shot_count": 3,
  "shot_index": 1,
  "ground_truth": {
    "target_visible": true,
    "center_offset_m": 0.244,
    "lateral_bearing_deg": 12.0,
    "distance_m": 1.15,
    "obstacle_ahead": "none",
    "additional_objects": [
      {
        "label": "blue cube",
        "distance_m": 0.95,
        "center_offset_m": -0.1,
        "lateral_bearing_deg": -6.01
      },
      {
        "label": "yellow duck",
        "distance_m": 1.2,
        "center_offset_m": 0.05,
        "lateral_bearing_deg": 2.39
      }
    ],
    "occlusion_percent": 40.0,
    "visible_side": "right",
    "notes": "white bottle on the mat"
  }
}
```

The center offset, bearing, and distance in these files are the values
`vision_eval` will compare with every pipeline answer for that shot.

### Step 7 - Capture the other scene cases

Include every scene for one toy in that toy's count, entering fresh distance
and center-offset measurements for each one. When that group is finished, enter
the next toy and its scene count at the toy prompts. Keep the session open for
the whole `--run-id`. Type `q` at a toy or scene-count prompt when no more
scenes are needed. The scripted commands below are for non-interactive
single-scene captures or for starting a new session with different command-line
defaults:

```bash
# Target absent: stores target_visible=false, distance=0, bearing=0; ID suggests red_ball_absent
ros2 run dog_toy_finder_vision vision_capture \
    --target "red ball" \
    --shots "3" \
    --not-visible \
    --run-id "capture_run1" \
    --output-dir "/workspace/data/vision/captures" \
    --config "/workspace/software/ros2_ws/src/dog_toy_finder_vision/config/vision_detectors.yaml" \
    --timeout "20.0"

# Obstacle plus notes: distance and center offset are still entered at the prompts
ros2 run dog_toy_finder_vision vision_capture \
    --target "red ball" \
    --shots "3" \
    --obstacle chair \
    --notes "chair between cameras and toy" \
    --run-id "capture_run1" \
    --output-dir "/workspace/data/vision/captures" \
    --config "/workspace/software/ros2_ws/src/dog_toy_finder_vision/config/vision_detectors.yaml" \
    --timeout "20.0"

# Non-interactive shells/scripts: supply measurements as flags; ID is generated
ros2 run dog_toy_finder_vision vision_capture \
    --target "red ball" \
    --shots "3" \
    --depth-m 0.90 --center-offset-m -0.1265 \
    --run-id "capture_run1" \
    --output-dir "/workspace/data/vision/captures" \
    --config "/workspace/software/ros2_ws/src/dog_toy_finder_vision/config/vision_detectors.yaml" \
    --timeout "20.0"

# Scripted multi-object scene: one --additional-object-gt per object
ros2 run dog_toy_finder_vision vision_capture \
    --target "red ball" \
    --shots "3" \
    --depth-m 1.15 --center-offset-m 0.244 \
    --additional-objects "blue cube, yellow duck" \
    --additional-object-gt "blue cube:0.95:-0.10" \
    --additional-object-gt "yellow duck:1.20:0.05" \
    --run-id "capture_run1" \
    --output-dir "/workspace/data/vision/captures" \
    --config "/workspace/software/ros2_ws/src/dog_toy_finder_vision/config/vision_detectors.yaml" \
    --timeout "20.0"
```

`--depth-m` and either `--center-offset-m` or `--bearing-deg` are required in a
non-interactive shell unless `--not-visible` is set; the `capture_id` is generated
from the toy name and ground-truth distances there as well. `--bearing-deg`
remains available for older scripts; do not pass both it and
`--center-offset-m`. Scripted `--additional-objects` labels require matching
`--additional-object-gt` entries. Use `--notes` for anything the numeric fields
do not capture.

### Step 8 - Aim for a varied set

A useful comparison covers numeric variety **and** per-eye visibility. The
distance and center-offset values are typed at the Step 5 prompts (bearing is
computed); other flags stay on the command line. The tool always suggests a
base ID from the toy name and measurements; for the special cases below, type
the shown suffixed ID at the prompt. Use `--notes` for per-eye visibility,
because the numeric fields describe one visible toy centre, and `--obstacle`
to label an occluder.

| Use case | Example scene | Capture ID to use | Ground truth / other options |
|---|---|---|---|
| Normal object in both images | On axis, 1 m | `red_ball_d1_op0` | distance 1.00 m, offset 0 m; visible in both eyes |
| Normal object in both images | Positive bearing | `red_ball_d1p15_op0p244` | distance 1.15 m, offset +0.244 m (+12°); visible in both eyes |
| Normal object in both images | Negative bearing | `red_ball_d0p9_om0p126` | distance 0.90 m, offset -0.126 m (-8°); visible in both eyes |
| Normal object in both images | Near / far | `red_ball_d0p4_op0p35`, `red_ball_d2_om0p105` | distance 0.40 m / 2.00 m; measure each visible centre |
| Object in one image only | Toy outside the right camera's field of view | `red_ball_d1p15_op0p244_left_only` | enter measurements for the visible left-eye centre; `--notes "visible left image only"` |
| Object in one image only | Toy outside the left camera's field of view | `red_ball_d1p15_op0p244_right_only` | enter measurements for the visible right-eye centre; `--notes "visible right image only"` |
| Object in neither image | Target absent | `red_ball_absent` | `--not-visible` (no measurement prompts) |
| Partially visible in one image | Toy cut by the left frame edge | `red_ball_d1p15_op0p244_partial_left` | measure the visible part's centre; `--notes "partial in left image only"` (use `_partial_right` when reversed) |
| Partially visible in both images, occluded | Chair blocks part of the toy in both eyes | `red_ball_d0p9_om0p126_partial_both_occluded` | distance 0.90 m, offset -0.126 m; `--obstacle chair --notes "partial in both images, occluded by chair"` |
| Different target | Dog bone | `dog_bone_d1p1_op0p194` | distance 1.10 m, offset +0.194 m (+10°), enter `dog bone` as a new toy group |

### Step 9 - Finish capture

Type `q` at the toy or scene-count prompt so `vision_capture` finishes, then
press Ctrl+C in the first shell to stop the stereo launch. The captures can now
be replayed offline; no camera topics, Pico, or ROS graph are needed for
`vision_eval`.

## Replay every shot offline

`vision_eval` runs the **full model matrix in one invocation** by default:
three detector configurations for `triangulation`, then all nine
detector/depth pairs for `stereo-net`. Every run replays the same shots in the
same randomized order and writes its own outputs, so no scripted loop over YAML
files is needed. Start both host services before the command, as described
below. Before each run, `vision_eval` sends the backend selections to the host
services with `POST /configure`; after each run it asks them to unload their
models and caches. The HTTP processes stay running and the next run loads fresh
weights. No camera topics or ROS graph are needed. If you stop the evaluator
with Ctrl+C, it unloads the active host models and removes any output files
created by that interrupted run; files that already existed are restored.

### Start and stop the host services yourself

`vision_eval` does not start or kill these service processes. From the repository
root on the host, start both in the background:

```bash
./scripts/start_host_vision_services.sh
```

No model variable is needed. The script prepares the venv and weights on first
run, writes PID files under `/tmp`, waits for both `/health` endpoints, and
leaves the services running in the background. Pass `--device cpu` to use the
same device for both services, or `--detector-arg` / `--depth-arg` for
service-specific options; `YOLO_DEVICE` and `STEREO_DEVICE` also work. Check
readiness with:

```bash
curl http://localhost:5006/health
curl http://localhost:5007/health
```

The responses include `configured` and `loaded` flags; they stay `false` until a
client sends `POST /configure` and the first inference request loads the
weights. Each service also exposes `GET /metrics` and `POST /metrics/reset` for
its own process-level CPU, RAM, and GPU usage. `vision_eval` resets those windows
before a run and reads them before unloading the run's models. Stop both services
when finished:

```bash
./scripts/stop_host_vision_services.sh
```

The YAML still selects the live
`/vision/ask` backend for `vision_node`; offline `vision_eval` ignores that
selection and sweeps every backend unless `--detector` / `--depth-model` filters
are given. If you pass `--pipeline triangulation`, the depth service is not
needed.

```bash
ros2 run dog_toy_finder_vision vision_eval \
    --captures-dir "/workspace/data/vision/captures" \
    --tolerance "0.25" \
    --bearing-tolerance "5.0" \
    --seed "1234"
```

Every shot of every scene is replayed; scenes are shuffled first, then the shots
inside each scene are shuffled, so directory names do not determine the
processing order. `--limit` applies after this hierarchical shuffle. One seed
is generated when `--seed` is omitted, printed once, and reused for all twelve
matrix runs. Progress lines show the active run key, detector/depth models, and
the current scene and shot being processed.

Without output overrides, the command creates a new folder and writes one
CSV/JSONL/summary trio per run inside it, for example:

```text
/workspace/data/vision/vision_eval_<timestamp>_seed_<seed>/
  vision_eval_triangulation__yolo_world_*.{csv,jsonl,json}
  vision_eval_triangulation__yoloe_26_*.{csv,jsonl,json}
  vision_eval_triangulation__grounding_dino_*.{csv,jsonl,json}
  vision_eval_stereo-net__yolo_world__lite_any_stereo_*.{csv,jsonl,json}
  ...
  vision_eval_all_trials.csv
  vision_eval_all_summary.json
  vision_eval_overlays/<run_key>/<run_id>/<capture_id>/...
```

With `--pilot`, that folder is named
`/workspace/data/vision/pilot_vision_eval_<timestamp>_seed_<seed>/`. Even if
`--captures-dir` points at a scene or single shot directory, the new folder is
still created under the shared data directory rather than beside the images. If
you pass explicit output paths, the run key is inserted before the extension; for example
`--output-csv /workspace/data/vision/trials.csv` writes
`trials_triangulation__yolo_world.csv`,
`trials_stereo-net__grounding_dino__rt_igevpp.csv`, and so on, plus
`trials_all.csv` with every run's rows; the combined manifest becomes
`.../summary_all.json`. Pass `--pipeline triangulation` or `--pipeline
stereo-net` to evaluate one pipeline's whole matrix. Repeatable filters such as
`--detector yolo_world --depth-model rt_igevpp` narrow the matrix; when only one
configuration remains, the generic `vision_eval_trials.csv`,
`vision_eval_results.jsonl`, and `vision_eval_summary.json` names are kept (or
your exact explicit paths).

One scored row is written per model per object per shot in each run's CSV.
Every object recorded for a scene is evaluated separately: the primary toy plus
each label in `additional_objects`, each with its own ground truth. A
single-object scene captured with `--shots "3"` contributes three rows; adding
two additional objects makes it nine. The primary object keeps the historic
shot `ask_id` (`<capture_id>_shot_NN`, or `<capture_id>` for flat captures),
while additional objects append `__additional_01`, `__additional_02`, and so
on, so each object is paired with itself across models while shots and objects
stay distinct. The detection and ground-truth columns are unchanged; resource
columns are added as described below. For `triangulation` the `model` column
is reported by the host detector service (falling back to `open_vocab.name`),
answers carry `method=triangulation`, and matched detections report
`distance_source=stereo_triangulation`. For `stereo-net` the `model` column is
the dense depth model name from the host depth service, answers carry
`method=stereo-net` and `detector_model` for the one-eye detector, and use
`distance_source=dense_stereo_depth` plus `depth_sample_*` fields. Older pilot
rows may still carry `method=open_vocab`; the retired ML path uses `method=ml`.
Ground truth is copied from each shot's
`meta.json`: the primary toy's fields for `primary`, and each object's own
distance, offset, and bearing for `additional_*`; no spreadsheet annotation is
needed. Each per-run summary manifest records the pipeline, detector backend,
depth backend (for `stereo-net`), its `run_key`, the shared `shuffle_seed`, the
resulting `shot_order` (paths relative to `--captures-dir`), `scene_order`,
`shots_per_scene`, and `objects_per_scene`. It also records `resource_metrics`
with one entry per host service process used by that run: average/peak/current
CPU percentage (0–100% of total logical CPU capacity), RSS/VMS RAM in MB and
percent, and NVIDIA process GPU memory in MB plus GPU-wide utilization. The GPU
memory field is per process; utilization
is device-wide because `nvidia-smi` does not expose per-process percentages.
A missing service or GPU is recorded as unavailable and does not fail the run.
`vision_eval` also writes the service's per-run CPU average/peak, RSS RAM
average/peak, GPU process-memory average/peak, and GPU-wide utilization
average/peak into separate `detector_*` and `depth_*` CSV columns; blanks mean
that service or metric was unavailable. After all configurations finish, it
normalizes detector/depth CPU average, RSS RAM peak, GPU process-memory peak,
and GPU-wide utilization across the successful runs so the lowest-using run has
efficiency `1.0` and the highest-using run `0.0`. It writes `resource_efficiency`
and `overall_score = 0.65 × score + 0.35 × resource_efficiency` into every trial
row and records the weights and per-component scores in each manifest. When no
metrics are available, `overall_score` falls back to the detection-only `score`.
`vision_eval_all_trials.csv` contains every matrix run's rows for paired
analysis, and `vision_eval_all_summary.json` lists all runs, their output paths,
row and object counts, models, resource metrics, unload statuses, and any failed
runs or pipelines.

Each run also writes annotated JPEGs under
`vision_eval_overlays/<run_key>/<run_id>/<capture_id>/...`. For every scored
object there is a `<object_id>_left.jpg`, plus `<object_id>_right.jpg` when
triangulation matched the target in both eyes. The model's selected box is
green, its reported centre is a cyan cross, and the left eye shows the
operator's bearing as a yellow dashed guide; a miss is labelled `NOT SEEN`.
The raw saved captures are not modified, and the per-run summary records
`overlay_count` and `overlay_images`. Use `--overlays-dir DIR` to place the tree
elsewhere or `--no-overlays` to skip image generation entirely.

Useful options:

```bash
# one run, one whole scene (all of its shots), or one shot directory only
ros2 run dog_toy_finder_vision vision_eval \
    --capture /workspace/data/vision/captures/capture_run1/red_ball_d1p15_op0p244

# --limit applies after the scene/shot shuffle; every matrix run shares the order
ros2 run dog_toy_finder_vision vision_eval \
    --captures-dir "/workspace/data/vision/captures" --limit 10

# replay the exact order recorded in a previous summary
ros2 run dog_toy_finder_vision vision_eval \
    --captures-dir "/workspace/data/vision/captures" --seed 1234

# evaluate one pipeline's whole detector matrix
ros2 run dog_toy_finder_vision vision_eval \
    --captures-dir "/workspace/data/vision/captures" --pipeline triangulation

# evaluate one specific detector/depth pair with historic default output names
ros2 run dog_toy_finder_vision vision_eval \
    --captures-dir "/workspace/data/vision/captures" \
    --pipeline stereo-net --detector yolo_world --depth-model rt_igevpp

# relocate or skip the annotated detection images
ros2 run dog_toy_finder_vision vision_eval \
    --captures-dir "/workspace/data/vision/captures" \
    --overlays-dir "/workspace/data/vision/detection_overlays"
ros2 run dog_toy_finder_vision vision_eval \
    --captures-dir "/workspace/data/vision/captures" --no-overlays
```

## Score and analyse the replay

`vision_eval` already writes scored columns and a per-name summary. For a
machine-readable summary or paired statistics (objects and shots, not just
scenes, are the paired observations):

```bash
ros2 run dog_toy_finder_data llm_trials aggregate "/workspace/data/vision/vision_eval_<timestamp>_seed_<seed>/vision_eval_all_trials.csv" --json

ros2 run dog_toy_finder_data llm_trials analyze "/workspace/data/vision/vision_eval_<timestamp>_seed_<seed>/vision_eval_all_trials.csv" \
    --tolerance "0.25" \
    --bearing-tolerance "5.0" \
    --confidence "0.95" \
    --output "/workspace/data/vision/vision_eval_<timestamp>_seed_<seed>/vision_eval_analysis.json"
```

The per-run CSVs remain available for individual model inspection. Vision rows
are paired by `run_id` + `ask_id`; for offline captures, `ask_id` is the shot ID
for the primary object and the shot ID plus `__additional_NN` for each
additional object, so every model is compared on the same saved object in the
same shot. One `vision_eval` invocation already uses the same captures and seed
for all matrix runs.

The live `/vision/ask` path remains available for robot control, but it does not
record comparison trials. Capture-first comparisons use the same answer schema
while keeping images and ground truth fixed across pipelines.

## Statistical analysis (after collection)

`analyze` scores the CSV in memory, then reports descriptive statistics for
every model and paired comparisons between models on matched trials. Vision
rows are matched by `run_id` + `ask_id` (the per-object, per-shot ID for
`vision_eval`), so all objects in all shots of a scene contribute separate
paired observations.

```bash
ros2 run dog_toy_finder_data llm_trials analyze "/workspace/data/vision/vision_eval_<timestamp>_seed_<seed>/vision_eval_all_trials.csv" \
    --tolerance "0.25" \
    --bearing-tolerance "5.0" \
    --confidence "0.95" \
    --output "/workspace/data/vision/vision_eval_<timestamp>_seed_<seed>/vision_eval_analysis.json" \
    --csv-output /workspace/data/vision/vision_eval_<timestamp>_seed_<seed>/vision_eval_analysis.csv
```

The JSON report contains, for each model/metric: `n`, `mean`, `median`,
`std` (sample), `sem`, `ci_low`, `ci_high`, `min`, and `max`. Pairwise entries
report `mean_diff` (`model_a - model_b`), its confidence interval, a two-sided
paired t-test `p_value`, a Holm-adjusted `p_value_holm`, `effect_dz`, and
win/tie/loss counts. The CSV option writes one tidy table containing both
descriptive and comparison rows.

Useful options:

```bash
# 99% confidence intervals, and a different matching field
ros2 run dog_toy_finder_data llm_trials analyze "/workspace/data/vision/vision_eval_<timestamp>_seed_<seed>/vision_eval_all_trials.csv" \
    --confidence 0.99 --pair-field run_id,scene --json
```

Set the `LLM_TRIAL_CONFIDENCE` environment variable for the confidence level
used in evaluation runs. Pairs with fewer than two observations get no
p-value; rows with different `ask_id` values are never compared. See
[Metric definitions and statistical analysis](#metric-definitions-and-statistical-analysis)
for the full metric catalogue, interval formulas, rank rules, and weighting.

## Collecting with a template instead

If another process produces the answers, create an empty CSV with the
correct columns and ground-truth fields. Use the detector name configured for
the pipeline in the `model` column:

```bash
ros2 run dog_toy_finder_data llm_trials template \
    --kind vision \
    --models "yolov8s-world" \
    --target "red ball" \
    --run-id capture_run1 \
    --output /workspace/data/vision/manual_vision_trials.csv
```

Fill in the answer and ground-truth columns (including
`gt_lateral_bearing_deg` and `gt_center_offset_m`), then run
`llm_trials score` as described above.

## How to read the results

| Column | Meaning |
|---|---|
| `visible_correct` | Detector's visible/not-visible answer matches ground truth. |
| `distance_m` | Optical-axis distance in metres (`0` when not visible). |
| `center_offset_m` | Signed lateral distance from the optical-axis center in metres, positive to the robot's left. |
| `lateral_bearing_deg` | Detector's numeric bearing in degrees, positive to the robot's left. |
| `bearing_error_deg` | Absolute bearing error in degrees against the operator's measurement. |
| `bearing_within_tolerance` | Error is within `--bearing-tolerance` (default `5°`). |
| `distance_error_m` | Absolute error in metres, against the mean when several ground-truth measurements are recorded. |
| `distance_within_tolerance` | Error is within `--tolerance`. |
| `obstacle_correct` | Obstacle description matches. |
| `score` | Detection-only mean of the checks that apply to that row. |
| `detector_cpu_percent_avg`, `detector_cpu_percent_peak` | Detector service CPU use for the run, as a 0–100% share of total logical CPU capacity. |
| `detector_ram_rss_mb_avg`, `detector_ram_rss_mb_peak` | Detector service resident RAM for the run. |
| `detector_gpu_memory_mb_avg`, `detector_gpu_memory_mb_peak` | Detector process GPU memory for the run. |
| `detector_gpu_utilization_percent_avg`, `detector_gpu_utilization_percent_peak` | GPU-wide utilization while the detector service ran. |
| `depth_*` | Same resource columns for the depth service; blank when `triangulation` does not use it. |
| `resource_efficiency` | `0–1` efficiency from CPU, RAM, and GPU usage across the matrix (`1` = lowest usage). |
| `overall_score` | Automated score: `0.65 × score + 0.35 × resource_efficiency`; equals `score` when resource metrics are unavailable. The plot script recomputes a manual-label version for its overall-score plot and ranking when labels exist. |

Each summary manifest also reports `bearing_mae_deg` and
`bearing_within_rate` for each `model` value reported by its pipeline (detector
name for `triangulation`, dense depth model name for `stereo-net`). Rows where
the toy is not visible only score visibility and obstacle checks. A scene whose
target label is `none` is treated the same way even if an older capture recorded
a nominal distance: `vision_eval` rewrites its ground truth to
`target_visible=false`, clears distance/offset/bearing, and scores a no-detection
answer as correct. A spurious detection in that scene is marked wrong, and its
overlay is labelled `FALSE POSITIVE` rather than a normal hit. Blank
ground-truth fields are ignored, so partial annotation still produces useful
results.

## Metric definitions and statistical analysis

This section defines the metrics and tests used by
`scripts/plot_vision_eval.py`. The `llm_trials analyze` command in the previous
section computes the same paired statistics directly from a single trials CSV;
the results script reproduces the relevant parts for the whole matrix.

### Observations and pairing

The unit of analysis is one saved object in one saved shot. Vision rows are
paired by `run_id` + `ask_id`; for offline captures, `ask_id` is the shot ID
for the primary object and the shot ID plus `__additional_NN` for each extra
object. Every configuration is therefore compared on the same objects in the
same shots. Rows with different IDs are never compared. The equal-weight plot
comparisons skip a pair with fewer than two shared observations; the weighted
script treats a pair with fewer than three as a non-significant tie.

The pairing rule matters for the denominators:

- Automatic metrics use every row where the metric is nonblank.
- A metric ending in `_detected` uses only rows where the configuration
  reported a visible target.
- A metric ending in `_correct` uses only rows the overlay reviewer marked
  correct.
- A paired test uses only the IDs where both configurations have that metric.
- Manual localisation accuracy uses the reviewed labels; a configuration with
  no label CSV is reported as `n/a` rather than silently dropped.

### Per-shot columns written by `vision_eval`

| Column | Definition |
| --- | --- |
| `target_visible` | The detector's visible/not-visible answer. |
| `visible_correct` | `1` when `target_visible` equals `gt_target_visible`, else `0`. |
| `distance_m` | Optical-axis distance in metres, `0` when the target is not visible. |
| `center_offset_m` | Signed lateral offset from the optical axis in metres, positive to the robot's left. |
| `lateral_bearing_deg` | Detector bearing in degrees, positive to the robot's left. |
| `distance_error_m` | Absolute distance error in metres against the operator's ground truth. A missed target is normally reported at distance `0`, so it contributes the ground-truth distance; a blank distance is excluded. |
| `bearing_error_deg` | Absolute bearing error in degrees against the operator's ground truth. |
| `distance_within_tolerance` | `1` when both sides have a distance and `abs(predicted - truth) <= --tolerance` (default `0.25 m`). |
| `bearing_within_tolerance` | `1` when both sides have a bearing and `abs(predicted - truth) <= --bearing-tolerance` (default `5°`). |
| `obstacle_correct` | `1` when the obstacle answer matches `gt_obstacle_ahead`. |
| `score` | Automated detection score for the row: the mean of the applicable checks below. |
| `latency_s` | Wall-clock seconds for the configuration to answer that shot. |
| `manual_correct` | `1` when the overlay reviewer selected `yes`, `0` for `no`, blank when the shot was skipped or not reviewed. |

The automated check set is:

- `visible_correct` always applies.
- For a visible target, `distance_within_tolerance` applies when both sides
  have a distance, `bearing_within_tolerance` applies when both sides have a
  bearing, and `obstacle_correct` applies when `gt_obstacle_ahead` is filled.
- For an absent target, only `visible_correct` and, when present,
  `obstacle_correct` apply. A correct non-detection scores `1.0`; a
  false-positive detection scores `0` for visibility.
- Blank checks are not applicable and are excluded from the mean, so they are
  never counted as failures.

`manual_correct` is independent of `score`: it checks that the selected object
was the right object, while `score` checks visibility and numeric tolerance. A
configuration can pick a distractor and still report plausible numbers, or pick
the right object and measure it poorly, so the two metrics answer different
questions.

### Configuration-level metrics

These are the columns in `config_metrics.csv`, `config_metrics.json`, and the
generated report.

| Metric | Definition | Direction |
| --- | --- | --- |
| Detection performance | Mean `score` over all rows. | Higher is better. |
| Manual localisation accuracy | Mean `manual_correct` over reviewed rows, i.e. `yes / (yes + no)`. | Higher is better. |
| Visibility | Mean `visible_correct`. | Higher is better. |
| Distance within tolerance | Mean `distance_within_tolerance`. | Higher is better. |
| Bearing within tolerance | Mean `bearing_within_tolerance`. | Higher is better. |
| Obstacle accuracy | Mean `obstacle_correct`. | Higher is better. |
| Distance MAE | Mean `distance_error_m` over rows with an error. | Lower is better. |
| Distance RMSE | `sqrt(mean(distance_error_m²))` over the same rows. | Lower is better. |
| Bearing MAE | Mean `bearing_error_deg`. | Lower is better. |
| Bearing RMSE | `sqrt(mean(bearing_error_deg²))`. | Lower is better. |
| Latency | Mean `latency_s`. | Lower is better. |
| Resource efficiency | `0–1` score from CPU, RAM, and GPU usage across the matrix; `1` is the lowest usage. | Higher is better. |
| Overall score | `0.65 × manual localisation accuracy + 0.35 × resource efficiency`. | Higher is better. |
| Automated overall score | `0.65 × mean score + 0.35 × resource efficiency`, preserved for comparison. | Higher is better. |

`overall_score` falls back to the automated overall score when a row has no
manual label, and to manual accuracy when resource efficiency is unavailable.
The `score` column in the raw trials CSV remains the automated detection score;
the report's overall score is the manual-weighted value when labels exist.

MAE is the average absolute error. RMSE is the square root of the average
squared error, so large misses and outliers affect it more strongly than MAE.
Both use only rows with a nonblank error, which means a target that was not
reported contributes its full ground-truth error rather than being dropped.

Resource efficiency uses these low-is-better components: detector CPU average,
detector RAM RSS peak, detector GPU process-memory peak, depth CPU average,
depth RAM RSS peak, depth GPU process-memory peak, and device-wide GPU
utilization average. Each component is min-max normalized across the
configurations in the run, the lowest score becomes `1.0`, the highest becomes
`0.0`, and the available components are averaged. Missing components are
skipped.

### Metric families used by the weighted ranking

`scripts/plot_vision_eval.py` exposes a larger catalogue through `--mode rank`.
Run `python3 scripts/plot_vision_eval.py --list-metrics` for the current list.
The names follow these families:

| Family | Meaning |
| --- | --- |
| `distance_mae`, `distance_rmse`, `bearing_mae`, `bearing_rmse`, `lateral_offset_mae` | Error over every row with an error; misses included. |
| `*_detected` | The same error restricted to rows where a target was reported. |
| `*_correct` | The same error restricted to rows the reviewer marked correct. |
| `*_penalized` | Error over every reviewed row that has a raw error, replacing a wrong answer with the fixed penalty from `weights.json` (`2.0 m` and `20°` by default). |
| `distance_hit`, `bearing_hit` | Binary tolerance pass over rows with the tolerance value; misses count as failures. |
| `distance_hit_detected`, `bearing_hit_detected` | Tolerance pass given a reported target. |
| `distance_hit_correct`, `bearing_hit_correct` | Tolerance pass on shots judged correct. |
| `success_distance`, `success_bearing`, `success_both` | `1` only when the shot is correct and also within the distance, bearing, or both tolerances over all reviewed shots. |
| `visible_accuracy` | Visibility answer matches ground truth. |
| `recall` | Target reported visible on shots where it really is visible. |
| `false_positive_rate` | Target reported on absent-target shots; very low power because absent-target captures are rare. |
| `latency` | Seconds per shot. |
| `efficiency` | Deterministic configuration-level resource score. |
| `detection_score` | Automated row score; redundant with the tolerance metrics and off by default. |
| `manual_accuracy` | Overlay reviewer's object-selection judgement. |

Append `@subset` to any metric to restrict it. Available subsets are
`occluded`, `unoccluded`, `near` (`<= 0.5 m`), `mid` (`1.0 m`), `far`
(`>= 1.5 m`), `offaxis`, `onaxis`, and the object labels
`green_and_blue_ball`, `white_bottle`, `black_bottle`, and `drinking_glass`.
For example, `manual_accuracy@occluded` uses only occluded scenes, and
`distance_mae@far` uses only far scenes.

`_correct` and `_detected` metrics compare configurations only on the shots
both configurations got right or both reported. A weak configuration therefore
has few shared shots and mostly ties against a strong one. The `_penalized`
metrics avoid that by scoring every reviewed shot, with a fixed penalty for a
wrong or missed answer.

### Descriptive statistics and uncertainty

For each configuration and metric, the plot script reports:

- `n`: number of nonblank observations.
- `mean`: arithmetic mean.
- `ci95`: `1.96 × SEM`, where `SEM = sqrt(sample variance / n)`. This is the
  normal-approximation interval used by the bar charts.
- `min` and `max`.
- For RMSE, the RMSE value and its own interval described below.

`llm_trials analyze` reports a t-based confidence interval at the requested
level instead. The `--mode accuracy` chart reports a 95% nonparametric
percentile bootstrap interval for manual localisation accuracy by default
(10,000 resamples, seed printed on the chart) or a Wilson score interval with
`--ci wilson`.

RMSE intervals use the delta method. Let `s²` be the sample variance of the
squared errors and `n` the number of rows. The variance of the mean squared
error is approximately `s² / n`, so the variance of the root mean squared error
is:

```text
Var(RMSE) ≈ (s² / n) / (4 × RMSE²)
```

The reported interval is `RMSE ± 1.96 × sqrt(Var(RMSE))`. The same variance is
in `config_metrics.csv` as `distance_rmse_variance` and
`bearing_rmse_variance`, and the plots use the matching `*_rmse_ci95` values.

### Paired significance tests

Pairwise comparisons keep only the IDs where both configurations have the
metric and compute differences as `model_a - model_b`.

- Manual localisation accuracy is binary (`yes`/`no`). It uses the exact
  two-sided McNemar test on the discordant pairs: `only_a` shots where A is
  correct and B is not, and `only_b` the reverse. With `n = only_a + only_b`,
  `p = 2 × P(X <= min(only_a, only_b))` for `X ~ Binomial(n, 0.5)`, capped at
  `1`. When there are no discordant pairs, `p = 1`.
- Detection score, distance absolute error, bearing absolute error, and latency
  use a two-sided paired t-test on the per-shot differences:
  `t = mean(d) / (sd(d) / sqrt(n))` with `n - 1` degrees of freedom. If there
  are fewer than two pairs, or the differences have zero variance, the test
  returns no p-value or a degenerate result rather than dividing by zero.
- Cohen's dz is `mean(d) / sd(d)` and is written for the t-tested metrics.
  McNemar comparisons report the discordant counts instead.

The weighted ranking can also test on per-scene averages with
`--cluster scene`, which treats the shots from one scene as one observation and
is the more conservative choice when shots within a scene are not independent.
It can use the exact McNemar test for binary metrics with
`--binary-test mcnemar`.

### Multiple comparisons

Every metric is tested across every configuration pair. For `m` pairs in one
metric, raw p-values are sorted ascending and the Holm step-down adjustment is
applied:

```text
p_holm(i) = max over j <= i of min(1, (m - j + 1) × p_sorted(j))
```

The adjusted value is written as `p_holm`; `significant` is `p_holm < 0.05`.
Because the correction is applied within each metric, the five plot metrics
(manual accuracy, detection score, distance error, bearing error, and latency)
are corrected separately, not as one combined family across metrics. The weighted
ranking applies the same Holm rule within each metric and across all
configuration pairs.

Significance heatmaps use `***` for `p < 0.001`, `**` for `p < 0.01`, and `*`
for `p < 0.05`. Effect panels plot the mean paired difference against
`-log10(p_holm)`, with the sign flipped for lower-is-better metrics so that
positive always favours model A.

### Pairwise rankings

Two equal-weight rankings are produced from the same five metrics.

**All-outcome ranking.** For each metric and each configuration pair, the
configuration with the better mean gets one win, the other gets one loss, and
an exact mean tie gives half a win to each side. A configuration's per-metric
win rate is:

```text
(wins + 0.5 × ties) / (number of configurations - 1)
```

The overall rate is the mean of the per-metric rates, which is the same as
summing wins, losses, and ties across metrics and applying the same formula.
This ranking uses the ordering of the means whether or not the paired test was
significant.

**Significant-only ranking.** The same wins and losses are counted only for
pairs whose Holm-adjusted test is significant. Non-significant pairs are
treated as ties, so they contribute half a win to each side. This ranking shows
only the ordering the tests actually support, and it is usually more
conservative than the all-outcome ranking.

Per-metric rankings are produced for manual localisation accuracy, detection
score, distance absolute error, bearing absolute error, and latency. The
`pairwise_ranking.csv` and `pairwise_ranking.json` files contain both the
all-outcome and significant-only ranks and rates for every metric.

### Weighted ranking

The weighted leaderboard combines the same paired tests with explicit metric
weights from `data/vision/weights.json` or the built-in defaults. For each
metric with a positive weight:

1. Compare every configuration pair on the shots both configurations answered.
2. Apply the paired t-test, or exact McNemar for binary metrics, and
   Holm-correct within that metric. An RMSE metric is tested on the per-shot
   squared errors and then interpreted in the RMSE direction.
3. Give a significant winner one win and the loser one loss. A
   non-significant pair is half a win for each side.
4. Compute the per-metric rate as `(wins + 0.5 × ties) / (n_configs - 1)`.

The final score is the weighted average of the per-metric rates:

```text
score = Σ(weight × per-metric rate) / Σ(weight)
```

Weights are relative and may be zero or missing to disable a metric.
`--set NAME=WEIGHT` overrides one weight without editing the file. The script's
default weights are: distance RMSE penalized `6`, bearing RMSE penalized `5`,
distance MAE penalized `5`, bearing MAE penalized `4`, latency `2`, and
efficiency `1`. An optional `data/vision/weights.json` can override these
values.

Two details differ from the equal-weight ranking:

- `*_penalized` metrics cover every reviewed shot, so a wrong or missed answer
  cannot be hidden by dropping it from the denominator.
- Resource efficiency is deterministic and configuration-level, so it is
  compared directly: the higher efficiency wins, equal values tie, and no
  significance test is applied.

The weighted report keeps the same significant-only semantics as the unweighted
significant-only ranking: a non-significant pair is a tie, not a win for the
better-looking mean.

### Assumptions and caveats

- The paired tests assume the matched shots are the independent observations.
  Shots from the same scene may be correlated; use `--cluster scene` when that
  matters.
- The normal-approximation intervals on the bar charts are descriptive. The
  bootstrap interval is the more appropriate uncertainty estimate for the
  manual accuracy proportion, especially with few labels.
- Holm controls the family-wise error rate within each metric. It does not make
  the five metrics independent of each other, and it does not correct across
  metrics.
- Absent-target captures are rare, so `false_positive_rate` has very low power.
  Treat it as descriptive unless more absent-target scenes are captured.
- The automated detection score and manual localisation accuracy are separate
  checks. They are not combined into a single accuracy number; the overall score
  deliberately uses the manual check because it is the stronger test of whether
  the right object was selected.
- A configuration with no labels is reported as `n/a` and is excluded from the
  manual accuracy and weighted-ranking metrics, but remains in the automated
  plots and tables.

## Review overlays and manual localization accuracy

`vision_eval` writes annotated detection images under
`vision_eval_overlays/<run_key>/<run_id>/<capture_id>/`. Review them before
plotting so the comparison includes a check on whether the detector really
selected the toy, independent of its distance and bearing numbers.

```bash
python3 scripts/review_vision_overlays.py \
    data/vision/vision_eval_<timestamp>_seed_<seed>/vision_eval_overlays
```

The reviewer sees one model at a time and one target at a time. Press `y` when
the detector picked the correct object, `n` when it did not, `s` to skip,
`b` to go back, `t` to skip the rest of a target, `m` to skip the rest of a
model, and `q` to quit. Triangulation left/right images are shown as one pair
and get one label, so every configuration is judged on the same number of
shots. Labels are saved beside the overlays in the eval folder's `labels/`
directory, with `summary.csv` and `summary_by_target.csv` totals. Re-run the
same command any time to review or change existing labels; `--resume`,
`--restart`, `--review`, `--only yes|no`, `--skip-target`, and `--skip-model`
control what is shown.

For a standalone manual-accuracy chart:

```bash
python3 scripts/plot_vision_eval.py --mode accuracy
```

`--mode all` (the default) also writes the same chart to `data/vision/accuracy.png`.

`scripts/plot_vision_eval.py` reads the same label CSVs automatically and adds
manual localisation accuracy to `config_metrics.csv`, `config_metrics.json`,
the per-object and per-scene drill-down tables, the report headline, and
`manual_accuracy.png` plus `accuracy_stacked.png` (automated detection and
manual localisation bars overlaid at the same position for comparison). A
configuration with no label CSV is reported as `n/a`
instead of being dropped. Labels are read from the eval folder's `labels/`;
pass `--labels-dir DIR` to read them elsewhere, or `--no-labels` to ignore
them. When labels are present, the
overall score plot and configuration ranking use
`0.65 × manual localisation accuracy + 0.35 × resource efficiency`; rows without
a label fall back to the automated overall score. The pairwise rankings are
separate and use their own metric definitions described below.

## Plotting a completed matrix

After a full matrix evaluation, generate comparison plots, metrics tables, the
rankings, and the manual-accuracy chart from the same outputs with matplotlib:

```bash
python3 -m pip install -r scripts/requirements-vision-plots.txt
python3 scripts/plot_vision_eval.py \
  --captures-dir data/vision/captures
```

`scripts/plot_vision_eval.py` is the single results script. `--mode all` is the
default and writes the eval plots plus `data/vision/ranking.csv` and
`data/vision/accuracy.png`. `--mode eval` writes only the eval plots and their
weighted ranking, `--mode rank` writes only the ranking, and `--mode accuracy`
writes only the manual-accuracy chart.

The script reads `vision_eval_all_summary.json` and each run's trial CSV from
the newest `data/vision/vision_eval_<timestamp>_seed_<seed>/` folder (or an
explicit `--eval-dir`; older outputs kept beside the captures are still found);
it does not contact a model service or re-score captures. It writes
`vision_eval_plots/` inside that same eval folder, including overall score
(manual localisation accuracy weighted with resource efficiency when label
CSVs are present, otherwise the automated accuracy+resource score),
detection performance, manual localisation accuracy and an overlaid
automated-vs-manual accuracy comparison (when the label CSVs are present),
resource efficiency, CPU/RAM and device-wide GPU
utilization percentages by pipeline and by configuration, visibility,
distance/bearing MAE
and RMSE (with 95% confidence-interval error bars), latency,
tolerance-rate, latency-vs-accuracy, stereo-net
detector-by-depth, object-difficulty, per-object, per-scene, and
scene-difficulty plots. Point it
at a pilot capture tree or pass `--pilot` to select the newest
`pilot_vision_eval_*` folder instead.
`config_metrics.csv` and `config_metrics.json` include the separate per-process
CPU/RAM/GPU columns alongside the score and accuracy metrics, plus
`distance_rmse_ci95`/`distance_rmse_variance` and
`bearing_rmse_ci95`/`bearing_rmse_variance`. The RMSE plots and tables use those
95% intervals; they come from the delta-method variance of RMSE over the
squared errors. The
`per_object_*` and `per_scene_*`
CSV/JSON tables, and `README.md` in that directory contain the underlying values
and a short summary. The drill-down tables aggregate the same trial rows by
scene, object label, and scene/object/configuration. `object_difficulty.png`
ranks object labels from hardest to easiest by detection performance with 95%
confidence intervals and shows visibility, distance, and bearing success rates;
absent-target `none` captures are excluded. Pass `--output-dir DIR` to place
them elsewhere.

`pairwise_significance.csv` and `pairwise_significance.json` compare every
configuration with every other configuration on the same paired shots. Manual
localisation accuracy uses an exact McNemar test on the paired yes/no overlay
labels; detection score, absolute distance/bearing error, and latency use a
paired t-test. `p_holm` applies the Holm correction within each metric across
all configuration pairs, and `significant` marks adjusted `p < 0.05`.
`pairwise_effects.png` plots every comparison as an effect panel: the x axis
is the mean paired difference (flipped for lower-is-better metrics so positive
always favours model A), the y axis is `-log10(Holm p)`, and marker shape shows
model A's pipeline. `pairwise_significance_summary.png` stacks significant and
non-significant pair counts per metric. `pairwise_ranking.png` and
`pairwise_ranking_by_metric.png` rank configurations by all pairwise wins:
each pair awards the better mean one win, and the overall rate averages the
metrics that have pairwise comparisons equally (all five when manual labels
are present). `pairwise_significant_ranking.png` and
`pairwise_significant_ranking_by_metric.png` show the same rankings using only
significant outcomes, treating non-significant pairs as ties. `significance_<metric>.png` shows the full matrix for manual localisation
accuracy, detection score, distance error, bearing error, and latency, with
`***`/`**`/`*` markers; `README.md` summarises the significant-pair counts,
strongest differences, and pairwise leaderboard.

When pandas and scipy are installed, the same script also computes the weighted
ranking and writes `weighted_ranking.csv`, `weighted_ranking.json`,
`weighted_ranking.png`, and `weighted_ranking_report.txt` beside the other
outputs, and adds a weighted significant-only ranking section to `README.md`.
The weights come from `data/vision/weights.json` when that file exists,
otherwise from the script's built-in defaults. Pass `--weights FILE` to choose
another weights file, `--set NAME=WEIGHT` to override one value, or
`--no-weighted-ranking` to skip it. `--no-labels` also skips the weighted
ranking because the default weights use the manual overlay labels, and
`--labels-dir` selects the label directory for both the plots and the ranking.
`pairwise_ranking.*` remains the equal-weight diagnostic; the weighted ranking
is the configurable leaderboard. The weighted leaderboard counts only
significant pairwise outcomes: a significant winner gets a win, the loser a
loss, and a non-significant pair is half a win for each side.

## Weighted configuration ranking

`--mode rank` ranks the matrix with explicit metric weights, using the same
paired shots as the plot script. For every metric with a positive weight, each
configuration pair is compared on the shots both configurations answered.
Continuous metrics use a paired t-test and binary metrics can use an exact
McNemar test; `p` values are Holm-corrected across all configuration pairs
within the metric. A significant winner receives one win, the loser one loss,
and a non-significant pair gives half a win to each side. A configuration's
per-metric rate is `(wins + 0.5 × ties) / (n_configs - 1)`; the final score is
the weighted average of those rates. Resource efficiency is compared
deterministically because it has no per-shot variance.

Run it against the newest eval folder under `data/vision/`:

```bash
python3 scripts/plot_vision_eval.py --mode rank
```

Or select a specific run and weights file:

```bash
python3 scripts/plot_vision_eval.py --mode rank \
    --root data/vision \
    --eval-dir data/vision/vision_eval_<timestamp>_seed_<seed> \
    --weights data/vision/weights.json \
    --rank-out data/vision/ranking.csv \
    --rank-json data/vision/ranking.json
```

Useful options (`--mode rank`; `--set`, `--weights`, `--cluster`,
`--binary-test`, and `--labels-dir` also apply in `--mode all`):

- `--set NAME=WEIGHT` overrides one weight without editing the JSON, for
  example `--set latency=0` or `--set bearing_rmse=8`. Prefix efficiency
  components with `eff:` and penalties with `penalty:`.
- `--compare OTHER.json` prints the rank and score under a second weights file
  beside the first ranking.
- `--cluster scene` averages the three shots in each scene before testing, which
  treats non-independent shots conservatively. `--binary-test mcnemar` uses the
  exact McNemar test for binary metrics instead of a paired t-test.
- `--labels-dir DIR` reads the per-configuration overlay CSVs from `DIR`
  instead of `<run-dir>/labels`.
- `--raw` prints the underlying metric values per configuration.
- `--list-metrics` lists every metric, direction, subset, and efficiency
  component; `--write-default-weights FILE` writes the built-in weights.

The weights file has three sections:

```json
{
  "metrics": {
    "bearing_rmse_penalized": 5,
    "distance_rmse_penalized": 6,
    "bearing_mae_penalized": 4,
    "distance_mae_penalized": 5,
    "latency": 2,
    "efficiency": 1
  },
  "penalties": {"distance_m": 2.0, "bearing_deg": 20.0},
  "efficiency_components": {
    "detector_cpu_percent_avg": 2,
    "depth_cpu_percent_avg": 2,
    "detector_ram_rss_mb_peak": 2,
    "depth_ram_rss_mb_peak": 2,
    "detector_gpu_utilization_percent_avg": 1
  }
}
```

`*_penalized` metrics score every shot: a shot the reviewer judged incorrect
gets the fixed distance or bearing penalty, so correctness is built into the
distance and bearing ranking. Metrics ending in `_correct` or `_detected` use
only the applicable subset and compare configurations on the shots both got
right. Append `@subset` to any metric to restrict it, such as
`manual_accuracy@occluded` or `distance_mae@far`; run `--list-metrics` for the
available subsets. Zero or missing weights turn a metric off, and weights are
relative, so they do not need to sum to one.

## Experiment discipline

1. Keep the captures and evaluation settings identical across the models being
   compared; `vision_eval` changes only the detector/depth backend per run.
2. Use one `run_id` per experiment and a new run ID when the captures change.
3. Save several shots of each scene with `vision_capture` and replay those same
   shots with one `vision_eval` command; reuse the recorded seed so every run
   sees the same order, measure depth and center offset before running
   `vision_eval`, and never use a detector under test to create ground truth.
4. Keep the captures, the raw CSV, the summary manifest, and the `*_scored.csv`;
   the raw files preserve what the robot saw and what each pipeline produced.
5. Run `llm_trials analyze` on the completed CSV and keep the `*_analysis.json`
   report beside the trial data.

For planning experiments, use the
[planning comparison guide](planning_comparison_guide.md). That guide is a
proposed workflow that was not tested.

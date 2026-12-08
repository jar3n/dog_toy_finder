# Stereo vision

`dog_toy_finder_vision` turns the two ESP32-CAM eyes into a ROS 2 stereo
pipeline and runs a **selectable vision pipeline on the same rectified colour
pair**. Both pipelines are implemented:

- `triangulation`: one host-side open-vocabulary detector runs on both rectified
  images, detections are matched between the eyes, and the target location is
  triangulated from disparity using `fx`, the stereo baseline, and the
  rectified principal-point offset.
- `stereo-net`: the same detector runs on the left image only; a dense stereo model
  on the host produces a disparity map from the full pair and its median over
  the object's mask pixels (YOLOE-26) or a small window around the box centre
  (YOLO-World / Grounding DINO) gives the depth.

The detector runs on the computer (YOLO-World, YOLOE-26, or Grounding DINO).
YOLOE-26-seg supplies instance masks, so the reported centre is the mean of the
mask pixels; YOLO-World and Grounding DINO are box-only, so they use the box
centre. All model weights, torch, and the dense stereo repositories stay on the
computer, never in the ROS container.

The live pipeline is chosen by the launch arg `pipeline:=triangulation|stereo-net`,
the `VISION_PIPELINE` environment variable, or the top-level `pipeline` key in
`vision_detectors.yaml` (in that order of precedence). The committed defaults
select `stereo-net` with `grounding_dino` and `fast_foundation_stereo`.
`vision_eval` still defaults to the full model matrix in one run and has
`--pipeline NAME` plus repeatable `--detector` / `--depth-model` flags for a
subset.

The detector inputs are `/stereo/{left,right}/image_rect_color`; raw images still
exist for rectification and the point-cloud pipeline. The node also subscribes
to `/stereo/disparity` so each answer carries the depth map computed from the
same rectified pair. Raw images are never sent to the host detector services.

Comparison is **capture-first**. `vision_capture` saves several rectified
left/right shots per scene with operator-measured ground truth, and `vision_eval`
later replays every saved shot through the full model matrix in one command.
Each live answer
reports `distance_m` along the optical axis, `center_offset_m` as the signed
lateral distance from the optical-axis center (positive = robot-left / ROS
`+y`), and `lateral_bearing_deg` in degrees from the optical axis. They satisfy
`center_offset_m = distance_m * tan(lateral_bearing_deg)`. No coarse side label
is emitted or accepted.

## Topics

### Stereo pipeline
| Topic | Type | Source |
|---|---|---|
| `/stereo/left/image_raw` | `sensor_msgs/Image` (rgb8) | `stereo_camera_node` |
| `/stereo/right/image_raw` | `sensor_msgs/Image` (rgb8) | `stereo_camera_node` |
| `/stereo/left/image_mono` | `sensor_msgs/Image` (mono8) | `stereo_camera_node` |
| `/stereo/right/image_mono` | `sensor_msgs/Image` (mono8) | `stereo_camera_node` |
| `/stereo/left/camera_info` | `sensor_msgs/CameraInfo` | `stereo_camera_node` |
| `/stereo/right/camera_info` | `sensor_msgs/CameraInfo` | `stereo_camera_node` |
| `/stereo/{left,right}/image_rect` | `sensor_msgs/Image` (mono8) | `image_proc` rectify |
| `/stereo/{left,right}/image_rect_color` | `sensor_msgs/Image` (rgb8) | `image_proc` rectify |
| `/stereo/disparity` | `stereo_msgs/DisparityImage` | `stereo_image_proc` |
| `/stereo/points2` | `sensor_msgs/PointCloud2` | `stereo_image_proc` |

### Detector interface
| Topic | Type | Source |
|---|---|---|
| `/stereo/left/image_rect_color` | `sensor_msgs/Image` | `image_proc` rectify |
| `/stereo/right/image_rect_color` | `sensor_msgs/Image` | `image_proc` rectify |
| `/stereo/disparity` | `stereo_msgs/DisparityImage` | `stereo_image_proc` |
| `/vision/ask` | `std_msgs/String` (JSON) | user / planner |
| `/vision/result` | `std_msgs/String` (JSON) | `vision_node` |

`vision_node` also refreshes the map in the background so it keeps receiving
fresh depth even when nobody is driving the robot. These polls are **depth-only**:
they ask the host dense-stereo service (`/depth_grid`) for a coarse disparity
grid and publish a `depth_map` on `/vision/result`. They never call the toy
detector, save images, or publish motor commands. Toy detection runs only for
an explicit `/vision/ask` from a tool or a manual command using this ROS
package. `poll_period` is the minimum time between completed refreshes; a new
poll is skipped while a request is still in flight, so requests cannot pile up.
`poll_target` is kept for compatibility but is ignored. Set
`poll_enable:=false` (or `VISION_POLL_ENABLE=false`) to disable background
refresh entirely.

## Physical measurement config

The node reads the same YAML file:

```text
software/ros2_ws/src/dog_toy_finder_vision/config/vision_detectors.yaml
```

The default path is passed to `stereo_vision.launch.py` with
`config_path:=...`; the launch file and the offline capture/eval tools read the
same YAML. Put your measured camera values there:

- `pipeline` — live `/vision/ask` pipeline: `stereo-net` (default) or
  `triangulation`; offline `vision_eval` runs both unless `--pipeline` is passed
- `open_vocab.service_url` — host detector service URL (default
  `http://localhost:5006`; `YOLO_SERVICE_URL` overrides it)
- `open_vocab.timeout_s` — HTTP timeout in seconds
- `open_vocab.detector` — host detector backend sent with `POST /configure`
  (`yolo_world`, `yoloe_26`, or `grounding_dino`)
- `open_vocab.name` — fallback model name recorded in results and trial CSVs
  (the host service reports its own name)
- `open_vocab.confidence_threshold`, `max_detections`, `min_disparity`,
  `max_disparity`, `max_vertical_delta_px` — detector and stereo-matching limits
- `stereo-net.service_url` — host dense-stereo depth service URL (default
  `http://localhost:5007`; `STEREO_SERVICE_URL` overrides it)
- `stereo-net.timeout_s`, `stereo-net.window_radius_px` — HTTP timeout and the
  `(2r+1)^2` box-centre window used by box-only detectors
- `stereo-net.model` — host depth backend sent with `POST /configure`
  (`lite_any_stereo`, `fast_foundation_stereo`, or `rt_igevpp`)
- `stereo-net.name`, `stereo-net.max_disparity` — fallback depth model name and the
  upper bound on sampled disparity
- Checkpoint paths and torch devices are prepared on the host by the start
  scripts; they are not needed at service startup (see below)
- `camera.left.fx/fy/cx/cy`, `camera.right.fx/fy/cx/cy` — separate rectified
  intrinsics in pixels for the two eyes
- `camera.baseline_m` — spacing between the two optical centres
- `camera.depth_min_m`, `depth_max_m` — valid metric depth range
- `camera.{left,right}_rectified_topic` — detector image inputs

`stereo_vision.launch.py` reads `camera.width`, `height`, `baseline_m`, and
both eyes' intrinsic values from this YAML into its launch arguments, so edit
them here only. The defaults are placeholders until you calibrate the cameras.

`scripts/calibrate_stereo.py` can also save both eyes' `K` matrices and the
solved relative rotation to a JSON file. Pass it as
`calibration_file:=...` (or export `STEREO_CALIBRATION_FILE`) to publish
independent per-eye `K/D/R/P` through
`CameraInfo`. Without it, the camera node publishes each eye's configured
rectified intrinsics with identity rectification.

The bearing convention is `atan((left.cx - u) / left.fx)` in degrees, where `u`
is the target's horizontal pixel centre in the rectified left image. Positive
values mean the target is left of the optical axis; zero means centred. This
same field is used by live control, mapping, and offline scoring.

### Depth map carried on `/vision/result`

Each result carries a compact `depth_map` envelope. On an explicit ask it comes
from the `DisparityImage` whose stamp matches the processed left/right pair. On
a background poll it comes from the host dense-stereo service's `/depth_grid`
reply for the same rectified pair; no detector is involved.

```json
{
  "format": "depth_map_v1",
  "width": 40,
  "height": 30,
  "image_width": 320,
  "image_height": 240,
  "fx": 250.0,
  "fy": 250.0,
  "cx": 160.0,
  "cy": 120.0,
  "baseline_m": 0.08,
  "depth_f32_b64": "...",
  "observed_b64": "...",
  "min_depth_m": 0.1,
  "max_depth_m": 5.0,
  "stamp": {"sec": 0, "nanosec": 0}
}
```

`depth_f32_b64` is row-major little-endian float32 depth along the optical
axis; `observed_b64` marks which downsampled pixels were inside the disparity
image's valid window. Invalid disparity is encoded as NaN but remains observed,
so the mapper can clear stale cells seen again with no reliable depth. The
launch arguments `depth_map_stride` (default `8`), `depth_map_block` (default
`4`) and `depth_map_max_range` (default `5.0` m) control size, noise filtering,
and range. If no matching disparity is available, the answer is still published
without the `depth_map` field.

## Triangulation pipeline

`triangulation` sends both rectified JPEGs and the text target to a detector
service running **on the computer**, not in the ROS container. Start both host
services once in the background from the repository root:

```bash
./scripts/start_host_vision_services.sh
```

`triangulation` uses only the detector; the depth service waits unconfigured.
One detector runs at a time. The script creates `software/host_vision/.venv`,
installs CPU torch/ultralytics/transformers, prepares all supported weights
(`yolov8s-world.pt`, `yoloe-26s-seg.pt`, and
`IDEA-Research/grounding-dino-tiny`), and starts the detector service, which
serves `POST /detect` on `http://localhost:5006` (host networking lets the
container reach it). The service starts with **no** model selected:
`vision_node` / `vision_eval` send `open_vocab.detector` with `POST /configure`
(`yolo_world`, `yoloe_26`, or `grounding_dino`) before the first detection.
`GET /health` reports `configured` and `loaded` flags plus the selected detector
and model name. Stop both services with
`./scripts/stop_host_vision_services.sh`.

The service detects the text target independently in each eye. It uses each
model's own output for the centre: **YOLOE-26-seg** returns instance masks, so
the reported `u`/`v` is the mean of the mask pixels (`center_source:
"mask_centroid"`), and the box/area fields are derived from that mask.
**YOLO-World** and **Grounding DINO** are box-only models, so they report the
box centre (`center_source: "box_center"`). No masks cross HTTP — only the
centroid, mask-derived box, and area. Full masks stay on the computer.

The container pairs detections by label, image row, and horizontal disparity;
distance is `left.fx * baseline_m / disparity`, where
`disparity = (u_left - u_right) - (left.cx - right.cx)`. Lateral bearing comes
from the left-image centre described above. The service's model name (or
`open_vocab.name`) is reported as `model`, with `method: "triangulation"` and
`distance_source: "stereo_triangulation"` for matched detections.

Each answer uses this schema:

```json
{
  "model": "yolov8s-world",
  "method": "triangulation",
  "distance_source": "stereo_triangulation",
  "description": "...",
  "target_visible": true,
  "lateral_bearing_deg": 12.0,
  "center_offset_m": 0.244,
  "distance_m": 1.15,
  "obstacle_ahead": "none",
  "bbox_px": [140, 96, 176, 132],
  "bbox_right_px": [120, 96, 156, 132],
  "center_source": "mask_centroid | box_center | mixed | none",
  "mask_centroid_px": [158.0, 114.0],
  "mask_area_px": 900,
  "disparity_px": 20.0,
  "raw_disparity_px": 49.04,
  "disparity_offset_px": 29.04
}
```

## Stereo-net pipeline (dense stereo depth)

`stereo-net` reuses the **same detector service** as `triangulation`, but calls
`POST /detect` with a single rectified left image and
`include_depth_samples: true`. The second host service started by the same
command computes a dense disparity map from the full pair.

One depth model runs at a time:

| `stereo-net.model` | Model | Default weights |
|---|---|---|
| `lite_any_stereo` | Lite Any Stereo V2 (small) | `LAS2_S.pth` |
| `fast_foundation_stereo` | NVIDIA Fast-FoundationStereo 23-36-37 | `model_best_bp2_serialize.pth` |
| `rt_igevpp` | IGEV++ real-time (`core_rt`, 6 iterations) | `sceneflow.pth` |

The script creates the same `software/host_vision/.venv`, clones each upstream
repository over HTTPS into `software/host_vision/models/repos/`, and downloads
weights from Hugging Face (no file-sharing drives). The depth service serves
`POST /depth` on `http://localhost:5007` and `GET /health` (which reports
`configured`, `loaded`, and the selected model). The service starts with no
model selected; the client sends `stereo-net.model` with `POST /configure`. The
container reaches it via `STEREO_SERVICE_URL` (default
`http://localhost:5007`, also settable through `stereo-net.service_url`). Stop
both services with `./scripts/stop_host_vision_services.sh`.

Host-only environment variables consumed by the depth service when a client
configures it (normally set by the start script):

| Variable | Meaning |
|---|---|
| `STEREO_DEVICE` | torch device (`cpu` or `cuda:0`); auto-selects CUDA when available |
| `LITE_ANY_STEREO_MODEL_PATH` | override the Lite Any Stereo checkpoint path |
| `FAST_FOUNDATION_STEREO_MODEL_PATH` | override the Fast Foundation Stereo checkpoint path |
| `RT_IGEVPP_MODEL_PATH` | override the RT-IGEV++ checkpoint path |
| `LITE_ANY_STEREO_REPO`, `FAST_FOUNDATION_STEREO_REPO`, `IGEV_PLUSPLUS_REPO` | override upstream source checkout locations |

The depth sampler uses every instance-mask pixel from YOLOE-26, or the
`(2 * stereo-net.window_radius_px + 1)^2` window around the box centre for
YOLO-World and Grounding DINO, and takes the median of the valid disparities.
Depth is `left.fx * baseline_m / disparity_px`, where `disparity_px` has the
`left.cx - right.cx` offset removed; bearing uses the same left-image centre and
convention as `triangulation`. The answer reports `method: "stereo-net"`,
`distance_source: "dense_stereo_depth"`, the dense model name in `model`, the
detector name in `detector_model`, and `depth_sample_source`,
`depth_sample_count`, `depth_valid_count`, and `depth_disparity_px` describing
the depth read. The trial CSV fields are the same for both pipelines: the
`model` column (dense model name) distinguishes Lite Any Stereo, Fast
Foundation Stereo, and RT-IGEV++ runs.

## Result fields

`/vision/result` contains a `results` array plus the selected `pipeline` name.
Every entry has:

| Field | Meaning |
|---|---|
| `model` | detector name for `triangulation`; dense depth model name for `stereo-net` |
| `method` | `triangulation` or `stereo-net` (`ml` only on legacy rows) |
| `detector_model` | detector used for the single-image detection (`stereo-net` only) |
| `target_visible` | whether the requested target was found |
| `distance_m` | optical-axis distance (normal to the optical plane) in metres, `0` if unknown/not visible |
| `center_offset_m` | signed lateral distance from the optical-axis center in metres, positive = robot-left / ROS `+y`, `0` if not visible |
| `lateral_bearing_deg` | numeric bearing from the optical axis in degrees, positive = robot-left / ROS `+y`; `atan(center_offset_m / distance_m)` |
| `obstacle_ahead` | object blocking the centre of the path, or `none` |
| `path_clear` | `true` when `obstacle_ahead` is `none` |
| `description` | human-readable detector summary |
| `seconds` | detector latency |
| `distance_source` | `stereo_triangulation` (`triangulation`), `dense_stereo_depth` (`stereo-net`), or `none` |
| `bbox_px` | left rectified-image box `[x1, y1, x2, y2]` in pixels (mask bounds for YOLOE-26) |
| `bbox_right_px` | matching box in the right rectified image (`triangulation` only) |
| `center_source` | `mask_centroid` (YOLOE-26), `box_center` (YOLO-World/Grounding DINO), `mixed`, or `none` |
| `mask_centroid_px` | `[u, v]` mean of mask pixels on the left image, or `null` for box-only models |
| `mask_area_px` | mask area in left-image pixels, `0` for box-only models |
| `disparity_px` | rectified disparity after subtracting `left.cx - right.cx` (`triangulation` only) |
| `raw_disparity_px` | raw `u_left - u_right` before the principal-point correction (`triangulation` only) |
| `disparity_offset_px` | `left.cx - right.cx` removed before depth conversion (`triangulation` only) |
| `depth_sample_source` | `mask_pixels` or `box_window` used by `stereo-net` |
| `depth_sample_count` | number of disparity samples requested by `stereo-net` |
| `depth_valid_count` | number of valid samples in the median |
| `depth_disparity_px` | median rectified disparity used for dense depth (`stereo-net` only) |
| `depth_raw_disparity_px` | median raw `u_left - u_right` sample (`stereo-net` only) |
| `depth_disparity_offset_px` | principal-point offset removed before depth conversion (`stereo-net` only) |

The mapping node consumes all entries and fuses visible toys by median bearing
and distance. For fair offline comparison, use `vision_capture` + `vision_eval`
below: each selected pipeline sees the exact same saved images.

## Capture-first comparison

`vision_capture` is an offline data-collection tool, separate from the live
robot vision processing. With a capture-only rectified stereo pipeline running
(`vision:=false`, `stereo_proc:=false`), start one session and save as many
labelled scenes as needed. No detector, depth model, or `/vision/ask` is
involved:

```bash
cd /workspace

ros2 run dog_toy_finder_vision vision_capture \
    --target "red ball" \
    --shots "3" \
    --run-id "capture_run1" \
    --output-dir "/workspace/data/vision/captures" \
    --config "/workspace/software/ros2_ws/src/dog_toy_finder_vision/config/vision_detectors.yaml"
```

Add `--pilot` to capture pilot scenes under
`/workspace/data/vision/pilot_captures` instead of
`/workspace/data/vision/captures`. An explicit `--output-dir` still wins. Use
the same `--pilot` flag on `vision_eval` so its fresh output folder is named
`pilot_vision_eval_*` instead of `vision_eval_*`.

In a TTY, `vision_capture` stays open for the whole run and groups scenes by
toy. It first asks:

```text
Describe a toy and how many scenes to capture with it (q to finish):
toy [red ball]: red ball
scenes with this toy [1]: 3
```

For each of those scenes it then asks for `distance_m along optical axis
(normal)` and `center_offset_m along optical plane (+left)`, computes
`lateral_bearing_deg`, asks `Add in brief notes on the scene` (`--notes`
supplies the default), asks `additional_objects (comma-separated, blank for
none, q to finish)` for other objects in a multi-object scene
(`--additional-objects` supplies the default), then asks for each object's own
`distance_m` and `center_offset_m` and computes that object's
`lateral_bearing_deg`. Repeatable
`--additional-object-gt "LABEL:DISTANCE_M:CENTER_OFFSET_M"` pre-fills those
measurements and is required for additional objects in scripted runs. Finally
it asks `occlusion_percent (0-100)` with `0` as the default, and asks
`visible_side (left/right)` only when the primary toy is occluded. It then
suggests a `capture_id` from the toy name, measurements, occlusion, and
additional-object labels when present, such as `red_ball_d1p15_op0p244`,
`red_ball_d1p15_op0p244_occ40_right`, or
`red_ball_d1p15_op0p244_plus_blue_cube_yellow_duck`. Press Enter to accept the
suggestion or type a custom ID, then press Enter at `Press Enter to capture
stereo pair` to save the scene's shots. When that group is finished, it prompts
for the next toy. Type `q`, `quit`, `done`, or `exit` at the toy, scene-count,
measurement, notes, additional-objects, per-object measurement, occlusion,
capture-ID, or capture-ready prompt to finish the session. It prints three blank
lines and a `--- Next scene ---` separator before each subsequent scene, plus a
tab-indented recap after each scene with one ground-truth field per line; it
does not dump the run JSON. Interactive groups assume the toy is visible; use
the scripted `--not-visible` command below for an absent-target scene.
`--obstacle`, `--notes`, `--additional-objects`, `--additional-object-gt`,
`--occlusion-percent`, and `--visible-side` provide defaults for every scene.
Scripted runs that pass `--depth-m` plus `--center-offset-m` (or, for older
scripts, `--bearing-deg`) still capture one scene and exit. `--capture-id` is
not a command-line flag: non-interactive callers get the same generated ID.

The default `--shots "3"` saves three fresh matched pairs under
`<output_dir>/<run_id>/<capture_id>/shot_01/` through `shot_03/`, plus
`scene.json` for the shared ground truth. Each shot directory holds
`left.jpg`, `right.jpg`, and `meta.json`; each `meta.json` holds the operator's
ground truth, including the entered `center_offset_m`, computed
`lateral_bearing_deg`, per-object `additional_objects` entries (each with its
own label, distance, offset, and bearing), `occlusion_percent`, and
`visible_side`. `--shots "1"`
keeps the older flat layout directly in
`<capture_id>/`. Use `--not-visible` for an empty scene. `vision_capture` waits
for a new matched rectified pair for every shot, so consecutive shots cannot
reuse the same camera frames from the non-hardware-synchronised ESP32-CAMs.

For a scripted multi-object scene, repeat `--additional-object-gt` once per
object:

```bash
ros2 run dog_toy_finder_vision vision_capture \
    --target "red ball" --depth-m "1.15" --center-offset-m "0.244" \
    --additional-objects "blue cube, yellow duck" \
    --additional-object-gt "blue cube:0.95:-0.10" \
    --additional-object-gt "yellow duck:1.20:0.05" \
    --run-id "capture_run1"
```

After capturing all scenes, replay them offline. One `vision_eval` command runs
the full model matrix on the same captures and the same shuffle seed: all three
detectors for `triangulation`, then all nine detector/depth pairs for
`stereo-net`. `vision_eval` selects each combination with `POST /configure`,
then unloads the host models and caches before the next combination. Start both
services in the background first with
`./scripts/start_host_vision_services.sh`; the HTTP processes stay running.
Stop them with `./scripts/stop_host_vision_services.sh`. No camera topics or ROS
graph are needed. If you interrupt `vision_eval` with Ctrl+C, it unloads the
host models and removes any output files or annotated images created by that
run; files that already existed are restored.

```bash
ros2 run dog_toy_finder_vision vision_eval \
    --captures-dir "/workspace/data/vision/captures" \
    --tolerance "0.25" \
    --bearing-tolerance "5.0" \
    --seed "1234"
```

Progress lines show the active run key, detector/depth models, and the current
scene and shot being processed. Every invocation creates a fresh
`/workspace/data/vision/vision_eval_<timestamp>_seed_<seed>/` folder for all of
its generated files, even when `--captures-dir` points at a scene or shot
directory. Defaults are one trio of
`vision_eval_<run_key>_{trials.csv,results.jsonl,summary.json}` per matrix run,
for example `vision_eval_triangulation__yolo_world_*` and
`vision_eval_stereo-net__yolo_world__lite_any_stereo_*`, plus a combined
`vision_eval_all_trials.csv` and `vision_eval_all_summary.json` index. With
explicit output paths, the run key is inserted before the extension. Use
`--pipeline NAME` to evaluate one pipeline's whole matrix, or repeatable
`--detector NAME` / `--depth-model NAME` to restrict it. When only one
configuration remains, the historic generic `vision_eval_*` output names are
kept.

By default `vision_eval` also writes annotated detection images under
`vision_eval_overlays/<run_key>/<run_id>/<capture_id>/...`. Each scored object
gets `<object_id>_left.jpg` (and `<object_id>_right.jpg` when triangulation
matched both eyes), with the model's selected box in green, its centre in cyan,
and the operator-measured bearing as a yellow dashed guide on the left eye. A
missed target is labelled `NOT SEEN`; the raw captures are never modified. For
an absent target, including a scene labelled `none`, a clean image is labelled
`CORRECT: NO DETECTION` and a hallucinated box is `FALSE POSITIVE`. The per-run
summary records `overlay_count` and `overlay_images`. Pass `--overlays-dir DIR`
to relocate the tree or `--no-overlays` to disable it.

`vision_eval` needs no ROS graph. It writes one scored row per model per object
per shot using the model name produced by each pipeline (detector name for
`triangulation`, dense depth model name for `stereo-net`) and records the pipeline
in its summary manifest. Every object in a scene is queried: the
primary toy plus each `additional_objects` entry with its own ground truth. The
primary object keeps the historic `ask_id` (`<capture_id>_shot_NN`, or
`<capture_id>` for flat captures); additional objects append `__additional_NN`,
so each object in each shot pairs across pipelines without changing the CSV
schema. A target labelled `none` means the scene intentionally contains no
object: `vision_eval` overrides any recorded distance and scores a no-detection
answer as correct, while a reported detection is wrong.
Scenes are shuffled first and the shots inside each scene are shuffled next
(`--limit` applies after both shuffles); a random `shuffle_seed` is generated
unless `--seed` is given, and the seed, `shot_order`, `scene_order`,
`shots_per_scene`, and `objects_per_scene` are saved in the summary manifest so
the order can be reproduced. `--capture` accepts either one shot
directory or a whole scene
directory. Other useful flags include `--pilot`, `--run-id`, `--limit`, and
`--seed`. After reviewing the overlays, `scripts/plot_vision_eval.py` writes
the comparison plots and the weighted significant-only pairwise ranking
(`weighted_ranking.csv`, `.json`, `.png`) from `data/vision/weights.json`. See
the
[vision comparison guide](../../../../docs/comparisons/vision_comparison_guide.md)
for the full experiment workflow.

## Run

```bash
cd /workspace/software/ros2_ws
colcon build --symlink-install
source install/setup.bash

# full stack: cameras + rectification + depth + open-vocabulary detector
ros2 launch dog_toy_finder_vision stereo_vision.launch.py \
    pipeline:=triangulation

# one-eye detection + dense stereo depth (start both host services first)
ros2 launch dog_toy_finder_vision stereo_vision.launch.py \
    pipeline:=stereo-net

# same pipeline selected via the environment (VISION_PIPELINE in the config)
VISION_PIPELINE=triangulation ros2 launch dog_toy_finder_vision stereo_vision.launch.py

# point at a non-default host depth service
STEREO_SERVICE_URL=http://localhost:5007 ros2 launch \
    dog_toy_finder_vision stereo_vision.launch.py pipeline:=stereo-net

# use a different physical measurement config (including its pipeline key)
ros2 launch dog_toy_finder_vision stereo_vision.launch.py \
    config_path:=/workspace/data/vision/my_calibration.yaml

# depth pipeline only: keep cameras and depth, skip the detector node
ros2 launch dog_toy_finder_vision stereo_vision.launch.py vision:=false
```

## Test without ROSA

With the launch above running:

```bash
python3 /workspace/scripts/vision_test.py "red ball"
python3 /workspace/scripts/vision_test.py ""   # describe the scene
```

It waits for `/vision/ask` to be discovered, publishes one request, and prints
the full `/vision/result` JSON.

## Tuning

- `rate` controls how often each eye is sampled (default 2 Hz). Higher rates
  need a stronger Wi-Fi link.
- `stereo:=false` skips cameras/depth pipeline, `stereo_proc:=false` skips
  disparity/point cloud, and `vision:=false` skips the vision node.
- Tune `open_vocab.confidence_threshold`, `min_disparity`, `max_disparity`, and
  `max_vertical_delta_px` in the YAML when calibration or lighting makes
  left/right matches noisy.
- `approximate_sync:=true` is the default because the eyes are not
  hardware-synchronised.
- At 640x480 the ~900 KB colour frames are often dropped by DDS. If you raise
  width/height, scale both eyes' `fx`, `fy`, `cx`, `cy` and every physical
  measurement in the detector YAML accordingly.

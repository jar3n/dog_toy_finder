# Full system test and evaluation guide

This guide covers flashing every firmware, bringing up the ROS 2 stack, and
running a complete evaluation of the robot finding a given pet toy. Both the
LLM (ROSA) planner and the autonomous planner are exercised and compared
using the shared CSV/evaluation tools.

## 1. Prerequisites

- Docker + Docker Compose (the `ros2` image is built from `docker/ros2/Dockerfile`).
- PlatformIO (`pio`) for the ESP32-CAM, Pico SDK toolchain for the Pico.
- A 2.4 GHz Wi-Fi network reachable by the Pico, both ESP32-CAMs and the
  computer.
- A toy (e.g. a red ball) and a clear floor area.

Build the ROS 2 image once:

```bash
cd docker
docker compose build
```

The image includes Pillow for JPEG conversion, but open-vocabulary and
dense-stereo inference run on the computer, not in Docker. Start both host
services in the background before the vision node:

```bash
cd /workspace   # or the repository root on the host
./scripts/start_host_vision_services.sh
```

Or start them individually with `./scripts/start_yolo_service.sh` and
`./scripts/start_stereo_service.sh`. On first run the scripts create
`software/host_vision/.venv`, install CPU torch/ultralytics/transformers, and
prepare all supported weights (`yolov8s-world.pt`, `yoloe-26s-seg.pt`,
`IDEA-Research/grounding-dino-tiny`) and depth repositories under
`software/host_vision/models/`. The services serve HTTP on `YOLO_SERVICE_URL`
(default `http://localhost:5006`) and `STEREO_SERVICE_URL`
(default `http://localhost:5007`). No model variable is needed: the vision node
or `vision_eval` selects one detector (`yolo_world`, `yoloe_26`, or
`grounding_dino`) and one depth model (`lite_any_stereo`,
`fast_foundation_stereo`, or `rt_igevpp`) with `POST /configure` from the vision
YAML. Stop both with `./scripts/stop_host_vision_services.sh`. Ollama is only
needed for the ROSA/planning comparisons; vision does not use it.

## 2. Flash the Pico firmware

```bash
cd firmware/pico_microros
# Create the local Wi-Fi config (git-ignored) from its template:
../../scripts/setup_firmware_config.sh
# Set the SSID/password in config/wifi_config.h. Then edit the committed
# configs in place: ros_config.h (agent IP/port), encoder_config.h,
# motor_config.h, cmd_vel_config.h, imu_config.h, ir_obstacle_config.h,
# status_led_config.h, and pinout.h.
```

Build:

```bash
cd ../../   # repo root
firmware/scripts/pico_build/build.sh
```

The UF2 is staged at `firmware/pico_microros/build/artifacts/dtf_pico_fw.uf2`.
Hold BOOTSEL on the Pico, plug it in, then copy the UF2 to the mounted drive.
The built-in LED blinks while the firmware starts up, turns solid once the
control loop is running with every required device up, and stays off if any
initialization step failed (see `config/status_led_config.h`).

The Pico waits indefinitely for Wi-Fi and for the micro-ROS agent, logging one
connect message for each. While it waits the LED keeps blinking; a power cycle
is the only way to reboot. If `docker compose logs micro_ros_agent` shows
repeated 23-byte pings from `client_key: 0x00000000` but no `/dtf_pico` node,
the custom transport is framed and the agent cannot answer it; see
`firmware/pico_microros/udp_transport/README.md`.

After flashing/rebooting the Pico, verify that exactly one micro-ROS session is
in the graph before starting any motion test:

```bash
docker exec -it rosa-ros2 bash -lc \
  'source /opt/ros/humble/setup.bash; /workspace/firmware/scripts/check_pico_graph.sh'
```

The firmware uses a stable client key so reboots reuse one agent session. If
the check reports duplicates from an older firmware, restart the micro-ROS
agent once to discard the stale sessions, then rerun the check.

Geometry defaults (Module 8 course robot): wheel diameter 0.065 m, wheel
separation 0.133 m, 4320 counts/rev. Refine in `encoder_config.h` and
`cmd_vel_config.h` for your chassis.

## 3. Flash the ESP32-CAM (stereo eyes)

```bash
cd firmware/esp_cam
cp wifi_config.example.h wifi_config.h   # fill in SSID/password (2.4 GHz only)
```

Flash the left eye and the right eye (PlatformIO):

```bash
pio run -e esp32cam_left  -t upload
pio run -e esp32cam_right -t upload
```

Or with the Arduino IDE: open `esp32_cam_stereo.ino`, select board
"AI Thinker ESP32-CAM", set `CAMERA_SIDE` to `"left"` / `"right"`, and upload.

Note the printed IPs / mDNS names (`esp32cam-left.local`, `esp32cam-right.local`).

## 4. Start the ROS 2 stack

A launcher opens one pane per component. On a desktop with Konsole
available it uses a single Konsole window with split panes; otherwise it falls
back to tmux:

```bash
# on the host:
./scripts/launch_all.sh
# or, already inside the ros2 container:
./scripts/launch_all.sh

# start the stack and open keyboard manual drive in the same terminal session:
./scripts/launch_all.sh --manual
```

All software parameters for the evaluation run (bringup geometry, health
timeouts, camera URLs/intrinsics, the detector config path, vision pipeline
choice, map/toy settings, web-map port, manual drive speeds, and
the ROSA environment) live in
`scripts/full_system_eval.conf`. Set `VISION_PIPELINE` there to `triangulation`
(two-eye detection and triangulation) or `stereo-net` (one-eye detection plus dense
stereo depth; start both host services first) for the live `/vision/ask` node.
The live pipeline can also be set with the top-level `pipeline` key in
`vision_detectors.yaml`; the committed defaults select `stereo-net` with
`grounding_dino` and `fast_foundation_stereo`. The launch arg `pipeline:=...`
wins over `VISION_PIPELINE`, which wins over the YAML key. Offline
`vision_eval` instead runs the full model matrix by default; pass
`vision_eval --pipeline NAME` to
evaluate one pipeline's matrix, or repeatable `--detector` / `--depth-model`
flags to restrict it. `launch_all.sh` sources
that file and passes each value to its launch file. Edit the file for a run,
pass a different file as the first argument, or override one value from the
environment (`WEBMAP_PORT=9000 ./scripts/launch_all.sh`). `--manual` adds and
selects a `manual` pane/window without editing the config; setting
`MANUAL_DRIVE=true` in the config does the same for every launch.
`./scripts/launch_all.sh --dry-run` prints the exact commands without starting
anything. `--konsole` / `--tmux` force the launcher; `KONSOLE=true` in the
config makes Konsole the default.

Konsole mode needs the security-sensitive D-Bus API enabled so panes can run
their commands:

```bash
mkdir -p ~/.config
cat > ~/.config/konsolerc <<'EOF'
[KonsoleWindow]
EnableSecuritySensitiveDBusAPI=true
EOF
```

Stop everything by pressing Ctrl+C in the `launch_all.sh` terminal; that
tears down the whole stack (tmux/Konsole panes and docker containers).

Alternatively, start the pieces by hand. On the host:

```bash
cd docker
docker compose up -d micro_ros_agent
```

In the ROS 2 container:

```bash
docker compose run --rm ros2
cd /workspace/software/ros2_ws
colcon build --symlink-install
source install/setup.bash

# Terminal A: robot stack (odometry + EKF)
ros2 launch dog_toy_finder_bringup robot.launch.py

# Terminal B: stereo vision + live detector (rectified pair, /vision/ask)
# For capture-only comparison, add vision:=false; vision_capture needs
# only /stereo/{left,right}/image_rect_color and waits for a fresh pair.
ros2 launch dog_toy_finder_vision stereo_vision.launch.py \
    left_url:=http://esp32cam-left.local/capture \
    right_url:=http://esp32cam-right.local/capture \
    config_path:=/workspace/software/ros2_ws/src/dog_toy_finder_vision/config/vision_detectors.yaml \
    pipeline:="stereo-net"      # or omit to use the committed defaults
```

Check data flow:

```bash
ros2 topic hz /joint_states
ros2 topic hz /imu/data
ros2 topic hz /stereo/disparity
ros2 topic echo /odometry/filtered --once
```

If any sensor (Pico IMU, encoders, IR, either camera eye, or the fused
odometry) stops publishing, the health monitor started by the bringup launch
logs an ERROR on `/rosout`. Watch for failures with:

```bash
ros2 topic echo /rosout | grep FAILED
```

### 4.1 Manual drive mode (keyboard)

The easiest way is to start (or restart) the whole stack with manual mode
already open:

```bash
./scripts/launch_all.sh --manual
```

That starts every component and creates a `manual` pane/window (the keyboard
driver, terminal in cbreak mode) plus a `shell` pane/window with a normal
terminal. The shell is selected on attach so ROS commands can be typed freely.
Switch to `manual` to drive, then press `Q` there to stop driving.

- **tmux:** `Ctrl-b m` selects `manual`; `Ctrl-b s` selects `shell`,
  `Ctrl-b b` selects `bringup`, and `Ctrl-b w` lists windows.
- **Konsole:** use the split-view focus shortcut (Shift+Right / Shift+Left by
  default) to move between the `shell` and `manual` panes.

With only the bringup stack running (micro-ROS agent + `robot.launch.py`), the
manual node can also be started on its own:

```bash
# on the host, opens the ros2 container with a TTY:
./scripts/manual_drive.sh

# or inside the ROS 2 container:
ros2 run dog_toy_finder_motion manual_drive
```

| Key | Action |
|---|---|
| `W` / Up | drive forward |
| `S` / Down | drive backward |
| `A` / Left | turn left |
| `D` / Right | turn right |
| Space | stop now |
| `Q` | stop and quit |

Manual mode never drives and turns at the same time: each command sets one
axis and clears the other, so a `Twist` cannot contain both. Hold a key to keep
moving (keyboard auto-repeat); releasing it stops the robot after
`key_timeout` (default 0.6 s). If a longer keyboard repeat delay causes
stutter, raise it:

```bash
ros2 run dog_toy_finder_motion manual_drive --ros-args -p key_timeout:=0.8
# also available: -p linear_speed:=0.10 -p angular_speed:=0.4
```

When manual drive is started by `launch_all.sh`, set the same values through
`MANUAL_LINEAR_SPEED`, `MANUAL_ANGULAR_SPEED`, `MANUAL_KEY_TIMEOUT`, and
`MANUAL_PUBLISH_RATE` in `scripts/full_system_eval.conf` instead.

Manual drive publishes `/cmd_vel_manual`, not `/cmd_vel`. The bringup
`cmd_vel_mux` owns `/cmd_vel` and gives manual commands priority over
autonomous ones, so no second publisher can fight the keyboard. Check which
source currently has control with:

```bash
ros2 topic echo /cmd_vel_source
```

The mux holds zero for a short release window after manual input stops before
autonomous commands may resume; tune it with the `CMD_VEL_*` values in
`scripts/full_system_eval.conf`. It also blocks non-zero manual or autonomous
commands while `/odometry/filtered` is missing or stale
(`CMD_VEL_ODOMETRY_TIMEOUT`), so the EKF must be healthy before the robot moves.

The Pico's IR reflex still vetoes forward commands while the sensor sees an
obstacle, and the 500 ms `/cmd_vel` watchdog still stops the motors if command
publishing stops. Turns and reverse pass through the IR veto.

## 5. Run the full test evaluation

All evaluation parameters (target, search step distances, run IDs, CSV paths,
and data collection) have defaults in `scripts/full_system_eval.conf`. The
commands below show those defaults literally; edit the config or substitute your
own values for a different run. Run them from the repo root:

```bash
cd /workspace
```

### 5.1 LLM (ROSA) planner

ROSA has exactly seven tools: `forward`, `reverse`, `turn_left`, `turn_right`,
`scan`, `find_nearest_frontier`, and `drive_to_toy`. The four primitive tools are
the only way the robot drives. For a find task the model extracts the named toy
from the prompt and calls `scan(target)`, which spins the robot 360 degrees in
eight 45-degree stops and takes a fresh stereo pair at each stop. Every capture
records the toy's position and notes any object vision reports blocking the
centre of the path. Obstacle positions are approximate because the vision
answer names the blocker but does not measure its own range; ROSA places it a
conservative 0.8 m ahead at capture time and merges it into the planning map. If
it finds a toy, `scan` only reports the position; the model calls
`drive_to_toy()` to follow an obstacle-free route toward it using the motion
primitives. Arrival is confirmed when the mapper publishes a fresh IR,
stereo-depth, or multi-sensor obstacle source on `/map_sources` (100, 75, or 85)
beside both the robot and the recorded toy; toy, vision-only, and vision-free
sources (60, 70, 65) do not count. `/map` itself now carries occupancy
probability, not source labels. The Pico IR forward veto still protects the
motors but is not the arrival signal. If no match is visible, the model calls
`find_nearest_frontier()` to report a safe frontier near known-free and unknown
cells on the mapping node's `/map`, drives there with primitives, then calls
`scan(target)` again.
Routes inflate definite obstacles (occupancy 100) by the robot footprint (0.16 m
wide, 0.18 m long by default, plus 0.03 m margin). Unknown cells and cells with
probabilistic free evidence (occupancy 1..99) stay traversable but expensive:
cost rises with occupancy probability, so D* Lite prefers high-confidence free
space while still allowing exploration into less certain areas. The Pico IR
reflex remains the final collision layer for obstacles the map does not yet
describe.
Vision processing, frontier finding, clearance-aware primitive commands, and
hidden toy/obstacle state are handled behind those tools; there are no separate sensor, map,
navigation, or failsafe tools. The vision node must be running first (see
section 4), otherwise each stereo-pair check times out. Frontier finding
requires the mapping node from section 8; without `/map`,
`find_nearest_frontier()` reports that it cannot find a frontier.

```bash
cd /workspace/software/rosa_agent
# compare several models on one prompt and save the comparison rows:
python3 -m rosa_agent --compare "llama3.2,mistral,qwen2.5" --prompt "Find the red ball." \
    --output-csv "/workspace/data/planning/plan1/planning_trials.csv" --run-id "plan1"
# add planning ground truth from gt_planning.json (optional):
python3 -m rosa_agent --compare "llama3.2,mistral,qwen2.5" --prompt "Find the red ball." \
    --output-csv "/workspace/data/planning/plan1/planning_trials.csv" --run-id "plan1" \
    --gt-json "gt_planning.json"
# or interactive:
python3 -m rosa_agent --output-csv "/workspace/data/planning/plan1/planning_trials.csv" --run-id "plan1"
```

In the interactive session, ask for a find task ("Go find the green ball toy");
the agent calls `scan("green ball")` and then `drive_to_toy()`, which reports
whether `/map_sources` confirmed arrival from a fresh IR/depth/agreement source.
If the scan finds nothing, the agent
calls `find_nearest_frontier()`, drives there with motion primitives, and calls
`scan("green ball")` again. Each move has its own approval; the whole toy
approach is approved once. Ctrl-C stops it. The prompt tells the model to stop
when `find_nearest_frontier()` reports no frontier or no `/map`.

For repeatable runs use the autonomous node (5.2). The toy-search harness
(5.3) runs the same search loop through the experiments launch file, and the
data collector (5.4) records poses and images for offline analysis.

### 5.2 Autonomous (deterministic) planner

```bash
ros2 launch dog_toy_finder_planning autonomous_search.launch.py \
    target:="red ball" side:=0.5 \
    side_increment:=0.5 loops:=3 \
    max_time:=120.0 output_csv:=/tmp/autonomous_search.csv \
    run_id:=auto1 found_distance:=0.4 \
    find_all:=false \
    toy_forward_distance:=0.6 \
    toy_merge_radius:=0.15 \
    escape_distance:=0.3
```

### 5.3 Toy-search harness (baseline)

```bash
ros2 launch dog_toy_finder_experiments toy_search.launch.py \
    target:="red ball" pattern:=square side:=0.5 \
    side_increment:=0.5 loops:=3 \
    max_time:=120.0 output_csv:=/tmp/toy_search.csv \
    run_id:=run1 found_distance:=0.4 \
    find_all:=false \
    toy_forward_distance:=0.6 \
    toy_merge_radius:=0.15 \
    escape_distance:=0.3
```

### 5.3.1 Demo: find all toys

The demo workflow searches for every toy in the environment instead of
stopping at the first one. Set `AUTO_FIND_ALL=true` (or `TOY_FIND_ALL=true`)
in `scripts/full_system_eval.conf` and run section 5.2 or 5.3 as above. The
`target` accepts a comma-separated list, so several toy kinds can be searched
in one run — e.g. `EVAL_TARGET=red ball,blue bone`. The robot sweeps the same
expanding-square coverage, homes on each visible toy, records it, backs up
`escape_distance` (default 0.3 m), and keeps searching until the loops/time
budget end. Each found toy is labelled with the target that found it. The
summary prints `toys_found` with every estimated position, and the map shows
each toy as an occupied cell plus a sphere. "All toys" means all toys inside
the swept area — coverage sized with `side`/`side_increment`/`loops` decides
what area that is.

To re-run the demo, reset as described in section 6 (place the robot back at
the start, restart bringup/mapping, new `run_id`/`output_csv`).

### 5.4 Collect richer data (optional)

```bash
ros2 launch dog_toy_finder_data collect.launch.py \
    output_dir:=/tmp/dog_toy_dataset run_id:=run1 \
    record_images:=true \
    image_every:=5 \
    record_disparity:=false
```

### 5.5 LLM comparison trials

Vision and planning comparisons share the `dog_toy_finder_data.llm_trials` CSV
schema and scoring tools. **Vision comparison is capture-first**: save several
fresh rectified left/right shots of each scene with operator-measured ground
truth, then replay all shots offline. See the
[vision comparison guide](vision_comparison_guide.md) for the full step-by-step
workflow; live planning-model comparison is covered in the
[planning comparison guide](planning_comparison_guide.md).

Trial data is stored in the repository's `data/` folder, next to `hardware/`
and `software/`: `data/vision/captures/`, `data/vision/vision_eval_*.csv/json`
and `data/planning/<run_id>/`. Inside the ROS 2 container those paths are under
`/workspace/data`. Pilot runs use the sibling
`/workspace/data/vision/pilot_captures/` directory instead; add `--pilot` to
both `vision_capture` and `vision_eval`. Pilot captures stay in that tree, while
each `vision_eval` invocation creates a fresh folder under
`/workspace/data/vision/` for everything it generates (named
`pilot_vision_eval_*` for pilot runs). Explicit output paths still override the
defaults.

Calibrate the stereo pair first with
[camera_calibration.md](camera_calibration.md); put the printed per-eye rectified
intrinsics and baseline in the detector YAML. `scripts/full_system_eval.conf`
reads them from that file for the launch arguments. The same calibration run
writes a JSON file with both eyes' `K` matrices and the solved rotation; set
`STEREO_CALIBRATION_FILE` before launching so `stereo_camera_node` publishes the
per-eye `K/D/R/P` and `image_proc` rectifies with the real geometry. Without it,
the node publishes each eye's configured intrinsics with identity rectification.

For vision, use your measured camera YAML at
`/workspace/software/ros2_ws/src/dog_toy_finder_vision/config/vision_detectors.yaml`
and select `triangulation` or `stereo-net` for the live node (or use
`pipeline:=...` on the launch command). For live `/vision/ask`, the detector
backend in `open_vocab.detector` is shared by both pipelines and `stereo-net`
also uses one backend from `stereo-net.model`. Offline `vision_eval` ignores
those selections and sweeps every detector for `triangulation` and every
detector/depth pair for `stereo-net`. `triangulation` needs only the host
detector service; `stereo-net` also needs the host dense-stereo depth service.
The
live vision node is not needed for capture; terminate it (or launch
`stereo_vision.launch.py` with `vision:=false`) and leave the rectified stereo
pipeline running. Then save several labelled shots of one scene:

```bash
cd /workspace

ros2 run dog_toy_finder_vision vision_capture \
    --target "red ball" \
    --shots "3" \
    --run-id "capture_run1" \
    --output-dir "/workspace/data/vision/captures" \
    --config "/workspace/software/ros2_ws/src/dog_toy_finder_vision/config/vision_detectors.yaml" \
    --timeout "20.0"
```

`vision_capture` waits for each fresh matched
`/stereo/{left,right}/image_rect_color` pair; `--shots "3"` saves three pairs,
each with frames newer than the previous pair. Measure `distance_m` along the
optical axis (normal to the optical plane) and `center_offset_m` from the
optical-axis center in that plane; positive offset means robot-left (ROS `+y`).
The command above is interactive: it prompts once per scene for
`center_offset_m along optical plane (+left)` and `distance_m along optical
axis (normal)`, computes `lateral_bearing_deg = atan(offset / depth)`, then
suggests a `capture_id` built from the toy name and those measurements (for
example `red_ball_d1p15_op0p244`). Press Enter to accept the suggestion or type
a custom ID. Use `--not-visible` for an empty frame (the suggestion becomes
`red_ball_absent`), plus `--obstacle` and `--notes` where needed. For
non-interactive scripts, `--capture-id` is not available; the same generated ID
is used automatically, and `--depth-m` plus `--center-offset-m` are required for
a visible target. `--bearing-deg` is still accepted for older scripts instead of
the offset. Each call writes:

```text
/workspace/data/vision/captures/capture_run1/<capture_id>/scene.json
/workspace/data/vision/captures/capture_run1/<capture_id>/shot_01/left.jpg
/workspace/data/vision/captures/capture_run1/<capture_id>/shot_01/right.jpg
/workspace/data/vision/captures/capture_run1/<capture_id>/shot_01/meta.json
/workspace/data/vision/captures/capture_run1/<capture_id>/shot_02/...
/workspace/data/vision/captures/capture_run1/<capture_id>/shot_03/...
```

`scene.json` and each shot's `meta.json` contain the operator's ground truth:
`distance_m` along the optical axis, `center_offset_m` from the optical-axis
center, and the computed `lateral_bearing_deg`; all shots of a scene share those
values. `--shots "1"` keeps the older flat layout with `left.jpg`, `right.jpg`,
and `meta.json` directly in `<capture_id>/`. Both pipelines emit those same
three values in every live answer. Repeat with a new suggested or custom
`capture_id` for each scene. After the capture phase, replay every saved shot
offline with no camera topics or ROS graph. One `vision_eval` command runs the
full matrix in the same shuffled order: every detector for `triangulation`
first, then every detector/depth pair for `stereo-net`. The host detector
service and depth service must already be running; keep one detector and one
depth model active at a time. Between runs, `vision_eval` unloads the host
models and caches so the next configuration starts with fresh weights; the HTTP
service processes stay running. A seed is printed and recorded in every summary
when omitted, and is reused for all runs:

```bash
ros2 run dog_toy_finder_vision vision_eval \
    --captures-dir "/workspace/data/vision/captures" \
    --tolerance "0.25" \
    --bearing-tolerance "5.0" \
    --seed "1234"
```

Pass `--pipeline triangulation` or `--pipeline stereo-net` to evaluate one
pipeline's whole matrix. Repeatable `--detector NAME` and `--depth-model NAME`
flags narrow the matrix; with one configuration left, the generic
`vision_eval_*` names are kept. The default matrix writes one output trio per
run (for example `vision_eval_triangulation__yolo_world_*` and
`vision_eval_stereo-net__yolo_world__lite_any_stereo_*`), a combined
`vision_eval_all_trials.csv`, and a `vision_eval_all_summary.json` index.
Explicit output paths are suffixed per run before the file extension.

Every run also writes annotated detection images under
`vision_eval_overlays/<run_key>/<run_id>/<capture_id>/...`: the model's selected
box is green, its centre is a cyan cross, and the operator bearing appears as a
yellow dashed guide on the left eye. A missed target is labelled `NOT SEEN`, and
the saved capture JPEGs are never changed. Use `--overlays-dir DIR` to relocate
the images or `--no-overlays` to skip them; the per-run summary records
`overlay_count` and `overlay_images`.

One scored row is written per model per object per shot in each run's CSV.
Every recorded object is queried: the primary toy plus each `additional_objects`
entry, with its own ground truth. A single-object scene captured with
`--shots "3"` contributes three rows with `ask_id` values ending
`_shot_01`, `_shot_02`, and `_shot_03`; additional objects append
`__additional_01` and so on. The trial CSV schema is unchanged. For
`triangulation`, `model` is the detector name and matched detections carry
`method=triangulation` plus `distance_source=stereo_triangulation`. For
`stereo-net`, `model` is the dense depth model name, `detector_model` records the
one-image detector, and answers carry `method=stereo-net` plus
`distance_source=dense_stereo_depth`. `method=ml` is only used by legacy rows.
Ground truth is copied from each shot's `meta.json`, including per-object
measurements, and scored columns are written immediately. Each per-run summary
manifest records the pipeline, detector/depth backends, `run_key`, the shared
`shuffle_seed`, `shot_order` (paths relative to `--captures-dir`), `scene_order`,
`shots_per_scene`, and `objects_per_scene` so the shuffled scene order and the
shot order inside each scene can be reproduced. The combined CSV contains every
matrix run's rows for paired analysis; the combined manifest lists all runs,
their output paths, and host model unload statuses.

Planning rows are written by ROSA (section 5.1) to `/workspace/data/planning/plan1/planning_trials.csv`. The
`gt_*` columns stay blank unless `ROSA_GT_JSON` points at a JSON file. A flat
object applies to every model; the per-model/prompt form is documented in
`software/rosa_agent/README.md`.

Score a trial CSV after any manual ground-truth annotation:

```bash
ros2 run dog_toy_finder_data llm_trials score "/workspace/data/vision/vision_eval_<timestamp>_seed_<seed>/vision_eval_all_trials.csv"
ros2 run dog_toy_finder_data llm_trials score "/workspace/data/planning/plan1/planning_trials.csv"
ros2 run dog_toy_finder_data llm_trials aggregate "/workspace/data/planning/plan1/planning_trials.csv" --json
```

`score` writes `<name>_scored.csv` and prints per-model latency, error count,
ground-truthed row count, per-field accuracy, distance/bearing error, and mean
score. The combined CSV already holds every matrix run for paired analysis; the
per-run CSVs remain available for single-model inspection. Create an
empty template for data collected another way with
`llm_trials template --kind vision|planning --models ... --output ...`: for
vision use the detector name for `triangulation` rows or the dense depth model name
for `stereo-net` rows.

## 6. Reset and run again

The autonomous and toy-search nodes are one-shot: each launch runs one search
and exits. The search stops by itself when the target is found (visible and within
`found_distance`), printing `found: True` and writing
its CSV. The ROSA planner (section 5.1) is interactive instead — the operator
drives and stops it.

To run the test again from the same starting spot:

1. Physically place the robot back at the start mark, facing the same way.
2. **Restart the bringup and mapping nodes** (in `launch_all.sh`, the
   `bringup`, `mapping`, and `webmap` panes). This zeroes the EKF/odometry
   frame at the new pose and clears the occupancy map and toy markers.
   Without this, poses and the map keep accumulating from the previous run.
   The vision pane can stay up.
3. Give each run its own `run_id` and `output_csv` in
   `scripts/full_system_eval.conf` — the search nodes overwrite the CSV file
   on every run, so reusing a path destroys the previous run's log.
4. Run section 5.2 or 5.3 again. The search starts from `x=0, y=0` in the
   fresh odometry frame.

## 7. Evaluate

```bash
ros2 run dog_toy_finder_experiments evaluate_runs "/tmp/toy_search.csv" "/tmp/autonomous_search.csv"
ros2 run dog_toy_finder_data dataset_summary "/tmp/dog_toy_dataset/run1"
ros2 run dog_toy_finder_data llm_trials score "/workspace/data/planning/plan1/planning_trials.csv"
ros2 run dog_toy_finder_data llm_trials score "/workspace/data/vision/vision_eval_<timestamp>_seed_<seed>/vision_eval_all_trials.csv"

# Post-collection statistics (paired comparisons across models)
ros2 run dog_toy_finder_data llm_trials analyze "/workspace/data/planning/plan1/planning_trials.csv" \
    --confidence "0.95" --output "/workspace/data/planning/plan1/planning_analysis.json"
ros2 run dog_toy_finder_data llm_trials analyze "/workspace/data/vision/vision_eval_<timestamp>_seed_<seed>/vision_eval_all_trials.csv" \
    --tolerance "0.25" \
    --bearing-tolerance "5.0" \
    --confidence "0.95" --output "/workspace/data/vision/vision_eval_<timestamp>_seed_<seed>/vision_eval_analysis.json"
```

Metrics reported: success, time/steps to find, path length, vision call count
and average latency, target-visible rate, final pose. The LLM trial tool reports
vision accuracy per `model` value (detector name for `triangulation`, dense depth
model name for `stereo-net`), distance/bearing error, planning action/argument
matches, latency, errors, and a mean score. `llm_trials analyze` adds confidence
intervals and paired comparisons so differences can be judged after all trials
are collected. For captured trials, `ask_id` is the per-shot ID (scene ID plus
`_shot_NN` for multi-shot scenes), so each pipeline is compared on the same saved
shot; use the recorded `shuffle_seed`, `scene_order`, and `shot_order` to keep
replay order identical across pipelines.

## 8. Viewing the map

The occupancy mapper publishes `/map` (`nav_msgs/OccupancyGrid`) with occupancy
probabilities, `/map_sources` (`std_msgs/Int8MultiArray`) with aligned sensor
provenance, `/tracked_path` (`nav_msgs/Path`), and `/detected_toys`
(`geometry_msgs/PoseArray`) and atomically saves the source grid to
`data/maps/occupancy_map.npz` every 10 seconds and on shutdown. A matching saved
map is restored on startup. **When moving the robot to a new environment,
launch with `reset_map:=true`** (or set `RESET_MAP=true` in
`scripts/full_system_eval.conf` before `launch_all.sh`); that deletes the saved
snapshot and writes a new empty one so no stale map leaks into the new run.
ROSA's `find_nearest_frontier()` reads `/map` to report the free-to-unknown
boundary and can start from an empty map; `drive_to_toy()` reads it to plan
routes around known obstacles that prefer mapped open space and can cross
unmapped cells. Start the browser viewer:

```bash
ros2 run dog_toy_finder_mapping map_webserver
# next line of the log prints the URL, e.g. http://192.168.1.50:8765
```

Open that URL on any computer or phone on the same network. The dependency-free
Canvas2D view updates automatically. Click **Save PNG** to download the current
view to the computer running the browser; **Reset view** restores the zoom and
centre.

`/map` values are occupancy probabilities: `-1` unknown, `0` certain free,
`1..99` probable free (higher means riskier), and `100` definite occupied.
Certain free means the robot drove there, the square is within 5 cm ahead, or a
real IR reading reported no obstacle. Vision/depth free evidence decays
exponentially with distance to a 10% free floor, so it never claims certainty.
Colours on the
viewer distinguish where a cell came from using the aligned `/map_sources`:

| Colour | `/map_sources` value | Source |
|---|---|---|
| red | `100` | IR only |
| blue | `70` | vision only |
| purple | `75` | depth map only |
| orange | `85` | two or more sensors agree |
| green cells | `60` | occupied by a detected toy |
| light blue | `65` | vision-derived probable free space |
| white floor | `0` | certain free space |
| bright green sphere | `/detected_toys` pose | vision toy detection (vision pipeline answers fused by median) |

Vision obstacles expire after `vision_timeout` (default 5 s), so blue/orange
blocks reflect recent detector results rather than old ones. The purple depth
layer comes from the disparity map of the same rectified pair the vision answer
used; each new map replaces the depth-derived cells it measures instead of
accumulating them, so overlapping scans do not stack stale depth noise.
Valid depth hits are definite occupied cells; space before a hit is only
probabilistically free and never overrides a certain-free square. Free evidence
decays exponentially with distance (`vision_free_decay_m`, default 0 = one third
of `depth_map_max_range`), and that same distance-derived value weights the new
sample when it is averaged with older evidence: a nearby update is trusted more
than a faraway one. Only squares covered by a valid ray update: a pixel with no
usable depth provides no data and leaves every square unchanged, and a square
with earlier sensor evidence is never returned to unknown. If a later scan
measures a cell whose free estimate is still recent, the two estimates are
averaged with known same/nearer neighbour evidence; a stale estimate is replaced
by the new measurement (`vision_free_recent_window_s`, default 10 s, and
`vision_free_neighbor_weight`, default 1.0). Neighbour obstacles pull a square's
free probability down, while evidence from cells farther from the robot is
ignored so the square just before a hit is not penalised. Only the nearest valid
sample per ground ray is trusted, and nothing beyond a definite hit in the same
frame or an IR obstacle is written as free or occupied because the cameras
cannot see through walls. A ray at or beyond `depth_map_max_range` is not a hit:
it can add weak free evidence before the boundary but never marks the boundary
square as an obstacle. Depth-only obstacles use hysteresis
(`depth_hit_confirmations`, default 1, and
`depth_clear_confirmations`, default 3): a clear ray must be seen three times in
a row before a depth square is released, so vision-only squares do not flicker
between occupied and free on one noisy scan. A nearer hit that contradicts an
older, farther depth hit recorded from the same pose (within 0.05 m and 10 deg)
needs one extra confirmation, so a stationary robot cannot replace a known wall
with a single closer ghost; moving the robot makes the new ray fresh evidence.
IR is the highest-trust source: IR-backed
cells are authoritative, and vision, depth, and toy evidence never overwrite or
weaken their source label or occupancy. A square the robot actually drove through
is certain free and heavily distrusts vision-derived obstacle labels: vision,
depth, and toy hits cannot relabel it, while a real IR hit still wins. Each IR
hit stores the robot pose and
heading that saw it. A clear IR reading revises an old square only when the robot
returns within `ir_revisit_position_tolerance_m` (default 0.30 m) of that pose
and is still facing roughly the recorded heading (`ir_clear_yaw_tolerance_deg`,
default 30 deg); among those cells, only ones within `ir_clear_radius_m`
(default 0.15 m, below `obstacle_range`) of the current robot position clear, so
the nearest squares go first after an obstacle is moved. Turning away, staying far away, or seeing
vision/depth clear space leaves the old IR square intact; driving through it
still marks it free. Disable the depth layer with
`use_depth_map:=false`. Toy cells are a separate occupied source
(`60`) so they stay visually distinct from obstacles and are never mistaken for
an IR or vision detection. Toy spheres use the
fused detectors' median `distance_m` as the distance ahead and the median
`lateral_bearing_deg` for the lateral angle (degrees from the optical axis,
positive = robot-left / ROS `+y`). No coarse side label is emitted or accepted.
If `distance_m` is missing or zero, the fallback `toy_forward_distance`
(default 0.6 m) is used. Markers are merged
within `toy_merge_radius` (default 0.15 m), and each toy marks a
`(2 * toy_occupancy_radius + 1)` square of cells (default radius `1`, a 3x3
patch). Tune these with:

```bash
ros2 launch dog_toy_finder_mapping mapping.launch.py \
    toy_forward_distance:=0.4 toy_merge_radius:=0.2 \
    toy_occupancy_radius:=2 vision_timeout:=3.0
```

## 9. Unit tests

```bash
cd /workspace/software/rosa_agent && python3 -m unittest discover -s tests
cd /workspace/software/ros2_ws/src/dog_toy_finder_planning && python3 -m unittest discover -s tests
cd /workspace/software/ros2_ws/src/dog_toy_finder_motion && python3 -m unittest discover -s tests
cd /workspace/software/ros2_ws/src/dog_toy_finder_data && python3 -m unittest discover -s tests
cd /workspace/software/ros2_ws/src/dog_toy_finder_vision && python3 -m unittest discover -s tests
cd /workspace/software/ros2_ws/src/dog_toy_finder_mapping && python3 -m unittest discover -s tests
```

End-to-end search workflow tests (fake robot + scripted vision, no hardware
needed) live in `tests_e2e/`:

```bash
./scripts/run_e2e_tests.sh                 # everything (several minutes)
./scripts/run_e2e_tests.sh note_found homing # two deterministic scenarios
./scripts/run_e2e_tests.sh rosa_scan rosa_none # scan/frontier scenarios
```

## Notes

- Keep `ROSA_REQUIRE_APPROVAL=1` during development to avoid unintended motion.
- The Pico's 500 ms `/cmd_vel` watchdog stops the robot if the computer or
  Wi-Fi link stalls.
- The Pico also runs a local IR reflex: while the forward-facing sensor sees an
  obstacle, it replaces a positive linear `/cmd_vel` command with zero. It
  never generates a motor command of its own; turns and reverse pass through
  unchanged, so ROSA can use its `turn_left`, `turn_right`, and `reverse`
  primitives to get out of a blocked spot. This works without Wi-Fi. The
  sensor is set to roughly 5 cm of reach in front of its mount, which is 0.12 m
  ahead of `base_link`; the map therefore marks IR obstacles at 0.17 m ahead of
  the frame origin. Configure it with `CMD_VEL_IR_REFLEX` in
  `firmware/pico_microros/config/cmd_vel_config.h`.
- ROS knows the sensor state because the Pico mirrors the reflex engage/clear
  messages and the watchdog stop to `/pico/log`
  (`ros2 topic echo /pico/log`) and publishes `/ir_obstacle/detected`, which
  the motion layer subscribes to. A move that is interrupted reports it in the
  ROSA tool result; ROSA has no separate failsafe tool and handles escape with
  its ordinary motion primitives.
- Toy cells in `/map` are map memory for display; the local IR reflex is what
  prevents the robot from driving into an obstacle or toy. Do not rely on the
  map alone for collision avoidance.
- All geometry values must agree between `encoder_config.h`,
  `cmd_vel_config.h`, `robot.yaml`, and the launch defaults.

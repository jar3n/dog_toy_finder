# Mapping

`dog_toy_finder_mapping` builds a lightweight 2D occupancy map so the robot can
track where it has been.

## Topics

| Topic | Type | Source |
|---|---|---|
| `/map` | `nav_msgs/OccupancyGrid` | `occupancy_mapper` |
| `/tracked_path` | `nav_msgs/Path` | `occupancy_mapper` |
| `/detected_toys` | `geometry_msgs/PoseArray` | `occupancy_mapper` |

## Run

```bash
ros2 launch dog_toy_finder_mapping mapping.launch.py
```

Cells the robot travels through are marked free (`0`); unknown cells stay `-1`.
Obstacle cells encode which sensor reported them so the browser can colour them
separately:

| `/map` value | Meaning | Browser colour |
|---|---|---|
| `-1` | unknown | not drawn |
| `0` | free floor | white |
| `60` | toy (occupied space) | green |
| `70` | vision only | blue |
| `75` | depth map only | purple |
| `85` | two or more sensors agree | orange |
| `100` | IR only | red |

Vision contributes only while a result is fresh: a `/vision/result` with a
non-`none` `obstacle_ahead` marks a 5x5 cell block at `vision_obstacle_range`
(default 0.8 m) ahead, and expires after `vision_timeout` (default 5 s). IR
marks a 3x3 block at `obstacle_range` (default 0.17 m). That default is the
IR sensor's 0.12 m mounting offset from `base_link` plus its ~0.05 m detection
reach. When both sensors report an obstacle at the same time, the near and far regions are both marked
`85` so the fusion is visible. The map is published at 1 Hz; vision can be
disabled with `use_vision:=false`.

### Depth-map layer

`vision_node` includes a compact `depth_map` in each `/vision/result`. It comes
from the `stereo_msgs/DisparityImage` produced from the same rectified pair the
vision pipeline just processed. The mapper back-projects those samples along
ground-plane rays: cells before a valid depth become free (`0`), cells at the
hit become depth-occupied (`75`), and depth cells that agree with IR or vision
become `85`. Observed pixels with no usable depth clear stale depth cells in
that field of view.

Each new depth map **replaces** the depth-derived cells in its field of view
instead of OR-ing them into the old map. A later scan with an overlapping field
of view therefore cannot stack stale occupied/free cells or amplify disparity
noise; cells outside the new field of view keep their earlier depth state. The
map's pose is taken from the odometry sample nearest the disparity stamp
(`depth_map_pose_tolerance`, default 0.30 s). Disable the layer with
`use_depth_map:=false`.

### Persistent map storage

The mapper keeps the source grid and one mask per obstacle source, not just the
composed `/map` values. That state is written atomically to `map_file`
(default `data/maps/occupancy_map.npz`) every `save_period` seconds and once
more on shutdown. On startup a saved map with matching resolution, size, and
origin is restored so exploration continues where it left off; a missing,
corrupt, or incompatible file is reported and the mapper starts fresh. Saved
maps from before the depth layer (version 1) still load and start with empty
depth masks. Set
`load_on_start:=false` to ignore an existing file, `map_file:=""` to disable
storage, or `save_period:=0` to save only on shutdown.

To start a rerun with an empty map, launch with `reset_map:=true`:

```bash
ros2 launch dog_toy_finder_mapping mapping.launch.py reset_map:=true
```

That deletes the saved snapshot and its stale `.tmp` file before startup, then
writes a fresh empty snapshot so later restarts continue from the new run. The
default is `false`, so ordinary restarts keep the map. With the full-system
helper, set `RESET_MAP=true` (or edit `scripts/full_system_eval.conf`) before
running `./scripts/launch_all.sh`.

ROSA's `find_nearest_frontier()` tool reads `/map`: free cells next to unknown
cells are frontiers for exploration. `drive_to_toy()` also reads it so positive
occupancy cells are avoided when it plans an approach route. `drive_to_toy()`
also uses fresh IR (100), depth (75), or multi-sensor (85) cells near both the
robot and the toy as its arrival signal. The map is an exploration aid, not the
sole collision sensor; the Pico IR reflex still vetoes forward commands in an
emergency while turns and reverse pass through.

`/detected_toys` is a separate `geometry_msgs/PoseArray` layer. When a vision
pipeline answer has `target_visible: true`, the mapper uses its numeric
`lateral_bearing_deg` (degrees from the optical axis, positive = robot-left /
ROS `+y`) and `distance_m` to place the toy in the robot's frame. For
`triangulation`, `distance_m` comes from stereo triangulation. If several detector
answers arrive in one `/vision/result`, bearings and distances are fused by
median. The numeric bearing is the sole lateral measurement; no coarse side
label is emitted or accepted. If no answer provides a usable `distance_m`, the
fallback `toy_forward_distance` (default 0.6 m) is used; estimates are clamped
to `toy_max_distance` (default 5 m). Markers closer than `toy_merge_radius`
(default 0.15 m) are merged.

Each toy also marks a `(2 * toy_occupancy_radius + 1)` square of cells as
occupied with value `60`, so the toy appears as occupied space in `/map`
without being confused with IR, vision, or fused obstacles. The browser draws
those cells green and puts a bright green sphere at the estimated centre.
Toy cells are not cleared when the robot drives nearby; they persist as map
memory.

### Parameters

| Parameter | Default | Purpose |
|---|---|---|
| `resolution` | `0.05` | metres per cell |
| `width`, `height` | `200`, `200` | grid size in cells |
| `origin_x`, `origin_y` | `-5.0`, `-5.0` | world position of cell (0, 0) |
| `obstacle_range` | `0.17` | IR obstacle distance ahead of `base_link` (m): 0.12 m sensor mount + 0.05 m detection reach |
| `vision_obstacle_range` | `0.8` | vision detector obstacle distance ahead (m) |
| `vision_timeout` | `5.0` | seconds a vision result stays fresh (`0` = never expires) |
| `use_vision` | `true` | subscribe to `/vision/result` |
| `use_depth_map` | `true` | consume the `depth_map` payload on `/vision/result` |
| `depth_map_pose_tolerance` | `0.30` | maximum stamp difference when choosing the map pose (s) |
| `depth_map_occupied_radius` | `0` | cells around each depth hit marked occupied (0 = single cell) |
| `depth_map_min_range` | `0.12` | ignore depth samples closer than this (m) |
| `pose_history` | `512` | odometry samples retained for stamp matching |
| `ir_topic` | `/ir_obstacle/detected` | IR obstacle Bool topic |
| `map_file` | `data/maps/occupancy_map.npz` | atomic map snapshot path (empty disables storage) |
| `save_period` | `10.0` | seconds between saves (`0` saves only on shutdown) |
| `load_on_start` | `true` | restore a matching saved map at startup |
| `reset_map` | `false` | delete the saved map at startup and begin a fresh run |
| `publish_period` | `1.0` | seconds between `/map` publishes |
| `toy_forward_distance` | `0.6` | fallback toy distance ahead when no detector gives one (m) |
| `toy_max_distance` | `5.0` | clamp for vision detector distance estimates (m) |
| `toy_merge_radius` | `0.15` | toys within this distance are treated as the same toy (m) |
| `toy_occupancy_radius` | `1` | cells marked around each toy (1 = 3x3) |
| `toy_max_count` | `500` | maximum stored toy markers |

The update and storage logic is pure Python, so it can be checked without a ROS
graph:

```bash
python3 -m unittest discover -s tests -p 'test_*.py'
```

## View the map

The live map is viewed in a browser. The page, styles, and JavaScript live in
`web/` (`index.html`, `style.css`, `app.js`); `map_webserver.py` only serves
those files and the map data. Vendored Three.js files are in `static/`. The
server listens on all interfaces, so any phone, tablet, or computer on the same
network can open it.

```bash
ros2 run dog_toy_finder_mapping map_webserver
# open http://<computer-ip>:8765
# (override with: ros2 run ... map_webserver --ros-args -p port:=9000)
```

The page updates automatically as `/map`, `/tracked_path`, and `/detected_toys`
change and prints the URL to use in the node log. The server exposes
`/map.json`, `/path.json`, and `/toys.json` for the page. Three.js is bundled
in the package, so the viewing computer does not need internet access. Use
**Save PNG** in the page to download the current view to the computer running
the browser (no file is written on the robot computer). **Reset view** returns
the camera to its default angle.

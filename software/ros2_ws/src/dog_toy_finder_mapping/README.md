# Mapping

`dog_toy_finder_mapping` builds a lightweight 2D occupancy map so the robot can
track where it has been.

## Topics

| Topic | Type | Source |
|---|---|---|
| `/map` | `nav_msgs/OccupancyGrid` | `occupancy_mapper` |
| `/map_sources` | `std_msgs/Int8MultiArray` | `occupancy_mapper` |
| `/tracked_path` | `nav_msgs/Path` | `occupancy_mapper` |
| `/detected_toys` | `geometry_msgs/PoseArray` | `occupancy_mapper` |

## Run

```bash
ros2 launch dog_toy_finder_mapping mapping.launch.py
```

`/map` is a **full occupancy probability**, not a source ID:

| `/map` value | Meaning | Viewer colour |
|---|---|---|
| `-1` | unknown | dark grey |
| `0` | certain free | white |
| `1..99` | probable free (occupancy probability in percent) | blue ramp |
| `100` | definite occupied | source colour from `/map_sources` |

Only certain squares are occupancy `0`: cells the robot has travelled through,
the cell `certain_front_distance_m` (default 0.05 m) ahead of it, and the 3x3
patch ahead of the IR sensor when it explicitly reports no obstacle. Unknown
cells stay `-1`. Vision and depth never claim 100% free: a missed detection
must not be read as certain clear floor. Their free evidence is probabilistic:

```
p_free = max(vision_free_min_probability, 1 - distance_from_robot / range)
occupancy = round(100 * (1 - p_free))
```

With the default 10% floor, the free probability decays exponentially with
distance from high confidence near the robot to occupancy 90 at and beyond the
maximum range. That same distance-derived value is the trust weight of a new
sample, so a far sample changes older or neighbouring evidence less than a near
sample does. Valid depth hits are definite occupied (`100`), regardless of the
ray's earlier free evidence. When another scan measures a cell whose free
probability is still recent, the old and new estimates are averaged; a stale
estimate is replaced by the new measurement. Cells without a new measurement are
never touched.

Provenance is published separately on `/map_sources` as `std_msgs/Int8MultiArray`
with exactly the same length and row-major order as `/map`:

| Label | Meaning | Viewer colour |
|---|---|---|
| `0` | none / certain free | (use `/map` colour) |
| `65` | vision-derived probable free | (use probability ramp) |
| `60` | toy (occupied space) | green |
| `70` | vision obstacle | blue |
| `75` | depth obstacle | purple |
| `85` | two or more sensors agree | orange |
| `100` | IR obstacle | red |

Obstacle provenance overrides vision-free labels, and the toy label wins over
other vision labels. IR obstacle cells (`100`) have final priority: vision,
depth, and toy evidence never overwrites a cell where the IR sensor detected an
obstacle. The viewer uses these labels as its provenance overlay; `/map` itself
only carries occupancy probability, and ROSA does not read `/map_sources`.

Vision contributes only while a result is fresh: a `/vision/result` with a
non-`none` `obstacle_ahead` marks a 5x5 cell block at `vision_obstacle_range`
(default 0.8 m) ahead, and expires after `vision_timeout` (default 5 s). IR
marks a 3x3 block at `obstacle_range` (default 0.17 m) when it fires. That default
is the IR sensor's 0.12 m mounting offset from `base_link` plus its ~0.05 m
detection reach. When the IR sensor reports `false`, the same 3x3 near patch is
marked certain free (`0`) instead; this is the only sensor-derived certain-free
evidence. IR is the highest-trust source: vision, depth, and toy evidence can
never weaken or relabel an IR-backed cell. A square the robot drove through is
also certain free: vision, depth, and toy obstacle evidence cannot claim it,
while an IR obstacle still wins. Each IR hit remembers the robot pose
and heading that saw it. A later clear reading revises that cell only when the
robot has returned near the recorded position
(`ir_revisit_position_tolerance_m`, default 0.30 m) and is facing roughly the
same way (`ir_clear_yaw_tolerance_deg`, default 30 deg). Among the revisited
cells, only those within `ir_clear_radius_m` (default 0.15 m) of the current
robot position clear, so the nearest squares go first when a moved obstacle is
revisited. That default is deliberately below `obstacle_range` (0.17 m).
Turning away, staying far away, or merely seeing vision/depth clear
space leaves the old IR patch intact; driving through the cell still clears it
as certain free. When
both sensors report an obstacle at the same time, the near and far regions are
both labelled `85` so the fusion is visible. Both grids are
published every `publish_period` seconds (1 s by default); vision can be
disabled with `use_vision:=false`.
The Pico publishes IR continuously and `vision_node` polls the host dense-stereo
depth service in the background, so the mapper sees fresh sensor state without
ROSA moving or the toy detector running. The
mapper also re-applies the newest IR/vision state at the last known pose on
every publish cycle, so a pause in odometry does not freeze the sensor layer.

### Depth-map layer

`vision_node` includes a compact `depth_map` in each `/vision/result`. An
explicit ask uses the `stereo_msgs/DisparityImage` from the processed pair; a
background depth-only poll uses a coarse disparity grid from the host dense-stereo
service. The mapper back-projects those samples along ground-plane rays: cells
at a valid hit are definite occupied (`100`, source `75`), and depth cells that
agree with IR or vision get source `85`. Cells before a valid hit get a
probabilistic free value (`1..99`, source `65`) computed from their distance to
the robot with exponential decay over `depth_map_max_range`; they are never
certain free because the depth model can miss objects. A pixel with no usable depth provides
no measurement, so it leaves every square unchanged. Certain-free cells and IR
obstacle cells are never overwritten by a depth map.

Each new depth map **replaces** the depth-derived occupied cells it measures
instead of OR-ing them into the old map, so overlapping scans cannot stack stale
occupied cells or amplify disparity noise. Only squares covered by a valid ray
change; every other square keeps its earlier state, and a square with previous
sensor evidence never returns to unknown. Covered probable-free cells are
handled differently: if the previous estimate is within
`vision_free_recent_window_s` (default 10 s), that estimate and known same/nearer
neighbour evidence are averaged with the new one; the new sample's weight is its
distance-decayed free probability, so a far sample has less influence than a
near one. A stale estimate is replaced by the new measurement. Neighbour evidence includes obstacles as zero free
probability and certain-free cells as one, so a square behind a likely obstacle
is pulled down. Evidence from cells farther from the robot is ignored, so the
square just before a hit is not penalised by that hit. Only the nearest valid
sample per ground ray is trusted, and nothing beyond a definite hit in the same
frame or an IR obstacle is written as free or occupied: the cameras cannot see
through walls. A ray at or beyond `depth_map_max_range` is not an obstacle; it
may only add weak free evidence before the boundary. Depth-only obstacles use
hysteresis: a hit needs `depth_hit_confirmations` observations to be written and
a clear ray needs `depth_clear_confirmations` consecutive observations to remove
it, so one noisy scan cannot make a vision-only square flicker between occupied
and free. If a nearer hit contradicts an older, farther depth hit recorded from
the same pose (within 0.05 m and 10 degrees), it needs one extra confirmation:
a stationary robot cannot replace a known wall with a single closer ghost. The
map's pose is taken from the odometry
sample nearest the disparity stamp
(`depth_map_pose_tolerance`, default 0.30 s). Disable the layer with
`use_depth_map:=false`.

### Persistent map storage

The mapper keeps the certain-free mask, per-cell vision free probability and its
last-update time, the pose and heading recorded for each IR obstacle cell, the
pose and range recorded for each depth obstacle cell (so a stationary robot can
detect contradictory nearer hits after a restart), and one mask per obstacle
source,
not just the composed `/map` values. That state (version 3) is written
atomically to `map_file`
(default `data/maps/occupancy_map.npz`) every `save_period` seconds and once
more on shutdown. On startup a saved map with matching resolution, size, and
origin is restored so exploration continues where it left off; a missing,
corrupt, or incompatible file is reported and the mapper starts fresh. Saved
maps from version 1 or 2 still load: their old `free_grid == 0` entries become
the certain-free mask, and their legacy `depth_free_mask` is ignored. Set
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

ROSA's `find_farthest_frontier()` tool reads `/map`: free cells (certain and
probable) next to unknown cells are frontiers for exploration. It records the
farthest boundary target from the current snapshot and keeps reporting that same
world point through later map changes until the robot reaches it. The chosen
coordinate is published on `/frontier_target`; the viewer draws it as an orange
crosshair. ROSA approaches a scanned toy only with the four motion primitives,
guided by the relative distance and bearing that `check_for_toy` reports; it no
longer uses `/map_sources` for arrival. The
map is an exploration aid, not the sole collision sensor; the Pico IR reflex
still vetoes forward commands in an emergency while turns and reverse pass
through.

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
definite occupied (`100`) with source label `60`, so the toy appears as
occupied space in `/map` without being confused with IR, vision, or fused
obstacles. The browser draws those cells green and puts a bright green sphere
at the estimated centre. Toy cells are not cleared when the robot drives
nearby; they persist as map memory.

### Parameters

| Parameter | Default | Purpose |
|---|---|---|
| `resolution` | `0.05` | metres per cell |
| `width`, `height` | `200`, `200` | grid size in cells |
| `origin_x`, `origin_y` | `-5.0`, `-5.0` | world position of cell (0, 0) |
| `certain_front_distance_m` | `0.05` | distance ahead of the robot marked certain free (m) |
| `obstacle_range` | `0.17` | IR obstacle distance ahead of `base_link` (m): 0.12 m sensor mount + 0.05 m detection reach |
| `ir_clear_yaw_tolerance_deg` | `30.0` | clear IR only clears an IR cell when the robot heading is within this angle of the recorded hit (deg) |
| `ir_revisit_position_tolerance_m` | `0.30` | robot must return within this distance of the recorded IR hit position to revise it |
| `ir_clear_radius_m` | `0.15` | revisited IR cells within this distance of the robot clear first; below `obstacle_range` by default |
| `vision_obstacle_range` | `0.8` | vision detector obstacle distance ahead (m) |
| `vision_timeout` | `5.0` | seconds a vision result stays fresh (`0` = never expires) |
| `use_vision` | `true` | subscribe to `/vision/result` |
| `use_depth_map` | `true` | consume the `depth_map` payload on `/vision/result` |
| `depth_map_pose_tolerance` | `0.30` | maximum stamp difference when choosing the map pose (s) |
| `depth_map_occupied_radius` | `0` | cells around each depth hit marked occupied (0 = single cell) |
| `depth_map_min_range` | `0.12` | ignore depth samples closer than this (m) |
| `depth_map_max_range` | `5.0` | maximum usable hit and exponential free-decay range (m); rays at or beyond it never create obstacles |
| `vision_free_min_probability` | `0.10` | free-probability floor for vision/depth clear rays (`1 - p_free` in `/map`) |
| `vision_free_recent_window_s` | `10.0` | average covered free estimates updated within this many seconds; older cells are replaced |
| `vision_free_neighbor_weight` | `1.0` | weight of known same/nearer neighbour evidence in free-probability averaging; `0` disables it |
| `vision_free_decay_m` | `0.0` | e-folding distance for exponential free decay and new-sample trust (m); `0` = one third of `depth_map_max_range` |
| `depth_hit_confirmations` | `1` | consecutive depth hits required before marking an obstacle; a same-pose contradiction of a farther hit needs one more |
| `depth_clear_confirmations` | `3` | consecutive clear rays required before releasing a depth-only obstacle |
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
those files and the map data. The viewer is a dependency-free Canvas2D page, so
it does not need WebGL, module imports, or internet access. The server listens
on all interfaces, so any phone, tablet, or computer on the same network can
open it.

```bash
ros2 run dog_toy_finder_mapping map_webserver
# open http://<computer-ip>:8765
# (override with: ros2 run ... map_webserver --ros-args -p port:=9000)
```

The page updates automatically as `/map`, `/map_sources`, `/tracked_path`,
`/detected_toys`, `/frontier_target`, and `/odometry/filtered` change and prints
the URL to use in the node log. It draws a blue ramp for occupancy `1..99`,
white for certain free, dark grey for unknown, and colours definite occupied
cells from their `/map_sources` label. It also draws ROSA's farthest frontier
coordinate, published on `/frontier_target`, as an orange crosshair. Before the
first messages it shows an unknown grid and zero source labels at the configured
map geometry. The server exposes `/map.json`, `/sources.json`, `/path.json`,
`/toys.json`, `/frontier.json`, and `/robot.json` for the page. Drag to pan and
scroll to zoom.
Use **Save PNG** in the page to download the current view to the computer
running the browser (no file is written on the robot computer). **Reset view**
returns to the default zoom and centre.

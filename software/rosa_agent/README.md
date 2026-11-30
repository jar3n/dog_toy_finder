# ROSA agent

ROSA is the high-level LLM brain. It turns a natural-language request into tool
calls that move the robot. The agent code stays separate from the ROS 2 nodes so
the model, prompts, and tools can change without touching the control stack.

## Layout

| File | Purpose |
|---|---|
| `rosa_agent/agent.py` | builds the Ollama model and ROSA instance |
| `rosa_agent/prompts.py` | robot persona, capabilities, and safety instructions |
| `rosa_agent/robot.py` | owns the rclpy node, spins it on a background thread, and caches `/map` plus `/map_sources` |
| `rosa_agent/navigation.py` | pure-Python frontier detection, probabilistic occupancy costs, footprint inflation, and incremental D* Lite planning |
| `rosa_agent/tools.py` | seven agent-facing tools: forward, reverse, turn_left, turn_right, scan, find_nearest_frontier, drive_to_toy |
| `rosa_agent/trial_log.py` | writes planning comparison rows to the shared trial CSV |
| `rosa_agent/__main__.py` | interactive command-line loop |
| `tests/test_agent_tools.py` | pure-Python tool, prompt, and search-behaviour tests |
| `tests/test_navigation.py` | pure-Python planner tests |
| `tests/test_transforms.py` | pure-Python transform tests |
| `.env.example` | model, endpoint, and approval settings |

The motion implementation itself lives in
`software/ros2_ws/src/dog_toy_finder_motion/`. Frontier planning reads the
mapping node's `/map` occupancy grid (full probabilities) and the aligned
`/map_sources` provenance layer; vision, obstacle handling, footprint
inflation, frontier planning, and hidden toy/obstacle state stay behind the tools. The
agent has no separate sensor, map, navigation, or failsafe tools.

## Search workflow

The robot is given only a text description of the toy, for example “go find the
green ball toy.” ROSA extracts that description and calls `scan(target)`:

1. `scan` sweeps 360 degrees in eight stereo-pair stops and asks vision for the
   named toy at each stop. Every capture records where the toy is and where
   vision reports obstacles might be; both stay in hidden state and are
   summarized in the tool result. Obstacle positions are approximate because
   the live answer names the object blocking the centre of the path but does
   not measure that object's own range.
2. If a toy is found, `scan` only reports its position. The model calls
   `drive_to_toy()`, which merges the recorded obstacle notes into the planning
   map, plans a footprint-safe route with D* Lite, and executes it through the
   same `forward`/`turn_left`/`turn_right` primitives. Arrival is confirmed from
   the mapper's `/map_sources` provenance layer: a fresh IR (100), stereo-depth
   (75), or multi-sensor agreement (85) source cell aligned with `/map` must
   appear beside both the robot and the recorded toy. `/map` itself holds
   occupancy probabilities, so its 75/85 cells are traversable risks, not
   arrival labels. The Pico IR forward veto still protects the motors but is
   not the arrival signal.
3. If nothing is found, the model calls `find_nearest_frontier()`, which reports
   the nearest known/traversable-unknown boundary and suggested primitives without
   moving. The model drives there with the primitives, then calls `scan(target)`
   again. This works from a map that contains only the robot's current cell.

The mapper builds `/map` from odometry, IR, and vision while this happens. D*
Lite repairs routes as cells change, so new obstacles and newly discovered free
space are handled without restarting the search. Only the seven tools above are
visible to the model; localization, mapping, and path planning stay behind
them. The four primitives are the only motion interface; `scan` never drives or
aims, and `find_nearest_frontier` never moves.

## Prerequisites

1. Build and source the ROS 2 workspace:

   ```bash
   cd /workspace/software/ros2_ws
   colcon build --symlink-install
   source install/setup.bash
   ```

2. Start the micro-ROS agent (on the host, as its own container) and the robot
   bringup:

   ```bash
   docker compose -f docker/docker-compose.yml up -d micro_ros_agent
   ros2 launch dog_toy_finder_bringup robot.launch.py
   ```

3. Confirm `/odometry/filtered` is arriving:

   ```bash
   ros2 topic hz /odometry/filtered
   ```

4. Start Ollama on the computer and make sure the configured model is pulled:

   ```bash
   ollama pull llama3.2
   ollama serve
   ```

## Run

```bash
cd /workspace/software/rosa_agent
set -a; source .env; set +a      # optional, copy .env.example first
python3 -m rosa_agent
```

Example requests:

```text
Drive forward 1 meter.
Reverse 0.5 meters.
Turn left 90 degrees.
Go find the green ball toy.
```

For a find request, ROSA extracts the toy description and calls
`scan("green ball")` for “Go find the green ball toy.” The `scan` tool spins in
place 360 degrees in eight 45-degree stops, takes a fresh stereo pair at each
stop, and reports where the toy is without driving. ROSA then calls
`drive_to_toy()`, which plans an obstacle-free route toward a match with
incremental D* Lite and executes it through the motion primitives. Routes
inflate definite occupied cells (100) by the robot footprint plus a small
margin; unknown cells and probabilistic free cells (1..99) are traversable but
expensive, so the robot can approach a toy before the space around it has been
mapped. D* Lite prefers lower-occupancy, open space and repairs the route as new
cells are mapped. Arrival is confirmed when `/map_sources` shows a fresh
IR/depth/agreement source cell beside both the robot and the toy. If no match is visible, ROSA calls `find_nearest_frontier()`
to report the known/traversable-unknown boundary on `/map` — including from an empty
map — drives there with primitives, then scans again. Each move has its own
approval; the whole toy approach is approved once.

## Comparing LLMs

Run the same request through several models and compare replies and timings:

```bash
python3 -m rosa_agent --compare llama3.2,mistral,qwen2.5
python3 -m rosa_agent --compare llama3.2,mistral --prompt "Drive forward 1 meter."
```

Each comparison model is loaded and unloaded in turn, so only one planner model
uses the Ollama host's VRAM at a time.

Add `--output-csv` to append one row per prompt and model to the shared
planning trial schema (reply, latency, tool calls, and blank ground truth).
Planning trials are written under the repository's `data/planning/<run_id>/`
directory (`/workspace/data/planning` inside the ROS 2 container):

```bash
python3 -m rosa_agent --compare llama3.2,mistral \
    --prompt "Drive forward 1 meter." \
    --output-csv /workspace/data/planning/plan1/planning_trials.csv \
    --run-id plan1
```

Score it later after filling the `gt_*` columns, or pass `--gt-json` now:

```bash
ros2 run dog_toy_finder_data llm_trials score \
    /workspace/data/planning/plan1/planning_trials.csv
```

The ground-truth file may be a flat object that applies to every model:

```json
{"expected_action": "forward", "expected_args": "1",
 "success": true, "notes": "checked on the bench"}
```

or structured by model and prompt:

```json
{
  "default": {"expected_action": "forward", "expected_args": "1"},
  "models": {"mistral": {"expected_args": "1"}},
  "prompts": [
    {"prompt": "Turn left 90 degrees.",
     "ground_truth": {"expected_action": "turn_left", "expected_args": "90"}}
  ]
}
```

`expected_action` and `expected_args` are matched against the reply and the
captured tool calls. `success` overrides those text checks with the operator's
verdict. In the interactive session the same logging applies to every prompt
when `--output-csv` is set; there is no ground truth unless `--gt-json` supplies
it.

Or pick a single model for a session:

```bash
python3 -m rosa_agent --model mistral
```

## Tools

| Tool | Arguments | Behavior |
|---|---|---|
| `forward` | `meters` | drive straight forward up to 2 m |
| `reverse` | `meters` | drive straight backward up to 2 m (passes through even while the IR forward veto is active) |
| `turn_left` | `degrees` | turn left in place up to 180 deg |
| `turn_right` | `degrees` | turn right in place up to 180 deg |
| `scan` | `target` (optional) | search over eight 45-degree stops; record toy and vision obstacle positions, report where the toy is, and do not drive or aim |
| `find_nearest_frontier` | none | report the nearest footprint-safe `/map` frontier, its bearing, and suggested primitives without moving |
| `drive_to_toy` | none | plan a footprint-safe D* Lite route to the scanned toy and execute it with motion primitives; a fresh IR/depth/agreement source cell in `/map_sources` confirms arrival |

### Incremental path policy for an unmapped, changing space

`/map` uses full occupancy probabilities: -1 unknown, 0 certainly free, 1..99
probable free (higher means more risk), and 100 definitely occupied.
`navigation.py` inflates only definite occupied (100) cells by the robot's
circumscribed footprint radius. The default chassis values are 0.16 m wide,
0.18 m long, plus 0.03 m of extra margin; tune them with the environment
variables below when using a different robot. Routes never plan through a cell
where the inflated footprint would hit a definite obstacle; cells with values
1..99 stay traversable but cost progressively more as occupancy risk rises, and
low-clearance cells cost more so paths prefer open space. Unknown cells are
traversable but carry an extra cost, which lets the robot explore from an empty
map and drive toward a toy seen beyond mapped space while preferring known,
lower-risk routes.

Routes are computed with D* Lite, an incremental search that repairs the
existing path when newly mapped obstacles change cell costs instead of
restarting from scratch. That suits an environment that is discovered and can
change while the robot drives. Frontier finding reports the
known/traversable-unknown boundary for the agent to reach with the primitives;
probable-free cells can be frontiers, starts, and goals, but definite obstacles
cannot. The Pico IR reflex remains the last-resort collision layer for
obstacles the map does not describe yet.

Arrival checks read provenance from the mapper's `/map_sources` layer, aligned
cell-for-cell with `/map`: 75 is depth-only, 85 is multi-sensor agreement, and
100 is IR-only. `/map` values 75/85 are occupancy risks, not arrival labels.
Vision-only toy markers (60), obstacles (70), and vision-free cells (65) are map
memory or mere risk and never count as arrival evidence. A source cell only
confirms arrival when it is close to both the robot and the recorded toy and was
published after the approach began.

These are the only tools registered with ROSA. Toy positions, vision results,
frontier planning, and obstacle handling stay private to the tools; no pose,
sensor, failsafe, stop, or path-clear tool is exposed to the model.

Every move uses fresh `/odometry/filtered` (EKF) feedback and reports what the
fused estimate measured; a missing or stale estimate blocks the move before
anything reaches the motors. If the Pico IR failsafe interrupts a move, the tool
result says so. The robot stops if a tool fails, if the user interrupts, or
when the Pico's 500 ms `/cmd_vel` watchdog expires. The Pico mirrors both
failsafes (IR reflex engage/clear and watchdog stop) to `/pico/log`, and the
motion layer subscribes to `/ir_obstacle/detected` so ROS acts on them.

ROSA's commands go to `/cmd_vel_auto`; the bringup `cmd_vel_mux` forwards them
to the Pico unless keyboard manual drive currently has priority. While manual
control is active, ROSA moves do not reach the motors, and a short release
window follows before autonomous commands resume.

## Environment

| Variable | Default | Meaning |
|---|---|---|
| `OLLAMA_MODEL` | `llama3.2` | model name passed to Ollama |
| `OLLAMA_URL` | `http://localhost:11434` | Ollama endpoint; localhost works with host networking |
| `ROSA_REQUIRE_APPROVAL` | `1` | ask before each move, scan, or toy approach; `0` disables the prompt |
| `ROSA_ROBOT_WIDTH_M` | `0.16` | robot width in metres used to inflate definite occupied cells |
| `ROSA_ROBOT_LENGTH_M` | `0.18` | robot length in metres used to inflate definite occupied cells |
| `ROSA_CLEARANCE_MARGIN_M` | `0.03` | extra clearance beyond the robot footprint, in metres |
| `ROSA_CLEARANCE_WEIGHT` | `3.0` | D* Lite penalty for cells close to inflated obstacles |
| `ROSA_UNKNOWN_COST_WEIGHT` | `5.0` | extra D* Lite cost for traversable but unmapped cells |
| `ROSA_OCCUPANCY_WEIGHT` | `3.0` | extra D* Lite cost scaling with occupancy probability 1..99 |

## Tests

```bash
cd /workspace/software/rosa_agent
python3 -m unittest discover -s tests
```

## Safety notes

- Approval is on by default because a hallucinated motion could drive the robot
  into something. One approval covers the whole eight-stop scan, one covers the
  whole `drive_to_toy()` route, and each direct primitive has its own approval.
- The prompts forbid claiming motion or sensor readings that no tool reported.
  Arrival at the toy is confirmed only when `drive_to_toy()` reports a fresh
  IR/depth/agreement source cell from `/map_sources` beside both the robot and
  the toy; otherwise ROSA keeps approaching with primitives.
- Vision processing, stereo-pair capture, frontier finding, footprint-aware
  clearance planning, primitive commands, and toy state are handled behind
  `scan`, `find_nearest_frontier()`, and `drive_to_toy()`. The map is an
  exploration aid, not the sole collision
  sensor: the Pico IR reflex blocks forward commands when an obstacle is
  detected; ROSA escapes with its ordinary `turn_left`, `turn_right`, and
  `reverse` primitives. Every motion result tells ROSA when that IR safety rule
  fired, including the escape primitives. The deterministic planner remains a
  separate ROS 2 package, not an agent tool. The arm is not implemented.

# ROSA agent

ROSA is the high-level LLM brain. It turns a natural-language request into tool
calls that move the robot. The agent code stays separate from the ROS 2 nodes so
the model, prompts, and tools can change without touching the control stack.

## Layout

| File | Purpose |
|---|---|
| `rosa_agent/agent.py` | builds the Ollama model and ROSA instance |
| `rosa_agent/prompts.py` | robot persona, capabilities, and safety instructions |
| `rosa_agent/robot.py` | owns the rclpy node, spins it on a background thread, and caches `/map` |
| `rosa_agent/navigation.py` | pure-Python frontier detection, probabilistic occupancy scoring, and footprint inflation |
| `rosa_agent/tools.py` | agent-facing tools: forward, reverse, turn_left, turn_right, check_for_toy, find_farthest_frontier, scan |
| `rosa_agent/trial_log.py` | writes planning comparison rows to the shared trial CSV |
| `rosa_agent/__main__.py` | interactive command-line loop |
| `tests/test_agent_tools.py` | pure-Python tool, prompt, and search-behaviour tests |
| `tests/test_navigation.py` | pure-Python frontier tests |
| `tests/test_transforms.py` | pure-Python transform tests |
| `.env.example` | model, endpoint, and approval settings |

The motion implementation itself lives in
`software/ros2_ws/src/dog_toy_finder_motion/`. Frontier reporting reads the
mapping node's `/map` occupancy grid (full probabilities); vision, footprint
inflation, frontier snapshot selection, and hidden toy/frontier state stay
behind the tools. The agent has no separate sensor, map, navigation, or
failsafe tools.

## Search workflow

The robot is given only a text description of the toy, for example “go find the
green ball toy.” ROSA extracts that description and calls `check_for_toy(target)`:

1. `check_for_toy` asks vision once from the current heading. The result reports
   whether the named toy is visible, with its distance and bearing relative to
   the robot's current heading. It does not turn, drive, or aim.
2. If a toy is found, ROSA uses `turn_left`/`turn_right` to face the reported
   bearing and `forward` to approach it, then calls `check_for_toy(target)` again
   to refresh the distance and bearing. Every move is a motion primitive; there
   is no separate approach or path-planning tool.
3. If nothing is visible, ROSA turns in place with the primitives and checks
   again. If the toy still does not appear, it calls `find_farthest_frontier()`.
   The first call records the farthest known/traversable-unknown boundary point
   from the current `/map` snapshot. Later calls return that same world point and
   suggested primitives even when the live map or its farthest frontier changes,
   so the robot keeps moving to the frontier it started toward. A new snapshot is
   chosen only after the robot reaches the point or it becomes definitely
   occupied. This works from a map that contains only the robot's current cell.
   The selected coordinate is published on `/frontier_target` and drawn as an
   orange crosshair in the browser map.

The mapper builds `/map` from odometry, IR, and vision while this happens. Only
the agent-facing tools above are visible to the model; localization, mapping, and
frontier selection stay behind them. The four primitives are the only motion
interface; `check_for_toy` is information only, and `find_farthest_frontier`
never moves.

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
`check_for_toy("green ball")` for “Go find the green ball toy.” The
`check_for_toy` tool asks vision once from the current heading and reports
whether the toy is visible, with its distance and bearing relative to the robot,
without turning or driving. ROSA then calls `turn_left`/`turn_right` and
`forward` to approach it, and checks again to refresh the relative position. If
nothing is visible it turns in place and checks again; if it still sees nothing,
ROSA calls `find_farthest_frontier()` to record the farthest
known/traversable-unknown boundary point on `/map` — including from an empty
map — drives there with primitives, then checks again. The saved frontier target
does not move when the live frontier changes, and the viewer shows it as an
orange crosshair. Each move has its own approval.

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
| `check_for_toy` | `target` (optional) | information only: ask vision once from the current heading and report whether the toy is visible, with its distance and bearing relative to the robot; do not turn, drive, or aim |
| `find_farthest_frontier` | none | record and report the farthest fixed footprint-safe `/map` frontier target, its bearing, and suggested primitives without moving; publish its coordinate on `/frontier_target` for the live map; keep that target through map changes until reached |

### Frontier snapshot policy for an unmapped, changing space

`/map` uses full occupancy probabilities: -1 unknown, 0 certainly free, 1..99
probable free (higher means more risk), and 100 definitely occupied.
`navigation.py` inflates only definite occupied (100) cells by the robot's
circumscribed footprint radius. The default chassis values are 0.16 m wide,
0.18 m long, plus 0.03 m of extra margin; tune them with the environment
variables below when using a different robot. A chosen frontier is never inside
an inflated obstacle; cells with values 1..99 can be frontiers, and unknown
cells are traversable.

`find_farthest_frontier()` selects the boundary point farthest from the robot
in a single `/map` snapshot and stores it in hidden state. Every later call
reports that same world point, recalculated from the robot's current pose, even
if the map or its farthest frontier changes. The target is replaced only when
the robot comes within 0.20 m of it or the cell becomes definitely occupied.
This lets ROSA drive to a frontier without the target moving underneath it. The
tool publishes the coordinate on `/frontier_target`; `map_webserver` serves it
as `/frontier.json`, and the browser draws it as an orange crosshair.
`check_for_toy` is information only and leaves the saved frontier snapshot
untouched, so checking for the toy while driving to a frontier does not reset
the target. The Pico IR reflex remains the last-resort collision layer for
obstacles the map does not describe yet.

`/map_sources` remains available to the viewer, but ROSA does not subscribe to
it; the agent decides how close to get from the relative distance reported by
`check_for_toy`.

These are the only tools registered with ROSA. Toy positions, vision results,
frontier snapshots, and obstacle handling stay private to the tools; no pose,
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
| `ROSA_REQUIRE_APPROVAL` | `1` | ask before each direct move; `0` disables the prompt |
| `ROSA_ROBOT_WIDTH_M` | `0.16` | robot width in metres used to inflate definite occupied cells |
| `ROSA_ROBOT_LENGTH_M` | `0.18` | robot length in metres used to inflate definite occupied cells |
| `ROSA_CLEARANCE_MARGIN_M` | `0.03` | extra clearance beyond the robot footprint, in metres |
| `ROSA_CLEARANCE_WEIGHT` | `3.0` | tie-break penalty for equally distant frontier cells close to inflated obstacles |
| `ROSA_UNKNOWN_COST_WEIGHT` | `5.0` | tie-break penalty for equally distant unknown frontier cells |
| `ROSA_OCCUPANCY_WEIGHT` | `3.0` | tie-break penalty scaling with occupancy probability 1..99 |

## Tests

```bash
cd /workspace/software/rosa_agent
python3 -m unittest discover -s tests
```

## Safety notes

- Approval is on by default because a hallucinated motion could drive the robot
  into something. Each direct primitive has its own approval; the
  information-only toy check has none.
- The prompts forbid claiming motion or sensor readings that no tool reported.
  ROSA approaches a toy only with the four motion primitives, guided by the
  relative distance and bearing from `check_for_toy`, and stops when the
  reported distance is close enough for the task.
- Vision processing, single stereo-pair capture, frontier snapshot selection,
  footprint-aware clearance scoring, primitive commands, and toy state are
  handled behind `check_for_toy` and `find_farthest_frontier()`. `find_farthest_frontier()`
  keeps one saved target point through map changes so a moving frontier cannot
  leave the robot with no goal. The map is an exploration aid, not the sole
  collision sensor: the Pico IR reflex blocks forward commands when an obstacle
  is detected; ROSA escapes with its ordinary `turn_left`, `turn_right`, and
  `reverse` primitives. Every motion result tells ROSA when that IR safety rule
  fired, including the escape primitives. The deterministic planner remains a
  separate ROS 2 package, not an agent tool. The arm is not implemented.

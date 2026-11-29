# End-to-end search workflow tests

These run the deterministic search nodes (`autonomous_search`, `toy_search`)
and the ROSA `scan` / `go_to_frontier()` workflow (footprint-safe,
D* Lite approach that may cross unmapped cells, aim, and a post-move vision
heading check) against a
**fake robot**, **fake `/map`**,
and **scripted fake vision**, so no hardware, cameras, or vision pipeline are
needed. The fake robot integrates `/cmd_vel_auto` (the Mover input) into
`/odometry/filtered`; the fake vision answers `/vision/ask` from a script.

## Run everything

From the repo root (builds are cached after the first run):

```bash
./scripts/run_e2e_tests.sh
```

Or one scenario at a time:

```bash
./scripts/run_e2e_tests.sh note_found homing
```

The full suite takes several minutes. The ROSA scenarios use one or two
eight-stop 360-degree scans; the no-toy case calls `go_to_frontier()` between
them, so they are much shorter than the multi-loop deterministic searches.

Manual equivalent (one scenario):

```bash
docker run --rm --network host -v .:/workspace \
  -w /workspace/software/ros2_ws docker-ros2:latest bash -lc '
  source /opt/ros/humble/setup.bash
  source install/setup.bash
  SCENARIO=distance timeout 300 python3 -u /workspace/tests_e2e/search_workflows.py'
```

## Scenarios

| Scenario | What it proves |
|---|---|
| `note_found` | Fast unit checks: single-target latching, find-all counting, position dedupe, invisible case (both nodes) |
| `homing` | Search homes on a far toy and stops once distance is within `found_distance` |
| `distance` | Search stops on vision `distance_m` within `found_distance` |
| `notfound` | Toy never appears: full 4-side coverage, `found=False` |
| `findall` | Two distinct toys found; keeps sweeping (no early exit); exactly two CSV found rows |
| `multitarget` | `target="red ball,blue bone"`: only the visible kind is found, labelled correctly |
| `rosa_scan` | ROSA `scan("green ball")` takes eight stereo-pair stops, approaches the toy, aims, and confirms heading with a ninth vision check |
| `rosa_multi` | ROSA `scan("red ball,blue bone")` keeps the visible toy's label, aims, and confirms heading |
| `rosa_none` | Nothing visible in `scan()`; `go_to_frontier()` drives to a footprint-safe `/map` frontier approach point, then a second scan still does not aim |

Each scenario prints `PASS`/`FAIL` per check and exits non-zero on failure.
Deterministic-search CSV artifacts land in the container's
`/tmp/search_e2e_<scenario>.csv`; the ROSA scan scenarios keep all toy
state in memory and write no CSV (gone with the container).

How to add a scenario: copy an entry in `search_workflows.py`'s `SCENARIOS`
(with `FakeVision` answers or a `per_target` script), or extend
`rosa_search.py`'s `MODE` handling.

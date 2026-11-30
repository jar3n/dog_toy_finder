# End-to-end search workflow tests

These run the deterministic search nodes (`autonomous_search`, `toy_search`)
and the ROSA `scan` / `find_nearest_frontier()` / `drive_to_toy()` workflow
(search only, info-only frontier reporting, and a footprint-safe D* Lite toy
approach driven by motion primitives with arrival confirmed by an IR/depth/
agreement label on `/map_sources`) against a
**fake robot**, **fake `/map` and `/map_sources`**,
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
eight-stop 360-degree scans; the no-toy case calls `find_nearest_frontier()`
between them, so they are much shorter than the multi-loop deterministic
searches.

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
| `rosa_scan` | ROSA `scan("green ball")` takes eight stereo-pair stops without driving; `drive_to_toy()` approaches with primitives and a fresh IR/depth/agreement source on `/map_sources` confirms arrival |
| `rosa_multi` | ROSA `scan("red ball,blue bone")` keeps the visible toy's label, then `drive_to_toy()` approaches it with primitives |
| `rosa_none` | Nothing visible in `scan()`; `find_nearest_frontier()` reports a `/map` frontier without moving, a primitive drives there, then a second scan still finds nothing |

Each scenario prints `PASS`/`FAIL` per check and exits non-zero on failure.
Deterministic-search CSV artifacts land in the container's
`/tmp/search_e2e_<scenario>.csv`; the ROSA scan scenarios keep all toy
state in memory and write no CSV (gone with the container).

How to add a scenario: copy an entry in `search_workflows.py`'s `SCENARIOS`
(with `FakeVision` answers or a `per_target` script), or extend
`rosa_search.py`'s `MODE` handling.

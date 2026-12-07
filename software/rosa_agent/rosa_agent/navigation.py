"""Pure-Python occupancy-grid helpers for ROSA open-space guidance.

The mapping node publishes an ``nav_msgs/OccupancyGrid`` on ``/map`` using full
occupancy probabilities: -1 is unknown, 0 is certainly free, 1..99 are probably
free with higher values meaning more occupancy risk, and 100 is definitely
occupied. This module turns that grid into a footprint-aware planning view and
picks nearby depth-observed free space. It has no ROS imports so the logic can
be unit-tested without a running graph.

ROSA does not plan paths in this module. The agent drives with its four motion
primitives, so these helpers only report targets and obstacle checks.

* Only definite occupied cells (100) are inflated by the robot footprint (plus
  a small margin), so a chosen target is never inside a mapped obstacle.
  Probable-free cells (1..99) remain traversable.
* Open-space targets require ``/map_sources`` depth/vision free-space evidence
  and low occupancy.
* A saved toy location is reported as impossible when a definite map obstacle
  blocks the straight line to it.

The Pico IR failsafe is still the last line of defence while the robot drives
through space the map does not yet describe.
"""

import math
import os
from typing import NamedTuple

UNKNOWN = -1
FREE = 0
DEFINITE_OCCUPIED = 100

_NEIGHBORS = ((1, 0), (-1, 0), (0, 1), (0, -1))


def _env_float(name, default, minimum=0.0):
    """Read a finite numeric override from the environment."""
    try:
        value = float(os.environ.get(name, str(default)))
    except (TypeError, ValueError):
        return default
    if not math.isfinite(value) or value < minimum:
        return default
    return value


class RobotFootprint(NamedTuple):
    """Robot size used to inflate obstacles when choosing a target.

    ``width`` and ``length`` are the chassis extents in metres. The circumscribed
    circle radius is used so the policy stays conservative while the robot turns
    in place. ``margin`` is extra breathing room in metres.
    """

    width: float
    length: float
    margin: float = 0.0

    def radius(self):
        return math.hypot(self.width, self.length) / 2.0 + self.margin

    def cells(self, resolution):
        """Number of grid cells needed to contain the footprint radius."""
        return int(math.ceil(self.radius() / float(resolution)))


ROBOT_WIDTH_M = _env_float("ROSA_ROBOT_WIDTH_M", 0.16, 0.01)
ROBOT_LENGTH_M = _env_float("ROSA_ROBOT_LENGTH_M", 0.18, 0.01)
CLEARANCE_MARGIN_M = _env_float("ROSA_CLEARANCE_MARGIN_M", 0.03, 0.0)
DEFAULT_FOOTPRINT = RobotFootprint(
    ROBOT_WIDTH_M, ROBOT_LENGTH_M, CLEARANCE_MARGIN_M
)


def _meta(grid):
    """Return occupancy-grid metadata from a ROS message or simple fake."""
    if grid is None:
        return None
    info = getattr(grid, "info", grid)
    resolution = float(getattr(info, "resolution", 0.0))
    width = int(getattr(info, "width", 0))
    height = int(getattr(info, "height", 0))
    origin = getattr(info, "origin", None)
    pose = getattr(origin, "position", origin)
    ox = float(getattr(pose, "x", 0.0))
    oy = float(getattr(pose, "y", 0.0))
    if resolution <= 0.0 or width <= 0 or height <= 0:
        return None
    data = getattr(grid, "data", None)
    if data is None or len(data) < width * height:
        return None
    return {
        "resolution": resolution,
        "width": width,
        "height": height,
        "ox": ox,
        "oy": oy,
    }


def _value(grid, row, col, meta):
    data = getattr(grid, "data", None)
    if data is None:
        return None
    index = row * meta["width"] + col
    if index < 0 or index >= len(data):
        return None
    return int(data[index])


def _in_bounds(meta, row, col):
    return 0 <= row < meta["height"] and 0 <= col < meta["width"]


def cell_center(grid, row, col):
    """Return the world-frame centre of a grid cell."""
    meta = _meta(grid)
    if meta is None or not _in_bounds(meta, row, col):
        return None
    resolution = meta["resolution"]
    return (
        meta["ox"] + (col + 0.5) * resolution,
        meta["oy"] + (row + 0.5) * resolution,
    )


def world_to_cell(grid, x, y):
    """Return the ``(row, col)`` cell containing a world point, or None."""
    meta = _meta(grid)
    if meta is None:
        return None
    col = int(math.floor((float(x) - meta["ox"]) / meta["resolution"]))
    row = int(math.floor((float(y) - meta["oy"]) / meta["resolution"]))
    return (row, col) if _in_bounds(meta, row, col) else None


class PlanningMap:
    """A grid prepared with footprint inflation."""

    def __init__(self, grid, footprint):
        self.valid = False
        meta = _meta(grid)
        if meta is None:
            return
        self.meta = meta
        self.width = meta["width"]
        self.height = meta["height"]
        self.resolution = meta["resolution"]
        self.count = self.width * self.height
        self.inflation_cells = footprint.cells(self.resolution)
        self.values = [int(value) for value in grid.data[:self.count]]

        self.blocked = [False] * self.count
        radius = self.inflation_cells
        for row in range(self.height):
            for col in range(self.width):
                index = row * self.width + col
                # Only definite occupied cells are inflated. Unknown and
                # probable-free cells stay traversable so exploration can begin
                # from an empty map and risky cells can still be crossed; the
                # IR failsafe handles obstacles the map does not describe yet.
                if self.values[index] < DEFINITE_OCCUPIED:
                    continue
                row0 = max(0, row - radius)
                row1 = min(self.height, row + radius + 1)
                col0 = max(0, col - radius)
                col1 = min(self.width, col + radius + 1)
                for blocked_row in range(row0, row1):
                    base = blocked_row * self.width
                    for blocked_col in range(col0, col1):
                        self.blocked[base + blocked_col] = True

        self.valid = True

    def in_bounds(self, cell):
        return 0 <= cell[0] < self.height and 0 <= cell[1] < self.width

    def index(self, row, col):
        return row * self.width + col

    def value_at(self, row, col):
        return self.values[self.index(row, col)]

    def blocked_at(self, row, col):
        return self.blocked[self.index(row, col)]

    def traversable_at(self, row, col):
        """Unknown, certainly free, or probably free space without a blocker.

        Only a definite occupied cell (100) is impassable; occupancy values
        1..99 are traversable but progressively more expensive.
        """
        return (self.in_bounds((row, col))
                and self.value_at(row, col) < DEFINITE_OCCUPIED
                and not self.blocked_at(row, col))

    def cell_center(self, row, col):
        return (
            self.meta["ox"] + (col + 0.5) * self.resolution,
            self.meta["oy"] + (row + 0.5) * self.resolution,
        )


def planning_map(grid, footprint=DEFAULT_FOOTPRINT):
    planning = PlanningMap(grid, footprint)
    return planning if planning.valid else None


# /map_sources labels (must match map_storage.py)
SOURCE_NONE = 0
VISION_FREE = 65
TOY = 60
VISION_ONLY = 70
DEPTH_ONLY = 75
BOTH = 85
IR_ONLY = 100


def depth_observed_free_target(grid, sources_msg, pose, min_distance=0.25,
                               max_distance=1.5, footprint=DEFAULT_FOOTPRINT):
    """Return a nearby target in depth-observed, mostly-free space.

    Prefers cells whose /map_sources label is vision/depth-derived free space
    (VISION_FREE=65) and whose occupancy value is low. Unknown, certain-free-only
    traversal, IR, and definite obstacles are excluded. The candidate with the
    best score is returned; score favors mostly-free depth-observed space and
    reachable distance, with a mild preference for headings reachable by
    turning rather than reversing.
    """
    planning = planning_map(grid, footprint)
    if planning is None or pose is None or sources_msg is None:
        return None
    data = getattr(sources_msg, "data", None)
    if data is None or len(data) < planning.count:
        return None
    try:
        px, py, yaw = float(pose[0]), float(pose[1]), float(pose[2])
    except (TypeError, ValueError, IndexError):
        return None
    if not all(math.isfinite(v) for v in (px, py, yaw)):
        return None

    best = None
    # Sample every cell; 200x200 is cheap.
    for row in range(planning.height):
        base = row * planning.width
        for col in range(planning.width):
            idx = base + col
            src = int(data[idx])
            if src != VISION_FREE:
                continue
            val = planning.value_at(row, col)
            if val < 0 or val >= 60:  # must be mostly free/probable-free
                continue
            if planning.blocked_at(row, col):
                continue
            cx, cy = planning.cell_center(row, col)
            dx, dy = cx - px, cy - py
            dist = math.hypot(dx, dy)
            if dist < min_distance or dist > max_distance:
                continue
            bearing = math.atan2(dy, dx) - yaw
            # normalize
            while bearing > math.pi:
                bearing -= 2 * math.pi
            while bearing < -math.pi:
                bearing += 2 * math.pi
            abs_bearing = abs(bearing)
            # prefer turn-in-place reachable headings; reverse is last resort
            reverse_penalty = 2.0 if abs_bearing > math.radians(120) else 0.0
            # score: lower is better
            score = (val / 100.0) + (dist / max_distance) * 0.3 + reverse_penalty + abs_bearing / math.pi * 0.2
            if best is None or score < best[0]:
                best = (score, dist, bearing, row, col, cx, cy, val, src)
    if best is None:
        return None
    _, dist, bearing, row, col, cx, cy, val, src = best
    return {
        "goal": (cx, cy),
        "row": row,
        "col": col,
        "distance_m": dist,
        "bearing_rad": bearing,
        "occupancy": val,
        "source": src,
    }


def toy_blocked_by_obstacle(grid, pose, toy_xy, footprint=DEFAULT_FOOTPRINT):
    """Return True when a definite map obstacle blocks the line to a toy.

    Only definite occupied cells (value 100) count as blockers. Unknown and
    probable-free cells are treated as passable for this check. The toy cell
    itself and its immediate neighborhood are excluded so the toy's own marker
    does not block the line of sight.
    """
    planning = planning_map(grid, footprint)
    if planning is None or pose is None or toy_xy is None:
        return False
    try:
        x0, y0 = float(pose[0]), float(pose[1])
        x1, y1 = float(toy_xy[0]), float(toy_xy[1])
    except (TypeError, ValueError, IndexError):
        return False
    if not all(math.isfinite(v) for v in (x0, y0, x1, y1)):
        return False

    dx, dy = x1 - x0, y1 - y0
    distance = math.hypot(dx, dy)
    if distance <= planning.resolution:
        return False
    steps = max(1, int(math.ceil(distance / (planning.resolution * 0.5))))
    toy_cell = world_to_cell(grid, x1, y1)
    for i in range(1, steps):
        t = i / steps
        x = x0 + dx * t
        y = y0 + dy * t
        cell = world_to_cell(grid, x, y)
        if cell is None:
            continue
        row, col = cell
        if toy_cell is not None and abs(row - toy_cell[0]) <= 1 and abs(col - toy_cell[1]) <= 1:
            continue
        if planning.blocked_at(row, col) or planning.value_at(row, col) >= DEFINITE_OCCUPIED:
            return True
    return False

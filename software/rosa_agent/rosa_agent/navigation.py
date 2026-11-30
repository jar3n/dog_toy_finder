"""Pure-Python occupancy-grid helpers for ROSA frontier reporting.

The mapping node publishes an ``nav_msgs/OccupancyGrid`` on ``/map`` using full
occupancy probabilities: -1 is unknown, 0 is certainly free, 1..99 are probably
free with higher values meaning more occupancy risk, and 100 is definitely
occupied. This module turns that grid into a single footprint-safe farthest
frontier target. It has no ROS imports so the logic can be unit-tested without a
running graph.

ROSA does not plan paths in this module. The agent drives with its four motion
primitives, so the frontier helper only chooses the farthest boundary point and
reports it. The caller is responsible for keeping that target stable while the
robot moves toward it.

* Only definite occupied cells (100) are inflated by the robot footprint (plus
  a small margin), so a chosen frontier is never inside a mapped obstacle.
  Probable-free cells (1..99) remain traversable.
* Frontier candidates sit at the known/traversable-unknown boundary, so
  exploration advances one safe step at a time instead of jumping deep into
  unknown space. Probable-free cells count as known and traversable.
* The candidate farthest from the robot wins. Low clearance, unknown cells, and
  higher occupancy probabilities only break ties between equally distant
  candidates.

The Pico IR failsafe is still the last line of defence while the robot drives
through space the map does not yet describe.
"""

import math
import os
from collections import deque
from typing import NamedTuple

UNKNOWN = -1
FREE = 0
DEFINITE_OCCUPIED = 100

_NEIGHBORS = ((1, 0), (-1, 0), (0, 1), (0, -1))
_NEIGHBORS_8 = _NEIGHBORS + ((1, 1), (1, -1), (-1, 1), (-1, -1))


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
    """Robot size used to inflate obstacles when choosing a frontier.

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
CLEARANCE_COST_WEIGHT = _env_float("ROSA_CLEARANCE_WEIGHT", 3.0, 0.0)
UNKNOWN_COST_WEIGHT = _env_float("ROSA_UNKNOWN_COST_WEIGHT", 5.0, 0.0)
OCCUPANCY_COST_WEIGHT = _env_float("ROSA_OCCUPANCY_WEIGHT", 3.0, 0.0)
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
    """A grid prepared with footprint inflation and a clearance estimate."""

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

        # Clearance is the 4-connected distance from the nearest inflated
        # obstacle. A value of 1 means the footprint just fits; larger values
        # mean progressively more open space.
        self.clearance = [0] * self.count
        self.max_clearance = self.width + self.height
        queue = deque()
        for row in range(self.height):
            for col in range(self.width):
                index = row * self.width + col
                if self.blocked[index]:
                    continue
                for dr, dc in _NEIGHBORS:
                    nr, nc = row + dr, col + dc
                    if (0 <= nr < self.height and 0 <= nc < self.width
                            and self.blocked[nr * self.width + nc]):
                        self.clearance[index] = 1
                        queue.append(index)
                        break
        while queue:
            index = queue.popleft()
            row, col = divmod(index, self.width)
            next_value = self.clearance[index] + 1
            for dr, dc in _NEIGHBORS:
                nr, nc = row + dr, col + dc
                if not (0 <= nr < self.height and 0 <= nc < self.width):
                    continue
                neighbor = nr * self.width + nc
                if self.blocked[neighbor] or self.clearance[neighbor]:
                    continue
                self.clearance[neighbor] = next_value
                queue.append(neighbor)
        for index in range(self.count):
            if not self.blocked[index] and not self.clearance[index]:
                self.clearance[index] = self.max_clearance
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

    def clearance_at(self, row, col):
        return self.clearance[self.index(row, col)]

    def cell_center(self, row, col):
        return (
            self.meta["ox"] + (col + 0.5) * self.resolution,
            self.meta["oy"] + (row + 0.5) * self.resolution,
        )


def planning_map(grid, footprint=DEFAULT_FOOTPRINT):
    planning = PlanningMap(grid, footprint)
    return planning if planning.valid else None


def _distance_to(planning, predicate, radius):
    """Return a distance-in-cells array from the nearest matching seed.

    A single multi-source breadth-first search replaces scanning a large square
    neighbourhood around every cell. Unreached cells stay at ``-1`` and the walk
    stops expanding past ``radius``; a 200x200 grid is therefore handled in one
    pass per query instead of tens of millions of repeated checks.
    """
    distance = [-1] * planning.count
    queue = deque()
    for index, value in enumerate(planning.values):
        if predicate(value):
            distance[index] = 0
            queue.append(index)
    while queue:
        index = queue.popleft()
        current = distance[index]
        if current >= radius:
            continue
        row, col = divmod(index, planning.width)
        for dr, dc in _NEIGHBORS_8:
            nr, nc = row + dr, col + dc
            if not (0 <= nr < planning.height and 0 <= nc < planning.width):
                continue
            neighbor = nr * planning.width + nc
            if distance[neighbor] == -1:
                distance[neighbor] = current + 1
                queue.append(neighbor)
    return distance


def _penalty(planning, row, col):
    """Penalize low clearance, unknown cells, and risky occupancy values."""
    clearance = planning.clearance_at(row, col)
    score = CLEARANCE_COST_WEIGHT / (clearance + 1.0)
    value = planning.value_at(row, col)
    if value == UNKNOWN:
        score += UNKNOWN_COST_WEIGHT
    elif value > FREE:
        score += OCCUPANCY_COST_WEIGHT * value / DEFINITE_OCCUPIED
    return score


def farthest_frontier(grid, pose, min_distance=0.35,
                      footprint=DEFAULT_FOOTPRINT):
    """Return the farthest footprint-safe known/traversable-unknown target.

    The returned dict contains the world-frame ``goal`` point, its ``row`` and
    ``col``, and the cell's ``clearance_cells``. Candidates are the same
    footprint-safe boundary cells used for exploration; the one farthest from
    the robot wins, and clearance and occupancy only break exact distance ties.
    No path is computed and no motion is issued; the caller drives to the point
    with primitives and keeps the chosen point fixed while the map changes.
    """
    planning = planning_map(grid, footprint)
    if planning is None or pose is None:
        return None

    candidates = []
    boundary_radius = planning.inflation_cells + 1
    search_radius = boundary_radius + int(math.ceil(
        min_distance / planning.resolution
    ))
    # Known cells near unknown space are boundary candidates. Unknown cells
    # near known space are also candidates so exploration still has a target
    # when only the robot's own cell is mapped. Two bounded breadth-first
    # searches collect both sets in one pass over the grid.
    near_unknown = _distance_to(
        planning, lambda value: value == UNKNOWN, boundary_radius
    )
    near_known = _distance_to(
        planning,
        lambda value: FREE <= value < DEFINITE_OCCUPIED,
        search_radius,
    )

    def add_candidate(row, col):
        if planning.blocked_at(row, col):
            return
        point = planning.cell_center(row, col)
        distance = math.hypot(point[0] - pose[0], point[1] - pose[1])
        if distance < min_distance:
            return
        penalty = _penalty(planning, row, col)
        candidates.append((penalty, distance, row, col, point))

    for index in range(planning.count):
        value = planning.values[index]
        distance_to_unknown = near_unknown[index]
        if (FREE <= value < DEFINITE_OCCUPIED
                and 0 <= distance_to_unknown <= boundary_radius):
            row, col = divmod(index, planning.width)
            add_candidate(row, col)
            continue
        distance_to_known = near_known[index]
        if (value == UNKNOWN
                and 0 <= distance_to_known <= search_radius):
            row, col = divmod(index, planning.width)
            add_candidate(row, col)
    if not candidates:
        return None

    # Farthest first; ties go to the safer, more open cell.
    _penalty_value, _distance, row, col, point = min(
        candidates, key=lambda item: (-item[1], item[0], item[2], item[3])
    )
    return {
        "goal": point,
        "row": row,
        "col": col,
        "clearance_cells": planning.clearance_at(row, col),
    }

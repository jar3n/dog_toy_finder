"""Pure-Python occupancy-grid helpers for ROSA exploration and approach.

The mapping node publishes an ``nav_msgs/OccupancyGrid`` on ``/map`` using full
occupancy probabilities: -1 is unknown, 0 is certainly free, 1..99 are probably
free with higher values meaning more occupancy risk, and 100 is definitely
occupied. This module turns that grid into reachable frontiers and
obstacle-free waypoints. It has no ROS imports so the logic can be unit-tested
without a running graph.

The planner is designed for a robot dropped into an unmapped, changing space:

* Only definite occupied cells (100) are inflated by the robot footprint (plus
  a small margin), so routes never plan through a cell where a mapped obstacle
  blocks the chassis. Probable-free cells (1..99) remain traversable.
* Unknown cells are traversable but expensive, so the robot can explore into
  unmapped space and approach a toy seen before the area is mapped, while still
  preferring known-free routes whenever they exist.
* D* Lite incrementally repairs routes when mapped cells change, which suits an
  environment that is discovered and modified while the robot drives.
* Low clearance, unknown cells, and higher occupancy probabilities all cost
  more, so routes prefer open, certainly-free space where possible.
* Frontier candidates sit at the known/traversable-unknown boundary, so
  exploration advances one safe step at a time instead of jumping deep into
  unknown space. Probable-free cells count as known and traversable.
* Line-of-sight simplification may not cut through definite occupied cells or
  cells where the inflated footprint would collide with one.

The Pico IR failsafe is still the last line of defence while the robot follows
a path through space the map does not yet describe.
"""

import heapq
import math
import os
from collections import deque
from typing import NamedTuple

UNKNOWN = -1
FREE = 0
DEFINITE_OCCUPIED = 100

_NEIGHBORS = ((1, 0), (-1, 0), (0, 1), (0, -1))
_AROUND = (
    (-1, -1), (-1, 0), (-1, 1),
    (0, -1),           (0, 1),
    (1, -1),  (1, 0),  (1, 1),
)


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
    """Robot size used to inflate obstacles during planning.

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


class _GridView:
    """A grid-shaped view over copied occupancy data."""

    def __init__(self, info, data):
        self.info = info
        self.data = data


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


class _PlanningMap:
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

    def count_within(self, row, col, radius, value):
        """Count raw cells of ``value`` within a Chebyshev radius of a cell."""
        count = 0
        row0 = max(0, row - radius)
        row1 = min(self.height, row + radius + 1)
        col0 = max(0, col - radius)
        col1 = min(self.width, col + radius + 1)
        for candidate_row in range(row0, row1):
            base = candidate_row * self.width
            for candidate_col in range(col0, col1):
                if self.values[base + candidate_col] == value:
                    count += 1
        return count

    def unknown_within(self, row, col, radius):
        return self.count_within(row, col, radius, UNKNOWN)


def _planning_map(grid, footprint):
    planning = _PlanningMap(grid, footprint)
    return planning if planning.valid else None


def overlay_obstacles(grid, obstacles, radius=1):
    """Return a grid copy with recorded obstacle points marked as occupied.

    Vision observations gathered during a scan are merged into the map used for
    planning even if the mapping node has not published them yet. They are
    written as definite occupied (100), and footprint inflation then keeps the
    route away from those cells.
    """
    meta = _meta(grid)
    if meta is None or not obstacles:
        return grid
    data = list(getattr(grid, "data", []))
    for point in obstacles:
        if isinstance(point, dict):
            x, y = point.get("x"), point.get("y")
        else:
            x, y = point[0], point[1]
        if x is None or y is None:
            continue
        cell = world_to_cell(grid, x, y)
        if cell is None:
            continue
        for dr in range(-radius, radius + 1):
            for dc in range(-radius, radius + 1):
                row, col = cell[0] + dr, cell[1] + dc
                if not _in_bounds(meta, row, col):
                    continue
                index = row * meta["width"] + col
                if data[index] < DEFINITE_OCCUPIED:
                    data[index] = DEFINITE_OCCUPIED
    return _GridView(grid.info, data)


def _nearest_free(grid, cell, planning=None, max_radius=20):
    """Find the nearest known traversable cell to ``cell`` within a radius.

    Values 0..99 count as known/traversable, so probable-free cells (including
    the mapper's 90-occupancy floor) can be frontiers, starts, and goals. Values
    below 0 are unknown and are not returned here; 100 is a definite obstacle.
    """
    meta = _meta(grid)
    if meta is None or cell is None:
        return None
    row, col = cell
    for radius in range(max_radius + 1):
        for dr in range(-radius, radius + 1):
            for dc in range(-radius, radius + 1):
                if max(abs(dr), abs(dc)) != radius:
                    continue
                nr, nc = row + dr, col + dc
                if not _in_bounds(meta, nr, nc):
                    continue
                value = _value(grid, nr, nc, meta)
                if value is None or not FREE <= value < DEFINITE_OCCUPIED:
                    continue
                if planning is not None and planning.blocked_at(nr, nc):
                    continue
                return (nr, nc)
    return None


def _nearest_safe_free(grid, cell, planning):
    """Prefer a known traversable cell where the whole robot footprint fits."""
    safe = _nearest_free(grid, cell, planning)
    if safe is not None:
        return safe
    # The robot may already be in a tight spot; allow its current traversable
    # cell as the start of an escape route rather than refusing to plan at all.
    return _nearest_free(grid, cell)


def _line_cells(start, goal):
    """Bresenham cell sequence between two cells, inclusive."""
    row, col = start
    end_row, end_col = goal
    d_row = abs(end_row - row)
    d_col = abs(end_col - col)
    step_row = 1 if end_row > row else -1
    step_col = 1 if end_col > col else -1
    error = d_col - d_row
    cells = []
    while True:
        cells.append((row, col))
        if (row, col) == (end_row, end_col):
            return cells
        doubled = 2 * error
        if doubled > -d_row:
            error -= d_row
            col += step_col
        if doubled < d_col:
            error += d_col
            row += step_row


def _line_clear(planning, start, goal):
    """True when every cell on the straight cell path is safe.

    The start cell is allowed to be inside the inflated region because it can
    be the robot's current pose; every other cell must fit the footprint.
    """
    for cell in _line_cells(start, goal):
        row, col = cell
        if not planning.in_bounds(cell):
            return False
        if planning.value_at(row, col) >= DEFINITE_OCCUPIED:
            return False
        if cell != start and planning.blocked_at(row, col):
            return False
    return True


class DStarLitePlanner:
    """Incremental D* Lite planner for a changing occupancy grid.

    The planner searches backward from ``goal`` and keeps ``g``/``rhs`` values
    between calls. When the map changes, only the changed cells and their
    neighbours are repaired instead of restarting the whole search. Cells inside
    the inflated footprint of a definite occupied cell are impassable; unknown
    cells and probable-free cells (1..99) are traversable at a higher cost, and
    entering a known cell costs more when it has low clearance or a higher
    occupancy probability.
    """

    def __init__(self, planning, start, goal):
        self.planning = planning
        self.start = tuple(start)
        self.goal = tuple(goal)
        self.km = 0.0
        self.g = {}
        self.rhs = {}
        self.open = []
        self.open_keys = {}
        self.signature = self._signature(planning)
        self.rhs[self.goal] = 0.0
        self._push(self.goal)

    @staticmethod
    def _distance(left, right):
        return abs(left[0] - right[0]) + abs(left[1] - right[1])

    def _h(self, cell):
        # D* Lite searches backward from the goal, so the heuristic must
        # estimate the distance from the robot's start to each cell.
        return self._distance(self.start, cell)

    def _step_cost(self, planning, cell):
        row, col = cell
        value = planning.value_at(row, col)
        if (value >= DEFINITE_OCCUPIED
                or (planning.blocked_at(row, col) and cell != self.start)):
            return math.inf
        if value == UNKNOWN:
            # Unknown space is passable but deliberately expensive, so the
            # robot prefers mapped routes and only expands the map as needed.
            return 1.0 + UNKNOWN_COST_WEIGHT
        clearance = planning.clearance_at(row, col)
        cost = 1.0 + CLEARANCE_COST_WEIGHT / (clearance + 1.0)
        if value > FREE:
            # Probable-free cells stay traversable but cost more as occupancy
            # risk rises, including the mapper's 90-occupancy floor.
            cost += OCCUPANCY_COST_WEIGHT * value / DEFINITE_OCCUPIED
        return cost

    def _signature(self, planning):
        """Record the cost of every cell so map changes can be detected."""
        signature = {}
        for row in range(planning.height):
            for col in range(planning.width):
                cell = (row, col)
                signature[cell] = self._step_cost(planning, cell)
        return signature

    def _neighbors(self, cell):
        for dr, dc in _NEIGHBORS:
            neighbor = (cell[0] + dr, cell[1] + dc)
            if self.planning.in_bounds(neighbor):
                yield neighbor

    def _key(self, cell):
        g_value = self.g.get(cell, math.inf)
        rhs_value = self.rhs.get(cell, math.inf)
        estimate = min(g_value, rhs_value)
        return (estimate + self._h(cell) + self.km, estimate + self.km)

    def _push(self, cell):
        key = self._key(cell)
        self.open_keys[cell] = key
        heapq.heappush(self.open, (key, cell))

    def _pop(self):
        while self.open:
            key, cell = heapq.heappop(self.open)
            if self.open_keys.get(cell) == key:
                del self.open_keys[cell]
                return key, cell
        return None

    def _update_vertex(self, cell):
        """Recompute rhs from the cost of entering each successor cell."""
        if cell == self.goal:
            self.rhs[cell] = 0.0
        else:
            best = math.inf
            for successor in self._neighbors(cell):
                edge = self._step_cost(self.planning, successor)
                if edge < math.inf:
                    candidate = edge + self.g.get(successor, math.inf)
                    if candidate < best:
                        best = candidate
            self.rhs[cell] = best
        if self.g.get(cell, math.inf) != self.rhs[cell]:
            self._push(cell)
        else:
            self.open_keys.pop(cell, None)

    def _compute_shortest_path(self):
        while self.open:
            start_key = self._key(self.start)
            if (self.open[0][0] >= start_key
                    and self.g.get(self.start, math.inf)
                    == self.rhs.get(self.start, math.inf)):
                break
            entry = self._pop()
            if entry is None:
                break
            _key, cell = entry
            if self.g.get(cell, math.inf) > self.rhs.get(cell, math.inf):
                self.g[cell] = self.rhs[cell]
            else:
                self.g[cell] = math.inf
            self._update_vertex(cell)
            for neighbor in self._neighbors(cell):
                self._update_vertex(neighbor)

    def update(self, planning, start):
        """Move the robot start and repair cells whose costs changed."""
        new_start = tuple(start)
        if new_start != self.start:
            self.km += self._distance(self.start, new_start)
            self.start = new_start
        signature = self._signature(planning)
        changed = [cell for cell, cost in signature.items()
                   if cost != self.signature.get(cell, math.inf)]
        self.signature = signature
        self.planning = planning
        for cell in changed:
            if cell != self.goal:
                self.g[cell] = math.inf
            self._update_vertex(cell)
            for neighbor in self._neighbors(cell):
                self._update_vertex(neighbor)

    def plan(self):
        """Return the current start-to-goal cell path, or ``[]`` if none."""
        if (not self.planning.in_bounds(self.start)
                or not self.planning.in_bounds(self.goal)
                or self.planning.value_at(*self.start) >= DEFINITE_OCCUPIED
                or self.planning.value_at(*self.goal) >= DEFINITE_OCCUPIED
                or self.planning.blocked_at(*self.goal)):
            return []
        self._compute_shortest_path()
        if self.rhs.get(self.start, math.inf) == math.inf:
            return []

        path = [self.start]
        current = self.start
        while current != self.goal:
            best_cell = None
            best_cost = math.inf
            for successor in self._neighbors(current):
                edge = self._step_cost(self.planning, successor)
                if edge < math.inf:
                    candidate = edge + self.g.get(successor, math.inf)
                    if candidate < best_cost:
                        best_cost = candidate
                        best_cell = successor
            if best_cell is None:
                return []
            current = best_cell
            path.append(current)
            if len(path) > self.planning.count:
                return []
        return path


class PlannerCache:
    """Reuse D* Lite planners by goal so map changes repair previous searches."""

    def __init__(self, max_entries=8):
        self._planners = {}
        self._max_entries = max(1, int(max_entries))

    def plan(self, grid, start, goal, footprint):
        planning = _planning_map(grid, footprint)
        if planning is None or start is None or goal is None:
            return []
        key = (
            tuple(footprint),
            planning.meta["resolution"],
            planning.width,
            planning.height,
            planning.meta["ox"],
            planning.meta["oy"],
            tuple(goal),
        )
        planner = self._planners.get(key)
        if planner is None:
            planner = DStarLitePlanner(planning, start, goal)
            if len(self._planners) >= self._max_entries:
                self._planners.pop(next(iter(self._planners)))
            self._planners[key] = planner
        else:
            planner.update(planning, start)
        return planner.plan()


_PLANNER_CACHE = PlannerCache()


def d_star_lite(grid, start, goal, footprint=DEFAULT_FOOTPRINT):
    """Return a clearance-aware D* Lite path from ``start`` to ``goal``.

    Endpoints must be traversable (0..99) or unknown; definite occupied cells
    and cells inside their inflated footprint are impassable, except that the
    start cell may be inside the inflated area if the robot is already in a
    tight spot. Unknown and probable-free cells are traversable at a higher
    cost so an unmapped or risky space can be explored. Repeated
    calls with the same goal reuse the planner so newly mapped obstacles trigger
    incremental repair instead of a fresh full search.
    """
    return _PLANNER_CACHE.plan(grid, start, goal, footprint)


def _simplify(planning, path):
    """Remove intermediate cells when the direct line stays footprint-safe."""
    if len(path) <= 2:
        return list(path)
    result = [path[0]]
    index = 0
    while index < len(path) - 1:
        target = len(path) - 1
        while target > index + 1 and not _line_clear(
            planning, path[index], path[target]
        ):
            target -= 1
        result.append(path[target])
        index = target
    return result


def simplify(grid, path, footprint=DEFAULT_FOOTPRINT):
    planning = _planning_map(grid, footprint)
    if planning is None or len(path) <= 2:
        return list(path)
    return _simplify(planning, path)


def _points_from_planning(planning, path):
    """Convert a cell path into world-frame waypoints."""
    points = []
    for row, col in _simplify(planning, path):
        points.append(planning.cell_center(row, col))
    return points


def _points(grid, path, footprint=DEFAULT_FOOTPRINT):
    planning = _planning_map(grid, footprint)
    if planning is None:
        return []
    return _points_from_planning(planning, path)


def _clearance_score(distance, planning, row, col):
    """Rank a candidate by distance, clearance, and occupancy confidence."""
    clearance = planning.clearance_at(row, col)
    score = distance + CLEARANCE_COST_WEIGHT / (clearance + 1.0)
    value = planning.value_at(row, col)
    if value == UNKNOWN:
        score += UNKNOWN_COST_WEIGHT
    elif value > FREE:
        score += OCCUPANCY_COST_WEIGHT * value / DEFINITE_OCCUPIED
    return score


def plan_to_frontier(grid, pose, min_distance=0.35, max_candidates=60,
                     footprint=DEFAULT_FOOTPRINT):
    """Plan a route to the closest reachable safe known/unknown boundary.

    A frontier candidate is a cell at the known/traversable-unknown boundary
    where no definite obstacle blocks the footprint. Known cells with values
    0..99 (including probable-free space) are preferred over unknown boundary
    cells; unknown cells let the robot expand an empty map one short step at a
    time instead of being stuck until something is already known beyond its pose.
    """
    planning = _planning_map(grid, footprint)
    if planning is None or pose is None:
        return None
    start = _nearest_safe_free(grid, world_to_cell(grid, pose[0], pose[1]),
                               planning)

    candidates = []
    boundary_radius = planning.inflation_cells + 1
    search_radius = boundary_radius + int(math.ceil(
        min_distance / planning.resolution
    ))
    known_cells = [
        (row, col)
        for row in range(planning.height)
        for col in range(planning.width)
        if FREE <= planning.value_at(row, col) < DEFINITE_OCCUPIED
    ]
    # Unknown frontier cells are enumerated from the known/traversable area
    # instead of scanning a large neighbourhood around every cell in the map.
    unknown_cells = set()
    for row, col in known_cells:
        for dr in range(-search_radius, search_radius + 1):
            nr = row + dr
            if not 0 <= nr < planning.height:
                continue
            for dc in range(-search_radius, search_radius + 1):
                nc = col + dc
                if not 0 <= nc < planning.width:
                    continue
                if planning.value_at(nr, nc) == UNKNOWN:
                    unknown_cells.add((nr, nc))

    def add_candidate(row, col, neighbors):
        if not neighbors or planning.blocked_at(row, col):
            return
        point = planning.cell_center(row, col)
        distance = math.hypot(point[0] - pose[0], point[1] - pose[1])
        if distance < min_distance:
            return
        score = _clearance_score(distance, planning, row, col)
        candidates.append((score, distance, -neighbors, row, col, point))

    for row, col in known_cells:
        add_candidate(
            row, col, planning.unknown_within(row, col, boundary_radius)
        )
    for row, col in unknown_cells:
        add_candidate(row, col, 1)
    candidates.sort()

    for _score, _distance, _unknown, row, col, point in candidates[:max_candidates]:
        path = _PLANNER_CACHE.plan(grid, start, (row, col), footprint)
        if path:
            return {
                "goal": point,
                "points": _points_from_planning(planning, path),
                "clearance_cells": planning.clearance_at(row, col),
            }
    return None


def plan_near_goal(grid, pose, goal_x, goal_y, stop_distance=0.45,
                   max_candidates=60, footprint=DEFAULT_FOOTPRINT):
    """Plan a traversable route to a footprint-safe pose near ``(goal_x, goal_y)``.

    The approach point is a known/traversable (0..99) or unknown cell inside
    ``stop_distance`` of the goal where no definite obstacle blocks the
    footprint. Lower-occupancy cells are preferred; unknown cells allow
    approaching a toy before the area around it has been mapped. The toy's own
    definitely-occupied map cell and cells blocked by footprint inflation are
    never waypoints.
    """
    planning = _planning_map(grid, footprint)
    if planning is None or pose is None:
        return None
    start = _nearest_safe_free(grid, world_to_cell(grid, pose[0], pose[1]),
                               planning)
    if math.hypot(pose[0] - goal_x, pose[1] - goal_y) <= stop_distance:
        return {"goal": (float(pose[0]), float(pose[1])), "points": []}

    candidates = []
    for row in range(planning.height):
        for col in range(planning.width):
            if (planning.value_at(row, col) >= DEFINITE_OCCUPIED
                    or planning.blocked_at(row, col)):
                continue
            point = planning.cell_center(row, col)
            distance_to_goal = math.hypot(point[0] - goal_x, point[1] - goal_y)
            if distance_to_goal > stop_distance:
                continue
            distance_to_robot = math.hypot(point[0] - pose[0], point[1] - pose[1])
            score = _clearance_score(distance_to_robot, planning, row, col)
            candidates.append((score, distance_to_robot, row, col, point))
    candidates.sort()

    for _score, _distance, row, col, point in candidates[:max_candidates]:
        path = _PLANNER_CACHE.plan(grid, start, (row, col), footprint)
        if path:
            return {
                "goal": point,
                "points": _points_from_planning(planning, path),
                "clearance_cells": planning.clearance_at(row, col),
            }
    return None

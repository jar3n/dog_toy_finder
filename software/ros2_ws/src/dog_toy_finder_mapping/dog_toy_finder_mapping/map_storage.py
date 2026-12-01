"""Pure-Python occupancy-map state and persistence for the mapping node.

This module has no ROS imports so the update and storage behaviour can be
tested without a running graph. ``/map`` carries a full occupancy probability:
``-1`` unknown, ``0`` certain free, ``1..99`` probable free (occupancy
probability in percent), and ``100`` definite occupied. A parallel source grid
is published on ``/map_sources`` so the viewer can show which sensor produced
each occupied cell.

State is kept per evidence type:

* ``certain_free_mask`` -- only robot traversal, the cell 5 cm ahead, and a
  genuinely clear IR reading may write these cells;
* ``vision_free_prob`` -- probable-free evidence from depth/vision rays before a
  valid hit, with exponential decay to a configurable floor, plus the wall-clock
  time each cell was last updated;
* one mask per obstacle source (IR, vision, depth, agreement, toy).

A new depth map updates only the squares it actually measures: the hit squares
and the squares before each valid ray. A ray at or beyond the usable range has
no hit and never creates an obstacle at the range boundary. Only the nearest
valid sample per ground ray is used, and nothing behind a definite hit in the
same frame or behind an IR obstacle is written, because the cameras cannot see
through walls. A ray with no usable depth provides no measurement and leaves the
map untouched. Free evidence decays exponentially
with distance from the robot, so a nearby sample is trusted more than a distant
one; that same value weights the new sample when it is averaged with older or
neighbouring evidence. Known neighbour evidence at the same or a nearer range
is averaged in as well, so a square behind a likely obstacle is pulled toward
that obstacle's low free probability instead of staying optimistic. An estimate
outside ``vision_free_recent_window_s`` is stale and is replaced by the new
measurement, but never erased back to unknown. Definite obstacle hits and IR
evidence always override free evidence. Depth-only obstacles use hysteresis: a
hit needs ``depth_hit_confirmations`` observations to be written, and a clear
ray needs ``depth_clear_confirmations`` consecutive observations to remove it,
so one noisy scan cannot make a vision-only square flicker. A nearer hit that
contradicts an older, farther depth hit recorded from the same robot pose needs
one extra confirmation, so a stationary robot cannot replace a known wall with
a single closer ghost.

Sensor trust is hierarchical: IR evidence wins over everything, and a square
the robot drove through is certain free and heavily distrusts vision-derived
obstacle labels. Vision, depth, and toy never replace an IR cell's provenance
label, add free probability to it, or relabel a driven square. Each IR obstacle
cell remembers the robot pose
and heading that saw it. A later clear IR reading can clear that cell only when
the robot has returned near the recorded position and is facing roughly the
same way; among those cells, only the ones close enough to the robot are
updated, so the nearest squares clear first. Turning away or staying far away
does not erase the hit by itself; driving through the cell still marks it free.

Helpers mutate that state and write it to a compressed ``.npz`` file
atomically. Reloading restores the exact source state, not just the composed
occupancy values, so mapping can continue after restart. A saved map can also
be cleared at startup for a fresh rerun.
"""

import math
import os
from pathlib import Path
import time

import numpy as np

MAP_VERSION = 4

# A nearer hit needs one extra confirmation when it contradicts a farther hit
# seen from the same pose. Tolerances absorb odometry noise without letting a
# genuinely moved robot count as stationary.
NEAR_HIT_EXTRA_CONFIRMATIONS = 1
DEPTH_SAME_POSE_POSITION_TOLERANCE_M = 0.05
DEPTH_SAME_POSE_YAW_TOLERANCE_DEG = 10.0
DEPTH_POSE_FIELDS = ("depth_obstacle_x", "depth_obstacle_y",
                     "depth_obstacle_yaw", "depth_obstacle_range")

# /map occupancy values.
UNKNOWN = -1
FREE = 0
OCCUPIED = 100

# /map_sources labels. Vision-derived probable-free cells keep their source
# label even though their /map value is a probability, not a sensor ID.
SOURCE_NONE = 0
VISION_FREE = 65
TOY = 60
VISION_ONLY = 70
DEPTH_ONLY = 75
BOTH = 85
IR_ONLY = 100

OBSTACLE_MASKS = ("ir_mask", "vision_mask", "both_mask", "toy_mask",
                  "depth_mask")
VISION_DERIVED_MASKS = ("vision_mask", "depth_mask", "toy_mask")
IR_DERIVED_MASKS = ("ir_mask", "both_mask")
MASK_NAMES = OBSTACLE_MASKS
META_FIELDS = ("resolution", "width", "height", "origin_x", "origin_y")


def normalise_meta(meta):
    """Return a plain metadata dict with the expected numeric types."""
    return {
        "resolution": float(meta["resolution"]),
        "width": int(meta["width"]),
        "height": int(meta["height"]),
        "origin_x": float(meta["origin_x"]),
        "origin_y": float(meta["origin_y"]),
    }


def as_bool(value):
    """Parse ROS launch strings as booleans, not Python truthiness."""
    if isinstance(value, bool):
        return value
    if isinstance(value, (int, float)):
        return bool(value)
    return str(value).strip().lower() in ("1", "true", "yes", "on")


def meta_matches(left, right):
    """True when two map geometries describe the same grid."""
    for key in META_FIELDS:
        if key in ("width", "height"):
            if int(left[key]) != int(right[key]):
                return False
        elif abs(float(left[key]) - float(right[key])) > 1e-9:
            return False
    return True


def probable_free_probability(distance_m, range_m, minimum_probability=0.10,
                              decay_m=None):
    """Return p_free for a clear ray sample: exponential decay to a floor.

    ``decay_m`` is the e-folding distance; when omitted it is one third of
    ``range_m``. The curve is normalised so p_free is 1 at the robot and the
    configured floor at ``range_m``.
    """
    distance = max(0.0, float(distance_m))
    span = float(range_m)
    floor = min(1.0, max(0.0, float(minimum_probability)))
    if span <= 0.0 or floor >= 1.0:
        return floor
    if distance >= span:
        return floor
    decay = float(decay_m) if decay_m is not None else span / 3.0
    if not math.isfinite(decay) or decay <= 0.0:
        decay = span / 3.0
    end = math.exp(-span / decay)
    if end >= 1.0 - 1e-12:
        return 1.0
    shape = (math.exp(-distance / decay) - end) / (1.0 - end)
    return min(1.0, max(floor, floor + (1.0 - floor) * shape))


class MapState:
    """Mutable evidence state for one occupancy grid."""

    def __init__(self, meta, state=None):
        self.meta = normalise_meta(meta)
        shape = (self.meta["height"], self.meta["width"])
        if state is None:
            self.certain_free_mask = np.zeros(shape, dtype=bool)
            self.vision_free_prob = np.zeros(shape, dtype=np.float32)
            self.vision_free_stamp = np.full(shape, np.nan, dtype=np.float64)
            self.ir_mask = np.zeros(shape, dtype=bool)
            self.vision_mask = np.zeros(shape, dtype=bool)
            self.both_mask = np.zeros(shape, dtype=bool)
            self.toy_mask = np.zeros(shape, dtype=bool)
            self.depth_mask = np.zeros(shape, dtype=bool)
            self.depth_hit_votes = np.zeros(shape, dtype=np.uint8)
            self.depth_clear_votes = np.zeros(shape, dtype=np.uint8)
            for name in DEPTH_POSE_FIELDS:
                setattr(self, name, np.full(shape, np.nan, dtype=np.float64))
            self.ir_obstacle_yaw = np.full(shape, np.nan, dtype=np.float32)
            self.ir_obstacle_x = np.full(shape, np.nan, dtype=np.float64)
            self.ir_obstacle_y = np.full(shape, np.nan, dtype=np.float64)
            # Display-only evidence: cells a toy check actually observed and
            # found empty. This never changes /map or /map_sources.
            self.searched_mask = np.zeros(shape, dtype=bool)
            self.toys = []
            return

        empty = np.zeros(shape, dtype=bool)
        # Version 1/2 snapshots stored source labels in ``free_grid``; only the
        # FREE entries were certain free. Version 3 stores the mask directly.
        if "certain_free_mask" in state:
            self.certain_free_mask = np.array(
                state["certain_free_mask"], dtype=bool, copy=True)
        else:
            old_free = np.array(state.get("free_grid", empty), copy=True)
            self.certain_free_mask = old_free == FREE
        self.vision_free_prob = np.array(
            state.get("vision_free_prob", np.zeros(shape, dtype=np.float32)),
            dtype=np.float32, copy=True)
        np.clip(self.vision_free_prob, 0.0, 1.0, out=self.vision_free_prob)
        self.vision_free_stamp = np.array(
            state.get("vision_free_stamp",
                      np.full(shape, np.nan, dtype=np.float64)),
            dtype=np.float64, copy=True)
        self.vision_free_stamp[~np.isfinite(self.vision_free_stamp)] = np.nan

        self.ir_mask = np.array(state["ir_mask"], dtype=bool, copy=True)
        self.vision_mask = np.array(state["vision_mask"], dtype=bool, copy=True)
        self.both_mask = np.array(state["both_mask"], dtype=bool, copy=True)
        self.toy_mask = np.array(state["toy_mask"], dtype=bool, copy=True)
        self.depth_mask = np.array(state.get("depth_mask", empty),
                                   dtype=bool, copy=True)
        # Older snapshots predate depth-obstacle hysteresis; start those cells
        # with no votes. An existing depth hit stays occupied until the
        # configured number of clear observations arrives.
        self.depth_hit_votes = np.array(
            state.get("depth_hit_votes", np.zeros(shape, dtype=np.uint8)),
            dtype=np.uint8, copy=True)
        self.depth_clear_votes = np.array(
            state.get("depth_clear_votes", np.zeros(shape, dtype=np.uint8)),
            dtype=np.uint8, copy=True)
        # Older snapshots have no depth-hit pose, so those cells cannot claim a
        # nearer hit contradicts them until they are seen again.
        for name in DEPTH_POSE_FIELDS:
            values = np.array(
                state.get(name, np.full(shape, np.nan, dtype=np.float64)),
                dtype=np.float64, copy=True)
            values[~np.isfinite(values)] = np.nan
            setattr(self, name, values)
        # Old maps have no per-cell IR heading, so their IR cells may be
        # cleared by any later clear-IR reading.
        self.ir_obstacle_yaw = np.array(
            state.get("ir_obstacle_yaw",
                      np.full(shape, np.nan, dtype=np.float32)),
            dtype=np.float32, copy=True)
        self.ir_obstacle_yaw[~np.isfinite(self.ir_obstacle_yaw)] = np.nan
        self.ir_obstacle_x = np.array(
            state.get("ir_obstacle_x",
                      np.full(shape, np.nan, dtype=np.float64)),
            dtype=np.float64, copy=True)
        self.ir_obstacle_y = np.array(
            state.get("ir_obstacle_y",
                      np.full(shape, np.nan, dtype=np.float64)),
            dtype=np.float64, copy=True)
        self.ir_obstacle_x[~np.isfinite(self.ir_obstacle_x)] = np.nan
        self.ir_obstacle_y[~np.isfinite(self.ir_obstacle_y)] = np.nan
        # Version 3 and older snapshots predate the toy-checked layer; start
        # with nothing marked as checked.
        self.searched_mask = np.array(
            state.get("searched_mask", empty), dtype=bool, copy=True)
        # Old ``depth_free_mask`` evidence is deliberately ignored: depth
        # misses are not free-space evidence.
        self.toys = [tuple(float(value) for value in item)
                     for item in state.get("toys", [])]
        expected = {
            "certain_free_mask": shape,
            "vision_free_prob": shape,
            "vision_free_stamp": shape,
            "ir_mask": shape,
            "vision_mask": shape,
            "both_mask": shape,
            "toy_mask": shape,
            "depth_mask": shape,
            "depth_hit_votes": shape,
            "depth_clear_votes": shape,
            **{name: shape for name in DEPTH_POSE_FIELDS},
            "ir_obstacle_yaw": shape,
            "ir_obstacle_x": shape,
            "ir_obstacle_y": shape,
            "searched_mask": shape,
        }
        for name, wanted in expected.items():
            if getattr(self, name).shape != wanted:
                raise ValueError(
                    "saved %s has shape %s, expected %s"
                    % (name, getattr(self, name).shape, wanted)
                )

    def world_to_cell(self, x, y):
        """Return ``(row, col)`` for a world point, or None when outside.

        The small epsilon keeps an exact cell boundary (for example a point
        5 cm ahead on a 5 cm grid) in the cell it enters instead of letting
        floating-point truncation leave it in the previous cell.
        """
        epsilon = 1e-9
        col = int((float(x) - self.meta["origin_x"]) / self.meta["resolution"]
                  + epsilon)
        row = int((float(y) - self.meta["origin_y"]) / self.meta["resolution"]
                  + epsilon)
        if 0 <= row < self.meta["height"] and 0 <= col < self.meta["width"]:
            return row, col
        return None

    def cell_center(self, row, col):
        """Return the world-frame centre of a cell."""
        return (
            self.meta["origin_x"] + (col + 0.5) * self.meta["resolution"],
            self.meta["origin_y"] + (row + 0.5) * self.meta["resolution"],
        )

    @staticmethod
    def bresenham(row0, col0, row1, col1):
        """Return the inclusive 4-connected cell line between two cells."""
        cells = []
        d_row = abs(row1 - row0)
        d_col = abs(col1 - col0)
        step_row = 1 if row0 < row1 else -1
        step_col = 1 if col0 < col1 else -1
        error = d_row - d_col
        while True:
            cells.append((row0, col0))
            if row0 == row1 and col0 == col1:
                return cells
            doubled = 2 * error
            if doubled > -d_col:
                error -= d_col
                row0 += step_row
            if doubled < d_row:
                error += d_row
                col0 += step_col

    def mark_free(self, row, col, clear_ir=True, ir_yaw=None,
                  ir_yaw_tolerance=0.0, robot_pose=None,
                  ir_revisit_position_tolerance=0.0, ir_clear_radius=0.0):
        """Mark one certain-free cell, clearing obstacle and probable evidence.

        A square the robot actually drove through is certain free: all
        vision-derived obstacle masks, including toys, are cleared. The toy
        position list is kept as map memory, but it no longer labels the cell as
        an obstacle. IR-derived cells are kept unless the clear reading is a
        genuine revisit: the robot must be near where the obstacle was
        recorded, facing roughly the same way, and (when a clear radius is
        configured) close enough to the cell itself. Old maps without a
        recorded position use the legacy heading-only rule.
        """
        if 0 <= row < self.meta["height"] and 0 <= col < self.meta["width"]:
            clear_ir_cell = clear_ir
            recorded_yaw = float(self.ir_obstacle_yaw[row, col])
            if clear_ir_cell and ir_yaw is not None and math.isfinite(recorded_yaw):
                delta = math.atan2(math.sin(float(ir_yaw) - recorded_yaw),
                                   math.cos(float(ir_yaw) - recorded_yaw))
                if abs(delta) > float(ir_yaw_tolerance):
                    clear_ir_cell = False
                elif robot_pose is not None:
                    recorded_x = float(self.ir_obstacle_x[row, col])
                    recorded_y = float(self.ir_obstacle_y[row, col])
                    if math.isfinite(recorded_x) and math.isfinite(recorded_y):
                        revisit_m = math.hypot(
                            float(robot_pose[0]) - recorded_x,
                            float(robot_pose[1]) - recorded_y)
                        position_tolerance = float(
                            ir_revisit_position_tolerance)
                        if position_tolerance > 0.0 and revisit_m > position_tolerance:
                            clear_ir_cell = False
                        clear_radius = float(ir_clear_radius)
                        if clear_ir_cell and clear_radius > 0.0:
                            cell_x, cell_y = self.cell_center(row, col)
                            distance_m = math.hypot(
                                cell_x - float(robot_pose[0]),
                                cell_y - float(robot_pose[1]))
                            if distance_m > clear_radius:
                                clear_ir_cell = False
            preserved_ir = (not clear_ir_cell and any(
                getattr(self, name)[row, col] for name in IR_DERIVED_MASKS))
            self.certain_free_mask[row, col] = not preserved_ir
            self.vision_free_prob[row, col] = 0.0
            self.vision_free_stamp[row, col] = np.nan
            for name in OBSTACLE_MASKS:
                if name in IR_DERIVED_MASKS and not clear_ir_cell:
                    continue
                getattr(self, name)[row, col] = False
                if name == "depth_mask":
                    # An IR clear or traversal is authoritative; do not leave
                    # hysteresis votes or a remembered hit pose that could
                    # shorten or falsely distrust a later depth hit.
                    self.depth_hit_votes[row, col] = 0
                    self.depth_clear_votes[row, col] = 0
                    for field in DEPTH_POSE_FIELDS:
                        getattr(self, field)[row, col] = np.nan
                if clear_ir_cell and name in IR_DERIVED_MASKS:
                    self.ir_obstacle_yaw[row, col] = np.nan
                    self.ir_obstacle_x[row, col] = np.nan
                    self.ir_obstacle_y[row, col] = np.nan

    def mark_free_patch(self, x, y, radius, clear_ir=True, ir_yaw=None,
                        ir_yaw_tolerance=0.0, robot_pose=None,
                        ir_revisit_position_tolerance=0.0,
                        ir_clear_radius=0.0):
        """Mark a square patch around a world point as certain free."""
        cell = self.world_to_cell(x, y)
        if cell is None:
            return
        for row in range(max(0, cell[0] - radius),
                         min(self.meta["height"], cell[0] + radius + 1)):
            for col in range(max(0, cell[1] - radius),
                             min(self.meta["width"], cell[1] + radius + 1)):
                self.mark_free(
                    row, col, clear_ir=clear_ir, ir_yaw=ir_yaw,
                    ir_yaw_tolerance=ir_yaw_tolerance,
                    robot_pose=robot_pose,
                    ir_revisit_position_tolerance=ir_revisit_position_tolerance,
                    ir_clear_radius=ir_clear_radius)

    def mark_free_ahead(self, x, y, yaw, distance, radius=0, clear_ir=True,
                        ir_yaw=None, ir_yaw_tolerance=0.0,
                        robot_pose=None, ir_revisit_position_tolerance=0.0,
                        ir_clear_radius=0.0):
        """Mark the region ``distance`` ahead of the robot as certain free."""
        self.mark_free_patch(
            x + distance * math.cos(yaw),
            y + distance * math.sin(yaw),
            radius,
            clear_ir=clear_ir,
            ir_yaw=ir_yaw,
            ir_yaw_tolerance=ir_yaw_tolerance,
            robot_pose=robot_pose,
            ir_revisit_position_tolerance=ir_revisit_position_tolerance,
            ir_clear_radius=ir_clear_radius,
        )

    def mark_traversed(self, previous, cell):
        """Fill certain-free cells between two successive robot cells."""
        if previous is None or cell is None or previous == cell:
            return
        for row, col in self.bresenham(previous[0], previous[1], cell[0], cell[1]):
            self.mark_free(row, col)

    def mark_patch(self, mask_name, x, y, radius, yaw=None, robot_pose=None):
        """Mark a square patch around a world point in one source mask."""
        cell = self.world_to_cell(x, y)
        if cell is None:
            return
        mask = getattr(self, mask_name)
        row0 = max(0, cell[0] - radius)
        row1 = min(self.meta["height"], cell[0] + radius + 1)
        col0 = max(0, cell[1] - radius)
        col1 = min(self.meta["width"], cell[1] + radius + 1)
        patch = (slice(row0, row1), slice(col0, col1))
        ir_protected = self.ir_mask | self.both_mask
        if mask_name in VISION_DERIVED_MASKS:
            # IR evidence is the top of the trust hierarchy, and a square the
            # robot drove through is certain free. Vision, depth, and toy
            # evidence may not replace either kind of cell.
            writable = ~ir_protected[patch] & ~self.certain_free_mask[patch]
            region = mask[patch]
            region[writable] = True
            # Vision evidence may not add free probability to an IR-backed
            # cell; any stale probability there is discarded instead.
            self.vision_free_prob[patch] = 0.0
            self.vision_free_stamp[patch] = np.nan
        else:
            mask[patch] = True
            self.vision_free_prob[patch] = 0.0
            self.vision_free_stamp[patch] = np.nan
            if mask_name in IR_DERIVED_MASKS:
                # IR wins here; a stale depth-hit pose must not be used later
                # to distrust a nearer reading from the same spot.
                for field in DEPTH_POSE_FIELDS:
                    getattr(self, field)[patch] = np.nan
        if mask_name in IR_DERIVED_MASKS and yaw is not None:
            # Remember the pose and heading so a later clear reading can tell
            # a genuine revisit from a different spot or a turned robot.
            self.ir_obstacle_yaw[patch] = float(yaw)
            if robot_pose is not None:
                self.ir_obstacle_x[patch] = float(robot_pose[0])
                self.ir_obstacle_y[patch] = float(robot_pose[1])

    def mark_ahead(self, mask_name, x, y, yaw, distance, radius):
        """Mark a square obstacle patch ``distance`` metres ahead."""
        self.mark_patch(
            mask_name,
            x + distance * math.cos(yaw),
            y + distance * math.sin(yaw),
            radius,
            yaw=yaw,
            robot_pose=(x, y, yaw),
        )

    def _searched_writable(self, rows, cols):
        """Return which cells may be labelled checked-without-a-toy.

        The layer is display-only, but it must not paint a cell the map already
        treats as an obstacle: a wall is not evidence that the toy is absent.
        """
        occupied = (self.ir_mask | self.both_mask | self.vision_mask
                    | self.depth_mask | self.toy_mask)
        return ~occupied[rows, cols]

    def mark_searched_cells(self, cells):
        """Mark observed cells as checked for a toy and found empty."""
        if not cells:
            return 0
        rows = np.fromiter((int(cell[0]) for cell in cells), dtype=np.int64)
        cols = np.fromiter((int(cell[1]) for cell in cells), dtype=np.int64)
        inside = ((rows >= 0) & (rows < self.meta["height"])
                  & (cols >= 0) & (cols < self.meta["width"]))
        rows, cols = rows[inside], cols[inside]
        if rows.size == 0:
            return 0
        writable = self._searched_writable(rows, cols)
        self.searched_mask[rows[writable], cols[writable]] = True
        return int(np.count_nonzero(writable))

    def mark_searched_wedge(self, pose, range_m, half_angle_rad):
        """Mark a forward sector as checked when no depth map was available."""
        if pose is None:
            return 0
        span = max(0.0, float(range_m))
        half_angle = max(0.0, float(half_angle_rad))
        if span <= 0.0:
            return 0
        px, py = float(pose[0]), float(pose[1])
        yaw = float(pose[2])
        resolution = self.meta["resolution"]
        row0 = max(0, int(math.floor(
            (py - span - self.meta["origin_y"]) / resolution)) - 1)
        row1 = min(self.meta["height"], int(math.ceil(
            (py + span - self.meta["origin_y"]) / resolution)) + 1)
        col0 = max(0, int(math.floor(
            (px - span - self.meta["origin_x"]) / resolution)) - 1)
        col1 = min(self.meta["width"], int(math.ceil(
            (px + span - self.meta["origin_x"]) / resolution)) + 1)
        occupied = (self.ir_mask | self.both_mask | self.vision_mask
                    | self.depth_mask | self.toy_mask)
        marked = 0
        for row in range(row0, row1):
            for col in range(col0, col1):
                cx, cy = self.cell_center(row, col)
                dx, dy = cx - px, cy - py
                distance = math.hypot(dx, dy)
                if distance > span:
                    continue
                if distance > resolution * 0.5 and half_angle > 0.0:
                    delta = math.atan2(
                        math.sin(math.atan2(dy, dx) - yaw),
                        math.cos(math.atan2(dy, dx) - yaw))
                    if abs(delta) > half_angle:
                        continue
                if occupied[row, col]:
                    continue
                self.searched_mask[row, col] = True
                marked += 1
        return marked

    @staticmethod
    def _ground_ray(u, v, fx, cx):
        """Return unit ``(ahead, left)`` components for one camera pixel."""
        if fx <= 0.0:
            return None
        lateral = (float(cx) - float(u)) / float(fx)
        norm = math.hypot(1.0, lateral)
        if not math.isfinite(norm) or norm <= 0.0:
            return None
        return (1.0 / norm, lateral / norm)

    @staticmethod
    def _point_at_range(pose, direction, range_m):
        """Return an odom-frame point ``range_m`` along a ground-plane ray."""
        ahead_unit, left_unit = direction
        ahead = float(range_m) * ahead_unit
        left = float(range_m) * left_unit
        yaw = float(pose[2])
        return (
            float(pose[0]) + ahead * math.cos(yaw) - left * math.sin(yaw),
            float(pose[1]) + ahead * math.sin(yaw) + left * math.cos(yaw),
        )

    @staticmethod
    def _world_ray(pose, direction):
        """Return the ground-plane ray unit vector in odom frame."""
        ahead, left = direction
        yaw = float(pose[2])
        return (
            ahead * math.cos(yaw) - left * math.sin(yaw),
            ahead * math.sin(yaw) + left * math.cos(yaw),
        )

    def _depth_hits_from_same_pose(self, pose):
        """Return rows/cols of definite depth hits seen from ``pose``."""
        rows, cols = np.nonzero(self.depth_mask)
        if rows.size == 0:
            return rows, cols
        hit_x = self.depth_obstacle_x[rows, cols]
        hit_y = self.depth_obstacle_y[rows, cols]
        hit_yaw = self.depth_obstacle_yaw[rows, cols]
        dx = hit_x - float(pose[0])
        dy = hit_y - float(pose[1])
        tolerance = DEPTH_SAME_POSE_POSITION_TOLERANCE_M
        matching = (np.isfinite(hit_x) & np.isfinite(hit_y)
                    & np.isfinite(hit_yaw)
                    & (dx * dx + dy * dy <= tolerance * tolerance))
        if np.any(matching):
            delta = np.arctan2(
                np.sin(hit_yaw[matching] - float(pose[2])),
                np.cos(hit_yaw[matching] - float(pose[2])))
            yaw_tolerance = math.radians(DEPTH_SAME_POSE_YAW_TOLERANCE_DEG)
            matching_indices = np.nonzero(matching)[0]
            matching[matching_indices[np.abs(delta) > yaw_tolerance]] = False
        return rows[matching], cols[matching]

    def _contradicts_farther_depth_hit(self, pose, direction, hit_range,
                                       radius=0):
        """True when this nearer ray contradicts an older hit from here."""
        rows, cols = self._depth_hits_from_same_pose(pose)
        if rows.size == 0:
            return False
        ray_x, ray_y = self._world_ray(pose, direction)
        cell_x = (self.meta["origin_x"]
                  + (cols + 0.5) * self.meta["resolution"])
        cell_y = (self.meta["origin_y"]
                  + (rows + 0.5) * self.meta["resolution"])
        offset_x = cell_x - float(pose[0])
        offset_y = cell_y - float(pose[1])
        along = offset_x * ray_x + offset_y * ray_y
        across = np.abs(offset_x * ray_y - offset_y * ray_x)
        # Hit patches can span a few cells, so allow a little cross-ray slack.
        cell_tolerance = self.meta["resolution"] * (1.5 + max(0, int(radius)))
        farther = along > hit_range + self.meta["resolution"] * 0.5
        return bool(np.any(farther & (across <= cell_tolerance)))

    def _neighbor_free_estimate(self, row, col, pose, prior_prob,
                                prior_stamp, prior_certain, prior_obstacle,
                                occupied_cells, window, now):
        """Return known same/nearer neighbour free evidence for one cell.

        Unknown and stale probable-free neighbours are ignored rather than
        treated as obstacles. Cells farther from the robot than the target are
        ignored too, so a square in front of a definite hit is not penalised by
        that hit; a square behind an obstacle is penalised because the obstacle
        is nearer.
        """
        cell_x, cell_y = self.cell_center(row, col)
        cell_distance = math.hypot(
            cell_x - float(pose[0]), cell_y - float(pose[1]))
        weighted = 0.0
        total_weight = 0.0
        for dr in (-1, 0, 1):
            for dc in (-1, 0, 1):
                if dr == 0 and dc == 0:
                    continue
                nr, nc = row + dr, col + dc
                if not (0 <= nr < self.meta["height"]
                        and 0 <= nc < self.meta["width"]):
                    continue
                nx, ny = self.cell_center(nr, nc)
                neighbor_distance = math.hypot(
                    nx - float(pose[0]), ny - float(pose[1]))
                if neighbor_distance > cell_distance + 1e-9:
                    continue
                if neighbor_distance < cell_distance - 1e-9:
                    weight = 1.0
                else:
                    weight = 0.5
                if prior_obstacle[nr, nc] or (nr, nc) in occupied_cells:
                    value = 0.0
                elif prior_certain[nr, nc]:
                    value = 1.0
                elif prior_prob[nr, nc] > 0.0:
                    stamp = float(prior_stamp[nr, nc])
                    if window <= 0.0 or not math.isfinite(stamp):
                        continue
                    if abs(now - stamp) > window:
                        continue
                    value = float(prior_prob[nr, nc])
                else:
                    continue
                weighted += weight * value
                total_weight += weight
        return weighted / total_weight if total_weight > 0.0 else None

    def _first_ray_blocker_index(self, target, pose, camera_cell, blockers):
        """Return the line index of the first nearer blocker, or ``None``.

        ``blockers`` contains IR obstacles and definite hits measured in the
        current frame. Older depth hits are deliberately excluded so a later
        clear ray can still release them through hysteresis.
        """
        if not (0 <= target[0] < self.meta["height"]
                and 0 <= target[1] < self.meta["width"]):
            return None
        tx, ty = self.cell_center(*target)
        target_distance = math.hypot(tx - float(pose[0]), ty - float(pose[1]))
        line = self.bresenham(camera_cell[0], camera_cell[1],
                              target[0], target[1])
        for index, cell in enumerate(line[1:-1], start=1):
            if not (0 <= cell[0] < self.meta["height"]
                    and 0 <= cell[1] < self.meta["width"]):
                continue
            if not blockers[cell]:
                continue
            bx, by = self.cell_center(*cell)
            if math.hypot(bx - float(pose[0]),
                          by - float(pose[1])) < target_distance - 1e-9:
                return index
        return None

    def _ray_cell_is_blocked(self, target, pose, camera_cell, blockers):
        """True when a nearer definite cell lies on the ray to ``target``."""
        return self._first_ray_blocker_index(
            target, pose, camera_cell, blockers) is not None

    def _update_depth_obstacle_votes(self, cells, hit,
                                     hit_confirmations, clear_confirmations,
                                     contradictory_cells=None):
        """Apply one depth observation per cell with hysteresis.

        A hit starts or sustains ``depth_mask``; a clear ray must be seen
        ``clear_confirmations`` times in a row before the cell is released. A
        hit in ``contradictory_cells`` needs one extra confirmation. IR
        evidence is never touched. Returns the cells whose mask changed.
        """
        if not cells:
            return set()
        rows = np.fromiter((cell[0] for cell in cells), dtype=np.int64)
        cols = np.fromiter((cell[1] for cell in cells), dtype=np.int64)
        ir_protected = self.ir_mask | self.both_mask
        writable = (~ir_protected[rows, cols]
                    & ~self.certain_free_mask[rows, cols])
        rows, cols = rows[writable], cols[writable]
        if rows.size == 0:
            return set()

        if hit:
            self.depth_clear_votes[rows, cols] = 0
            votes = np.minimum(
                self.depth_hit_votes[rows, cols].astype(np.int32) + 1,
                hit_confirmations + NEAR_HIT_EXTRA_CONFIRMATIONS
            ).astype(np.uint8)
            self.depth_hit_votes[rows, cols] = votes
            required = np.full(rows.shape, hit_confirmations, dtype=np.int32)
            if contradictory_cells:
                contradicted = np.fromiter(
                    ((int(row), int(col)) in contradictory_cells
                     for row, col in zip(rows, cols)),
                    dtype=bool, count=rows.size)
                required[contradicted] += NEAR_HIT_EXTRA_CONFIRMATIONS
            confirmed = votes >= required
            self.depth_mask[rows[confirmed], cols[confirmed]] = True
        else:
            self.depth_hit_votes[rows, cols] = 0
            votes = np.minimum(
                self.depth_clear_votes[rows, cols].astype(np.int32) + 1,
                clear_confirmations).astype(np.uint8)
            self.depth_clear_votes[rows, cols] = votes
            confirmed = votes >= clear_confirmations
            self.depth_mask[rows[confirmed], cols[confirmed]] = False
            self.depth_clear_votes[rows[confirmed], cols[confirmed]] = 0
            for field in DEPTH_POSE_FIELDS:
                getattr(self, field)[rows[confirmed], cols[confirmed]] = np.nan

        changed_rows, changed_cols = rows[confirmed], cols[confirmed]
        return {(int(row), int(col))
                for row, col in zip(changed_rows, changed_cols)}

    def apply_depth_map(self, pose, decoded, occupied_radius=0,
                        min_range_m=0.12, max_depth_m=None,
                        vision_free_min_probability=0.10,
                        vision_free_recent_window_s=10.0,
                        vision_free_neighbor_weight=1.0,
                        vision_free_decay_m=None,
                        depth_hit_confirmations=1,
                        depth_clear_confirmations=3, now=None,
                        mark_searched=False):
        """Fuse one depth map into the depth-derived evidence layers.

        Rays with a hit closer than the usable range mark occupied cells at the
        hit and give the cells before it a probable-free value that decays
        exponentially with distance from the robot. A ray at or beyond the
        usable range gives no hit: it contributes weak free evidence before the
        boundary but never creates an occupied cell there. Only the nearest
        valid sample per ground ray is used,
        and any cell behind a definite hit in this frame or behind an IR
        obstacle is ignored: the cameras cannot see through walls. Older depth
        hits are not occluders, so a later clear ray can still release them.
        A pixel with no usable depth provides no measurement for any square and
        is ignored entirely. That same distance-derived value is the trust
        weight of the new sample: a far sample changes an older or neighbouring
        estimate less than a near sample does. A depth obstacle needs
        ``depth_hit_confirmations`` hits to
        be written and ``depth_clear_confirmations`` consecutive clear rays to
        be removed, so vision-only squares do not flicker on one noisy scan.
        A nearer hit that replaces an older, farther depth hit seen from the
        same pose needs one extra confirmation. Stale evidence is replaced but
        never erased to unknown. Certain-free
        cells are never downgraded to a probability by this method. With
        ``mark_searched`` every valid free-space cell observed by this frame is
        also flagged in the display-only ``searched_mask``; cells on a hit or
        beyond an occluder are not.
        """
        if pose is None or not isinstance(decoded, dict):
            return 0
        camera_cell = self.world_to_cell(pose[0], pose[1])
        if camera_cell is None:
            return 0

        width = int(decoded.get("width", 0))
        height = int(decoded.get("height", 0))
        fx = float(decoded.get("fx", 0.0))
        cx = float(decoded.get("cx", 0.0))
        depths = decoded.get("depth") or []
        observed = decoded.get("observed") or []
        image_width = float(decoded.get("image_width") or width)
        image_height = float(decoded.get("image_height") or height)
        # Both the mapper's configured range and the payload's sensor range
        # cap a usable hit. The tighter one wins so a saturated reading is not
        # mistaken for an obstacle at the edge of the sensor's range.
        limits = []
        for value in (max_depth_m, decoded.get("max_depth_m")):
            if value in (None, ""):
                continue
            candidate = float(value)
            if math.isfinite(candidate) and candidate > 0.0:
                limits.append(candidate)
        limit = min(limits) if limits else 5.0
        floor = min(1.0, max(0.0, float(vision_free_min_probability)))
        window = max(0.0, float(vision_free_recent_window_s))
        neighbor_weight = max(0.0, float(vision_free_neighbor_weight))
        decay_m = (None if vision_free_decay_m is None
                   else float(vision_free_decay_m))
        hit_confirmations = max(1, int(depth_hit_confirmations))
        clear_confirmations = max(1, int(depth_clear_confirmations))
        now = float(time.time() if now is None else now)
        if not math.isfinite(now):
            now = float(time.time())
        if (width <= 0 or height <= 0 or fx <= 0.0
                or len(depths) < width * height
                or len(observed) < width * height or limit <= 0.0):
            return 0

        occupied_cells = set()
        contradictory_hits = set()
        hit_ranges = {}
        free_updates = {}
        ir_protected = self.ir_mask | self.both_mask
        # Neighbour evidence is read from the state before this frame is
        # written so one ray cannot bias the next ray's estimate.
        prior_prob = self.vision_free_prob.copy()
        prior_stamp = self.vision_free_stamp.copy()
        prior_certain = self.certain_free_mask.copy()
        # Vision-derived obstacles on driven squares are heavily distrusted,
        # so they must not influence a neighbour's free estimate either.
        prior_obstacle = (ir_protected
                          | ((self.vision_mask | self.depth_mask
                              | self.toy_mask)
                             & ~self.certain_free_mask))
        min_range = max(0.0, float(min_range_m))
        radius = max(0, int(occupied_radius))

        # Several depth pixels can project onto the same ground ray. Keep only
        # the nearest valid hit, otherwise a far sample would describe squares
        # behind the near obstacle as free.
        samples = {}
        for row in range(height):
            for col in range(width):
                index = row * width + col
                if not observed[index]:
                    continue
                u = (col + 0.5) * image_width / width
                v = (row + 0.5) * image_height / height
                direction = self._ground_ray(u, v, fx, cx)
                if direction is None:
                    continue

                depth = depths[index]
                if depth is None:
                    # No usable depth means no measurement for any square.
                    # Leave the existing map exactly as it was.
                    continue
                lateral = (cx - u) * float(depth) / fx
                raw_range = math.hypot(float(depth), lateral)
                if raw_range <= min_range:
                    continue
                # A ray at or beyond the usable range reports no surface. It
                # can still support weak free evidence before the boundary,
                # but must never create an occupied cell there.
                has_hit = raw_range < limit
                hit_range = min(raw_range, limit)

                end = self._point_at_range(pose, direction, hit_range)
                end_cell = self.world_to_cell(end[0], end[1])
                if end_cell is None:
                    continue
                previous = samples.get(direction)
                if previous is None or hit_range < previous["hit_range"]:
                    samples[direction] = {
                        "hit_range": hit_range,
                        "end_cell": end_cell,
                        "has_hit": has_hit,
                        "direction": direction,
                    }

        # Definite hits from this frame and authoritative IR cells occlude
        # everything farther along their rays. Prior depth hits are excluded so
        # hysteresis clear rays can still pass through them and release them.
        shape = (self.meta["height"], self.meta["width"])
        blockers = np.zeros(shape, dtype=bool)
        for sample in samples.values():
            if not sample["has_hit"]:
                continue
            end_row, end_col = sample["end_cell"]
            patch_cells = []
            for dr in range(-radius, radius + 1):
                for dc in range(-radius, radius + 1):
                    r, c = end_row + dr, end_col + dc
                    if 0 <= r < shape[0] and 0 <= c < shape[1]:
                        patch_cells.append((r, c))
            for cell in patch_cells:
                # A hit on a driven square is a vision outlier, not a wall.
                if self.certain_free_mask[cell]:
                    continue
                blockers[cell] = True
        blockers |= ir_protected

        for sample in samples.values():
            end_cell = sample["end_cell"]
            line = self.bresenham(camera_cell[0], camera_cell[1],
                                  end_cell[0], end_cell[1])
            blocker_index = self._first_ray_blocker_index(
                end_cell, pose, camera_cell, blockers)

            if blocker_index is None:
                if sample["has_hit"]:
                    contradicted = self._contradicts_farther_depth_hit(
                        pose, sample["direction"],
                        sample["hit_range"], radius)
                    for dr in range(-radius, radius + 1):
                        for dc in range(-radius, radius + 1):
                            cell = (end_cell[0] + dr, end_cell[1] + dc)
                            if not (0 <= cell[0] < shape[0]
                                    and 0 <= cell[1] < shape[1]):
                                continue
                            if (ir_protected[cell]
                                    or self.certain_free_mask[cell]):
                                continue
                            if self._ray_cell_is_blocked(
                                    cell, pose, camera_cell, blockers):
                                continue
                            occupied_cells.add(cell)
                            previous_range = hit_ranges.get(cell)
                            if (previous_range is None
                                    or sample["hit_range"] < previous_range):
                                hit_ranges[cell] = sample["hit_range"]
                            if contradicted:
                                contradictory_hits.add(cell)
                # Cells strictly before the endpoint get probabilistic free
                # evidence. The endpoint is only occupied for a real hit; an
                # at/beyond-range ray never writes an obstacle there.
                visible_cells = line[1:-1]
            else:
                # The hit is hidden behind a nearer obstacle. The stretch
                # before that obstacle is still visible and may be marked
                # free; everything from the obstacle outward is not measured.
                visible_cells = line[1:blocker_index]

            for cell in visible_cells:
                if not (0 <= cell[0] < shape[0]
                        and 0 <= cell[1] < shape[1]):
                    continue
                if ir_protected[cell]:
                    continue
                cx_m, cy_m = self.cell_center(*cell)
                distance = math.hypot(cx_m - float(pose[0]),
                                      cy_m - float(pose[1]))
                probability = probable_free_probability(
                    distance, limit, floor, decay_m)
                free_updates[cell] = max(free_updates.get(cell, 0.0),
                                         probability)

        updated_cells = occupied_cells | set(free_updates)
        # Hysteresis: a single noisy scan cannot clear an existing depth-only
        # obstacle. Hits and clear rays update per-cell votes instead.
        confirmed_hits = self._update_depth_obstacle_votes(
            occupied_cells, True, hit_confirmations, clear_confirmations,
            contradictory_hits)
        self._update_depth_obstacle_votes(
            set(free_updates), False, hit_confirmations, clear_confirmations)

        for row, col in confirmed_hits:
            self.vision_free_prob[row, col] = 0.0
            self.vision_free_stamp[row, col] = np.nan
            self.depth_obstacle_x[row, col] = float(pose[0])
            self.depth_obstacle_y[row, col] = float(pose[1])
            self.depth_obstacle_yaw[row, col] = float(pose[2])
            self.depth_obstacle_range[row, col] = float(
                hit_ranges[(row, col)])

        for (row, col), probability in free_updates.items():
            if (self.certain_free_mask[row, col]
                    or (row, col) in occupied_cells):
                continue
            # p_free already decays exponentially with distance, so it is also
            # the trust placed in this new sample. A near sample therefore
            # outweighs older/neighbour evidence more than a far sample does.
            new_weight = max(1e-3, probability)
            estimates = [(probability, new_weight)]
            previous = float(self.vision_free_prob[row, col])
            stamp = float(self.vision_free_stamp[row, col])
            if (window > 0.0 and previous > 0.0 and math.isfinite(stamp)
                    and abs(now - stamp) <= window):
                # Multiple rays inside one frame are reduced to their maximum
                # above; overlapping recent frames are averaged here.
                estimates.append((previous, 1.0))
            if neighbor_weight > 0.0:
                neighbor = self._neighbor_free_estimate(
                    row, col, pose, prior_prob, prior_stamp, prior_certain,
                    prior_obstacle, occupied_cells, window, now)
                if neighbor is not None:
                    estimates.append((neighbor, neighbor_weight))
            total_weight = sum(weight for _, weight in estimates)
            probability = sum(value * weight for value, weight in estimates)
            self.vision_free_prob[row, col] = probability / total_weight
            self.vision_free_stamp[row, col] = now

        if mark_searched:
            # Only free-space cells before a hit are observed; the endpoint of
            # a ray is a wall or the sensor's range limit, not checked floor.
            self.mark_searched_cells(set(free_updates))

        return len(updated_cells)

    def record_toy(self, x, y, radius=1):
        """Mark toy occupancy after the caller has deduplicated the position."""
        self.toys.append((float(x), float(y)))
        self.mark_patch("toy_mask", x, y, radius)
        # A toy found here contradicts an earlier "checked, no toy" label on
        # the same squares, so clear the display-only layer around the toy.
        cell = self.world_to_cell(x, y)
        if cell is not None:
            self.searched_mask[
                max(0, cell[0] - radius):
                min(self.meta["height"], cell[0] + radius + 1),
                max(0, cell[1] - radius):
                min(self.meta["width"], cell[1] + radius + 1)] = False

    def compose(self):
        """Return the full occupancy probability published on ``/map``.

        -1 is unknown, 0 certain free, 1..99 probable free (rounded occupancy
        probability), and 100 a definite obstacle from any source mask.
        Vision-derived probabilities never become 0 or 100.
        """
        data = np.full(self.vision_free_prob.shape, UNKNOWN, dtype=np.int8)
        probable = self.vision_free_prob > 0.0
        if np.any(probable):
            values = np.rint(
                100.0 * (1.0 - np.clip(self.vision_free_prob, 0.0, 1.0)))
            values = np.clip(values, 1, 99).astype(np.int8)
            data[probable] = values[probable]
        data[self.certain_free_mask] = FREE
        # IR is authoritative over a driven square; vision-derived obstacle
        # evidence is not.
        for name in IR_DERIVED_MASKS:
            data[getattr(self, name)] = OCCUPIED
        vision_obstacles = ((self.vision_mask | self.depth_mask
                             | self.toy_mask)
                            & ~self.certain_free_mask)
        data[vision_obstacles] = OCCUPIED
        return data

    def compose_sources(self):
        """Return the ``/map_sources`` label grid aligned with ``compose()``.

        IR obstacle labels have final priority, and vision-derived obstacle
        labels are suppressed on cells the robot drove through.
        """
        shape = self.certain_free_mask.shape
        sources = np.zeros(shape, dtype=np.int8)
        probable = self.vision_free_prob > 0.0
        sources[probable] = VISION_FREE
        # A driven/IR-clear cell has no sensor provenance, even if stale
        # probability evidence is still present in the underlying array.
        sources[self.certain_free_mask] = SOURCE_NONE

        vision_obstacles = ((self.vision_mask | self.depth_mask
                             | self.toy_mask)
                            & ~self.certain_free_mask)
        sources[self.vision_mask & vision_obstacles] = VISION_ONLY
        sources[self.depth_mask & vision_obstacles] = DEPTH_ONLY
        sources[self.ir_mask] = IR_ONLY
        agreement = self.both_mask | (
            ((self.ir_mask.astype(np.int8) + self.vision_mask
              + self.depth_mask) >= 2) & ~self.certain_free_mask)
        sources[agreement] = BOTH
        # Toy labels override other vision provenance, but not an IR hit or a
        # square the robot drove through.
        sources[self.toy_mask & vision_obstacles] = TOY
        # An IR-backed agreement cell keeps the multi-sensor label; plain IR
        # cells use the stronger IR-only label. Neither can be displaced by a
        # later vision, depth, or toy reading.
        sources[self.both_mask] = BOTH
        sources[self.ir_mask] = IR_ONLY
        return sources

    def compose_searched(self):
        """Return the display-only toy-checked layer: 1 checked, 0 not."""
        return self.searched_mask.astype(np.int8)

    def snapshot(self):
        """Return a copy of the source state for storage."""
        return {
            "meta": dict(self.meta),
            "certain_free_mask": self.certain_free_mask.copy(),
            "vision_free_prob": self.vision_free_prob.copy(),
            "vision_free_stamp": self.vision_free_stamp.copy(),
            "ir_mask": self.ir_mask.copy(),
            "vision_mask": self.vision_mask.copy(),
            "both_mask": self.both_mask.copy(),
            "toy_mask": self.toy_mask.copy(),
            "depth_mask": self.depth_mask.copy(),
            "depth_hit_votes": self.depth_hit_votes.copy(),
            "depth_clear_votes": self.depth_clear_votes.copy(),
            **{name: getattr(self, name).copy()
               for name in DEPTH_POSE_FIELDS},
            "ir_obstacle_yaw": self.ir_obstacle_yaw.copy(),
            "ir_obstacle_x": self.ir_obstacle_x.copy(),
            "ir_obstacle_y": self.ir_obstacle_y.copy(),
            "searched_mask": self.searched_mask.copy(),
            "toys": list(self.toys),
        }


def save_state(path, state):
    """Atomically save one map snapshot to a compressed ``.npz`` file."""
    meta = normalise_meta(state["meta"])
    toys = np.asarray(state.get("toys", []), dtype=np.float64).reshape(-1, 2)
    arrays = {
        "version": np.array([MAP_VERSION], dtype=np.int64),
        "saved_at": np.array([time.time()], dtype=np.float64),
        "resolution": np.array([meta["resolution"]], dtype=np.float64),
        "width": np.array([meta["width"]], dtype=np.int64),
        "height": np.array([meta["height"]], dtype=np.int64),
        "origin_x": np.array([meta["origin_x"]], dtype=np.float64),
        "origin_y": np.array([meta["origin_y"]], dtype=np.float64),
        "certain_free_mask": np.asarray(state["certain_free_mask"], dtype=bool),
        "vision_free_prob": np.asarray(
            state["vision_free_prob"], dtype=np.float32),
        "vision_free_stamp": np.asarray(
            state["vision_free_stamp"], dtype=np.float64),
        "depth_hit_votes": np.asarray(
            state.get("depth_hit_votes",
                      np.zeros(state["certain_free_mask"].shape,
                               dtype=np.uint8)),
            dtype=np.uint8),
        "depth_clear_votes": np.asarray(
            state.get("depth_clear_votes",
                      np.zeros(state["certain_free_mask"].shape,
                               dtype=np.uint8)),
            dtype=np.uint8),
        **{
            name: np.asarray(
                state.get(name,
                          np.full(state["certain_free_mask"].shape,
                                  np.nan, dtype=np.float64)),
                dtype=np.float64)
            for name in DEPTH_POSE_FIELDS
        },
        "ir_obstacle_yaw": np.asarray(
            state["ir_obstacle_yaw"], dtype=np.float32),
        "ir_obstacle_x": np.asarray(
            state["ir_obstacle_x"], dtype=np.float64),
        "ir_obstacle_y": np.asarray(
            state["ir_obstacle_y"], dtype=np.float64),
        "searched_mask": np.asarray(
            state.get("searched_mask",
                      np.zeros(state["certain_free_mask"].shape, dtype=bool)),
            dtype=bool),
        "toys": toys,
    }
    for name in MASK_NAMES:
        arrays[name] = np.asarray(state[name], dtype=bool)

    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    temporary = target.with_name(target.name + ".tmp")
    with temporary.open("wb") as handle:
        np.savez_compressed(handle, **arrays)
        handle.flush()
        os.fsync(handle.fileno())
    os.replace(temporary, target)
    return target


def reset_state(path):
    """Delete a saved map and its stale temporary file.

    Returns the number of files removed. A missing map is not an error, so the
    call is safe to make on every fresh run.
    """
    if path is None or not str(path).strip():
        return 0
    target = Path(path)
    temporary = target.with_name(target.name + ".tmp")
    removed = 0
    for candidate in (target, temporary):
        try:
            candidate.unlink()
            removed += 1
        except FileNotFoundError:
            pass
    return removed


def load_state(path, expected_meta=None):
    """Load a saved map or return ``(None, reason)`` when it cannot be used."""
    target = Path(path)
    if not target.exists():
        return None, "no saved map at %s" % target
    try:
        with np.load(target, allow_pickle=False) as data:
            version = int(data["version"][0])
            if version not in (1, 2, 3, MAP_VERSION):
                return None, "unsupported saved map version %d" % version
            meta = {
                "resolution": float(data["resolution"][0]),
                "width": int(data["width"][0]),
                "height": int(data["height"][0]),
                "origin_x": float(data["origin_x"][0]),
                "origin_y": float(data["origin_y"][0]),
            }
            if expected_meta is not None and not meta_matches(meta, expected_meta):
                return None, (
                    "saved map geometry %gx%g at (%.2f, %.2f) does not match "
                    "current geometry"
                    % (meta["width"], meta["height"],
                       meta["origin_x"], meta["origin_y"])
                )
            state = {
                "meta": meta,
                "version": version,
                "saved_at": float(data["saved_at"][0]),
                "toys": [tuple(float(value) for value in row)
                         for row in data["toys"]],
            }
            if version >= 3:
                state["certain_free_mask"] = np.array(
                    data["certain_free_mask"], dtype=bool, copy=True)
                state["vision_free_prob"] = np.array(
                    data["vision_free_prob"], dtype=np.float32, copy=True)
            else:
                # v1/v2 stored source labels in free_grid. FREE (0) meant
                # certain free; depth_free_mask is intentionally discarded.
                old_free = np.array(data["free_grid"], dtype=np.int8, copy=True)
                state["certain_free_mask"] = old_free == FREE
                state["vision_free_prob"] = np.zeros(
                    old_free.shape, dtype=np.float32)
            shape = state["certain_free_mask"].shape
            state["vision_free_stamp"] = np.array(
                data["vision_free_stamp"] if "vision_free_stamp" in data
                else np.full(shape, np.nan, dtype=np.float64),
                dtype=np.float64, copy=True)
            state["ir_obstacle_yaw"] = np.array(
                data["ir_obstacle_yaw"] if "ir_obstacle_yaw" in data
                else np.full(shape, np.nan, dtype=np.float32),
                dtype=np.float32, copy=True)
            state["ir_obstacle_x"] = np.array(
                data["ir_obstacle_x"] if "ir_obstacle_x" in data
                else np.full(shape, np.nan, dtype=np.float64),
                dtype=np.float64, copy=True)
            state["ir_obstacle_y"] = np.array(
                data["ir_obstacle_y"] if "ir_obstacle_y" in data
                else np.full(shape, np.nan, dtype=np.float64),
                dtype=np.float64, copy=True)
            for name in MASK_NAMES:
                if name in data:
                    state[name] = np.array(data[name], dtype=bool, copy=True)
                elif name == "depth_mask":
                    # Version 1 maps predate the depth layer.
                    state[name] = np.zeros(
                        state["certain_free_mask"].shape, dtype=bool)
                else:
                    raise KeyError("missing %s" % name)
            for name in ("depth_hit_votes", "depth_clear_votes"):
                state[name] = np.array(
                    data[name] if name in data
                    else np.zeros(shape, dtype=np.uint8),
                    dtype=np.uint8, copy=True)
            for name in DEPTH_POSE_FIELDS:
                state[name] = np.array(
                    data[name] if name in data
                    else np.full(shape, np.nan, dtype=np.float64),
                    dtype=np.float64, copy=True)
            # Version 3 and older maps have no toy-checked layer. The saved
            # snapshot version is not bumped for this optional array.
            state["searched_mask"] = np.array(
                data["searched_mask"] if "searched_mask" in data
                else np.zeros(shape, dtype=bool), dtype=bool, copy=True)
    except Exception as error:
        return None, "could not load %s: %s" % (target, error)
    return state, None

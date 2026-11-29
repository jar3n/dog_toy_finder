"""Pure-Python occupancy-map state and persistence for the mapping node.

This module has no ROS imports so the update and storage behaviour can be
tested without a running graph. The mapping node keeps a source grid plus one
mask per obstacle source, including separate free/occupied layers for depth
maps; these helpers mutate that state and write it to a compressed ``.npz``
file atomically. Reloading restores the exact source state, not just the
composed occupancy values, so mapping can continue after restart. A saved map
can also be cleared at startup for a fresh rerun.
"""

import math
import os
from pathlib import Path
import time

import numpy as np

MAP_VERSION = 2

UNKNOWN = -1
FREE = 0
TOY = 60
VISION_ONLY = 70
DEPTH_ONLY = 75
BOTH = 85
IR_ONLY = 100

DEPTH_MASKS = ("depth_mask", "depth_free_mask")
MASK_NAMES = (
    "ir_mask", "vision_mask", "both_mask", "toy_mask",
) + DEPTH_MASKS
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


class MapState:
    """Mutable source state for one occupancy grid."""

    def __init__(self, meta, state=None):
        self.meta = normalise_meta(meta)
        shape = (self.meta["height"], self.meta["width"])
        if state is None:
            self.free_grid = np.full(shape, UNKNOWN, dtype=np.int8)
            self.ir_mask = np.zeros(shape, dtype=bool)
            self.vision_mask = np.zeros(shape, dtype=bool)
            self.both_mask = np.zeros(shape, dtype=bool)
            self.toy_mask = np.zeros(shape, dtype=bool)
            self.depth_mask = np.zeros(shape, dtype=bool)
            self.depth_free_mask = np.zeros(shape, dtype=bool)
            self.toys = []
            return
        self.free_grid = np.array(state["free_grid"], dtype=np.int8, copy=True)
        self.ir_mask = np.array(state["ir_mask"], dtype=bool, copy=True)
        self.vision_mask = np.array(state["vision_mask"], dtype=bool, copy=True)
        self.both_mask = np.array(state["both_mask"], dtype=bool, copy=True)
        self.toy_mask = np.array(state["toy_mask"], dtype=bool, copy=True)
        empty = np.zeros(shape, dtype=bool)
        self.depth_mask = np.array(state.get("depth_mask", empty),
                                   dtype=bool, copy=True)
        self.depth_free_mask = np.array(state.get("depth_free_mask", empty),
                                        dtype=bool, copy=True)
        self.toys = [tuple(float(value) for value in item)
                     for item in state.get("toys", [])]
        expected = {
            "free_grid": shape,
            "ir_mask": shape,
            "vision_mask": shape,
            "both_mask": shape,
            "toy_mask": shape,
            "depth_mask": shape,
            "depth_free_mask": shape,
        }
        for name, wanted in expected.items():
            if getattr(self, name).shape != wanted:
                raise ValueError(
                    "saved %s has shape %s, expected %s"
                    % (name, getattr(self, name).shape, wanted)
                )

    def world_to_cell(self, x, y):
        """Return ``(row, col)`` for a world point, or None when outside."""
        col = int((float(x) - self.meta["origin_x"]) / self.meta["resolution"])
        row = int((float(y) - self.meta["origin_y"]) / self.meta["resolution"])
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

    def mark_free(self, row, col):
        """Mark one driven cell free and clear its obstacle masks."""
        if 0 <= row < self.meta["height"] and 0 <= col < self.meta["width"]:
            self.free_grid[row, col] = FREE
            self.ir_mask[row, col] = False
            self.vision_mask[row, col] = False
            self.both_mask[row, col] = False
            self.depth_mask[row, col] = False
            self.depth_free_mask[row, col] = False

    def mark_traversed(self, previous, cell):
        """Fill free cells between two successive robot cells."""
        if previous is None or cell is None or previous == cell:
            return
        for row, col in self.bresenham(previous[0], previous[1], cell[0], cell[1]):
            if 0 <= row < self.meta["height"] and 0 <= col < self.meta["width"]:
                self.free_grid[row, col] = FREE

    def mark_patch(self, mask_name, x, y, radius):
        """Mark a square patch around a world point in one source mask."""
        cell = self.world_to_cell(x, y)
        if cell is None:
            return
        mask = getattr(self, mask_name)
        row0 = max(0, cell[0] - radius)
        row1 = min(self.meta["height"], cell[0] + radius + 1)
        col0 = max(0, cell[1] - radius)
        col1 = min(self.meta["width"], cell[1] + radius + 1)
        mask[row0:row1, col0:col1] = True

    def mark_ahead(self, mask_name, x, y, yaw, distance, radius):
        """Mark a square obstacle patch ``distance`` metres ahead."""
        self.mark_patch(
            mask_name,
            x + distance * math.cos(yaw),
            y + distance * math.sin(yaw),
            radius,
        )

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

    def apply_depth_map(self, pose, decoded, occupied_radius=0,
                        min_range_m=0.12, max_depth_m=None):
        """Replace depth-derived cells covered by one new depth map.

        This is deliberately a replacement, not an accumulation: cells in the
        new field of view lose their previous depth state before the new rays
        are applied. Repeated scans with overlapping fields of view therefore
        cannot stack stale occupied/free cells or amplify disparity noise.
        Cells outside the new field of view keep their earlier depth state.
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
        limit = float(max_depth_m or decoded.get("max_depth_m") or 5.0)
        if (width <= 0 or height <= 0 or fx <= 0.0
                or len(depths) < width * height
                or len(observed) < width * height or limit <= 0.0):
            return 0

        coverage = set()
        free_cells = set()
        occupied_cells = set()
        min_range = max(0.0, float(min_range_m))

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
                    hit_range = limit
                else:
                    lateral = (cx - u) * float(depth) / fx
                    hit_range = min(limit, math.hypot(float(depth), lateral))
                if hit_range <= min_range:
                    continue

                end = self._point_at_range(pose, direction, hit_range)
                end_cell = self.world_to_cell(end[0], end[1])
                if end_cell is None:
                    continue
                line = self.bresenham(camera_cell[0], camera_cell[1],
                                      end_cell[0], end_cell[1])
                coverage.update(line)

                if depth is None:
                    continue
                for cell in line[:-1]:
                    x, y = self.cell_center(cell[0], cell[1])
                    if math.hypot(x - pose[0], y - pose[1]) >= min_range:
                        free_cells.add(cell)
                radius = max(0, int(occupied_radius))
                for dr in range(-radius, radius + 1):
                    for dc in range(-radius, radius + 1):
                        r, c = end_cell[0] + dr, end_cell[1] + dc
                        if 0 <= r < self.meta["height"] and 0 <= c < self.meta["width"]:
                            occupied_cells.add((r, c))

        if coverage:
            rows = np.fromiter((cell[0] for cell in coverage), dtype=np.int64)
            cols = np.fromiter((cell[1] for cell in coverage), dtype=np.int64)
            self.depth_mask[rows, cols] = False
            self.depth_free_mask[rows, cols] = False
        for row, col in free_cells:
            self.depth_free_mask[row, col] = True
            self.depth_mask[row, col] = False
        for row, col in occupied_cells:
            self.depth_mask[row, col] = True
            self.depth_free_mask[row, col] = False
        return len(coverage)

    def record_toy(self, x, y, radius=1):
        """Mark toy occupancy after the caller has deduplicated the position."""
        self.toys.append((float(x), float(y)))
        self.mark_patch("toy_mask", x, y, radius)

    def compose(self):
        """Return the occupancy values published on /map."""
        data = self.free_grid.astype(np.int16, copy=True)
        data[self.depth_free_mask] = FREE
        data[self.depth_mask] = DEPTH_ONLY
        data[self.ir_mask] = IR_ONLY
        data[self.vision_mask] = VISION_ONLY
        data[self.depth_mask & self.ir_mask] = BOTH
        data[self.depth_mask & self.vision_mask] = BOTH
        data[self.ir_mask & self.vision_mask] = BOTH
        data[self.both_mask] = BOTH
        data[self.toy_mask] = TOY
        return data

    def snapshot(self):
        """Return a copy of the source state for storage."""
        return {
            "meta": dict(self.meta),
            "free_grid": self.free_grid.copy(),
            "ir_mask": self.ir_mask.copy(),
            "vision_mask": self.vision_mask.copy(),
            "both_mask": self.both_mask.copy(),
            "toy_mask": self.toy_mask.copy(),
            "depth_mask": self.depth_mask.copy(),
            "depth_free_mask": self.depth_free_mask.copy(),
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
        "free_grid": np.asarray(state["free_grid"], dtype=np.int8),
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
            if version not in (1, MAP_VERSION):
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
                "saved_at": float(data["saved_at"][0]),
                "free_grid": np.array(data["free_grid"], dtype=np.int8, copy=True),
                "toys": [tuple(float(value) for value in row)
                         for row in data["toys"]],
            }
            for name in MASK_NAMES:
                if name in data:
                    state[name] = np.array(data[name], dtype=bool, copy=True)
                elif name in DEPTH_MASKS:
                    # Version 1 saved maps predate the depth layer.
                    state[name] = np.zeros(
                        (state["free_grid"].shape), dtype=bool)
                else:
                    raise KeyError("missing %s" % name)
    except Exception as error:
        return None, "could not load %s: %s" % (target, error)
    return state, None

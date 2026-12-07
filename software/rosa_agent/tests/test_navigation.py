"""Pure-Python tests for ROSA's occupancy-grid helpers."""

import math
import sys
import types
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[3]
AGENT_SRC = REPO_ROOT / "software" / "rosa_agent"
if str(AGENT_SRC) not in sys.path:
    sys.path.insert(0, str(AGENT_SRC))

from rosa_agent import navigation  # noqa: E402


SMALL_FOOTPRINT = navigation.RobotFootprint(width=0.1, length=0.1, margin=0.0)


class _Point:
    def __init__(self, x, y):
        self.x = float(x)
        self.y = float(y)


class _Origin:
    def __init__(self, x, y):
        self.position = _Point(x, y)


class _Info:
    def __init__(self, width, height, resolution, ox=0.0, oy=0.0):
        self.width = width
        self.height = height
        self.resolution = resolution
        self.origin = _Origin(ox, oy)


class _Grid:
    def __init__(self, width, height, resolution, ox=0.0, oy=0.0):
        self.info = _Info(width, height, resolution, ox, oy)
        self.data = [-1] * (width * height)

    def set(self, row, col, value):
        self.data[row * self.info.width + col] = value

    def block(self, row, col):
        self.set(row, col, navigation.DEFINITE_OCCUPIED)


def _sources(width, height):
    return types.SimpleNamespace(data=[navigation.SOURCE_NONE] * (width * height))


class NavigationTests(unittest.TestCase):
    def test_world_and_cell_round_trip(self):
        grid = _Grid(20, 20, 0.1, -1.0, -1.0)
        cell = navigation.world_to_cell(grid, 0.25, 0.35)
        self.assertEqual(cell, (13, 12))
        center = navigation.cell_center(grid, *cell)
        self.assertAlmostEqual(center[0], 0.25)
        self.assertAlmostEqual(center[1], 0.35)

    def test_footprint_inflation_blocks_definite_obstacles(self):
        grid = _Grid(15, 15, 0.1)
        for row in range(15):
            for col in range(15):
                grid.set(row, col, navigation.FREE)
        grid.block(7, 7)
        planning = navigation.planning_map(grid, SMALL_FOOTPRINT)

        self.assertTrue(planning.blocked_at(7, 7))
        self.assertTrue(planning.blocked_at(7, 8))
        self.assertTrue(planning.blocked_at(8, 8))
        self.assertFalse(planning.blocked_at(9, 9))

    def test_larger_footprint_inflates_more(self):
        grid = _Grid(20, 20, 0.1)
        for row in range(20):
            for col in range(20):
                grid.set(row, col, navigation.FREE)
        grid.block(10, 10)

        small = navigation.planning_map(grid, SMALL_FOOTPRINT)
        large = navigation.planning_map(
            grid, navigation.RobotFootprint(width=0.2, length=0.3, margin=0.05)
        )
        self.assertFalse(small.blocked_at(10, 12))
        self.assertTrue(large.blocked_at(10, 12))
        self.assertGreater(large.inflation_cells, small.inflation_cells)

    def test_unknown_cells_are_not_inflated_but_obstacles_are(self):
        grid = _Grid(20, 20, 0.1)
        for row in range(20):
            for col in range(20):
                grid.set(row, col, navigation.FREE)
        grid.block(10, 10)
        planning = navigation.planning_map(grid, SMALL_FOOTPRINT)
        self.assertTrue(planning.blocked_at(10, 11))
        far_unknown = (2, 2)
        grid.set(*far_unknown, navigation.UNKNOWN)
        planning = navigation.planning_map(grid, SMALL_FOOTPRINT)
        self.assertFalse(planning.blocked_at(*far_unknown))
        self.assertTrue(planning.traversable_at(*far_unknown))

    def test_probability_cells_are_traversable(self):
        grid = _Grid(10, 10, 0.1)
        for row in range(10):
            for col in range(10):
                grid.set(row, col, navigation.FREE)
        for col, value in ((1, 60), (2, 70), (3, 90)):
            grid.set(0, col, value)
        grid.block(9, 9)  # 100 is the only definite occupied value

        planning = navigation.planning_map(grid, SMALL_FOOTPRINT)
        for col in (1, 2, 3):
            self.assertTrue(planning.traversable_at(0, col))
            self.assertFalse(planning.blocked_at(0, col))
        self.assertTrue(planning.blocked_at(9, 9))
        self.assertFalse(planning.traversable_at(9, 9))

    def test_depth_observed_free_target_prefers_vision_free_space(self):
        grid = _Grid(20, 20, 0.1)
        sources = _sources(20, 20)
        for row in range(20):
            for col in range(20):
                grid.set(row, col, 20)
        for row in range(6, 15):
            for col in range(6, 15):
                sources.data[row * 20 + col] = navigation.VISION_FREE

        target = navigation.depth_observed_free_target(
            grid, sources, (0.25, 0.25, 0.0), min_distance=0.25, max_distance=1.5
        )

        self.assertIsNotNone(target)
        row, col = target["row"], target["col"]
        self.assertEqual(sources.data[row * 20 + col], navigation.VISION_FREE)
        self.assertLess(target["occupancy"], 60)
        self.assertGreaterEqual(target["distance_m"], 0.25)
        self.assertLessEqual(target["distance_m"], 1.5)

    def test_depth_observed_free_target_requires_sources(self):
        grid = _Grid(10, 10, 0.1)
        for row in range(10):
            for col in range(10):
                grid.set(row, col, 0)

        self.assertIsNone(
            navigation.depth_observed_free_target(grid, None, (0.0, 0.0, 0.0))
        )
        self.assertIsNone(
            navigation.depth_observed_free_target(
                grid, types.SimpleNamespace(data=[0] * 5), (0.0, 0.0, 0.0)
            )
        )

    def test_toy_blocked_by_definite_obstacle(self):
        grid = _Grid(20, 20, 0.1)
        for row in range(20):
            for col in range(20):
                grid.set(row, col, navigation.FREE)
        grid.block(7, 7)

        self.assertTrue(
            navigation.toy_blocked_by_obstacle(
                grid, (0.05, 0.05, 0.0), (1.25, 1.25)
            )
        )

    def test_toy_not_blocked_by_unknown_or_probable_cells(self):
        grid = _Grid(20, 20, 0.1)
        for row in range(20):
            for col in range(20):
                grid.set(row, col, 90)
        grid.set(7, 7, navigation.UNKNOWN)

        self.assertFalse(
            navigation.toy_blocked_by_obstacle(
                grid, (0.05, 0.05, 0.0), (1.25, 1.25)
            )
        )


if __name__ == "__main__":
    unittest.main()

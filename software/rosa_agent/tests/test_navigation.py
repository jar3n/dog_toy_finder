"""Pure-Python tests for ROSA's probability-aware frontier helper."""

import math
import sys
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


class NavigationTests(unittest.TestCase):
    def test_world_and_cell_round_trip(self):
        grid = _Grid(20, 20, 0.1, -1.0, -1.0)
        cell = navigation.world_to_cell(grid, 0.25, 0.35)
        self.assertEqual(cell, (13, 12))
        center = navigation.cell_center(grid, *cell)
        self.assertAlmostEqual(center[0], 0.25)
        self.assertAlmostEqual(center[1], 0.35)

    def test_frontier_target_is_footprint_safe(self):
        grid = _Grid(20, 20, 0.1, -1.0, -1.0)
        for row in range(6, 17):
            for col in range(6, 17):
                grid.set(row, col, navigation.FREE)
        target = navigation.farthest_frontier(
            grid, (0.0, 0.0, 0.0), min_distance=0.2
        )
        self.assertIsNotNone(target)
        self.assertGreater(
            math.hypot(target["goal"][0], target["goal"][1]), 0.2
        )
        row, col = navigation.world_to_cell(grid, *target["goal"])
        self.assertEqual((row, col), (target["row"], target["col"]))
        planning = navigation.planning_map(
            grid, navigation.DEFAULT_FOOTPRINT
        )
        self.assertFalse(planning.blocked_at(row, col))
        self.assertLess(planning.value_at(row, col),
                        navigation.DEFINITE_OCCUPIED)
        self.assertTrue(planning.traversable_at(row, col))

    def test_frontier_target_is_the_farthest_candidate(self):
        grid = _Grid(60, 20, 0.1, -3.0, -1.0)
        for row in range(6, 17):
            for col in range(2, 59):
                grid.set(row, col, navigation.FREE)
        target = navigation.farthest_frontier(
            grid, (-2.5, 0.1, 0.0), min_distance=0.2
        )
        self.assertIsNotNone(target)
        # The left end is near the robot; the farthest boundary is on the
        # right side of the known region.
        self.assertGreater(target["goal"][0], 2.0)
        self.assertGreater(
            math.hypot(target["goal"][0] + 2.5, target["goal"][1] - 0.1),
            4.0,
        )

    def test_frontier_target_works_from_a_fresh_map(self):
        grid = _Grid(200, 200, 0.05, -5.0, -5.0)
        grid.set(100, 100, navigation.FREE)  # only the robot's cell is known
        target = navigation.farthest_frontier(
            grid, (0.025, 0.025, 0.0), min_distance=0.35
        )
        self.assertIsNotNone(target)
        distance = math.hypot(
            target["goal"][0] - 0.025, target["goal"][1] - 0.025
        )
        self.assertGreaterEqual(distance, 0.35)

    def test_footprint_inflation_and_clearance_estimate(self):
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
        self.assertLess(planning.clearance_at(9, 9),
                        planning.clearance_at(10, 10))

    def test_clearance_penalty_prefers_the_more_open_cell(self):
        grid = _Grid(15, 15, 0.1)
        for row in range(15):
            for col in range(15):
                grid.set(row, col, navigation.FREE)
        grid.block(7, 3)
        planning = navigation.planning_map(grid, SMALL_FOOTPRINT)

        near = (7, 5)
        far = (7, 12)
        self.assertLess(planning.clearance_at(*near),
                        planning.clearance_at(*far))
        self.assertLess(
            navigation._penalty(planning, *far),
            navigation._penalty(planning, *near),
        )

    def test_larger_footprint_needs_more_clearance(self):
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

    def test_frontier_goal_keeps_the_footprint_clear_of_obstacles(self):
        grid = _Grid(20, 20, 0.1, -1.0, -1.0)
        for row in range(6, 17):
            for col in range(6, 17):
                grid.set(row, col, navigation.FREE)
        target = navigation.farthest_frontier(
            grid, (0.0, 0.0, 0.0), min_distance=0.2
        )
        self.assertIsNotNone(target)
        planning = navigation.planning_map(
            grid, navigation.DEFAULT_FOOTPRINT
        )
        self.assertFalse(planning.blocked_at(target["row"], target["col"]))
        self.assertLess(
            grid.data[target["row"] * grid.info.width + target["col"]],
            navigation.DEFINITE_OCCUPIED,
        )
        self.assertTrue(planning.traversable_at(target["row"], target["col"]))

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

    def test_probability_cells_are_traversable_but_less_preferred(self):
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

        scores = [
            navigation._penalty(planning, 0, col)
            for col in (0, 1, 2, 3)
        ]
        self.assertLess(scores[0], scores[1])
        self.assertLess(scores[1], scores[2])
        self.assertLess(scores[2], scores[3])

    def test_frontiers_can_use_probable_free_cells(self):
        grid = _Grid(10, 10, 0.1)
        for row in range(10):
            for col in range(10):
                grid.set(row, col, 90)  # probabilistic free, e.g. 90 floor
        for row in range(10):
            grid.set(row, 7, navigation.UNKNOWN)
        target = navigation.farthest_frontier(
            grid, (0.05, 0.05, 0.0), min_distance=0.2
        )
        self.assertIsNotNone(target)
        self.assertEqual(
            grid.data[target["row"] * grid.info.width + target["col"]],
            90,
        )

    def test_no_frontier_when_no_unknown_remains(self):
        grid = _Grid(20, 20, 0.1, -1.0, -1.0)
        for row in range(20):
            for col in range(20):
                grid.set(row, col, navigation.FREE)
        self.assertIsNone(navigation.farthest_frontier(
            grid, (0.0, 0.0, 0.0), min_distance=0.2
        ))


if __name__ == "__main__":
    unittest.main()

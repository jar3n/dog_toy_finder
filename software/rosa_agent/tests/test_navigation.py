"""Pure-Python tests for ROSA's probability-aware occupancy-grid planner."""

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

    def test_frontier_plan_stays_on_known_free_cells(self):
        grid = _Grid(20, 20, 0.1, -1.0, -1.0)
        for row in range(6, 17):
            for col in range(6, 17):
                grid.set(row, col, navigation.FREE)
        plan = navigation.plan_to_frontier(
            grid, (0.0, 0.0, 0.0), min_distance=0.2
        )
        self.assertIsNotNone(plan)
        self.assertGreater(
            math.hypot(plan["goal"][0], plan["goal"][1]), 0.2
        )
        self.assertTrue(plan["points"])
        start = navigation.world_to_cell(grid, 0.0, 0.0)
        for row, col in navigation.d_star_lite(grid, start, navigation.world_to_cell(
            grid, plan["goal"][0], plan["goal"][1]
        )):
            self.assertEqual(grid.data[row * grid.info.width + col],
                             navigation.FREE)

    def test_d_star_lite_routes_around_a_blocked_cell_row(self):
        grid = _Grid(6, 3, 0.1)
        for row in range(3):
            for col in range(6):
                grid.set(row, col, navigation.FREE)
        for col in range(1, 4):
            grid.block(0, col)
        path = navigation.d_star_lite(grid, (2, 0), (0, 5),
                                      footprint=SMALL_FOOTPRINT)
        self.assertTrue(path)
        self.assertEqual(path[0], (2, 0))
        self.assertEqual(path[-1], (0, 5))
        self.assertIn((2, 1), path)
        planning = navigation._PlanningMap(grid, SMALL_FOOTPRINT)
        for row, col in path:
            self.assertFalse(planning.blocked_at(row, col))

    def test_d_star_lite_replans_when_a_route_cell_becomes_blocked(self):
        grid = _Grid(7, 5, 0.1)
        for row in range(5):
            for col in range(7):
                grid.set(row, col, navigation.FREE)

        first = navigation.d_star_lite(grid, (2, 0), (2, 6),
                                       footprint=SMALL_FOOTPRINT)
        self.assertIn((2, 3), first)

        grid.block(2, 3)
        second = navigation.d_star_lite(grid, (2, 0), (2, 6),
                                        footprint=SMALL_FOOTPRINT)
        self.assertTrue(second)
        self.assertNotIn((2, 3), second)
        planning = navigation._PlanningMap(grid, SMALL_FOOTPRINT)
        for row, col in second:
            self.assertFalse(planning.blocked_at(row, col))

    def test_goal_approach_avoids_a_mapped_obstacle(self):
        grid = _Grid(14, 5, 0.1)
        for row in range(5):
            for col in range(14):
                grid.set(row, col, navigation.FREE)
        grid.block(0, 5)
        plan = navigation.plan_near_goal(
            grid, (0.05, 0.05, 0.0), 1.05, 0.05, stop_distance=0.35,
            footprint=SMALL_FOOTPRINT
        )
        self.assertIsNotNone(plan)
        self.assertTrue(plan["points"])
        self.assertGreaterEqual(plan["goal"][0], 0.75)
        cells = [navigation.world_to_cell(grid, x, y) for x, y in plan["points"]]
        self.assertTrue(any(
            cell is not None and cell[0] >= 2 and 5 <= cell[1] <= 7
            for cell in cells
        ))
        planning = navigation._PlanningMap(grid, SMALL_FOOTPRINT)
        for cell in cells:
            if cell is None:
                continue
            self.assertEqual(grid.data[cell[0] * grid.info.width + cell[1]],
                             navigation.FREE)
            self.assertFalse(planning.blocked_at(*cell))

    def test_close_goal_needs_no_driving(self):
        grid = _Grid(10, 10, 0.1)
        grid.set(0, 0, navigation.FREE)
        plan = navigation.plan_near_goal(
            grid, (0.05, 0.05, 0.0), 0.2, 0.05, stop_distance=0.45
        )
        self.assertIsNotNone(plan)
        self.assertEqual(plan["points"], [])

    def test_footprint_inflation_and_clearance_estimate(self):
        grid = _Grid(15, 15, 0.1)
        for row in range(15):
            for col in range(15):
                grid.set(row, col, navigation.FREE)
        grid.block(7, 7)
        planning = navigation._PlanningMap(grid, SMALL_FOOTPRINT)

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
        planning = navigation._PlanningMap(grid, SMALL_FOOTPRINT)

        near = (7, 5)
        far = (7, 12)
        self.assertLess(planning.clearance_at(*near),
                        planning.clearance_at(*far))
        self.assertLess(
            navigation._clearance_score(1.0, planning, *far),
            navigation._clearance_score(1.0, planning, *near),
        )

    def test_larger_footprint_needs_more_clearance(self):
        grid = _Grid(20, 20, 0.1)
        for row in range(20):
            for col in range(20):
                grid.set(row, col, navigation.FREE)
        grid.block(10, 10)

        small = navigation._PlanningMap(grid, SMALL_FOOTPRINT)
        large = navigation._PlanningMap(
            grid, navigation.RobotFootprint(width=0.2, length=0.3, margin=0.05)
        )
        self.assertFalse(small.blocked_at(10, 12))
        self.assertTrue(large.blocked_at(10, 12))
        self.assertGreater(large.inflation_cells, small.inflation_cells)

    def test_frontier_goal_keeps_the_footprint_out_of_unknown(self):
        grid = _Grid(20, 20, 0.1, -1.0, -1.0)
        for row in range(6, 17):
            for col in range(6, 17):
                grid.set(row, col, navigation.FREE)
        plan = navigation.plan_to_frontier(
            grid, (0.0, 0.0, 0.0), min_distance=0.2
        )
        self.assertIsNotNone(plan)
        planning = navigation._PlanningMap(grid, navigation.DEFAULT_FOOTPRINT)
        row, col = navigation.world_to_cell(grid, *plan["goal"])
        self.assertFalse(planning.blocked_at(row, col))
        self.assertEqual(grid.data[row * grid.info.width + col], navigation.FREE)


    def test_frontier_plan_works_from_a_fresh_map(self):
        grid = _Grid(200, 200, 0.05, -5.0, -5.0)
        grid.set(100, 100, navigation.FREE)  # only the robot's cell is known
        plan = navigation.plan_to_frontier(
            grid, (0.025, 0.025, 0.0), min_distance=0.35
        )
        self.assertIsNotNone(plan)
        self.assertTrue(plan["points"])
        distance = math.hypot(plan["goal"][0] - 0.025, plan["goal"][1] - 0.025)
        self.assertGreaterEqual(distance, 0.35)
        path = navigation.d_star_lite(
            grid, (100, 100),
            navigation.world_to_cell(grid, *plan["goal"]),
        )
        self.assertTrue(path)
        self.assertEqual(path[0], (100, 100))
        for row, col in path:
            self.assertLessEqual(
                grid.data[row * grid.info.width + col], navigation.FREE
            )

    def test_goal_approach_can_cross_unknown_space(self):
        grid = _Grid(100, 100, 0.1, -5.0, -5.0)
        grid.set(50, 50, navigation.FREE)  # robot's cell; rest is unknown
        plan = navigation.plan_near_goal(
            grid, (0.05, 0.05, 0.0), 0.8, 0.05, stop_distance=0.35,
            footprint=SMALL_FOOTPRINT,
        )
        self.assertIsNotNone(plan)
        self.assertTrue(plan["points"])
        path = navigation.d_star_lite(
            grid, (50, 50),
            navigation.world_to_cell(grid, *plan["goal"]),
            footprint=SMALL_FOOTPRINT,
        )
        self.assertTrue(path)
        self.assertTrue(any(
            grid.data[row * grid.info.width + col] == navigation.UNKNOWN
            for row, col in path
        ))

    def test_unknown_cells_are_not_inflated_but_obstacles_are(self):
        grid = _Grid(20, 20, 0.1)
        for row in range(20):
            for col in range(20):
                grid.set(row, col, navigation.FREE)
        grid.block(10, 10)
        planning = navigation._PlanningMap(grid, SMALL_FOOTPRINT)
        self.assertTrue(planning.blocked_at(10, 11))
        far_unknown = (2, 2)
        grid.set(*far_unknown, navigation.UNKNOWN)
        planning = navigation._PlanningMap(grid, SMALL_FOOTPRINT)
        self.assertFalse(planning.blocked_at(*far_unknown))
        self.assertTrue(planning.traversable_at(*far_unknown))

    def test_vision_obstacle_notes_are_avoided_by_the_planner(self):
        grid = _Grid(12, 12, 0.1)
        for row in range(12):
            for col in range(12):
                grid.set(row, col, navigation.FREE)

        direct = navigation.d_star_lite(
            grid, (5, 0), (5, 11), footprint=SMALL_FOOTPRINT
        )
        self.assertIn((5, 5), direct)

        # A vision observation at the centre of cell (5, 5) is merged into a
        # planning copy before the mapping node has published it.
        overlaid = navigation.overlay_obstacles(grid, [(0.55, 0.55)])
        detour = navigation.d_star_lite(
            overlaid, (5, 0), (5, 11), footprint=SMALL_FOOTPRINT
        )
        self.assertTrue(detour)
        self.assertNotIn((5, 5), detour)
        planning = navigation._PlanningMap(overlaid, SMALL_FOOTPRINT)
        for row, col in detour:
            self.assertFalse(planning.blocked_at(row, col))

    def test_probability_cells_are_traversable_but_less_preferred(self):
        grid = _Grid(10, 10, 0.1)
        for row in range(10):
            for col in range(10):
                grid.set(row, col, navigation.FREE)
        for col, value in ((1, 60), (2, 70), (3, 90)):
            grid.set(0, col, value)
        grid.block(9, 9)  # 100 is the only definite occupied value

        planning = navigation._PlanningMap(grid, SMALL_FOOTPRINT)
        for col in (1, 2, 3):
            self.assertTrue(planning.traversable_at(0, col))
            self.assertFalse(planning.blocked_at(0, col))
        self.assertTrue(planning.blocked_at(9, 9))
        self.assertFalse(planning.traversable_at(9, 9))

        planner = navigation.DStarLitePlanner(planning, (9, 0), (0, 0))
        costs = [
            planner._step_cost(planning, (0, col)) for col in (0, 1, 2, 3)
        ]
        self.assertTrue(all(math.isfinite(cost) for cost in costs))
        self.assertLess(costs[0], costs[1])
        self.assertLess(costs[1], costs[2])
        self.assertLess(costs[2], costs[3])
        self.assertTrue(math.isinf(planner._step_cost(planning, (9, 9))))

        scores = [
            navigation._clearance_score(1.0, planning, 0, col)
            for col in (0, 1, 2, 3)
        ]
        self.assertLess(scores[0], scores[1])
        self.assertLess(scores[1], scores[2])
        self.assertLess(scores[2], scores[3])

    def test_nearest_free_accepts_probable_free_but_not_unknown_or_occupied(self):
        grid = _Grid(5, 5, 0.1)
        grid.set(2, 2, 90)
        grid.set(1, 1, navigation.UNKNOWN)
        grid.block(3, 3)
        self.assertEqual(navigation._nearest_free(grid, (1, 1)), (2, 2))
        self.assertEqual(navigation._nearest_free(grid, (3, 3)), (2, 2))

    def test_line_clear_only_rejects_definite_occupied_cells(self):
        grid = _Grid(5, 5, 0.1)
        for row in range(5):
            for col in range(5):
                grid.set(row, col, navigation.FREE)
        grid.set(2, 2, 90)
        planning = navigation._PlanningMap(grid, SMALL_FOOTPRINT)
        self.assertTrue(navigation._line_clear(planning, (0, 2), (4, 2)))

        grid.set(2, 2, navigation.DEFINITE_OCCUPIED)
        planning = navigation._PlanningMap(grid, SMALL_FOOTPRINT)
        self.assertFalse(navigation._line_clear(planning, (0, 2), (4, 2)))

    def test_frontiers_can_use_probable_free_cells(self):
        grid = _Grid(20, 20, 0.1, -1.0, -1.0)
        for row in range(6, 17):
            for col in range(6, 17):
                grid.set(row, col, 90)  # probabilistic free, e.g. 90 floor
        plan = navigation.plan_to_frontier(
            grid, (0.0, 0.0, 0.0), min_distance=0.2
        )
        self.assertIsNotNone(plan)
        row, col = navigation.world_to_cell(grid, *plan["goal"])
        self.assertEqual(grid.data[row * grid.info.width + col], 90)
        path = navigation.d_star_lite(
            grid, (10, 10), (row, col), footprint=SMALL_FOOTPRINT
        )
        self.assertTrue(path)
        for path_row, path_col in path:
            self.assertEqual(
                grid.data[path_row * grid.info.width + path_col], 90
            )

    def test_overlay_obstacles_writes_definite_occupied(self):
        grid = _Grid(6, 6, 0.1)
        for row in range(6):
            for col in range(6):
                grid.set(row, col, navigation.FREE)
        overlaid = navigation.overlay_obstacles(grid, [(0.25, 0.25)])
        row, col = navigation.world_to_cell(grid, 0.25, 0.25)
        index = row * grid.info.width + col
        self.assertEqual(overlaid.data[index], navigation.DEFINITE_OCCUPIED)
        planning = navigation._PlanningMap(overlaid, SMALL_FOOTPRINT)
        self.assertTrue(planning.blocked_at(row, col))


if __name__ == "__main__":
    unittest.main()

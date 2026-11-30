"""Pure-Python tests for the seven-tool ROSA interface.

The real ROS 2 sessions are replaced with in-memory fakes, so these tests run
without rclpy, cameras, models, or robot motion. They cover tool registration,
prompt text, the search-only scan contract, frontier queries, primitive-driven
toy approach, and source-based arrival from IR/depth/agreement cells on
/map_sources aligned with /map geometry.
"""

import math
import os
import re
import sys
import types
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[3]
AGENT_SRC = REPO_ROOT / "software" / "rosa_agent"
MOTION_SRC = REPO_ROOT / "software" / "ros2_ws" / "src" / "dog_toy_finder_motion"
DATA_SRC = REPO_ROOT / "software" / "ros2_ws" / "src" / "dog_toy_finder_data"

for path in (AGENT_SRC, MOTION_SRC, DATA_SRC):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

os.environ["ROSA_REQUIRE_APPROVAL"] = "0"

# Stub LangChain's decorator: the tool functions stay directly callable.
_langchain = types.ModuleType("langchain_core")
_langchain_tools = types.ModuleType("langchain_core.tools")
_langchain_tools.tool = lambda fn: fn
_langchain.tools = _langchain_tools
sys.modules["langchain_core"] = _langchain
sys.modules["langchain_core.tools"] = _langchain_tools

# Stub only the ROS-backed mover; use the real pure transform implementations.
from dog_toy_finder_motion.transforms import wrap_angle  # noqa: E402

_mover = types.ModuleType("dog_toy_finder_motion.mover")


def _local_change(start, end):
    return (
        end[0] - start[0],
        end[1] - start[1],
        math.degrees(wrap_angle(end[2] - start[2])),
    )


_mover.local_change = _local_change
sys.modules["dog_toy_finder_motion.mover"] = _mover

# Stub the process-wide ROS sessions. get_robot/get_vision read mutable holders
# so each test can inject fresh fakes without reimporting the tools module.
_robot_holder = {"robot": None}
_vision_holder = {"vision": None}

_robot_module = types.ModuleType("rosa_agent.robot")
_robot_module.get_robot = lambda: _robot_holder["robot"]
sys.modules["rosa_agent.robot"] = _robot_module

_vision_module = types.ModuleType("rosa_agent.vision")
_vision_module.get_vision = lambda: _vision_holder["vision"]
_vision_module.close_vision = lambda: None
sys.modules["rosa_agent.vision"] = _vision_module

# Stub ROSA/Ollama so build_agent() can be inspected without a model server.
_rosa = types.ModuleType("rosa")


class RobotSystemPrompts:
    def __init__(self, **kwargs):
        self.__dict__.update(kwargs)


class ROSA:
    captured = None

    def __init__(self, **kwargs):
        ROSA.captured = kwargs


_rosa.RobotSystemPrompts = RobotSystemPrompts
_rosa.ROSA = ROSA
sys.modules["rosa"] = _rosa

_langchain_ollama = types.ModuleType("langchain_ollama")
_langchain_ollama.ChatOllama = lambda **kwargs: kwargs
sys.modules["langchain_ollama"] = _langchain_ollama

from rosa_agent import agent, navigation, tools, vision_tools  # noqa: E402

EXPECTED_TOOLS = [
    "forward",
    "reverse",
    "turn_left",
    "turn_right",
    "scan",
    "find_nearest_frontier",
    "drive_to_toy",
]
LEGACY_TOOLS = [
    "get_pose",
    "drive_distance",
    "turn",
    "go_to",
    "run_search",
    "check_failsafe",
    "stop_robot",
    "describe_scene",
    "find_toy",
    "is_path_clear",
    "home",
    "aim_at_toy",
]


class FakeGridInfo:
    def __init__(self, width, height, resolution, ox, oy):
        self.width = width
        self.height = height
        self.resolution = resolution
        self.origin = types.SimpleNamespace(position=types.SimpleNamespace(x=ox, y=oy))


class FakeGrid:
    """A small occupancy grid with a known-free corridor and unknown edges."""

    def __init__(self):
        self.info = FakeGridInfo(20, 20, 0.1, -1.0, -1.0)
        self.data = [-1] * 400
        # A wide enough free area for the default footprint inflation; the
        # robot starts at its centre and explores toward the right edge.
        for row in range(6, 17):
            for col in range(6, 19):
                self.data[row * self.info.width + col] = 0

    def block(self, row, col):
        self.data[row * self.info.width + col] = navigation.DEFINITE_OCCUPIED

    def mark(self, x, y, value):
        """Set one world-coordinate cell to an occupancy value."""
        row, col = navigation.world_to_cell(self, x, y)
        if row is None:
            raise ValueError("point outside fake map: %r" % ((x, y),))
        self.data[row * self.info.width + col] = value


class FakeMover:
    def __init__(self, pose):
        self.pose = pose
        self.turns = []
        self.straights = []
        self.stops = 0
        self.failsafe = False
        self.obstacle = False

    def turn(self, angle):
        self.turns.append(angle)
        self.pose[2] = wrap_angle(self.pose[2] + angle)

    def straight(self, distance):
        self.straights.append(distance)
        self.pose[0] += distance * math.cos(self.pose[2])
        self.pose[1] += distance * math.sin(self.pose[2])

    def stop(self):
        self.stops += 1

    def failsafe_hit(self):
        return self.failsafe

    def obstacle_ahead(self):
        return self.obstacle


class FakeRobot:
    def __init__(self, pose=(0.0, 0.0, 0.0), grid=None, source_map=None):
        self.pose_state = list(pose)
        self.mover = FakeMover(self.pose_state)
        self.grid_map = grid
        self.source_map = source_map

    def ready(self, timeout=8.0):
        return True

    def pose(self):
        return tuple(self.pose_state)

    def grid(self):
        return self.grid_map

    def sources(self):
        return self.source_map


class VersionedFakeRobot(FakeRobot):
    """FakeRobot that simulates periodic /map publishes."""

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.grid_seq = 0

    def grid_version(self):
        return self.grid_seq


class FakeVision:
    def __init__(self, answers):
        self.answers = list(answers)
        self.asks = []

    def ask(self, target, timeout=30.0):
        self.asks.append(target)
        if self.answers:
            answer = (self.answers.pop(0) if len(self.answers) > 1
                      else self.answers[0])
        else:
            answer = {}
        result = {
            "id": str(len(self.asks)),
            "target": target,
            "target_visible": False,
            "distance_m": 0.0,
            "lateral_bearing_deg": 0.0,
            "obstacle_ahead": "none",
            "path_clear": True,
        }
        result.update(answer)
        return result


class SevenToolTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls._sleep = tools.time.sleep
        tools.time.sleep = lambda _seconds: None

    @classmethod
    def tearDownClass(cls):
        tools.time.sleep = cls._sleep

    def setUp(self):
        tools.REQUIRE_APPROVAL = False
        tools._SCAN_STATE.update({
            "target": "",
            "toys": [],
            "obstacles": [],
            "stop_count": 0,
            "explorations": 0,
        })
        _robot_holder["robot"] = None
        _vision_holder["vision"] = None

    def test_agent_registers_exactly_the_seven_tools(self):
        agent.build_agent()
        registered = [fn.__name__ for fn in ROSA.captured["tools"]]
        self.assertEqual(registered, EXPECTED_TOOLS)

    def test_prompt_describes_only_the_seven_tools(self):
        agent.build_agent()
        prompt = ROSA.captured["prompts"]
        text = " ".join(str(value) for value in prompt.__dict__.values())
        for name in EXPECTED_TOOLS:
            self.assertIn(name, text)
        self.assertIn("go find the green ball toy", text.lower())
        self.assertIn("scan('green ball')", text)
        self.assertIn("find_nearest_frontier()", text)
        self.assertIn("drive_to_toy()", text)
        self.assertIn("frontier", text.lower())
        self.assertIn("avoids known obstacles", text.lower())
        self.assertIn("robot footprint", text.lower())
        self.assertIn("favours mapped open space", text.lower())
        self.assertIn("can cross unmapped space", text.lower())
        self.assertIn("call scan(target) again with the same target", text)
        self.assertIn("IR forward veto", text)
        self.assertIn("stereo-depth", text)
        self.assertIn("fresh IR", text)
        self.assertIn("/map confirmed arrival", text)
        self.assertIn("confirmed arrival", text)
        self.assertNotIn("go_to_frontier", text)
        self.assertNotIn("post-move vision check", text)
        for name in LEGACY_TOOLS:
            self.assertIsNone(
                re.search(
                    r"\b%s\s*\(" % re.escape(name), text, flags=re.IGNORECASE
                )
            )

    def test_scan_sweeps_360_and_reports_toy_without_moving(self):
        answers = [{"target_visible": False} for _ in range(8)]
        answers[1] = {
            "target_visible": True,
            "lateral_bearing_deg": 30.0,
            "distance_m": 0.3,
            "target": "green ball",
        }
        robot = FakeRobot(grid=FakeGrid())
        vision = FakeVision(answers)
        _robot_holder["robot"] = robot
        _vision_holder["vision"] = vision

        out = tools.scan("green ball")
        self.assertEqual(vision.asks, ["green ball"] * 8)
        self.assertEqual(len(robot.mover.turns), 8)
        for angle in robot.mover.turns:
            self.assertAlmostEqual(angle, math.radians(45.0))
        self.assertEqual(robot.mover.straights, [])
        self.assertIn("8/8 stereo-pair checks", out)
        self.assertIn("8 45-degree turns", out)
        self.assertIn("Toy seen at stops 2", out)

        toys = tools._SCAN_STATE["toys"]
        self.assertEqual(len(toys), 1)
        self.assertEqual(toys[0]["label"], "green ball")
        expected_heading = math.radians(45.0 + 30.0)
        self.assertAlmostEqual(toys[0]["x"], 0.3 * math.cos(expected_heading))
        self.assertAlmostEqual(toys[0]["y"], 0.3 * math.sin(expected_heading))
        self.assertIn("Call drive_to_toy()", out)
        self.assertNotIn("Aimed at", out)
        self.assertNotIn("Post-move vision check", out)

    def test_scan_notes_vision_obstacles_as_well_as_toys(self):
        answers = [{"target_visible": False} for _ in range(8)]
        answers[3] = {
            "target_visible": True,
            "lateral_bearing_deg": 10.0,
            "distance_m": 0.4,
            "target": "green ball",
            "obstacle_ahead": "cardboard box",
        }
        answers[4] = {
            "target_visible": False,
            "obstacle_ahead": "cardboard box",
        }
        robot = FakeRobot(grid=FakeGrid())
        vision = FakeVision(answers)
        _robot_holder["robot"] = robot
        _vision_holder["vision"] = vision

        out = tools.scan("green ball")

        toys = tools._SCAN_STATE["toys"]
        self.assertEqual(len(toys), 1)
        self.assertEqual(toys[0]["label"], "green ball")
        obstacles = tools._SCAN_STATE["obstacles"]
        self.assertEqual(len(obstacles), 2)
        self.assertEqual([o["label"] for o in obstacles],
                         ["cardboard box", "cardboard box"])
        # The fifth stop is after four turns, facing 180 degrees. The obstacle
        # is only labelled, so it is placed a conservative range straight
        # ahead rather than at the toy's measured distance and bearing.
        yaw = math.radians(4 * 45.0)
        expected_x = vision_tools.ASSUMED_OBSTACLE_RANGE_M * math.cos(yaw)
        expected_y = vision_tools.ASSUMED_OBSTACLE_RANGE_M * math.sin(yaw)
        self.assertAlmostEqual(obstacles[1]["x"], expected_x)
        self.assertAlmostEqual(obstacles[1]["y"], expected_y)
        self.assertTrue(obstacles[1]["estimated"])
        self.assertIn("Obstacles noted from vision: 2", out)
        self.assertIn("cardboard box at (%.2f, %.2f) approx" % (
            expected_x, expected_y
        ), out)

    def test_drive_to_toy_uses_obstacle_aware_primitives_and_map_arrival(self):
        answers = [{"target_visible": False} for _ in range(8)]
        answers[1] = {
            "target_visible": True,
            "lateral_bearing_deg": 0.0,
            "distance_m": 1.0,
            "target": "green ball",
        }
        robot = FakeRobot(grid=FakeGrid())
        vision = FakeVision(answers)
        _robot_holder["robot"] = robot
        _vision_holder["vision"] = vision
        tools.scan("green ball")
        turns_after_scan = len(robot.mover.turns)

        captured = {}
        original_plan = tools.navigation.plan_near_goal
        original_grid = robot.grid
        original_sources = robot.source_map
        arrival_grid = FakeGrid()
        arrival_grid.data = list(robot.grid_map.data)
        arrival_sources = FakeGrid()

        def spy_plan(*args, **kwargs):
            result = original_plan(*args, **kwargs)
            captured["plan"] = result
            return result

        original_straight = robot.mover.straight

        def straight_then_source_cell(distance):
            original_straight(distance)
            pose = robot.pose()
            cell_x = pose[0] + 0.12 * math.cos(pose[2])
            cell_y = pose[1] + 0.12 * math.sin(pose[2])
            arrival_grid.mark(cell_x, cell_y, navigation.DEFINITE_OCCUPIED)
            arrival_sources.mark(cell_x, cell_y, 85)

        tools.navigation.plan_near_goal = spy_plan
        robot.grid = lambda: arrival_grid
        robot.source_map = arrival_sources
        robot.mover.straight = straight_then_source_cell
        try:
            out = tools.drive_to_toy()
        finally:
            tools.navigation.plan_near_goal = original_plan
            robot.grid = original_grid
            robot.source_map = original_sources
            robot.mover.straight = original_straight

        self.assertIn("Arrival at the toy is confirmed by", out)
        self.assertIn("sensor agreement", out)
        self.assertIn("value 85", out)
        self.assertGreater(len(robot.mover.turns), turns_after_scan)
        self.assertTrue(robot.mover.straights)
        plan = captured["plan"]
        self.assertIsNotNone(plan)
        self.assertTrue(plan["points"])
        overlaid = navigation.overlay_obstacles(
            robot.grid_map, tools._SCAN_STATE["obstacles"]
        )
        planning = navigation._PlanningMap(overlaid, navigation.DEFAULT_FOOTPRINT)
        for point_x, point_y in plan["points"]:
            cell = navigation.world_to_cell(overlaid, point_x, point_y)
            self.assertIsNotNone(cell)
            self.assertFalse(planning.blocked_at(*cell))

    def test_visible_obstacles_uses_explicit_geometry_when_present(self):
        result = {
            "target_visible": False,
            "distance_m": 0.0,
            "obstacle_ahead": "chair",
            "obstacle_distance_m": 1.2,
            "obstacle_lateral_bearing_deg": -15.0,
        }
        obstacles = vision_tools.visible_obstacles(result)
        self.assertEqual(len(obstacles), 1)
        self.assertEqual(obstacles[0]["label"], "chair")
        self.assertAlmostEqual(obstacles[0]["distance_m"], 1.2)
        self.assertAlmostEqual(obstacles[0]["bearing_deg"], -15.0)
        self.assertFalse(obstacles[0]["estimated"])

    def test_drive_to_toy_reports_when_map_has_no_arrival_cell(self):
        answers = [{"target_visible": False} for _ in range(8)]
        answers[1] = {
            "target_visible": True,
            "lateral_bearing_deg": 0.0,
            "distance_m": 1.0,
            "target": "green ball",
        }
        robot = FakeRobot(grid=FakeGrid())
        vision = FakeVision(answers)
        _robot_holder["robot"] = robot
        _vision_holder["vision"] = vision
        tools.scan("green ball")

        out = tools.drive_to_toy()

        self.assertIn("no fresh IR/depth cell", out)
        self.assertIn("arrival is not confirmed", out)
        self.assertEqual(vision.asks, ["green ball"] * 8)
        self.assertTrue(robot.mover.straights)

    def test_scan_without_a_found_toy_does_not_move(self):
        robot = FakeRobot(grid=FakeGrid())
        vision = FakeVision([{"target_visible": False}])
        _robot_holder["robot"] = robot
        _vision_holder["vision"] = vision

        out = tools.scan("blue bone")
        self.assertIn("did not move", out)
        self.assertIn("Call find_nearest_frontier()", out)
        self.assertNotIn("Drove to frontier", out)
        self.assertEqual(vision.asks, ["blue bone"] * 8)
        self.assertEqual(len(robot.mover.turns), 8)
        self.assertEqual(robot.mover.straights, [])
        self.assertEqual(tools._SCAN_STATE["explorations"], 0)

    def test_find_nearest_frontier_reports_goal_without_moving(self):
        robot = FakeRobot(grid=FakeGrid())
        _robot_holder["robot"] = robot

        out = tools.find_nearest_frontier()

        self.assertIn("Nearest frontier at", out)
        self.assertIn("Suggested primitives:", out)
        self.assertIn("The robot did not move", out)
        self.assertEqual(tools._SCAN_STATE["explorations"], 1)
        self.assertEqual(robot.mover.turns, [])
        self.assertEqual(robot.mover.straights, [])

    def test_find_nearest_frontier_without_a_map_does_not_move(self):
        robot = FakeRobot(grid=None)
        _robot_holder["robot"] = robot

        out = tools.find_nearest_frontier()

        self.assertIn("No /map occupancy grid", out)
        self.assertEqual(tools._SCAN_STATE["explorations"], 0)
        self.assertEqual(robot.mover.turns, [])
        self.assertEqual(robot.mover.straights, [])

    def test_drive_to_toy_without_a_scan_does_not_move(self):
        robot = FakeRobot(grid=FakeGrid())
        _robot_holder["robot"] = robot

        out = tools.drive_to_toy()

        self.assertIn("No toy was recorded", out)
        self.assertEqual(robot.mover.turns, [])
        self.assertEqual(robot.mover.straights, [])

    def test_drive_to_toy_ir_veto_without_map_cell_does_not_confirm_arrival(self):
        robot = FakeRobot(grid=FakeGrid())
        robot.mover.obstacle = True
        tools._SCAN_STATE["toys"].append({
            "x": 1.0, "y": 0.0, "label": "green ball",
            "distance_m": 1.0, "bearing_deg": 0.0,
        })
        _robot_holder["robot"] = robot

        out = tools.drive_to_toy()

        self.assertIn("IR safety rule is active", out)
        self.assertIn("arrival is not confirmed", out)
        self.assertEqual(robot.mover.turns, [])
        self.assertEqual(robot.mover.straights, [])

    def test_map_arrival_uses_source_labels_not_vision_memory_or_map_values(self):
        target = {"x": 0.3, "y": 0.0, "label": "green ball"}
        robot = FakeRobot(grid=FakeGrid(), source_map=FakeGrid())
        robot.grid_map.mark(0.3, 0.0, navigation.DEFINITE_OCCUPIED)
        self.assertIsNone(tools._sensor_map_arrival(robot, target))

        for value in (60, 70, 65):  # toy, vision obstacle, vision free
            robot.source_map.mark(0.3, 0.0, value)
            self.assertIsNone(tools._sensor_map_arrival(robot, target))

        robot.source_map.mark(0.3, 0.0, 75)  # stereo depth source
        depth = tools._sensor_map_arrival(robot, target)
        self.assertIsNotNone(depth)
        self.assertEqual(depth["value"], 75)
        self.assertIn("stereo depth", tools._arrival_text(depth))

        robot.source_map.mark(0.3, 0.0, 85)  # multi-sensor agreement source
        agreement = tools._sensor_map_arrival(robot, target)
        self.assertEqual(agreement["value"], 85)
        self.assertIn("sensor agreement", tools._arrival_text(agreement))

        robot.source_map.mark(0.3, 0.0, 100)  # IR source
        ir = tools._sensor_map_arrival(robot, target)
        self.assertEqual(ir["value"], 100)
        self.assertIn("IR", tools._arrival_text(ir))

        # Full occupancy probabilities on /map are never arrival labels.
        robot.source_map.mark(0.3, 0.0, 0)
        robot.grid_map.mark(0.3, 0.0, 75)
        self.assertIsNone(tools._sensor_map_arrival(robot, target))
        self.assertEqual(tools.SENSOR_MAP_VALUES, tools.SENSOR_SOURCE_VALUES)

    def test_map_arrival_requires_a_new_map_message(self):
        target = {"x": 0.3, "y": 0.0, "label": "green ball"}
        robot = VersionedFakeRobot(grid=FakeGrid(), source_map=FakeGrid())
        robot.grid_map.mark(0.3, 0.0, navigation.DEFINITE_OCCUPIED)
        robot.source_map.mark(0.3, 0.0, 100)
        self.assertIsNone(tools._sensor_map_arrival(robot, target, 0))
        robot.grid_seq = 1
        evidence = tools._sensor_map_arrival(robot, target, 0)
        self.assertIsNotNone(evidence)
        self.assertEqual(evidence["value"], 100)
        self.assertIn("IR", tools._arrival_text(evidence))

    def test_leg_commands_respect_primitive_limits(self):
        commands = tools._leg_commands(5.0, math.radians(400.0))

        forwards = [amount for name, amount in commands if name == "forward"]
        turns = [amount for name, amount in commands if name != "forward"]
        self.assertTrue(forwards)
        self.assertTrue(turns)
        self.assertLessEqual(max(forwards), tools.MAX_DISTANCE)
        self.assertLessEqual(max(turns), tools.MAX_TURN_DEGREES)
        self.assertAlmostEqual(sum(forwards), 5.0)
        self.assertAlmostEqual(sum(turns), 40.0)

    def test_motion_tools_have_no_direction_argument(self):
        robot = FakeRobot()
        _robot_holder["robot"] = robot

        self.assertIn("Invalid forward", tools.forward("-1"))
        self.assertIn("Invalid reverse", tools.reverse("3"))
        self.assertIn("Invalid turn_left", tools.turn_left("-45"))
        self.assertIn("Invalid turn_right", tools.turn_right("200"))
        self.assertEqual(robot.mover.straights, [])
        self.assertEqual(robot.mover.turns, [])

    def test_forward_result_reports_ir_safety_veto(self):
        robot = FakeRobot()
        robot.mover.obstacle = True
        _robot_holder["robot"] = robot

        out = tools.forward("0.2")

        self.assertIn("IR safety rule triggered", out)
        self.assertIn("vetoing forward commands", out)
        self.assertIn("turn_left", out)
        self.assertIn("turn_right", out)
        self.assertIn("reverse", out)

    def test_result_reports_ir_veto_that_aborted_a_move(self):
        robot = FakeRobot()
        robot.mover.failsafe = True
        _robot_holder["robot"] = robot

        out = tools.turn_left("30")

        self.assertIn("IR safety rule triggered", out)
        self.assertIn("The move was aborted early", out)

    def test_no_ir_notice_when_sensor_is_clear(self):
        robot = FakeRobot()
        _robot_holder["robot"] = robot

        out = tools.reverse("0.2")

        self.assertNotIn("IR safety rule", out)


if __name__ == "__main__":
    unittest.main()

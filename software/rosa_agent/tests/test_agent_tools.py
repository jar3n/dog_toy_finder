"""Pure-Python tests for the six-tool ROSA interface.

The real ROS 2 sessions are replaced with in-memory fakes, so these tests run
without rclpy, cameras, models, or robot motion. They cover tool registration,
prompt text, the information-only toy check contract, toy positions reported
relative to the robot, and the fixed frontier snapshot used for exploration.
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

from rosa_agent import agent, navigation, tools  # noqa: E402

EXPECTED_TOOLS = [
    "forward",
    "reverse",
    "turn_left",
    "turn_right",
    "check_for_toy",
    "find_farthest_frontier",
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
    "drive_to_toy",
    "scan",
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
    def __init__(self, pose=(0.0, 0.0, 0.0), grid=None):
        self.pose_state = list(pose)
        self.mover = FakeMover(self.pose_state)
        self.grid_map = grid
        self.frontier_updates = []

    def ready(self, timeout=8.0):
        return True

    def pose(self):
        return tuple(self.pose_state)

    def set_pose(self, x, y, theta=0.0):
        self.pose_state[:] = [x, y, theta]

    def grid(self):
        return self.grid_map

    def publish_frontier(self, x=None, y=None):
        self.frontier_updates.append(
            None if x is None or y is None else (float(x), float(y))
        )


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


class SixToolTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls._sleep = tools.time.sleep
        tools.time.sleep = lambda _seconds: None

    @classmethod
    def tearDownClass(cls):
        tools.time.sleep = cls._sleep

    def setUp(self):
        tools.REQUIRE_APPROVAL = False
        tools._TOOL_STATE.update({
            "explorations": 0,
            "frontier": None,
        })
        _robot_holder["robot"] = None
        _vision_holder["vision"] = None

    def test_agent_registers_exactly_the_six_tools(self):
        agent.build_agent()
        registered = [fn.__name__ for fn in ROSA.captured["tools"]]
        self.assertEqual(registered, EXPECTED_TOOLS)

    def test_prompt_describes_only_the_six_tools(self):
        agent.build_agent()
        prompt = ROSA.captured["prompts"]
        text = " ".join(str(value) for value in prompt.__dict__.values())
        for name in EXPECTED_TOOLS:
            self.assertIn(name, text)
        self.assertIn("go find the green ball toy", text.lower())
        self.assertIn("check_for_toy('green ball')", text)
        self.assertIn("find_farthest_frontier()", text)
        self.assertIn("relative to the robot", text.lower())
        self.assertIn("bearing", text.lower())
        self.assertIn("frontier target", text.lower())
        self.assertIn("same world point", text.lower())
        self.assertIn("no separate approach tool", text.lower())
        self.assertNotIn("drive_to_toy", text)
        self.assertNotIn("go_to_frontier", text)
        self.assertNotIn("D* Lite", text)
        for name in LEGACY_TOOLS:
            self.assertIsNone(
                re.search(
                    r"\b%s\s*\(" % re.escape(name), text, flags=re.IGNORECASE
                )
            )

    def test_check_for_toy_reports_relative_position_without_moving(self):
        vision = FakeVision([{
            "target_visible": True,
            "lateral_bearing_deg": 30.0,
            "distance_m": 0.3,
            "target": "green ball",
        }])
        robot = FakeRobot(grid=FakeGrid())
        _robot_holder["robot"] = robot
        _vision_holder["vision"] = vision

        out = tools.check_for_toy("green ball")

        self.assertEqual(vision.asks, ["green ball"])
        self.assertEqual(robot.mover.turns, [])
        self.assertEqual(robot.mover.straights, [])
        self.assertIn("visible", out)
        self.assertIn("Relative to the robot, green ball is 0.30 m away", out)
        self.assertIn("30.0 deg left of the current heading", out)
        self.assertIn("turn_left('30.0')", out)
        self.assertIn("forward('0.30')", out)
        self.assertIn("did not move", out)
        self.assertIn("check_for_toy('green ball') again", out)
        self.assertNotIn("drive_to_toy", out)
        self.assertNotIn("Aimed at", out)

    def test_check_for_toy_without_a_found_toy_does_not_move(self):
        robot = FakeRobot(grid=FakeGrid())
        vision = FakeVision([{"target_visible": False}])
        _robot_holder["robot"] = robot
        _vision_holder["vision"] = vision

        out = tools.check_for_toy("blue bone")
        self.assertIn("no toy visible", out)
        self.assertIn("did not move", out)
        self.assertIn("find_farthest_frontier()", out)
        self.assertNotIn("Drove to frontier", out)
        self.assertEqual(vision.asks, ["blue bone"])
        self.assertEqual(robot.mover.turns, [])
        self.assertEqual(robot.mover.straights, [])
        self.assertEqual(tools._TOOL_STATE["explorations"], 0)

    def test_check_for_toy_preserves_the_saved_frontier_snapshot(self):
        robot = FakeRobot(grid=FakeGrid())
        _robot_holder["robot"] = robot
        tools.find_farthest_frontier()
        snapshot = dict(tools._TOOL_STATE["frontier"])
        self.assertIsNotNone(snapshot)

        _vision_holder["vision"] = FakeVision([{"target_visible": False}])
        tools.check_for_toy("blue bone")
        self.assertEqual(tools._TOOL_STATE["frontier"], snapshot)
        self.assertEqual(tools._TOOL_STATE["explorations"], 1)

    def test_find_farthest_frontier_reports_snapshot_without_moving(self):
        robot = FakeRobot(grid=FakeGrid())
        _robot_holder["robot"] = robot

        out = tools.find_farthest_frontier()

        self.assertIn("Farthest frontier at", out)
        self.assertIn("Recorded this target from the /map snapshot", out)
        self.assertIn("Suggested primitives:", out)
        self.assertIn("The robot did not move", out)
        self.assertEqual(tools._TOOL_STATE["explorations"], 1)
        self.assertEqual(robot.mover.turns, [])
        self.assertEqual(robot.mover.straights, [])
        snapshot = tools._TOOL_STATE["frontier"]
        self.assertIsNotNone(snapshot)
        self.assertEqual(
            robot.frontier_updates[-1], (snapshot["x"], snapshot["y"])
        )
        self.assertIn("map cell (row %d, col %d)" % (
            snapshot["row"], snapshot["col"]), out)

    def test_frontier_target_stays_fixed_when_the_map_changes(self):
        robot = FakeRobot(grid=FakeGrid())
        _robot_holder["robot"] = robot
        first = tools.find_farthest_frontier()
        snapshot = dict(tools._TOOL_STATE["frontier"])
        self.assertIn("Farthest frontier at", first)

        # Replace the map with a different free region. A fresh query would
        # choose a different farthest frontier, but the saved target must stay.
        replacement = FakeGrid()
        replacement.data = [-1] * 400
        for row in range(2, 9):
            for col in range(2, 9):
                replacement.data[row * replacement.info.width + col] = 0
        robot.grid_map = replacement

        second = tools.find_farthest_frontier()
        self.assertIn("Continuing to the saved farthest-frontier snapshot", second)
        self.assertIn(
            "target stays fixed even if the live frontier changes", second
        )
        self.assertEqual(tools._TOOL_STATE["frontier"], snapshot)
        self.assertEqual(tools._TOOL_STATE["explorations"], 1)
        self.assertEqual(
            robot.frontier_updates[-1], (snapshot["x"], snapshot["y"])
        )
        self.assertEqual(robot.mover.turns, [])
        self.assertEqual(robot.mover.straights, [])

    def test_frontier_target_is_refreshed_after_the_robot_reaches_it(self):
        robot = FakeRobot(grid=FakeGrid())
        _robot_holder["robot"] = robot
        tools.find_farthest_frontier()
        first = dict(tools._TOOL_STATE["frontier"])

        robot.set_pose(first["x"], first["y"])
        out = tools.find_farthest_frontier()

        self.assertIn("Farthest frontier at", out)
        self.assertEqual(tools._TOOL_STATE["explorations"], 2)
        self.assertNotEqual(tools._TOOL_STATE["frontier"], first)

    def test_frontier_target_is_replaced_when_it_becomes_occupied(self):
        robot = FakeRobot(grid=FakeGrid())
        _robot_holder["robot"] = robot
        tools.find_farthest_frontier()
        first = dict(tools._TOOL_STATE["frontier"])

        robot.grid_map.block(first["row"], first["col"])
        out = tools.find_farthest_frontier()

        self.assertIn("Farthest frontier at", out)
        self.assertEqual(tools._TOOL_STATE["explorations"], 2)
        self.assertNotEqual(tools._TOOL_STATE["frontier"], first)

    def test_find_farthest_frontier_without_a_map_does_not_move(self):
        robot = FakeRobot(grid=None)
        _robot_holder["robot"] = robot

        out = tools.find_farthest_frontier()

        self.assertIn("No /map occupancy grid", out)
        self.assertEqual(tools._TOOL_STATE["explorations"], 0)
        self.assertEqual(robot.frontier_updates[-1], None)
        self.assertEqual(robot.mover.turns, [])
        self.assertEqual(robot.mover.straights, [])

    def test_find_farthest_frontier_continues_snapshot_without_a_live_map(self):
        robot = FakeRobot(grid=FakeGrid())
        _robot_holder["robot"] = robot
        tools.find_farthest_frontier()
        snapshot = dict(tools._TOOL_STATE["frontier"])
        robot.grid_map = None

        out = tools.find_farthest_frontier()

        self.assertIn("Continuing to the saved farthest-frontier snapshot", out)
        self.assertEqual(tools._TOOL_STATE["frontier"], snapshot)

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

"""ROSA search E2E tests (fake robot + scripted vision).

Stubs the LangChain `tool` decorator so the six tool functions import without
the full LangChain/ROSA stack, then drives the real RobotSession, Mover, and
VisionSession through fake ROS nodes.

  MODE=check  one toy seen; check_for_toy only reports its position relative to
              the robot without moving, then the motion primitives approach it
  MODE=multi  a labelled toy from a comma-separated target list
  MODE=none   no toy visible; find_farthest_frontier() reports the farthest
              fixed frontier, the agent drives to it with primitives, then
              checks again

    MODE=check ROSA_REQUIRE_APPROVAL=0 python3 tests_e2e/rosa_search.py
"""

import math
import os
import sys
import threading
import time
import types

# Stub langchain_core.tools.tool before importing the rosa tools.
lc = types.ModuleType("langchain_core")
tools_mod = types.ModuleType("langchain_core.tools")
tools_mod.tool = lambda fn: fn
lc.tools = tools_mod
sys.modules["langchain_core"] = lc
sys.modules["langchain_core.tools"] = tools_mod

HERE = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(REPO_ROOT, "software", "rosa_agent"))

import rclpy
from rclpy.executors import SingleThreadedExecutor

from fakes import (
    FakeFrontier,
    FakeMap,
    FakeRobot,
    FakeVision,
    FakeVisionPerTarget,
)

MODE = os.environ.get("MODE", "check")


def hidden(visible=False, bearing=0.0, distance=0.3, label=None):
    """Build one scripted vision answer for a toy check."""
    answer = {
        "target_visible": bool(visible),
        "lateral_bearing_deg": float(bearing),
        "distance_m": float(distance),
    }
    if label:
        answer["target"] = label
    return answer


if MODE == "check":
    ANSWERS = [hidden(True, 30.0, 1.0, "green ball")]
    TARGET = "green ball"
elif MODE == "multi":
    ANSWERS = [hidden(True, -20.0, 1.0, "blue bone")]
    TARGET = "red ball,blue bone"
elif MODE == "none":
    ANSWERS = [hidden()]
    TARGET = "red ball"
else:
    raise SystemExit("unknown MODE %r" % MODE)


def check(name, cond):
    print(("PASS" if cond else "FAIL"), name, flush=True)
    if not cond:
        raise SystemExit(1)


os.environ["ROSA_REQUIRE_APPROVAL"] = "0"

from rosa_agent.robot import close_robot, get_robot
from rosa_agent.vision import close_vision
from rosa_agent import tools

rclpy.init()
# Simulate the toy touching the forward IR sensor on the first forward move.
robot_driver = FakeRobot(ir_block_on_forward=MODE in ("check", "multi"))
fake_map = FakeMap()
frontier_display = FakeFrontier()
if MODE == "multi":
    vision = FakeVisionPerTarget({TARGET: ANSWERS})
else:
    vision = FakeVision(ANSWERS)
ex = SingleThreadedExecutor()
ex.add_node(robot_driver)
ex.add_node(fake_map)
ex.add_node(frontier_display)
ex.add_node(vision)
threading.Thread(target=ex.spin, daemon=True).start()
time.sleep(0.5)

session = get_robot()
check("robot session ready", session.ready(timeout=8.0))

# Bad motion arguments never move the robot.
check("negative distance rejected", "Invalid forward" in tools.forward("-1"))
check("oversized turn rejected", "Invalid turn_left" in tools.turn_left("200"))

out = tools.check_for_toy(TARGET)
print("check %s ->" % MODE, out[:300], flush=True)
check("one vision check", vision.count == 1)
pose = session.mover.pose()
check("toy check did not turn", abs(pose[2]) < 0.05)
check("toy check did not drive", math.hypot(pose[0], pose[1]) < 0.1)

if MODE == "none":
    check("no toy visible", "no toy visible" in out)
    check("toy check requested frontier query",
          "find_farthest_frontier()" in out)
    frontier_out = tools.find_farthest_frontier()
    print("find_farthest_frontier ->", frontier_out[:300], flush=True)
    check("frontier reported", "Farthest frontier at" in frontier_out)
    check("frontier query did not drive", "The robot did not move" in frontier_out
          and math.hypot(*session.mover.pose()[:2]) < 0.1)
    time.sleep(0.2)
    snapshot = dict(tools._TOOL_STATE["frontier"])
    check("frontier coordinate published for the map viewer",
          frontier_display.latest and len(frontier_display.latest) == 1)
    shown = frontier_display.latest[0]
    check("displayed frontier is the reported target",
          shown == (snapshot["x"], snapshot["y"]))

    out = tools.forward("0.3")
    print("primitive drive ->", out[:200], flush=True)
    check("primitive drove toward frontier",
          math.hypot(*session.mover.pose()[:2]) > 0.1)

    again = tools.find_farthest_frontier()
    print("find_farthest_frontier again ->", again[:300], flush=True)
    check("frontier target stayed fixed while the robot moved",
          "Continuing to the saved farthest-frontier snapshot" in again)
    time.sleep(0.2)
    check("displayed frontier stayed fixed", frontier_display.latest == [shown])

    out = tools.check_for_toy(TARGET)
    print("second check ->", out[:300], flush=True)
    check("second check ran", "no toy visible" in out)
    check("scripted vision asks", vision.count == 2)
else:
    check("toy reported visible", "visible" in out)
    if MODE == "multi":
        check("toy label preserved", "blue bone" in out)
    check("check reported relative toy position",
          "Relative to the robot" in out and "deg" in out)
    check("check suggested primitive approach",
          "Suggested primitives to approach" in out)
    check("toy check used one vision query", vision.count == 1)

    facing = 30.0 if MODE == "check" else -20.0
    if facing >= 0.0:
        out = tools.turn_left("%.1f" % facing)
        check("primitive turned toward toy", "Turned left" in out)
    else:
        out = tools.turn_right("%.1f" % abs(facing))
        check("primitive turned toward toy", "Turned right" in out)
    print("turn primitive ->", out[:200], flush=True)
    out = tools.forward("0.5")
    print("forward primitive ->", out[:200], flush=True)
    check("primitive drove toward toy", "Drove forward" in out)
    check("toy approach moved the robot",
          math.hypot(*session.mover.pose()[:2]) > 0.02)
    check("toy approach used only primitives", vision.count == 1)

print("PASS ROSA six-tool scenario (%s)" % MODE, flush=True)
ex.shutdown()
close_robot()
close_vision()
if rclpy.ok():
    rclpy.shutdown()
os._exit(0)

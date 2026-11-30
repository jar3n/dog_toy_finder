"""ROSA search E2E tests (fake robot + scripted vision).

Stubs the LangChain `tool` decorator so the seven tool functions import without
the full LangChain/ROSA stack, then drives the real RobotSession, Mover, and
VisionSession through fake ROS nodes.

  MODE=scan   one toy seen; scan only searches, then drive_to_toy() approaches
              with primitives and a fresh IR/depth/agreement source on
              /map_sources confirms arrival
  MODE=multi  a labelled toy from a comma-separated target list
  MODE=none   no toy visible; find_nearest_frontier() reports a frontier,
              the agent drives to it with primitives, then scans again

    MODE=scan ROSA_REQUIRE_APPROVAL=0 python3 tests_e2e/rosa_search.py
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

from fakes import FakeMap, FakeRobot, FakeVision, FakeVisionPerTarget

MODE = os.environ.get("MODE", "scan")


def hidden(visible=False, bearing=0.0, distance=0.3, label=None):
    """Build one scripted vision answer for a scan stop."""
    answer = {
        "target_visible": bool(visible),
        "lateral_bearing_deg": float(bearing),
        "distance_m": float(distance),
    }
    if label:
        answer["target"] = label
    return answer


if MODE == "scan":
    ANSWERS = [hidden() for _ in range(8)]
    ANSWERS[1] = hidden(True, 30.0, 1.0, "green ball")
    TARGET = "green ball"
elif MODE == "multi":
    ANSWERS = [hidden() for _ in range(8)]
    ANSWERS[2] = hidden(True, -20.0, 1.0, "blue bone")
    TARGET = "red ball,blue bone"
elif MODE == "none":
    ANSWERS = [hidden() for _ in range(8)]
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
robot_driver = FakeRobot(ir_block_on_forward=MODE in ("scan", "multi"))
fake_map = FakeMap()
if MODE == "multi":
    vision = FakeVisionPerTarget({TARGET: ANSWERS})
else:
    vision = FakeVision(ANSWERS)
ex = SingleThreadedExecutor()
ex.add_node(robot_driver)
ex.add_node(fake_map)
ex.add_node(vision)
threading.Thread(target=ex.spin, daemon=True).start()
time.sleep(0.5)

session = get_robot()
check("robot session ready", session.ready(timeout=8.0))

# Bad motion arguments never move the robot.
check("negative distance rejected", "Invalid forward" in tools.forward("-1"))
check("oversized turn rejected", "Invalid turn_left" in tools.turn_left("200"))

out = tools.scan(TARGET)
print("scan %s ->" % MODE, out[:300], flush=True)
check("eight stereo-pair checks", "8/8 stereo-pair checks" in out)
check("eight 45-degree turns", "8 45-degree turns" in out)
check("scripted vision asks", vision.count == 8)
check("scan did not drive", math.hypot(*session.mover.pose()[:2]) < 0.1)

if MODE == "none":
    check("no toys recorded", "Toys recorded: 0" in out)
    check("scan requested frontier query", "Find_nearest_frontier()" in out
          or "find_nearest_frontier()" in out)
    frontier_out = tools.find_nearest_frontier()
    print("find_nearest_frontier ->", frontier_out[:300], flush=True)
    check("frontier reported", "Nearest frontier at" in frontier_out)
    check("frontier query did not drive", "The robot did not move" in frontier_out
          and math.hypot(*session.mover.pose()[:2]) < 0.1)

    out = tools.forward("0.3")
    print("primitive drive ->", out[:200], flush=True)
    check("primitive drove toward frontier",
          math.hypot(*session.mover.pose()[:2]) > 0.1)

    out = tools.scan(TARGET)
    print("second scan ->", out[:300], flush=True)
    check("second scan ran", "8/8 stereo-pair checks" in out)
    check("second scan found no toy", "Toys recorded: 0" in out)
    check("scripted vision asks", vision.count == 16)
else:
    check("toy seen during scan",
          "Toy seen at stops %d" % (2 if MODE == "scan" else 3) in out)
    if MODE == "multi":
        check("toy label preserved", "blue bone" in out)
    check("scan requested toy approach", "Call drive_to_toy()" in out)
    check("scan did not use extra vision", vision.count == 8)

    approach = tools.drive_to_toy()
    print("drive_to_toy ->", approach[:300], flush=True)
    check("map confirmed arrival",
          "Arrival at the toy is confirmed by fresh /map" in approach)
    check("arrival used IR/depth agreement source",
          "sensor agreement" in approach and "85" in approach)
    check("arrival did not use the IR veto",
          "IR safety veto fired" not in approach)
    check("toy approach moved the robot",
          math.hypot(*session.mover.pose()[:2]) > 0.02)
    check("toy approach used primitives",
          "primitive move(s)" in approach and vision.count == 8)

print("PASS ROSA seven-tool scenario (%s)" % MODE, flush=True)
ex.shutdown()
close_robot()
close_vision()
if rclpy.ok():
    rclpy.shutdown()
os._exit(0)

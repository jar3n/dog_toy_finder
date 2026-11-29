"""ROSA scan E2E tests (fake robot + scripted vision).

Stubs the LangChain `tool` decorator so the six tool functions import without
the full LangChain/ROSA stack, then drives the real RobotSession, Mover, and
VisionSession through fake ROS nodes.

  MODE=scan   one toy seen; scan completes the sweep and aims at it
  MODE=multi  a labelled toy from a comma-separated target list
  MODE=none   no toy visible; go_to_frontier() drives to /map, then scan runs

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
    ANSWERS = [hidden()]
    ANSWERS[1] = hidden(True, 30.0, 0.3, "green ball")
    ANSWERS += [hidden() for _ in range(6)]  # eight stops total
    ANSWERS.append(hidden(True, 0.0, 0.3, "green ball"))  # post-move check
    TARGET = "green ball"
    EXPECTED_HEADING = math.radians(45.0 + 30.0)
elif MODE == "multi":
    ANSWERS = [hidden(), hidden(), hidden(True, -20.0, 0.3, "blue bone")]
    ANSWERS += [hidden() for _ in range(5)]
    ANSWERS.append(hidden(True, 0.0, 0.3, "blue bone"))  # post-move check
    TARGET = "red ball,blue bone"
    EXPECTED_HEADING = math.radians(45.0 * 2 - 20.0)
elif MODE == "none":
    ANSWERS = [hidden() for _ in range(8)]
    TARGET = "red ball"
    EXPECTED_HEADING = None
else:
    raise SystemExit("unknown MODE %r" % MODE)


def check(name, cond):
    print(("PASS" if cond else "FAIL"), name, flush=True)
    if not cond:
        raise SystemExit(1)


os.environ["ROSA_REQUIRE_APPROVAL"] = "0"

from rosa_agent.robot import get_robot
from rosa_agent.vision import close_vision
from rosa_agent import tools

rclpy.init()
robot_driver = FakeRobot()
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

if MODE != "none":
    check("post-move vision check ran", "Post-move vision check" in out)

if MODE == "none":
    check("no toys recorded", "Toys recorded: 0" in out)
    check("scan did not aim", "did not aim" in out)
    check("scan requested frontier exploration", "Call go_to_frontier()" in out)
    check("scan did not drive", math.hypot(*session.mover.pose()[:2]) < 0.1)

    frontier_out = tools.go_to_frontier()
    print("go_to_frontier ->", frontier_out[:300], flush=True)
    check("drove to frontier", "Drove to frontier" in frontier_out)
    check("robot moved toward frontier",
          math.hypot(*session.mover.pose()[:2]) > 0.1)

    out = tools.scan(TARGET)
    print("second scan ->", out[:300], flush=True)
    check("second scan ran", "8/8 stereo-pair checks" in out)
    check("second scan found no toy", "Toys recorded: 0" in out)
    check("second scan did not aim", "did not aim" in out)
    check("scripted vision asks", vision.count == 16)
else:
    check("toy seen during scan", "Toy seen at stops %d" % (2 if MODE == "scan" else 3) in out)
    if MODE == "multi":
        check("toy label preserved", "blue bone" in out)
    check("scan aimed at toy", "Aimed at" in out)
    check("post-move check confirms heading", "still heading toward it" in out)
    check("scripted vision asks", vision.count == 9)
    check("scan heading matches toy bearing",
          abs(math.atan2(math.sin(session.mover.pose()[2] - EXPECTED_HEADING),
                         math.cos(session.mover.pose()[2] - EXPECTED_HEADING)))
          < math.radians(10.0))

print("PASS ROSA six-tool scenario (%s)" % MODE, flush=True)
close_vision()
ex.shutdown()
os._exit(0)

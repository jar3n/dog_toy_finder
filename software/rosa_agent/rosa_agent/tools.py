"""ROSA's six agent-facing tools for the Dog Toy Finder.

The agent sees ``forward``, ``reverse``, ``turn_left``, ``turn_right``,
``scan``, and ``go_to_frontier``. A scan sweeps for the named toy and follows an
obstacle-free route toward it when found. If the sweep finds nothing, the agent
can call ``go_to_frontier`` to drive to a free/unknown boundary on /map,
then scan again. Every capture records both the toy position and any vision
obstacle position; those obstacle notes also feed the routes, which inflate
known obstacles by the robot footprint, prefer known open space, and may cross
unmapped cells so an unmapped environment can be explored. Fresh stereo-pair
capture, vision interpretation, frontier planning, and hidden toy/obstacle state
stay behind those tools. Every argument is validated, a move is approved by
default, and
each result reports what the fused EKF estimate actually measured. ROS 2 publishing
and spinning live in ``robot.py``; this file is the agent-facing layer.
"""

import math
import os
import time

from langchain_core.tools import tool

from dog_toy_finder_data import toy_geometry
from dog_toy_finder_motion.mover import local_change
from dog_toy_finder_motion.transforms import distance_and_bearing, wrap_angle

from . import navigation
from .robot import get_robot
from .vision import get_vision
from .vision_tools import (
    MAX_TARGET_LEN, close_vision, visible_obstacles, visible_toy,
)

MAX_DISTANCE = 2.0        # m per drive command
MAX_TURN_DEGREES = 180.0  # deg per turn command
SCAN_STEP_DEGREES = 45.0  # one stereo-pair stop per 45 degrees
SCAN_STOPS = 8            # 8 x 45 degrees = a full 360-degree sweep
TOY_MERGE_RADIUS = 0.25   # m: same toy when two stops place it this close
FRONTIER_MIN_DISTANCE = 0.35  # m: do not explore back into the current cell
TOY_STOP_DISTANCE = 0.45      # m: approach close enough to aim safely
HEADING_TOLERANCE_DEGREES = 15.0  # post-move vision check: still ahead
APPROVAL_ENV = "ROSA_REQUIRE_APPROVAL"
REQUIRE_APPROVAL = os.environ.get(APPROVAL_ENV, "1").strip().lower() not in (
    "0",
    "false",
    "no",
    "off",
)

# Hidden behind scan()/go_to_frontier(): the agent never sees or edits this state.
_SCAN_STATE = {
    "target": "",
    "toys": [],
    "obstacles": [],
    "stop_count": 0,
    "explorations": 0,
}
OBSTACLE_MERGE_RADIUS = 0.20  # m: same obstacle seen from two stops
MAX_RECORDED_OBSTACLES = 24


def _number(text):
    """Parse the first token of a value into a finite float, or return None."""
    try:
        value = float(str(text).strip().split()[0])
    except (ValueError, IndexError):
        return None
    return value if math.isfinite(value) else None


def _word(text, allowed):
    """Return a lower-case word when it is one of the allowed words, else None."""
    word = str(text).strip().lower()
    return word if word in allowed else None


def _approved(description: str) -> bool:
    """Ask the human to approve a move unless approval is disabled."""
    if not REQUIRE_APPROVAL:
        return True
    try:
        answer = input(
            "\n[APPROVAL NEEDED] %s. Allow? [y/N] " % description
        )
    except (EOFError, KeyboardInterrupt):
        return False
    return answer.strip().lower() in ("y", "yes")


def _fmt(pose) -> str:
    """Format a pose for a human-readable tool result."""
    return "x = %.3f m, y = %.3f m, heading = %.1f deg" % (
        pose[0],
        pose[1],
        math.degrees(pose[2]),
    )


def _ready_or_error():
    """Return (robot, None) when odometry is flowing, else (None, message)."""
    robot = get_robot()
    if not robot.ready():
        return None, (
            "No /odometry/filtered. Is the bringup launch and micro-ROS agent "
            "running? The robot did not move."
        )
    return robot, None


def _report(robot, start, description: str) -> str:
    """Describe the measured motion and the current fused pose."""
    time.sleep(0.4)   # let the estimate and the motors settle
    end = robot.pose()
    if end is None:
        return "%s. The fused estimate stopped updating." % description
    forward, left, turned = local_change(start, end)
    text = (
        "%s. Fused estimate measured: forward %.3f m, left %.3f m, "
        "turned %+.1f deg. Fused pose now: %s."
        % (description, forward, left, turned, _fmt(end))
    )
    if robot.mover.failsafe_hit():
        text += (
            " Pico failsafe engaged: the IR sensor saw an obstacle ahead "
            "(/ir_obstacle/detected), so the Pico braked and blocked the "
            "command. The move was aborted early; obstacle handling is "
            "automatic and no additional sensor tool is available."
        )
    return text


def _drive(word: str, meters: str) -> str:
    """Shared implementation for ``forward`` and ``reverse``."""
    distance = _number(meters)
    if distance is None:
        return (
            "Invalid %s: meters must be a number. The robot did not move."
            % word
        )
    if not 0.0 < distance <= MAX_DISTANCE:
        return (
            "Invalid %s: 0 < meters <= %.1f. The robot did not move."
            % (word, MAX_DISTANCE)
        )

    robot, error = _ready_or_error()
    if error is not None:
        return error
    if not _approved("Drive %s %.2f m" % (word, distance)):
        return "The human declined. The robot did not move."

    start = robot.pose()
    robot.mover.straight(distance if word == "forward" else -distance)
    return _report(robot, start, "Drove %s %.2f m" % (word, distance))


def _turn(word: str, degrees: str) -> str:
    """Shared implementation for ``turn_left`` and ``turn_right``."""
    angle = _number(degrees)
    if angle is None:
        return (
            "Invalid turn_%s: degrees must be a number. The robot did not "
            "move." % word
        )
    if not 0.0 < angle <= MAX_TURN_DEGREES:
        return (
            "Invalid turn_%s: 0 < degrees <= %.0f. The robot did not move."
            % (word, MAX_TURN_DEGREES)
        )

    signed = abs(angle) if word == "left" else -abs(angle)
    robot, error = _ready_or_error()
    if error is not None:
        return error
    if not _approved("Turn %s %.1f deg" % (word, abs(angle))):
        return "The human declined. The robot did not move."

    start = robot.pose()
    robot.mover.turn(wrap_angle(math.radians(signed)))
    return _report(robot, start, "Turned %s %.1f deg" % (word, abs(angle)))


@tool
def forward(meters: str) -> str:
    """Drive straight forward and report the measured motion.

    meters: the distance exactly as the user wrote it, for example '1.0'.
    """
    return _drive("forward", meters)


@tool
def reverse(meters: str) -> str:
    """Drive straight backward and report the measured motion.

    meters: the distance exactly as the user wrote it, for example '0.5'.
    Reverse is stepped by the Pico when an obstacle is close.
    """
    return _drive("reverse", meters)


@tool
def turn_left(degrees: str) -> str:
    """Turn left in place and report the measured heading change.

    degrees: the angle exactly as the user wrote it, for example '90'.
    """
    return _turn("left", degrees)


@tool
def turn_right(degrees: str) -> str:
    """Turn right in place and report the measured heading change.

    degrees: the angle exactly as the user wrote it, for example '90'.
    """
    return _turn("right", degrees)


def _default_target() -> str:
    """Use the configured evaluation toy when the agent omits a target."""
    for key in ("TOY_TARGET", "EVAL_TARGET", "VISION_CAPTURE_TARGET"):
        value = os.environ.get(key, "").strip()
        if value:
            return value[:MAX_TARGET_LEN]
    return "dog toy"


def _remember_toy(pose, toy) -> bool:
    """Add a scanned toy to hidden state unless it duplicates a prior estimate."""
    placement = toy_geometry.place(
        pose[0], pose[1], pose[2], toy["distance_m"], toy["bearing_deg"]
    )
    tx, ty = placement["x"], placement["y"]
    for previous in _SCAN_STATE["toys"]:
        if math.hypot(previous["x"] - tx, previous["y"] - ty) <= TOY_MERGE_RADIUS:
            return False
    _SCAN_STATE["toys"].append({
        "x": tx,
        "y": ty,
        "label": toy["label"],
        "distance_m": toy["distance_m"],
        "bearing_deg": toy["bearing_deg"],
    })
    return True


def _remember_obstacle(pose, obstacle):
    """Add a vision-reported obstacle to hidden scan state, merging repeats."""
    placement = toy_geometry.place(
        pose[0], pose[1], pose[2], obstacle["distance_m"],
        obstacle["bearing_deg"],
    )
    tx, ty = placement["x"], placement["y"]
    for previous in _SCAN_STATE["obstacles"]:
        if math.hypot(previous["x"] - tx, previous["y"] - ty) <= OBSTACLE_MERGE_RADIUS:
            return False
    if len(_SCAN_STATE["obstacles"]) >= MAX_RECORDED_OBSTACLES:
        return False
    _SCAN_STATE["obstacles"].append({
        "x": tx,
        "y": ty,
        "label": obstacle["label"],
        "distance_m": obstacle["distance_m"],
        "bearing_deg": obstacle["bearing_deg"],
        "estimated": obstacle.get("estimated", False),
    })
    return True


def _closest_toy(robot):
    """Return ``(distance, bearing, toy)`` for the nearest scanned toy."""
    toys = list(_SCAN_STATE["toys"])
    pose = robot.pose()
    if not toys or pose is None:
        return None
    ranked = []
    for item in toys:
        distance, bearing = distance_and_bearing(pose, item["x"], item["y"])
        ranked.append((distance, bearing, item))
    return min(ranked, key=lambda row: row[0])


def _aim_at_found_toy(robot) -> str:
    """Turn toward the closest toy from the current scan; no extra approval."""
    closest = _closest_toy(robot)
    if not _SCAN_STATE["toys"]:
        return "No toy was found, so the robot did not aim."
    if closest is None:
        return "The fused estimate stopped updating, so the robot did not aim."
    distance, bearing, target = closest
    angle = wrap_angle(bearing)
    degrees = math.degrees(angle)
    if abs(degrees) < 2.0:
        return "Already aimed at %s (%.2f m away); no aim turn was needed." % (
            target["label"], distance
        )

    side = "left" if degrees > 0.0 else "right"
    if robot.mover.obstacle_ahead():
        return "Could not aim at %s: the IR obstacle failsafe blocked the turn." % (
            target["label"]
        )
    robot.mover.turn(angle)
    if robot.mover.failsafe_hit():
        return "Aim toward %s was interrupted by the IR obstacle failsafe." % (
            target["label"]
        )
    return "Aimed at %s (%.2f m away) by turning %s %.1f deg" % (
        target["label"], distance, side, abs(degrees)
    )


def _sweep_once(robot, toy):
    """Perform one eight-stop sweep and return stops, counts, and stop reason."""
    seen_at = []
    captures = 0
    turns = 0
    reason = ""
    _SCAN_STATE["stop_count"] = 0
    try:
        for stop in range(1, SCAN_STOPS + 1):
            pose = robot.pose()
            result = get_vision().ask(toy)
            captures += 1
            _SCAN_STATE["stop_count"] = captures
            if result is None or result.get("error"):
                reason = "vision did not return a result"
                break
            toy_seen = visible_toy(result, toy)
            if toy_seen is not None and pose is not None:
                seen_at.append(stop)
                _remember_toy(pose, toy_seen)
            if pose is not None:
                for obstacle in visible_obstacles(result):
                    _remember_obstacle(pose, obstacle)
            if robot.mover.obstacle_ahead():
                reason = "the IR obstacle failsafe blocked the turn"
                break
            robot.mover.turn(math.radians(SCAN_STEP_DEGREES))
            turns += 1
            if robot.mover.failsafe_hit():
                reason = "the IR obstacle failsafe interrupted the turn"
                break
    finally:
        robot.mover.stop()
    return seen_at, captures, turns, reason


def _follow_path(robot, points, what):
    """Follow planner waypoints with the same EKF/IR-gated motion primitives."""
    for x, y in points:
        if robot.mover.obstacle_ahead():
            return False, "the IR obstacle failsafe blocked %s" % what
        pose = robot.pose()
        if pose is None:
            return False, "the fused estimate stopped updating during %s" % what
        distance, bearing = distance_and_bearing(pose, x, y)
        if distance <= 0.05:
            continue
        robot.mover.turn(wrap_angle(bearing))
        if robot.mover.failsafe_hit():
            return False, "the IR obstacle failsafe blocked the turn during %s" % what
        robot.mover.straight(distance)
        if robot.mover.failsafe_hit():
            return False, "the IR obstacle failsafe interrupted %s" % what
    robot.mover.stop()
    return True, "followed %d waypoint(s)" % len(points)


def _drive_to_frontier(robot):
    """Drive to the nearest reachable free/unknown boundary on /map."""
    grid = robot.grid() if hasattr(robot, "grid") else None
    if grid is None:
        return False, (
            "No /map occupancy grid was available, so the robot could not "
            "explore"
        ), None
    planning_grid = navigation.overlay_obstacles(
        grid, _SCAN_STATE["obstacles"]
    )
    plan = navigation.plan_to_frontier(
        planning_grid, robot.pose(), min_distance=FRONTIER_MIN_DISTANCE
    )
    if plan is None:
        return False, (
            "No reachable frontier was available on /map, so the robot did "
            "not move"
        ), None
    ok, detail = _follow_path(robot, plan["points"], "frontier exploration")
    if not ok:
        return False, "Frontier exploration stopped early: %s" % detail, None
    _SCAN_STATE["explorations"] += 1
    return True, "Drove to frontier at (%.2f, %.2f); %s" % (
        plan["goal"][0], plan["goal"][1], detail
    ), plan["goal"]


@tool
def go_to_frontier() -> str:
    """Drive to a frontier between explored and unexplored space, then stop.

    The nearest reachable boundary between known-free and unknown space on /map
    is chosen, including from a map that only contains the robot's own cell.
    Routes avoid known obstacles with footprint inflation, prefer known free
    space, and may cross a short stretch of unmapped cells to expand the map;
    the Pico IR failsafe still aborts the move if an obstacle appears. Use this
    after scan() reports no toy, then call scan() again from the new pose.
    """
    robot, error = _ready_or_error()
    if error is not None:
        return error
    if not _approved(
        "Drive to the nearest reachable /map frontier between explored and "
        "unexplored space"
    ):
        return "The human declined. The robot did not move."

    start = robot.pose()
    ok, detail, _goal = _drive_to_frontier(robot)
    text = detail if ok else "Frontier navigation failed: %s" % detail
    return _report(robot, start, text)


def _check_heading_after_move(toy: str) -> str:
    """Ask vision once whether the toy is still ahead after a move."""
    result = get_vision().ask(toy)
    if result is None or result.get("error"):
        return (
            "Post-move vision check could not confirm heading because vision "
            "did not return a result."
        )
    seen = visible_toy(result, toy)
    if seen is None:
        return (
            "Post-move vision check: %s was not visible, so the robot could "
            "not confirm it is still heading toward the toy." % toy
        )
    bearing = seen["bearing_deg"]
    side = "left" if bearing >= 0.0 else "right"
    detail = "%.1f deg %s of centre, %.2f m away" % (
        abs(bearing), side, seen["distance_m"]
    )
    if abs(bearing) <= HEADING_TOLERANCE_DEGREES:
        return (
            "Post-move vision check: %s is still ahead (%s), so the robot is "
            "still heading toward it." % (seen["label"], detail)
        )
    return (
        "Post-move vision check: %s is %s, so the robot is no longer heading "
        "toward it." % (seen["label"], detail)
    )


def _navigate_to_toy(robot) -> str:
    """Follow an obstacle-free route toward the closest scanned toy, then aim."""
    closest = _closest_toy(robot)
    if closest is None:
        return "No toy was found, so the robot did not navigate or aim."
    _distance, _bearing, target = closest
    aim_text = _aim_at_found_toy(robot)
    grid = robot.grid() if hasattr(robot, "grid") else None
    if grid is None:
        return (
            "No /map occupancy grid was available, so the robot did not drive "
            "toward %s. %s" % (target["label"], aim_text)
        )
    planning_grid = navigation.overlay_obstacles(
        grid, _SCAN_STATE["obstacles"]
    )
    plan = navigation.plan_near_goal(
        planning_grid, robot.pose(), target["x"], target["y"],
        stop_distance=TOY_STOP_DISTANCE,
    )
    if plan is None:
        return (
            "No obstacle-free route to %s was available on /map, so the robot "
            "did not drive toward it. %s" % (target["label"], aim_text)
        )
    if not plan["points"]:
        return "The robot was already close enough to %s. %s" % (
            target["label"], aim_text
        )
    ok, detail = _follow_path(robot, plan["points"], "toy approach")
    if not ok:
        return "Navigation toward %s stopped early: %s. %s" % (
            target["label"], detail, aim_text
        )
    return (
        "Navigated toward %s to (%.2f, %.2f); %s. %s"
        % (target["label"], plan["goal"][0], plan["goal"][1], detail, aim_text)
    )


@tool
def scan(target: str = "") -> str:
    """Search for the named toy and approach it when found.

    The robot spins 360 degrees in eight 45-degree stops and takes a fresh
    stereo pair at every stop. Each capture records where the named toy is and
    where vision reports obstacles might be; both stay internal to the tool.
    Obstacle notes are also avoided when planning. If a toy is found, the robot
    plans a route that avoids known obstacles by its footprint, prefers mapped
    open space, and may cross unmapped cells, then aims at it and takes one
    fresh vision reading to report whether it is still heading toward the toy.
    If no toy is found, call go_to_frontier() to explore, then call scan() again
    with the same target.

    target: the specific toy description from the user's prompt, for example
    'green ball'. A comma-separated list is allowed. When omitted, the
    configured evaluation target is used.
    """
    toy = str(target).strip()[:MAX_TARGET_LEN] or _default_target()
    robot, error = _ready_or_error()
    if error is not None:
        return error
    if not _approved(
        "Spin 360 degrees with %d stereo-pair checks for '%s' and approach "
        "any toy found along footprint-safe routes" % (SCAN_STOPS, toy)
    ):
        return "The human declined. The robot did not move."

    _SCAN_STATE.update({
        "target": toy, "toys": [], "obstacles": [], "stop_count": 0,
    })
    start = robot.pose()
    seen_at, captures, turns, reason = _sweep_once(robot, toy)

    if reason:
        action_text = (
            "The robot did not navigate or aim because the scan stopped early."
        )
    elif _SCAN_STATE["toys"]:
        action_text = "%s %s" % (
            _navigate_to_toy(robot), _check_heading_after_move(toy)
        )
    else:
        action_text = (
            "No toy was found, so the robot did not aim. Call go_to_frontier() "
            "to explore, then scan again with the same target."
        )

    seen_text = ", ".join(str(stop) for stop in seen_at) or "none"
    toys_text = "; ".join(
        "%s at (%.2f, %.2f)" % (item["label"], item["x"], item["y"])
        for item in _SCAN_STATE["toys"]
    ) or "none"
    obstacles_text = "; ".join(
        "%s at (%.2f, %.2f)%s" % (
            item["label"], item["x"], item["y"],
            " approx" if item.get("estimated") else "",
        )
        for item in _SCAN_STATE["obstacles"]
    ) or "none"
    text = (
        "360 degree scan for '%s': %d/%d stereo-pair checks, %d 45-degree "
        "turns. Toy seen at stops %s. Toys recorded: %d (%s). Obstacles noted "
        "from vision: %d (%s). Frontier explorations so far: %d. %s"
        % (toy, captures, SCAN_STOPS, turns, seen_text,
           len(_SCAN_STATE["toys"]), toys_text,
           len(_SCAN_STATE["obstacles"]), obstacles_text,
           _SCAN_STATE["explorations"], action_text)
    )
    if reason:
        text += " Scan stopped early: %s." % reason
    return _report(robot, start, text)


__all__ = [
    "forward",
    "reverse",
    "turn_left",
    "turn_right",
    "scan",
    "go_to_frontier",
    "close_vision",
]

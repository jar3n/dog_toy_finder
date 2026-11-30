"""ROSA's six agent-facing tools for the Dog Toy Finder.

The agent sees ``forward``, ``reverse``, ``turn_left``, ``turn_right``,
``check_for_toy``, and ``find_farthest_frontier``. Every movement is made with
the four motion primitives; ``check_for_toy`` is information only, asking vision
once from the current heading and reporting where the toy is relative to the
robot without turning or driving. ``find_farthest_frontier`` reports the
farthest frontier target from one ``/map`` snapshot without moving, keeps
returning that same target while the map changes until the robot reaches it,
and publishes its world coordinate on ``/frontier_target`` for the map viewer.
Vision interpretation and hidden frontier state stay behind the tools.
Every argument is validated, every move is approved by default, and each move
reports what the fused EKF estimate measured and tells the agent when the IR
safety rule fired. ROS 2 publishing and spinning live in ``robot.py``; this file
is the agent-facing layer.
"""

import math
import os
import time

from langchain_core.tools import tool

from dog_toy_finder_motion.mover import local_change
from dog_toy_finder_motion.transforms import distance_and_bearing, wrap_angle

from . import navigation
from .robot import get_robot
from .vision import get_vision
from .vision_tools import MAX_TARGET_LEN, close_vision, visible_toy

MAX_DISTANCE = 2.0        # m per forward primitive
MAX_TURN_DEGREES = 180.0  # deg per turn primitive
FRONTIER_MIN_DISTANCE = 0.35  # m: do not explore back into the current cell
FRONTIER_REACHED_M = 0.20     # m: choose a new snapshot once this close
LEG_TOLERANCE = 0.05      # m / deg: skip negligible primitive steps
APPROVAL_ENV = "ROSA_REQUIRE_APPROVAL"
REQUIRE_APPROVAL = os.environ.get(APPROVAL_ENV, "1").strip().lower() not in (
    "0",
    "false",
    "no",
    "off",
)

# Hidden behind the tools: the agent never sees or edits this state directly.
_TOOL_STATE = {
    "explorations": 0,  # frontier snapshots selected so far
    "frontier": None,   # fixed world target chosen from one /map snapshot
}


def _number(text):
    """Parse the first token of a value into a finite float, or return None."""
    try:
        value = float(str(text).strip().split()[0])
    except (ValueError, IndexError):
        return None
    return value if math.isfinite(value) else None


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


def _ir_safety_notice(robot) -> str:
    """Report the Pico IR forward veto to the agent when it is active or just fired."""
    try:
        active = robot.mover.obstacle_ahead()
        hit = robot.mover.failsafe_hit()
    except AttributeError:
        return ""
    if not (active or hit):
        return ""
    notice = (
        " IR safety rule triggered: the Pico's forward-facing IR sensor saw an "
        "obstacle, so firmware is vetoing forward commands. Turns and reverse "
        "are not vetoed by firmware; use turn_left, turn_right, or reverse to "
        "escape."
    )
    if hit:
        notice += " The move was aborted early; try another escape primitive."
    return notice


def _report(robot, start, description: str, ir_notice: bool = True) -> str:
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
    return text + (_ir_safety_notice(robot) if ir_notice else "")


# The four motion primitives. Each one validates, asks for approval, and reports
# the measured fused-estimate change.

def _drive_step(robot, word: str, meters) -> str:
    """Validate, approve, and execute one forward/reverse primitive."""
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


def _turn_step(robot, word: str, degrees) -> str:
    """Validate, approve, and execute one turn_left/turn_right primitive."""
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
    robot, error = _ready_or_error()
    if error is not None:
        return error
    return _drive_step(robot, "forward", meters)


@tool
def reverse(meters: str) -> str:
    """Drive straight backward and report the measured motion.

    meters: the distance exactly as the user wrote it, for example '0.5'.
    Reverse passes through the Pico even while its IR forward veto is active.
    """
    robot, error = _ready_or_error()
    if error is not None:
        return error
    return _drive_step(robot, "reverse", meters)


@tool
def turn_left(degrees: str) -> str:
    """Turn left in place and report the measured heading change.

    degrees: the angle exactly as the user wrote it, for example '90'.
    """
    robot, error = _ready_or_error()
    if error is not None:
        return error
    return _turn_step(robot, "left", degrees)


@tool
def turn_right(degrees: str) -> str:
    """Turn right in place and report the measured heading change.

    degrees: the angle exactly as the user wrote it, for example '90'.
    """
    robot, error = _ready_or_error()
    if error is not None:
        return error
    return _turn_step(robot, "right", degrees)


def _default_target() -> str:
    """Use the configured evaluation toy when the agent omits a target."""
    for key in ("TOY_TARGET", "EVAL_TARGET", "VISION_CAPTURE_TARGET"):
        value = os.environ.get(key, "").strip()
        if value:
            return value[:MAX_TARGET_LEN]
    return "dog toy"


def _leg_commands(distance, bearing_rad):
    """Split one world-frame leg into bounded primitive commands."""
    commands = []
    remaining_turn = math.degrees(wrap_angle(bearing_rad))
    while abs(remaining_turn) > LEG_TOLERANCE:
        chunk = max(-MAX_TURN_DEGREES, min(MAX_TURN_DEGREES, remaining_turn))
        commands.append(("left" if chunk > 0 else "right", abs(chunk)))
        remaining_turn -= chunk
    remaining_distance = distance
    while remaining_distance > LEG_TOLERANCE:
        chunk = min(MAX_DISTANCE, remaining_distance)
        commands.append(("forward", chunk))
        remaining_distance -= chunk
    return commands


def _command_text(commands):
    """Render suggested primitive calls in a tool result."""
    parts = []
    for name, amount in commands:
        if name == "forward":
            parts.append("forward('%.2f')" % amount)
        else:
            parts.append("turn_%s('%.1f')" % (name, amount))
    return ", ".join(parts) or "none"


def _grid_version(robot):
    """Return the /map message count when the robot session exposes one."""
    getter = getattr(robot, "grid_version", None)
    if getter is None:
        return None
    try:
        return int(getter())
    except (TypeError, ValueError):
        return None


def _frontier_is_stale(robot, snapshot):
    """True when the saved target is reached or now definitely occupied."""
    pose = robot.pose()
    if pose is None:
        return True
    if math.hypot(pose[0] - snapshot["x"], pose[1] - snapshot["y"]) <= (
            FRONTIER_REACHED_M):
        return True
    grid = robot.grid() if hasattr(robot, "grid") else None
    meta = navigation._meta(grid)
    if meta is None:
        return False
    cell = navigation.world_to_cell(grid, snapshot["x"], snapshot["y"])
    if cell is None:
        return True
    value = navigation._value(grid, cell[0], cell[1], meta)
    return value is not None and value >= navigation.DEFINITE_OCCUPIED


def _show_frontier(robot, snapshot) -> None:
    """Publish the saved target for the map viewer, or clear it with no target."""
    publish = getattr(robot, "publish_frontier", None)
    if publish is None:
        return
    if snapshot is None:
        publish(None, None)
    else:
        publish(snapshot["x"], snapshot["y"])


def _frontier_snapshot(robot):
    """Return the saved frontier, choosing one new /map snapshot when needed."""
    snapshot = _TOOL_STATE["frontier"]
    if snapshot is not None and not _frontier_is_stale(robot, snapshot):
        return snapshot, False

    grid = robot.grid() if hasattr(robot, "grid") else None
    if grid is None:
        return None, False
    target = navigation.farthest_frontier(
        grid, robot.pose(), min_distance=FRONTIER_MIN_DISTANCE
    )
    if target is None:
        return None, False
    snapshot = {
        "x": target["goal"][0],
        "y": target["goal"][1],
        "row": target["row"],
        "col": target["col"],
        "grid_version": _grid_version(robot),
    }
    _TOOL_STATE["frontier"] = snapshot
    _TOOL_STATE["explorations"] += 1
    return snapshot, True


@tool
def find_farthest_frontier() -> str:
    """Report the farthest fixed /map frontier target without moving.

    The first call records the footprint-safe boundary point farthest from the
    robot in the current /map snapshot. Later calls keep returning that same
    world point even if the live map or its farthest frontier changes, so the
    robot continues to the frontier it started toward. A new target is chosen
    only after the robot reaches the saved point or the point becomes definitely
    occupied. The selected world coordinate is published on /frontier_target so
    the map viewer can display it. No motor command is issued: use turn_left,
    turn_right, and forward to reach the frontier, then call
    check_for_toy(target) again.
    """
    robot, error = _ready_or_error()
    if error is not None:
        return error
    pose = robot.pose()
    if pose is None:
        return "The fused estimate is unavailable, so no frontier was chosen."

    snapshot, fresh = _frontier_snapshot(robot)
    if snapshot is None:
        _show_frontier(robot, None)
        if (robot.grid() if hasattr(robot, "grid") else None) is None:
            return (
                "No /map occupancy grid was available, so no frontier could "
                "be found. The robot did not move."
            )
        return (
            "No frontier was available on /map. The robot did not move."
        )
    _show_frontier(robot, snapshot)

    distance, bearing = distance_and_bearing(
        pose, snapshot["x"], snapshot["y"]
    )
    side = "left" if bearing >= 0.0 else "right"
    commands = _leg_commands(distance, bearing)
    if fresh:
        lead = (
            "Farthest frontier at world (%.2f, %.2f), map cell (row %d, "
            "col %d): %.2f m away, %.1f deg %s of the current heading. "
            "Recorded this target from the /map snapshot now; later map "
            "changes will not move it."
            % (snapshot["x"], snapshot["y"], snapshot["row"],
               snapshot["col"], distance, abs(math.degrees(bearing)), side)
        )
    else:
        lead = (
            "Continuing to the saved farthest-frontier snapshot at world "
            "(%.2f, %.2f), map cell (row %d, col %d): %.2f m away, %.1f deg "
            "%s of the current heading. The target stays fixed even if the "
            "live frontier changes."
            % (snapshot["x"], snapshot["y"], snapshot["row"],
               snapshot["col"], distance, abs(math.degrees(bearing)), side)
        )
    return (
        "%s Suggested primitives: %s. The robot did not move; use turn_left, "
        "turn_right, and forward to get there, then check_for_toy(target) "
        "again."
        % (lead, _command_text(commands))
    )


@tool
def check_for_toy(target: str = "") -> str:
    """Check the current view for the named toy without moving the robot.

    This is information only: it asks vision once from the robot's current
    heading and reports whether the toy is visible, with its distance and
    bearing relative to the robot. It does not turn, drive, or aim. Use
    turn_left or turn_right to look in another direction, drive with forward,
    and call check_for_toy(target) again to refresh the relative position.

    target: the specific toy description from the user's prompt, for example
    'green ball'. A comma-separated list is allowed. When omitted, the
    configured evaluation target is used.
    """
    toy = str(target).strip()[:MAX_TARGET_LEN] or _default_target()
    robot, error = _ready_or_error()
    if error is not None:
        return error
    pose = robot.pose()
    result = get_vision().ask(toy)
    if result is None or result.get("error"):
        return (
            "Toy check for '%s' could not complete: vision did not return a "
            "result. The robot did not move." % toy
        )

    found = visible_toy(result, toy)
    if found is None:
        return (
            "Toy check for '%s' from the current heading: no toy visible. The "
            "robot did not move. Turn with turn_left or turn_right and call "
            "check_for_toy('%s') again, or call find_farthest_frontier() to "
            "explore." % (toy, toy)
        )

    distance = found["distance_m"]
    bearing_deg = found["bearing_deg"]
    bearing = math.radians(bearing_deg)
    side = "left" if bearing >= 0.0 else "right"
    commands = _leg_commands(distance, bearing)
    text = (
        "Toy check for '%s' from the current heading: visible. Relative to the "
        "robot, %s is %.2f m away and %.1f deg %s of the current heading. "
        "Suggested primitives to approach: %s. The robot did not move; call "
        "check_for_toy('%s') again after turning or moving to refresh."
        % (toy, found["label"], distance, abs(bearing_deg), side,
           _command_text(commands), toy)
    )
    if pose is not None:
        text += " Fused pose now: %s." % _fmt(pose)
    return text


__all__ = [
    "forward",
    "reverse",
    "turn_left",
    "turn_right",
    "check_for_toy",
    "find_farthest_frontier",
    "close_vision",
]

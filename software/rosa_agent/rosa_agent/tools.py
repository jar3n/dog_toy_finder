"""ROSA's agent-facing tools for the Dog Toy Finder.

The agent sees ``forward``, ``reverse``, ``turn_left``, ``turn_right``,
``check_for_toy``, ``scan``, and ``find_open_space``. Every movement is made
with the four motion primitives; ``check_for_toy`` is information only, asking
vision once from the current heading and reporting where the toy is relative to
the robot without turning or driving. ``find_open_space`` reports a nearby
large, depth-observed, mostly-free area without moving. Vision interpretation
stays behind the tools.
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
from .navigation import depth_observed_free_target, toy_blocked_by_obstacle
from .robot import get_robot
from .vision import get_vision
from .vision_tools import MAX_TARGET_LEN, close_vision, visible_toy

MAX_DISTANCE = 2.0        # m per forward primitive
MAX_TURN_DEGREES = 180.0  # deg per turn primitive
OPEN_SPACE_MIN_DISTANCE = 0.25  # m: avoid suggesting the current cell
OPEN_SPACE_MAX_DISTANCE = 1.5   # m: prefer nearby open space
LEG_TOLERANCE = 0.05      # m / deg: skip negligible primitive steps
APPROVAL_ENV = "ROSA_REQUIRE_APPROVAL"
REQUIRE_APPROVAL = os.environ.get(APPROVAL_ENV, "1").strip().lower() not in (
    "0",
    "false",
    "no",
    "off",
)

# Hidden behind the tools: the agent never sees or edits this state directly.
_TOOL_STATE = {}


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

    distance = _number(meters)
    if distance is not None and distance >= 0.4:
        return "Invalid reverse: max distance is 0.4 meters. The robot did not move."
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

    # Skip toy checks when the forward IR sensor sees a close obstacle.
    ir_obstacle = False
    try:
        ir_obstacle = bool(robot.mover.obstacle_ahead())
    except Exception:
        ir_obstacle = False
    if ir_obstacle:
        known = []
        try:
            known = list(robot.known_toys())
        except Exception:
            known = []
        grid = None
        sources = None
        try:
            grid = robot.grid()
        except Exception:
            grid = None
        try:
            sources = robot.sources()
        except Exception:
            sources = None

        if not known:
            target_suggestion = None
            if grid is not None and pose is not None and sources is not None:
                target_suggestion = depth_observed_free_target(grid, sources, pose)
            if target_suggestion is not None:
                dist = target_suggestion["distance_m"]
                bearing = target_suggestion["bearing_rad"]
                side = "left" if bearing >= 0.0 else "right"
                cmds = _leg_commands(dist, bearing)
                # Prefer turns; only suggest reverse if facing directly into obstacle and no turn helps
                turn_cmds = [c for c in cmds if c[0] in ("turn_left", "turn_right")]
                if not turn_cmds and cmds:
                    turn_cmds = cmds  # fallback
                return (
                    "Toy check for '%s' skipped: forward IR sensor reports an "
                    "obstacle ahead and there is no saved toy location yet. The "
                    "robot did not move. Recommended: turn to face a depth-observed "
                    "mostly-free area at world (%.2f, %.2f), %.2f m away, %.1f deg %s. "
                    "Suggested primitives (prefer turns; reverse only as last resort): %s. "
                    "Call check_for_toy('%s') after moving."
                    % (toy, target_suggestion["goal"][0], target_suggestion["goal"][1],
                       dist, abs(math.degrees(bearing)), side,
                       _command_text(turn_cmds), toy)
                )
            return (
                "Toy check for '%s' skipped: forward IR sensor reports an "
                "obstacle ahead and there is no saved toy location yet. The "
                "robot did not move. Turn with turn_left or turn_right to face "
                "open depth-observed space; use reverse only as a last resort. "
                "Then call check_for_toy('%s') again." % (toy, toy)
            )

        removed = None
        for tx, ty in known:
            if grid is not None and pose is not None and toy_blocked_by_obstacle(grid, pose, (tx, ty)):
                try:
                    robot.remove_impossible_toy(tx, ty)
                except Exception:
                    pass
                removed = (tx, ty)
                break
        if removed is not None:
            return (
                "Toy check for '%s' skipped: forward IR sensor reports an "
                "obstacle ahead and the last known toy location (%.2f, %.2f) "
                "appears behind an obstacle on the map, so that saved location "
                "was removed as impossible. The robot did not move. Turn with "
                "turn_left or turn_right to face open depth-observed space; use "
                "reverse only as a last resort. Then call check_for_toy('%s') "
                "again." % (toy, removed[0], removed[1], toy)
            )
        return (
            "Toy check for '%s' skipped: forward IR sensor reports an obstacle "
            "ahead. The robot did not move. Turn with turn_left or turn_right "
            "to look around the obstacle; use reverse only as a last resort. "
            "Then call check_for_toy('%s') again." % (toy, toy)
        )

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
            "check_for_toy('%s') again, call scan('%s'), or call "
            "find_open_space() to move to a large depth-observed open area."
            % (toy, toy, toy)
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


@tool
def find_open_space() -> str:
    """Report a nearby large, depth-observed, mostly-free area without moving.

    Uses the current /map and /map_sources to pick a nearby location that has
    depth/vision free-space evidence and low occupancy. It does not move the
    robot; it only reports the target's relative bearing/distance and suggested
    turn/forward primitives. Prefer this when the robot needs somewhere open to
    look around, instead of driving toward unknown frontiers.
    """
    robot, error = _ready_or_error()
    if error is not None:
        return error
    pose = robot.pose()
    if pose is None:
        return "The fused estimate is unavailable, so no open space was chosen."
    grid = None
    sources = None
    try:
        grid = robot.grid()
    except Exception:
        grid = None
    try:
        sources = robot.sources()
    except Exception:
        sources = None
    if grid is None or sources is None:
        return (
            "No /map or /map_sources data is available, so no depth-observed "
            "open space could be found. The robot did not move."
        )

    target = depth_observed_free_target(
        grid, sources, pose,
        min_distance=OPEN_SPACE_MIN_DISTANCE,
        max_distance=OPEN_SPACE_MAX_DISTANCE,
    )
    if target is None:
        return (
            "No nearby depth-observed, mostly-free open space was found. The "
            "robot did not move. Try turning in place and scanning again."
        )

    dist = target["distance_m"]
    bearing = target["bearing_rad"]
    side = "left" if bearing >= 0.0 else "right"
    commands = _leg_commands(dist, bearing)
    turn_cmds = [c for c in commands if c[0] in ("turn_left", "turn_right")]
    if not turn_cmds and commands:
        turn_cmds = commands
    return (
        "Depth-observed open space at world (%.2f, %.2f), map cell (row %d, "
        "col %d): %.2f m away, %.1f deg %s of the current heading. "
        "Suggested primitives (prefer turns; reverse only as last resort): %s. "
        "The robot did not move; use turn_left/turn_right and forward to get "
        "there, then call scan(target) or check_for_toy(target)."
        % (target["goal"][0], target["goal"][1], target["row"], target["col"],
           dist, abs(math.degrees(bearing)), side, _command_text(turn_cmds))
    )


@tool
def scan(target: str = "") -> str:
    """Spin in place and check for the toy at several headings.

    This tool performs a 360-degree scan by turning in place in 45-degree
    steps and calling check_for_toy at each heading. It stops early if the
    toy is found. It does not drive forward or reverse except the in-place
    turns. Use it when the toy may be nearby but not in the current view.

    target: toy description, e.g. 'green ball'. When omitted, uses configured
    default target.
    """
    toy = str(target).strip()[:MAX_TARGET_LEN] or _default_target()
    robot, error = _ready_or_error()
    if error is not None:
        return error

    step_deg = 45.0
    steps = 8
    sightings = []
    for i in range(steps):
        # Check current heading first.
        out = check_for_toy(toy)
        if "visible. Relative to the robot" in out and "skipped" not in out.lower():
            return (
                "Scan found target during 360-degree check. %s" % out
            )
        # Don't spin further after last check; we already checked all headings.
        if i == steps - 1:
            break
        turn_out = turn_right(str(int(step_deg)))
        if "Invalid turn_right" in turn_out or "declined" in turn_out.lower() or "did not move" in turn_out:
            return (
                "Scan stopped after %d heading(s): %s" % (i + 1, turn_out)
            )
    return (
        "Scan complete: checked %d headings over 360 degrees for '%s' but did "
        "not see it. The robot did not drive forward/reverse during scan. "
        "Call find_open_space() to move to a nearby large depth-observed "
        "mostly-free area, then scan/check again." % (steps, toy)
    )


__all__ = [
    "forward",
    "reverse",
    "turn_left",
    "turn_right",
    "check_for_toy",
    "scan",
    "find_open_space",
    "close_vision",
]

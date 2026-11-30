"""ROSA's seven agent-facing tools for the Dog Toy Finder.

The agent sees ``forward``, ``reverse``, ``turn_left``, ``turn_right``,
``scan``, ``find_nearest_frontier``, and ``drive_to_toy``. Every movement is
made with the four motion primitives; ``scan`` is the only tool that moves on
its own, as an eight-stop sweep. A scan records both the toy position and any
vision obstacle position, but does not drive or aim. ``find_nearest_frontier``
reports the nearest footprint-safe known/unknown boundary on /map without
moving. ``drive_to_toy`` follows a footprint-safe route by calling the same
primitive implementations as ``forward``/``turn_left``/etc.; arrival is decided
from a fresh IR/depth/agreement provenance cell in the mapper's /map_sources
layer, aligned with /map geometry. /map carries occupancy probabilities, not
source labels; its 75/85 values are traversable risks, not arrival evidence. Fresh
stereo-pair capture, vision interpretation, planning, and hidden toy/obstacle
state stay behind the tools.
Every argument is validated, every move is approved by default, and each
result reports what the fused EKF estimate measured and tells the agent when
the IR safety rule fired. ROS 2 publishing and spinning live in ``robot.py``;
this file is the agent-facing layer.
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

MAX_DISTANCE = 2.0        # m per forward primitive
MAX_TURN_DEGREES = 180.0  # deg per turn primitive
SCAN_STEP_DEGREES = 45.0  # one stereo-pair stop per 45 degrees
SCAN_STOPS = 8            # 8 x 45 degrees = a full 360-degree sweep
TOY_MERGE_RADIUS = 0.25   # m: same toy when two stops place it this close
FRONTIER_MIN_DISTANCE = 0.35  # m: do not explore back into the current cell
TOY_STOP_DISTANCE = 0.45      # m: approach close enough for map-based arrival
LEG_TOLERANCE = 0.05      # m / deg: skip negligible primitive steps

# /map_sources provenance labels written by the occupancy mapper from real
# sensor observations (map_storage.py). Values 75/85/100 are depth, sensor
# agreement, and IR evidence. Toy markers (60), vision obstacles (70), and
# vision-free (65) are memory or mere risk, not arrival evidence. /map now holds
# full occupancy probabilities, so 75/85 there are traversable risks.
SENSOR_SOURCE_VALUES = frozenset((75, 85, 100))
SENSOR_MAP_VALUES = SENSOR_SOURCE_VALUES  # backwards-compatible alias
ARRIVAL_MAP_RADIUS = 0.60    # m: sensor cell must be near both robot and toy
MAP_ARRIVAL_TIMEOUT = 2.0    # s: wait for the mapper's periodic /map publish
MAP_POLL_INTERVAL = 0.20     # s: poll cadence while waiting for a new grid
APPROVAL_ENV = "ROSA_REQUIRE_APPROVAL"
REQUIRE_APPROVAL = os.environ.get(APPROVAL_ENV, "1").strip().lower() not in (
    "0",
    "false",
    "no",
    "off",
)

# Hidden behind scan()/find_nearest_frontier()/drive_to_toy(): the agent never
# sees or edits this state directly.
_SCAN_STATE = {
    "target": "",
    "toys": [],
    "obstacles": [],
    "stop_count": 0,
    "explorations": 0,  # frontier queries made so far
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


# The four motion primitives. High-level tools call these same functions with
# approved=True so every movement still goes through a primitive implementation.

def _drive_step(robot, word: str, meters, approved: bool = False) -> str:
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
    if not approved and not _approved("Drive %s %.2f m" % (word, distance)):
        return "The human declined. The robot did not move."

    start = robot.pose()
    robot.mover.straight(distance if word == "forward" else -distance)
    return _report(robot, start, "Drove %s %.2f m" % (word, distance))


def _turn_step(robot, word: str, degrees, approved: bool = False) -> str:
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
    if not approved and not _approved("Turn %s %.1f deg" % (word, abs(angle))):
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
                reason = "the IR sensor saw an obstacle, so the sweep did not turn"
                break
            robot.mover.turn(math.radians(SCAN_STEP_DEGREES))
            turns += 1
    finally:
        robot.mover.stop()
    return seen_at, captures, turns, reason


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


def _planning_grid(robot):
    """Overlay hidden vision obstacles on the latest /map grid."""
    grid = robot.grid() if hasattr(robot, "grid") else None
    if grid is None:
        return None
    return navigation.overlay_obstacles(grid, _SCAN_STATE["obstacles"])


def _grid_version(robot):
    """Return the /map message count when the robot session exposes one."""
    getter = getattr(robot, "grid_version", None)
    if getter is None:
        return None
    try:
        return int(getter())
    except (TypeError, ValueError):
        return None


def _sensor_map_arrival(robot, target, since_version=None):
    """Find a fresh IR/depth/agreement source cell beside robot and toy.

    Provenance comes from /map_sources: 100 is IR, 75 is stereo depth, and 85 is
    sensor agreement. /map supplies the grid geometry and occupancy
    probabilities; its values are never treated as source labels. Vision-only
    toy markers (60), vision obstacles (70), and vision-free (65) are excluded
    because they are memory or mere risk, not fresh arrival evidence.
    """
    grid = robot.grid() if hasattr(robot, "grid") else None
    sources = robot.sources() if hasattr(robot, "sources") else None
    pose = robot.pose()
    if grid is None or sources is None or pose is None:
        return None
    if since_version is not None:
        version = _grid_version(robot)
        if version is not None and version <= since_version:
            return None
    meta = navigation._meta(grid)
    if meta is None:
        return None
    width, height = int(meta["width"]), int(meta["height"])
    source_data = getattr(sources, "data", None)
    if source_data is None or len(source_data) < width * height:
        return None
    centre_cell = navigation.world_to_cell(grid, pose[0], pose[1])
    if centre_cell is None:
        return None

    span = max(1, int(math.ceil(ARRIVAL_MAP_RADIUS / meta["resolution"])))
    for row in range(max(0, centre_cell[0] - span),
                     min(height, centre_cell[0] + span + 1)):
        for col in range(max(0, centre_cell[1] - span),
                         min(width, centre_cell[1] + span + 1)):
            index = row * width + col
            value = int(source_data[index])
            if value not in SENSOR_SOURCE_VALUES:
                continue
            cell_xy = navigation.cell_center(grid, row, col)
            if cell_xy is None:
                continue
            robot_distance = math.hypot(cell_xy[0] - pose[0],
                                        cell_xy[1] - pose[1])
            if robot_distance > ARRIVAL_MAP_RADIUS:
                continue
            toy_distance = math.hypot(cell_xy[0] - target["x"],
                                      cell_xy[1] - target["y"])
            if toy_distance > ARRIVAL_MAP_RADIUS:
                continue
            return {
                "value": value,
                "robot_distance_m": robot_distance,
                "toy_distance_m": toy_distance,
                "row": row,
                "col": col,
            }
    return None


def _wait_for_map_arrival(robot, target, since_version):
    """Poll briefly for a new /map_sources cell beside robot and toy."""
    version = _grid_version(robot)
    if version is None:
        # Fakes without a message counter have no publish delay to wait out.
        return _sensor_map_arrival(robot, target)
    deadline = time.monotonic() + MAP_ARRIVAL_TIMEOUT
    while True:
        evidence = _sensor_map_arrival(robot, target, since_version)
        if evidence is not None:
            return evidence
        if time.monotonic() >= deadline:
            return None
        time.sleep(MAP_POLL_INTERVAL)


def _arrival_text(evidence) -> str:
    """Describe the /map_sources provenance cell that confirmed arrival.

    ``evidence['value']`` is the source label (75 depth, 85 agreement, 100 IR)
    at the /map-aligned row and column, not an occupancy probability.
    """
    sources = {75: "stereo depth", 85: "sensor agreement", 100: "IR"}
    source = sources.get(evidence["value"], "sensor")
    return (
        "fresh /map_sources %s cell (source value %d at row %d, col %d), "
        "%.2f m from the robot and %.2f m from the recorded toy"
        % (source, evidence["value"], evidence["row"], evidence["col"],
           evidence["robot_distance_m"], evidence["toy_distance_m"])
    )


@tool
def find_nearest_frontier() -> str:
    """Report the nearest reachable /map frontier without moving the robot.

    The nearest footprint-safe boundary between known/traversable space (0..99)
    and unknown space is reported with its bearing and a suggested sequence of
    motion primitives.
    No motor command is issued: use turn_left, turn_right, and forward to reach
    the frontier, then call scan(target) again with the same target.
    """
    robot, error = _ready_or_error()
    if error is not None:
        return error
    planning_grid = _planning_grid(robot)
    if planning_grid is None:
        return (
            "No /map occupancy grid was available, so no frontier could be "
            "found. The robot did not move."
        )
    plan = navigation.plan_to_frontier(
        planning_grid, robot.pose(), min_distance=FRONTIER_MIN_DISTANCE
    )
    if plan is None:
        return (
            "No reachable frontier was available on /map. The robot did not "
            "move."
        )
    _SCAN_STATE["explorations"] += 1

    x, y = plan["goal"]
    distance, bearing = distance_and_bearing(robot.pose(), x, y)
    side = "left" if bearing >= 0.0 else "right"
    cursor = robot.pose()
    commands = []
    for point_x, point_y in plan["points"]:
        leg_distance, leg_bearing = distance_and_bearing(
            cursor, point_x, point_y
        )
        commands.extend(_leg_commands(leg_distance, leg_bearing))
        cursor = (
            point_x, point_y, wrap_angle(cursor[2] + leg_bearing)
        )
    return (
        "Nearest frontier at (%.2f, %.2f): %.2f m away, %.1f deg %s of the "
        "current heading. %d footprint-safe waypoint(s) from %s. Suggested "
        "primitives: %s. The robot did not move; use turn_left, turn_right, "
        "and forward to get there, then scan(target) again."
        % (x, y, distance, abs(math.degrees(bearing)), side,
           len(plan["points"]), _fmt(robot.pose()), _command_text(commands))
    )


def _execute_route(robot, points, target, since_version):
    """Drive waypoints with primitives; return map evidence of arrival."""
    steps = []
    evidence = None
    for point_x, point_y in points:
        distance, bearing = distance_and_bearing(
            robot.pose(), point_x, point_y
        )
        for name, amount in _leg_commands(distance, bearing):
            if name == "forward":
                text = _drive_step(
                    robot, "forward", "%.3f" % amount, approved=True
                )
            else:
                text = _turn_step(
                    robot, name, "%.2f" % amount, approved=True
                )
            steps.append(text)
            if name == "forward":
                evidence = _wait_for_map_arrival(robot, target, since_version)
                if evidence is not None:
                    break
        if evidence is not None:
            break
    robot.mover.stop()
    return evidence, steps


@tool
def drive_to_toy() -> str:
    """Drive toward the toy from the last scan using the motion primitives.

    A footprint-safe route is planned from the recorded toy position, then
    executed with the same forward and turn primitives the agent calls
    directly. Arrival is confirmed from the occupancy mapper's /map_sources
    provenance layer: a fresh IR (100), stereo-depth (75), or sensor-agreement
    (85) source cell aligned with /map must appear beside both the robot and the
    recorded toy. /map itself holds occupancy probabilities, so its 75/85 cells
    are traversable risks, not arrival evidence. The Pico's IR forward veto
    still protects the motors, but it is no longer the arrival signal.
    """
    robot, error = _ready_or_error()
    if error is not None:
        return error
    closest = _closest_toy(robot)
    if closest is None:
        return "No toy was recorded by scan(target); the robot did not move."
    _distance, _bearing, target = closest

    existing = _sensor_map_arrival(robot, target)
    if existing is not None:
        return (
            "The map already shows %s, so arrival at %s is confirmed. The "
            "robot did not move." % (_arrival_text(existing), target["label"])
        )
    if robot.mover.obstacle_ahead():
        return (
            "The IR safety rule is active, but /map has no IR/depth cell beside "
            "both the robot and %s, so arrival is not confirmed. The robot did "
            "not move; use turn_left, turn_right, or reverse to escape before "
            "approaching the toy." % target["label"]
        )
    if not _approved(
        "Drive toward %s using forward and turn primitives" % target["label"]
    ):
        return "The human declined. The robot did not move."

    planning_grid = _planning_grid(robot)
    if planning_grid is None:
        return (
            "No /map occupancy grid was available, so the robot did not drive "
            "toward %s." % target["label"]
        )
    plan = navigation.plan_near_goal(
        planning_grid, robot.pose(), target["x"], target["y"],
        stop_distance=TOY_STOP_DISTANCE,
    )
    if plan is None:
        return (
            "No footprint-safe route to %s was available on /map, so the "
            "robot did not move." % target["label"]
        )
    if not plan["points"]:
        return (
            "Already within %.2f m of %s, so no primitive move was needed. "
            "/map has no IR/depth cell beside both the robot and the toy, so "
            "arrival is not confirmed. Call forward('0.1') until one appears"
            % (TOY_STOP_DISTANCE, target["label"])
        )

    start = robot.pose()
    since_version = _grid_version(robot)
    evidence, steps = _execute_route(
        robot, plan["points"], target, since_version
    )
    if evidence is not None:
        summary = (
            "Drove toward %s with %d primitive move(s). Arrival at the toy is "
            "confirmed by %s"
            % (target["label"], len(steps), _arrival_text(evidence))
        )
    else:
        summary = (
            "Drove toward %s with %d primitive move(s) to the planned approach "
            "point; /map showed no fresh IR/depth cell beside both the robot "
            "and the toy, so arrival is not confirmed. Call forward('0.1') "
            "until one appears" % (target["label"], len(steps))
        )
    return _report(robot, start, summary, ir_notice=evidence is None)


@tool
def scan(target: str = "") -> str:
    """Search for the named toy and report where it is; do not approach it.

    The robot spins 360 degrees in eight 45-degree stops and takes a fresh
    stereo pair at every stop. Each capture records where the named toy is and
    where vision reports obstacles might be; both stay internal to the tool.
    The obstacles feed footprint-aware routes later. Call drive_to_toy() to
    approach a found toy with the motion primitives, or find_nearest_frontier()
    when no toy is found, then scan() again from the new pose.

    target: the specific toy description from the user's prompt, for example
    'green ball'. A comma-separated list is allowed. When omitted, the
    configured evaluation target is used.
    """
    toy = str(target).strip()[:MAX_TARGET_LEN] or _default_target()
    robot, error = _ready_or_error()
    if error is not None:
        return error
    if not _approved(
        "Spin 360 degrees with %d stereo-pair checks for '%s'"
        % (SCAN_STOPS, toy)
    ):
        return "The human declined. The robot did not move."

    _SCAN_STATE.update({
        "target": toy, "toys": [], "obstacles": [], "stop_count": 0,
    })
    start = robot.pose()
    seen_at, captures, turns, reason = _sweep_once(robot, toy)

    if reason:
        action_text = "Search only: the scan stopped early, so no approach was suggested."
    elif _SCAN_STATE["toys"]:
        closest = _closest_toy(robot)
        if closest is None:
            action_text = "The fused estimate stopped updating; no approach was planned."
        else:
            _distance, _bearing, found = closest
            action_text = (
                "Closest %s is at (%.2f, %.2f), %.2f m away. Call drive_to_toy() "
                "to approach it with the motion primitives."
                % (found["label"], found["x"], found["y"], _distance)
            )
    else:
        action_text = (
            "No toy was found, so the robot did not move. Call "
            "find_nearest_frontier() to explore, then scan again with the "
            "same target."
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
        "from vision: %d (%s). Frontier queries so far: %d. %s"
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
    "find_nearest_frontier",
    "drive_to_toy",
    "close_vision",
]

"""Internal vision-result helpers used by ROSA's check_for_toy tool.

The agent no longer calls vision tools directly. ``check_for_toy()`` asks the
vision node for one fresh stereo pair from the current heading and uses these
helpers to interpret the result. Toy and obstacle positions are kept relative to
the robot; obstacles also feed the movement logic. Neither is exposed as a
separate ROSA tool.
"""

import math

MAX_TARGET_LEN = 80
NO_OBSTACLE_LABELS = ("", "none", "nothing", "no", "n/a", "clear", "path clear")
# The live vision answer reports what blocks the centre of the path but does not
# give that object's own range. The mapper makes the same assumption: place the
# obstacle about this far ahead of the camera at the moment of the capture.
ASSUMED_OBSTACLE_RANGE_M = 0.8


def _entries(result):
    """Return the single-model entries from a /vision/result envelope."""
    if not isinstance(result, dict):
        return []
    entries = result.get("results")
    if isinstance(entries, list):
        return [entry for entry in entries if isinstance(entry, dict)]
    if "target_visible" in result:
        return [result]
    return []


def _distance(entry):
    """Return a positive finite distance in metres, or None."""
    try:
        value = float(entry.get("distance_m") or 0.0)
    except (TypeError, ValueError):
        return None
    return value if math.isfinite(value) and value > 0.0 else None


def _bearing(entry):
    """Return a finite lateral bearing in degrees, clamped to +/-90."""
    for key in ("lateral_bearing_deg", "bearing_deg", "lateral_bearing"):
        try:
            value = float(entry.get(key))
        except (TypeError, ValueError):
            continue
        if math.isfinite(value):
            return max(-90.0, min(90.0, value))
    return 0.0


def visible_toy(result, target):
    """Return the first visible toy estimate in a vision result, or None.

    The result may contain one answer or several model answers. A toy counts
    as found only when one answer says the target is visible and includes a
    positive distance. Bearing is numeric and positive means robot-left.
    """
    for entry in _entries(result):
        if not entry.get("target_visible"):
            continue
        distance = _distance(entry)
        if distance is None:
            continue
        label = str(entry.get("target") or result.get("target") or target)
        return {
            "label": label.strip() or str(target),
            "distance_m": distance,
            "bearing_deg": _bearing(entry),
        }
    return None


def _first_number(entry, keys, default):
    """Return the first finite numeric value among ``keys``, else ``default``."""
    for key in keys:
        try:
            value = float(entry.get(key))
        except (TypeError, ValueError):
            continue
        if math.isfinite(value):
            return value
    return default


def visible_obstacles(result):
    """Return obstacle estimates from one vision result.

    ``obstacle_ahead`` names something blocking the centre of the path. When the
    answer includes a separate obstacle range/bearing those are used; otherwise
    the obstacle is placed a conservative distance straight ahead at capture
    time. The target's own distance and bearing are deliberately not reused.
    Results with several model answers are all inspected, and duplicate
    obstacles are kept for the caller to merge. Bearings follow the toy
    convention: positive means robot-left.
    """
    obstacles = []
    for entry in _entries(result):
        label = str(entry.get("obstacle_ahead") or "").strip()
        if label.lower() in NO_OBSTACLE_LABELS:
            continue
        distance = _first_number(
            entry, ("obstacle_distance_m", "obstacle_distance"), None
        )
        estimated = distance is None or distance <= 0.0
        if estimated:
            distance = ASSUMED_OBSTACLE_RANGE_M
        bearing = _first_number(
            entry,
            ("obstacle_lateral_bearing_deg", "obstacle_bearing_deg",
             "obstacle_bearing"),
            0.0,
        )
        obstacles.append({
            "label": label,
            "distance_m": distance,
            "bearing_deg": bearing,
            "estimated": estimated,
        })
    return obstacles


def close_vision():
    """Release the process-wide /vision/ask session when the CLI exits."""
    from .vision import close_vision as _close
    _close()

"""Pure helpers for carrying a compact depth map from vision to mapping.

The ROS vision node downsampled a rectified disparity image; the mapper decodes
it and projects the samples into the occupancy grid. Keeping the encode/decode
and ray geometry here means both sides can be tested without rclpy, cameras, or
models.

The wire payload is JSON-safe: base64 little-endian float32 depths and a
base64 byte mask marking pixels that were actually observed. ``NaN`` depths mean
"observed but no usable depth"; the mask lets the mapper clear stale depth
cells in that field of view instead of leaving old observations behind.
"""

import base64
import math
import struct

FORMAT = "depth_map_v1"


def stamp_seconds(stamp):
    """Return a ROS-style ``{sec, nanosec}`` stamp as float seconds."""
    if isinstance(stamp, bool):
        return None
    if isinstance(stamp, (int, float)):
        value = float(stamp)
        return value if math.isfinite(value) else None
    if not isinstance(stamp, dict):
        return None
    try:
        seconds = float(stamp.get("sec", stamp.get("seconds", 0.0)))
        nanos = float(stamp.get("nanosec",
                                stamp.get("nanosecond",
                                          stamp.get("nanoseconds", 0.0))))
    except (TypeError, ValueError):
        return None
    value = seconds + nanos * 1e-9
    return value if math.isfinite(value) else None


def encode(width, height, depth, observed, fx, fy, cx, cy, baseline_m,
           image_width=None, image_height=None, min_depth_m=0.0,
           max_depth_m=0.0, stamp=None):
    """Return a compact JSON-safe depth-map payload.

    ``depth`` and ``observed`` are row-major with ``width * height`` entries.
    A ``None`` or non-finite depth is encoded as NaN but keeps its observed bit.
    """
    width = int(width)
    height = int(height)
    count = width * height
    if width <= 0 or height <= 0 or len(depth) != count or len(observed) != count:
        raise ValueError("depth map dimensions do not match sample arrays")

    values = []
    mask = bytearray()
    for value, seen in zip(depth, observed):
        try:
            number = float(value)
        except (TypeError, ValueError):
            number = float("nan")
        values.append(number if math.isfinite(number) else float("nan"))
        mask.append(1 if seen else 0)

    raw = struct.pack("<%df" % count, *values) if count else b""
    return {
        "format": FORMAT,
        "width": width,
        "height": height,
        "image_width": int(image_width or width),
        "image_height": int(image_height or height),
        "depth_f32_b64": base64.b64encode(raw).decode("ascii"),
        "observed_b64": base64.b64encode(bytes(mask)).decode("ascii"),
        "fx": float(fx),
        "fy": float(fy),
        "cx": float(cx),
        "cy": float(cy),
        "baseline_m": float(baseline_m),
        "min_depth_m": float(min_depth_m),
        "max_depth_m": float(max_depth_m),
        "stamp": dict(stamp) if isinstance(stamp, dict) else {},
    }


def decode(payload):
    """Decode a payload from :func:`encode`, or return ``None`` when invalid."""
    if not isinstance(payload, dict) or payload.get("format") != FORMAT:
        return None
    try:
        width = int(payload["width"])
        height = int(payload["height"])
        count = width * height
        if width <= 0 or height <= 0 or count > 200000:
            return None
        raw = base64.b64decode(payload["depth_f32_b64"], validate=True)
        mask = base64.b64decode(payload["observed_b64"], validate=True)
        if len(raw) != count * 4 or len(mask) != count:
            return None
        values = struct.unpack("<%df" % count, raw) if count else ()
        fx = float(payload["fx"])
        fy = float(payload["fy"])
        cx = float(payload["cx"])
        cy = float(payload["cy"])
    except (KeyError, TypeError, ValueError, base64.binascii.Error):
        return None
    if fx <= 0.0 or fy <= 0.0:
        return None

    depths = []
    observed = []
    for value, seen in zip(values, mask):
        valid = bool(seen)
        observed.append(valid)
        depths.append(float(value) if valid and math.isfinite(value) and value > 0
                      else None)

    def number(key, default=0.0):
        try:
            value = float(payload.get(key, default))
        except (TypeError, ValueError):
            return float(default)
        return value if math.isfinite(value) else float(default)

    return {
        "width": width,
        "height": height,
        "image_width": number("image_width", width),
        "image_height": number("image_height", height),
        "depth": depths,
        "observed": observed,
        "fx": fx,
        "fy": fy,
        "cx": cx,
        "cy": cy,
        "baseline_m": number("baseline_m"),
        "min_depth_m": number("min_depth_m"),
        "max_depth_m": number("max_depth_m"),
        "stamp": payload.get("stamp") if isinstance(payload.get("stamp"), dict) else {},
        "stamp_seconds": stamp_seconds(payload.get("stamp")),
    }


def ground_ray(u, v, fx, cx):
    """Return unit ``(ahead, left)`` components for one camera pixel."""
    if fx <= 0.0:
        return None
    lateral = (float(cx) - float(u)) / float(fx)  # image +x is robot-right
    norm = math.hypot(1.0, lateral)
    if not math.isfinite(norm) or norm <= 0.0:
        return None
    return (1.0 / norm, lateral / norm)


def point_at_range(pose, direction, range_m):
    """Return the odom-frame point at ``range_m`` along a ground-plane ray."""
    ahead_unit, left_unit = direction
    distance = float(range_m)
    ahead = distance * ahead_unit
    left = distance * left_unit
    yaw = float(pose[2])
    return (
        float(pose[0]) + ahead * math.cos(yaw) - left * math.sin(yaw),
        float(pose[1]) + ahead * math.sin(yaw) + left * math.cos(yaw),
    )


def world_point(pose, u, v, depth_m, fx, cx):
    """Project one pixel depth into the odom frame at ``pose``."""
    direction = ground_ray(u, v, fx, cx)
    if direction is None:
        return None
    lateral = (float(cx) - float(u)) * float(depth_m) / float(fx)
    return point_at_range(pose, direction, math.hypot(float(depth_m), lateral))

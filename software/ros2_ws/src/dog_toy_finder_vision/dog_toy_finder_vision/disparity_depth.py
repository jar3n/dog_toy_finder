"""Turn a rectified disparity image into the compact depth map mapping uses.

This helper is pure Python so it can be tested without rclpy. The vision node
feeds it the ``stereo_msgs/DisparityImage`` produced from the same rectified
stereo pair it processes for ``/vision/ask``; the resulting JSON payload travels
on ``/vision/result``. Block medians keep single-pixel disparity noise out of
the map, and the observed mask keeps track of pixels with no reliable depth so
the mapper can clear stale cells in an overlapping field of view.
"""

import math
import struct

try:
    from dog_toy_finder_data import depth_map
except ImportError:  # host tests that only put the inner data package on sys.path
    import depth_map

from . import vision_config

FLOAT_ENCODINGS = ("32fc1", "32f", "mono32f", "float32")


def _stamp_dict(header):
    stamp = getattr(header, "stamp", None)
    if stamp is None:
        return {}
    return {
        "sec": int(getattr(stamp, "sec", 0)),
        "nanosec": int(getattr(stamp, "nanosec", 0)),
    }


def _median(values):
    ordered = sorted(values)
    size = len(ordered)
    if size % 2:
        return ordered[size // 2]
    return 0.5 * (ordered[size // 2 - 1] + ordered[size // 2])


def _image_access(message):
    image = getattr(message, "image", None)
    if image is None:
        raise ValueError("disparity message has no image")
    encoding = str(getattr(image, "encoding", "")).strip().lower()
    if encoding not in FLOAT_ENCODINGS:
        raise ValueError("unsupported disparity encoding %r" % encoding)
    width = int(image.width)
    height = int(image.height)
    step = max(int(image.step), width * 4)
    data = bytes(image.data)
    if width <= 0 or height <= 0 or len(data) < step * height:
        raise ValueError("disparity image is empty or truncated")
    return image, width, height, step, data


def _valid_window(message, width, height):
    window = getattr(message, "valid_window", None)
    if window is None:
        return (0, 0, width, height)
    x = max(0, int(getattr(window, "x_offset", 0)))
    y = max(0, int(getattr(window, "y_offset", 0)))
    w = int(getattr(window, "width", 0))
    h = int(getattr(window, "height", 0))
    if w <= 0 or h <= 0:
        return (0, 0, width, height)
    return (x, y, min(width, x + w), min(height, y + h))


def encode_disparity(message, config, stride=8, block=4, max_depth_m=None):
    """Return a depth-map payload for one ``DisparityImage``-like message."""
    image, width, height, step, data = _image_access(message)
    stride = max(1, int(stride))
    block = max(1, int(block))
    coarse_w = max(1, int(math.ceil(float(width) / stride)))
    coarse_h = max(1, int(math.ceil(float(height) / stride)))

    fx = float(getattr(message, "f", 0.0))
    intrinsics = vision_config.eye_intrinsics(config, "left", width, height)
    if not math.isfinite(fx) or fx <= 0.0:
        fx = float(intrinsics["fx"])
    fy = float(intrinsics["fy"])
    cx = float(intrinsics["cx"])
    cy = float(intrinsics["cy"])
    baseline = float(getattr(message, "t", 0.0))
    if not math.isfinite(baseline) or baseline <= 0.0:
        baseline = float(vision_config.get(
            config, "camera", "baseline_m", default=0.08))
    offset = vision_config.stereo_disparity_offset_px(config)
    min_disp = float(getattr(message, "min_disparity", 0.0))
    max_disp = float(getattr(message, "max_disparity", 0.0))
    if not math.isfinite(max_disp) or max_disp <= 0.0:
        max_disp = float(vision_config.get(
            config, "stereo-net", "max_disparity", default=192))
    depth_min = float(vision_config.get(
        config, "camera", "depth_min_m", default=0.0))
    depth_max = float(vision_config.get(
        config, "camera", "depth_max_m", default=0.0))
    if max_depth_m is not None:
        depth_max = float(max_depth_m)
    if not math.isfinite(depth_max) or depth_max <= 0.0:
        depth_max = 5.0

    wx0, wy0, wx1, wy1 = _valid_window(message, width, height)
    half = max(1, block // 2)
    depths = []
    observed_flags = []

    for coarse_row in range(coarse_h):
        center_v = int((coarse_row + 0.5) * height / coarse_h)
        for coarse_col in range(coarse_w):
            center_u = int((coarse_col + 0.5) * width / coarse_w)
            u0 = max(0, center_u - half)
            u1 = min(width, center_u + half + 1)
            v0 = max(0, center_v - half)
            v1 = min(height, center_v + half + 1)

            seen = False
            corrected = []
            for row in range(v0, v1):
                if row < wy0 or row >= wy1:
                    continue
                base = row * step
                for col in range(u0, u1):
                    if col < wx0 or col >= wx1:
                        continue
                    seen = True
                    raw = struct.unpack_from("<f", data, base + col * 4)[0]
                    if not math.isfinite(raw) or raw <= min_disp or raw > max_disp:
                        continue
                    value = raw - offset
                    if value > 0.0:
                        corrected.append(value)

            depth = None
            if corrected:
                disparity = _median(corrected)
                candidate = fx * baseline / disparity
                if math.isfinite(candidate) and candidate > 0.0:
                    if candidate >= depth_min and candidate <= depth_max:
                        depth = candidate
            depths.append(depth)
            observed_flags.append(seen)

    return depth_map.encode(
        coarse_w, coarse_h, depths, observed_flags, fx, fy, cx, cy, baseline,
        image_width=width, image_height=height,
        min_depth_m=depth_min, max_depth_m=depth_max,
        stamp=_stamp_dict(getattr(message, "header", None)),
    )

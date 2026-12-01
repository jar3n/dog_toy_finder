"""Tests for downsampling rectified disparity into a compact depth map."""

import math
import os
import struct
import sys
import unittest

SRC_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
DATA_PKG = os.path.abspath(os.path.join(
    SRC_ROOT, "..", "dog_toy_finder_data", "dog_toy_finder_data"))
for path in (DATA_PKG, SRC_ROOT):
    if path not in sys.path:
        sys.path.insert(0, path)

import depth_map  # noqa: E402
from dog_toy_finder_vision import disparity_depth  # noqa: E402

CONFIG = {
    "camera": {
        "left": {"fx": 250.0, "fy": 250.0, "cx": 160.0, "cy": 120.0},
        "right": {"fx": 250.0, "fy": 250.0, "cx": 160.0, "cy": 120.0},
        "baseline_m": 0.08,
        "depth_min_m": 0.1,
        "depth_max_m": 5.0,
    },
    "stereo-net": {"max_disparity": 192},
}


class _Image:
    def __init__(self, width, height, values):
        self.width = width
        self.height = height
        self.encoding = "32FC1"
        self.step = width * 4
        self.data = struct.pack("<%df" % (width * height), *values)


class _Window:
    def __init__(self, x_offset, y_offset, width, height):
        self.x_offset = x_offset
        self.y_offset = y_offset
        self.width = width
        self.height = height


class _Header:
    stamp = type("Stamp", (), {"sec": 7, "nanosec": 250000000})()


class _Disparity:
    def __init__(self, image, f=250.0, t=0.08, valid_window=None):
        self.image = image
        self.f = f
        self.t = t
        self.min_disparity = 0.0
        self.max_disparity = 192.0
        self.delta_d = 0.0
        self.valid_window = valid_window
        self.header = _Header()


class DisparityDepthTests(unittest.TestCase):
    def test_constant_disparity_becomes_expected_depth(self):
        image = _Image(8, 4, [20.0] * 32)
        payload = disparity_depth.encode_disparity(
            _Disparity(image), CONFIG, stride=2, block=1)
        decoded = depth_map.decode(payload)
        self.assertEqual(decoded["width"], 4)
        self.assertEqual(decoded["height"], 2)
        self.assertTrue(all(decoded["observed"]))
        for value in decoded["depth"]:
            self.assertIsNotNone(value)
            self.assertAlmostEqual(value, 1.0, places=4)
        self.assertAlmostEqual(decoded["stamp_seconds"], 7.25)

    def test_invalid_disparity_stays_observed_without_depth(self):
        values = [20.0] * 32
        # block=1 still medians a 3x3 window; invalidate the whole first window.
        for row in range(2):
            for col in range(2):
                values[row * 8 + col] = 0.0
        payload = disparity_depth.encode_disparity(
            _Disparity(_Image(8, 4, values)), CONFIG, stride=1, block=1)
        decoded = depth_map.decode(payload)
        self.assertTrue(decoded["observed"][0])
        self.assertIsNone(decoded["depth"][0])

    def test_valid_window_marks_outside_pixels_unobserved(self):
        image = _Image(8, 4, [20.0] * 32)
        window = _Window(2, 1, 4, 2)
        payload = disparity_depth.encode_disparity(
            _Disparity(image, valid_window=window), CONFIG,
            stride=1, block=1)
        decoded = depth_map.decode(payload)
        self.assertFalse(decoded["observed"][0])
        self.assertTrue(decoded["observed"][1 * 8 + 2])
        self.assertFalse(decoded["observed"][3 * 8 + 7])

    def test_block_median_ignores_one_bad_pixel(self):
        values = []
        for _ in range(4):
            values.extend([20.0, 0.0, 20.0, 20.0, 20.0, 20.0, 20.0, 20.0])
        payload = disparity_depth.encode_disparity(
            _Disparity(_Image(8, 4, values)), CONFIG, stride=8, block=4)
        decoded = depth_map.decode(payload)
        self.assertAlmostEqual(decoded["depth"][0], 1.0, places=4)
        self.assertTrue(math.isfinite(decoded["depth"][0]))


if __name__ == "__main__":
    unittest.main()

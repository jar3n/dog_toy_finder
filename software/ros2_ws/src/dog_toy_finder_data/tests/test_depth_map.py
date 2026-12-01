"""Tests for the compact depth-map transport and ray geometry."""

import math
import os
import sys
import unittest

sys.path.insert(
    0, os.path.join(os.path.dirname(__file__), "..", "dog_toy_finder_data"))

import depth_map  # noqa: E402


class DepthMapTests(unittest.TestCase):
    def test_encode_decode_preserves_observed_invalid_pixels(self):
        payload = depth_map.encode(
            2, 1, [1.25, None], [True, True], 250.0, 250.0, 160.0, 120.0,
            0.08, image_width=320, image_height=240,
            stamp={"sec": 12, "nanosec": 500000000})
        decoded = depth_map.decode(payload)
        self.assertIsNotNone(decoded)
        self.assertEqual(decoded["width"], 2)
        self.assertEqual(decoded["depth"][0], 1.25)
        self.assertIsNone(decoded["depth"][1])
        self.assertEqual(decoded["observed"], [True, True])
        self.assertAlmostEqual(decoded["stamp_seconds"], 12.5)

    def test_unobserved_pixels_do_not_become_depth_data(self):
        payload = depth_map.encode(
            1, 1, [9.0], [False], 250.0, 250.0, 0.0, 0.0, 0.08)
        decoded = depth_map.decode(payload)
        self.assertIsNone(decoded["depth"][0])
        self.assertFalse(decoded["observed"][0])

    def test_decode_rejects_truncated_payload(self):
        payload = depth_map.encode(
            2, 2, [1.0, 1.0, 1.0, 1.0], [True] * 4,
            250.0, 250.0, 100.0, 100.0, 0.08)
        payload["depth_f32_b64"] = "AAAAAA=="
        self.assertIsNone(depth_map.decode(payload))

    def test_center_pixel_projects_straight_ahead(self):
        point = depth_map.world_point(
            (0.0, 0.0, 0.0), 160.0, 120.0, 2.0, 250.0, 160.0)
        self.assertAlmostEqual(point[0], 2.0)
        self.assertAlmostEqual(point[1], 0.0)

    def test_left_pixel_projects_to_robot_left_and_rotates_with_yaw(self):
        u = 100.0
        depth = 2.0
        fx = 250.0
        lateral = (160.0 - u) * depth / fx
        point = depth_map.world_point(
            (0.0, 0.0, math.pi / 2.0), u, 120.0, depth, fx, 160.0)
        self.assertAlmostEqual(point[0], -lateral, places=4)
        self.assertAlmostEqual(point[1], depth, places=4)

    def test_stamp_seconds_accepts_ros_style_dict(self):
        self.assertAlmostEqual(
            depth_map.stamp_seconds({"sec": 3, "nanosec": 250000000}), 3.25)


if __name__ == "__main__":
    unittest.main()

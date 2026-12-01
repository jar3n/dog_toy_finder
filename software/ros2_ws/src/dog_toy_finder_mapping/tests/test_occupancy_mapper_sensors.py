"""Stubbed mapper tests for probabilistic free space and /map_sources.

These tests replace rclpy and the message classes, so no ROS graph is needed.
They verify the mapper wiring: depth hits are definite occupied, clear rays are
probable free with the configured floor, clear IR and traversal are certain
free, and both published arrays stay aligned.
"""

import importlib.util
import json
import math
import sys
import types
import unittest

import numpy as np
from pathlib import Path
from unittest import mock

SRC_ROOT = Path(__file__).resolve().parents[2]
PKG = SRC_ROOT / "dog_toy_finder_mapping" / "dog_toy_finder_mapping"
DATA_PKG = SRC_ROOT / "dog_toy_finder_data" / "dog_toy_finder_data"

DEFAULT_PARAMETERS = {
    "resolution": 0.05, "width": 200, "height": 200,
    "origin_x": -5.0, "origin_y": -5.0,
    "certain_front_distance_m": 0.05,
    "obstacle_range": 0.17, "ir_clear_yaw_tolerance_deg": 30.0,
    "ir_revisit_position_tolerance_m": 0.30, "ir_clear_radius_m": 0.15,
    "vision_obstacle_range": 0.8,
    "vision_timeout": 5.0, "publish_period": 1.0,
    "ir_topic": "", "use_vision": False,
    "map_file": "", "save_period": 0.0,
    "load_on_start": False, "reset_map": False,
    "toy_forward_distance": 0.6, "toy_max_distance": 5.0,
    "toy_merge_radius": 0.15, "toy_occupancy_radius": 1,
    "toy_max_count": 500,
    "use_depth_map": True, "depth_map_pose_tolerance": 0.30,
    "depth_map_occupied_radius": 0, "depth_map_min_range": 0.12,
    "depth_map_max_range": 5.0, "vision_free_min_probability": 0.10,
    "vision_free_recent_window_s": 10.0,
    "vision_free_neighbor_weight": 1.0, "vision_free_decay_m": 0.0,
    "depth_hit_confirmations": 1, "depth_clear_confirmations": 3,
    "pose_history": 512,
}
PARAMETERS = dict(DEFAULT_PARAMETERS)


class FakeNode:
    def __init__(self, *args, **kwargs):
        self.logger = types.SimpleNamespace(
            info=lambda *a, **k: None, warning=lambda *a, **k: None,
            warn=lambda *a, **k: None)
        self.published = {}
        self.subscriptions = []

    def declare_parameter(self, name, value):
        PARAMETERS.setdefault(name, value)

    def get_parameter(self, name):
        return types.SimpleNamespace(value=PARAMETERS[name])

    def create_subscription(self, msg_type, topic, callback, *args):
        self.subscriptions.append((msg_type, topic, callback))
        return object()

    def create_publisher(self, msg_type, topic, *args):
        topic_published = self.published.setdefault(topic, [])

        def publish(msg):
            topic_published.append(msg)

        return types.SimpleNamespace(publish=publish)

    def create_timer(self, *args):
        return object()

    def get_logger(self):
        return self.logger

    def get_clock(self):
        return types.SimpleNamespace(now=lambda: types.SimpleNamespace(
            to_msg=lambda: object()))

    def destroy_node(self):
        return None


def _module(name, **attributes):
    module = types.ModuleType(name)
    for key, value in attributes.items():
        setattr(module, key, value)
    return module


class Int8MultiArrayStub:
    def __init__(self):
        self.data = []
        self.layout = types.SimpleNamespace(dim=[], data_offset=0)


class MultiArrayDimensionStub:
    def __init__(self, label="", size=0, stride=0):
        self.label = label
        self.size = size
        self.stride = stride


class OccupancyGridStub:
    def __init__(self):
        self.header = types.SimpleNamespace(stamp=object(), frame_id="odom")
        self.info = types.SimpleNamespace(
            resolution=0.0, width=0, height=0,
            origin=types.SimpleNamespace(
                position=types.SimpleNamespace(x=0.0, y=0.0, z=0.0),
                orientation=types.SimpleNamespace(w=1.0, x=0.0,
                                                 y=0.0, z=0.0)))
        self.data = []


class PathStub:
    def __init__(self):
        self.header = types.SimpleNamespace()
        self.poses = []


class PoseArrayStub:
    def __init__(self):
        self.header = types.SimpleNamespace()
        self.poses = []


class OccupancyMapperSensorTests(unittest.TestCase):
    def setUp(self):
        PARAMETERS.clear()
        PARAMETERS.update(DEFAULT_PARAMETERS)

        self.rclpy = _module(
            "rclpy", init=lambda *a, **k: None, ok=lambda: False,
            spin=lambda *a, **k: None, try_shutdown=lambda: None)
        rclpy_node = _module("rclpy.node", Node=FakeNode)
        rclpy_qos = _module("rclpy.qos", qos_profile_sensor_data=object())
        self.rclpy.node = rclpy_node
        self.rclpy.qos = rclpy_qos

        def message(*fields):
            def init(self):
                for field in fields:
                    setattr(self, field, types.SimpleNamespace())
            return type("StubMessage", (), {"__init__": init})

        geometry_msg = _module(
            "geometry_msgs.msg", Pose=message("position", "orientation"),
            PoseArray=PoseArrayStub,
            PoseStamped=message("header", "pose"))
        geometry_msgs = _module("geometry_msgs", msg=geometry_msg)
        nav_msg = _module(
            "nav_msgs.msg", OccupancyGrid=OccupancyGridStub,
            Odometry=message("header", "pose"), Path=PathStub)
        nav_msgs = _module("nav_msgs", msg=nav_msg)
        std_msg = _module(
            "std_msgs.msg", Bool=type("Bool", (), {}),
            Int8MultiArray=Int8MultiArrayStub,
            MultiArrayDimension=MultiArrayDimensionStub,
            String=type("String", (), {}))
        std_msgs = _module("std_msgs", msg=std_msg)

        package = _module("dog_toy_finder_mapping")
        package.__path__ = [str(PKG)]
        data_package = _module("dog_toy_finder_data")
        data_package.__path__ = [str(DATA_PKG)]
        data_package.depth_map = _module(
            "dog_toy_finder_data.depth_map", decode=lambda payload: payload)
        data_package.toy_geometry = _module(
            "dog_toy_finder_data.toy_geometry",
            bearing_deg=lambda result: 0.0,
            place=lambda x, y, yaw, ahead, bearing: {
                "x": x + ahead, "y": y, "ahead_m": ahead, "side_m": 0.0})

        storage_spec = importlib.util.spec_from_file_location(
            "dog_toy_finder_mapping.map_storage", PKG / "map_storage.py")
        storage = importlib.util.module_from_spec(storage_spec)
        storage_spec.loader.exec_module(storage)
        package.map_storage = storage
        self.storage = storage

        modules = {
            "rclpy": self.rclpy, "rclpy.node": rclpy_node,
            "rclpy.qos": rclpy_qos,
            "geometry_msgs": geometry_msgs, "geometry_msgs.msg": geometry_msg,
            "nav_msgs": nav_msgs, "nav_msgs.msg": nav_msg,
            "std_msgs": std_msgs, "std_msgs.msg": std_msg,
            "dog_toy_finder_mapping": package,
            "dog_toy_finder_mapping.map_storage": storage,
            "dog_toy_finder_data": data_package,
            "dog_toy_finder_data.depth_map": data_package.depth_map,
            "dog_toy_finder_data.toy_geometry": data_package.toy_geometry,
        }
        patcher = mock.patch.dict(sys.modules, modules)
        patcher.start()
        self.addCleanup(patcher.stop)

        spec = importlib.util.spec_from_file_location(
            "dog_toy_finder_mapping.occupancy_mapper",
            PKG / "occupancy_mapper.py")
        self.mapper_module = importlib.util.module_from_spec(spec)
        sys.modules[spec.name] = self.mapper_module
        spec.loader.exec_module(self.mapper_module)
        self.node = self.mapper_module.OccupancyMapper()

    @staticmethod
    def _bool(value):
        message = types.SimpleNamespace()
        message.data = value
        return message

    @staticmethod
    def _depth_map(distance, max_depth_m=0.35):
        return {
            "width": 1, "height": 1,
            "image_width": 10.0, "image_height": 10.0,
            "fx": 5.0, "cx": 5.0,
            "depth": [distance], "observed": [True],
            "max_depth_m": max_depth_m,
        }

    @staticmethod
    def _odometry(x, y, yaw):
        return types.SimpleNamespace(
            header=types.SimpleNamespace(
                stamp=types.SimpleNamespace(sec=0, nanosec=0),
                frame_id="odom"),
            pose=types.SimpleNamespace(pose=types.SimpleNamespace(
                position=types.SimpleNamespace(x=x, y=y, z=0.0),
                orientation=types.SimpleNamespace(
                    w=math.cos(yaw / 2.0), x=0.0, y=0.0,
                    z=math.sin(yaw / 2.0)))))

    def test_default_probability_parameters(self):
        self.assertAlmostEqual(self.node.certain_front, 0.05)
        self.assertAlmostEqual(self.node.vision_free_floor, 0.10)
        self.assertAlmostEqual(self.node.depth_max_range, 5.0)
        self.assertAlmostEqual(self.node.vision_free_recent_window, 10.0)
        self.assertAlmostEqual(self.node.vision_free_neighbor_weight, 1.0)
        self.assertAlmostEqual(self.node.vision_free_decay, 0.0)
        self.assertEqual(self.node.depth_hit_confirmations, 1)
        self.assertEqual(self.node.depth_clear_confirmations, 3)
        self.assertAlmostEqual(self.node.ir_clear_yaw_tolerance,
                               math.radians(30.0))
        self.assertAlmostEqual(self.node.ir_revisit_position_tolerance, 0.30)
        self.assertAlmostEqual(self.node.ir_clear_radius, 0.15)
        self.assertLess(self.node.ir_clear_radius, self.node.obs_range)

    def test_no_ir_message_does_not_invent_certain_free_cells(self):
        self.node._apply_sensor_state(0.0, 0.0, 0.0)
        self.assertEqual(
            self.node.map_state.compose()[100, 103], self.storage.UNKNOWN)

    def test_pose_marks_traversed_and_five_cm_front_certain_free(self):
        self.node.on_pose(self._odometry(-0.1, 0.0, 0.0))
        self.node.on_pose(self._odometry(0.0, 0.0, 0.0))
        state = self.node.map_state
        self.assertTrue(state.certain_free_mask[100, 99])
        self.assertTrue(state.certain_free_mask[100, 100])
        self.assertTrue(state.certain_free_mask[100, 101])
        self.assertFalse(state.certain_free_mask[100, 102])
        self.assertEqual(state.compose()[100, 101], self.storage.FREE)
        self.assertEqual(state.compose_sources()[100, 101],
                         self.storage.SOURCE_NONE)

    def test_configured_neighbor_weight_is_forwarded(self):
        PARAMETERS["vision_free_neighbor_weight"] = 0.25
        node = self.mapper_module.OccupancyMapper()
        self.assertAlmostEqual(node.vision_free_neighbor_weight, 0.25)

    def test_configured_free_decay_is_forwarded(self):
        PARAMETERS["vision_free_decay_m"] = 0.75
        node = self.mapper_module.OccupancyMapper()
        self.assertAlmostEqual(node.vision_free_decay, 0.75)

    def test_configured_depth_confirmations_are_forwarded(self):
        PARAMETERS["depth_hit_confirmations"] = 2
        PARAMETERS["depth_clear_confirmations"] = 5
        node = self.mapper_module.OccupancyMapper()
        self.assertEqual(node.depth_hit_confirmations, 2)
        self.assertEqual(node.depth_clear_confirmations, 5)

    def test_mapper_applies_configured_clear_confirmations(self):
        PARAMETERS["depth_clear_confirmations"] = 2
        node = self.mapper_module.OccupancyMapper()
        node.last_pose = (0.0, 0.0, 0.0)
        node.depth_max_range = 1.0
        node._apply_depth_map(self._depth_map(0.25))
        self.assertTrue(node.map_state.depth_mask[100, 105])

        node._apply_depth_map(self._depth_map(0.45))
        self.assertTrue(node.map_state.depth_mask[100, 105])
        node._apply_depth_map(self._depth_map(0.45))
        self.assertFalse(node.map_state.depth_mask[100, 105])

    def test_clear_ir_marks_the_near_patch_certain_free_and_clears_a_hit(self):
        self.node.on_ir(self._bool(True))
        self.node._apply_sensor_state(0.0, 0.0, 0.0)
        self.assertEqual(
            self.node.map_state.compose()[100, 103], self.storage.OCCUPIED)

        self.node.on_ir(self._bool(False))
        # The default clear radius is below the 0.17 m obstacle distance, so
        # the robot first moves slightly closer to the old square.
        self.node._apply_sensor_state(0.05, 0.0, 0.0)
        self.assertEqual(
            self.node.map_state.compose()[100, 103], self.storage.FREE)
        self.assertTrue(self.node.map_state.certain_free_mask[100, 103])
        self.assertFalse(self.node.map_state.ir_mask[100, 103])

    def test_clear_ir_after_turning_away_keeps_the_ir_obstacle(self):
        self.node.ir_clear_yaw_tolerance = math.radians(10.0)
        self.node.last_pose = (0.0, 0.0, 0.0)
        self.node.on_ir(self._bool(True))
        self.node._apply_sensor_state(0.0, 0.0, 0.0)
        index = 100 * self.node.w + 103
        self.assertEqual(
            self.node.map_state.compose()[100, 103], self.storage.OCCUPIED)

        self.node.on_ir(self._bool(False))
        self.node.last_pose = (0.0, 0.0, math.radians(20.0))
        self.node._apply_sensor_state(*self.node.last_pose)
        self.assertEqual(
            self.node.map_state.compose()[100, 103], self.storage.OCCUPIED)
        self.assertTrue(self.node.map_state.ir_mask[100, 103])
        self.assertFalse(self.node.map_state.certain_free_mask[100, 103])
        self.node.publish()
        sources = self.node.published["/map_sources"][-1]
        self.assertEqual(sources.data[index], self.storage.IR_ONLY)

        self.node._apply_sensor_state(0.05, 0.0, 0.0)
        self.assertEqual(
            self.node.map_state.compose()[100, 103], self.storage.FREE)
        self.assertFalse(self.node.map_state.ir_mask[100, 103])

    def test_clear_ir_from_a_different_spot_keeps_the_old_ir_obstacle(self):
        self.node.on_ir(self._bool(True))
        self.node._apply_sensor_state(0.0, 0.0, 0.0)
        self.assertEqual(
            self.node.map_state.compose()[100, 103], self.storage.OCCUPIED)

        self.node.on_ir(self._bool(False))
        self.node._apply_sensor_state(1.0, 0.0, 0.0)
        self.assertEqual(
            self.node.map_state.compose()[100, 103], self.storage.OCCUPIED)
        self.assertTrue(self.node.map_state.ir_mask[100, 103])

        self.node._apply_sensor_state(0.05, 0.0, 0.0)
        self.assertEqual(
            self.node.map_state.compose()[100, 103], self.storage.FREE)
        self.assertFalse(self.node.map_state.ir_mask[100, 103])

    def test_configured_ir_revisit_parameters_are_forwarded(self):
        PARAMETERS["ir_revisit_position_tolerance_m"] = 1.20
        PARAMETERS["ir_clear_radius_m"] = 0.75
        node = self.mapper_module.OccupancyMapper()
        self.assertAlmostEqual(node.ir_revisit_position_tolerance, 1.20)
        self.assertAlmostEqual(node.ir_clear_radius, 0.75)

        node.on_ir(self._bool(True))
        node._apply_sensor_state(0.0, 0.0, 0.0)
        self.assertTrue(node.map_state.ir_mask[100, 103])

        node.on_ir(self._bool(False))
        node._apply_sensor_state(0.0, 0.0, 0.0)
        self.assertFalse(node.map_state.ir_mask[100, 103])

    def test_depth_hit_is_occupied_and_clear_rays_are_probable_free(self):
        self.node.last_pose = (0.0, 0.0, 0.0)
        self.node._apply_depth_map(self._depth_map(0.25))
        data = self.node.map_state.compose()
        sources = self.node.map_state.compose_sources()
        for col in (101, 102, 103, 104):
            self.assertGreaterEqual(data[100, col], 1)
            self.assertLessEqual(data[100, col], 99)
            self.assertEqual(sources[100, col], self.storage.VISION_FREE)
        self.assertEqual(data[100, 105], self.storage.OCCUPIED)
        self.assertEqual(sources[100, 105], self.storage.DEPTH_ONLY)

    def test_configured_free_probability_floor_is_forwarded(self):
        PARAMETERS["vision_free_min_probability"] = 0.99
        node = self.mapper_module.OccupancyMapper()
        self.assertAlmostEqual(node.vision_free_floor, 0.99)
        node.last_pose = (0.0, 0.0, 0.0)
        node._apply_depth_map(self._depth_map(0.25))
        self.assertGreaterEqual(node.map_state.vision_free_prob[100, 101], 0.99)
        self.assertLessEqual(node.map_state.compose()[100, 101], 1)

    def test_recent_depth_estimates_are_averaged_through_mapper(self):
        self.node.last_pose = (0.0, 0.0, 0.0)
        self.node.depth_max_range = 0.35
        self.node._apply_depth_map(self._depth_map(0.25))
        first = float(self.node.map_state.vision_free_prob[100, 101])

        self.node.depth_max_range = 5.0
        self.node._apply_depth_map(self._depth_map(0.5, max_depth_m=5.0))
        cx = self.node.origin_x + 101.5 * self.node.res
        cy = self.node.origin_y + 100.5 * self.node.res
        distance = math.hypot(cx, cy)
        new = self.storage.probable_free_probability(distance, 5.0, 0.10)
        self.assertAlmostEqual(
            self.node.map_state.vision_free_prob[100, 101],
            (new * new + first) / (new + 1.0), places=5)

    def test_depth_hit_is_cleared_by_a_real_clear_ir_reading(self):
        self.node.last_pose = (0.0, 0.0, 0.0)
        self.node._apply_depth_map(self._depth_map(0.17))
        self.assertEqual(
            self.node.map_state.compose()[100, 103], self.storage.OCCUPIED)

        self.node.on_ir(self._bool(False))
        # The default clear radius is below the 0.17 m obstacle distance, so
        # the robot first moves slightly closer to the old square.
        self.node._apply_sensor_state(0.05, 0.0, 0.0)
        self.assertEqual(
            self.node.map_state.compose()[100, 103], self.storage.FREE)
        self.assertFalse(self.node.map_state.depth_mask[100, 103])
        self.assertEqual(self.node.map_state.depth_hit_votes[100, 103], 0)
        self.assertEqual(self.node.map_state.depth_clear_votes[100, 103], 0)

    def test_map_sources_and_searched_are_published_aligned_with_map(self):
        self.node.on_pose(self._odometry(0.0, 0.0, 0.0))
        self.node.publish()

        grids = self.node.published["/map"]
        sources = self.node.published["/map_sources"]
        searched = self.node.published["/map_searched"]
        self.assertEqual(len(grids), 1)
        self.assertEqual(len(sources), 1)
        self.assertEqual(len(searched), 1)
        self.assertEqual(len(grids[0].data), self.node.w * self.node.h)
        self.assertEqual(len(sources[0].data), len(grids[0].data))
        self.assertEqual(len(searched[0].data), len(grids[0].data))
        self.assertEqual([dim.label for dim in sources[0].layout.dim],
                         ["height", "width"])
        self.assertEqual([dim.label for dim in searched[0].layout.dim],
                         ["height", "width"])
        self.assertEqual(sources[0].layout.dim[0].size, self.node.h)
        self.assertEqual(sources[0].layout.dim[1].size, self.node.w)
        self.assertEqual(searched[0].layout.data_offset, 0)
        index = 100 * self.node.w + 101
        self.assertEqual(sources[0].data[index], self.storage.SOURCE_NONE)
        self.assertEqual(searched[0].data[index], 0)

    def test_ir_source_label_is_published(self):
        self.node.last_pose = (0.0, 0.0, 0.0)
        self.node.on_ir(self._bool(True))
        self.node.publish()
        sources = self.node.published["/map_sources"][-1]
        index = 100 * self.node.w + 103
        self.assertEqual(sources.data[index], self.storage.IR_ONLY)

    def test_vision_depth_and_toy_cannot_replace_an_ir_source(self):
        self.node.last_pose = (0.0, 0.0, 0.0)
        self.node.on_ir(self._bool(True))
        self.node._apply_sensor_state(0.0, 0.0, 0.0)
        self.node._apply_depth_map(self._depth_map(0.17))
        self.node.record_toy(0.0, 0.17)
        self.node.publish()

        index = 100 * self.node.w + 103
        sources = self.node.published["/map_sources"][-1]
        self.assertEqual(sources.data[index], self.storage.IR_ONLY)
        self.assertFalse(self.node.map_state.depth_mask[100, 103])
        self.assertFalse(self.node.map_state.toy_mask[100, 103])



    def test_explicit_no_toy_ask_marks_depth_observed_cells_as_searched(self):
        self.node.last_pose = (0.0, 0.0, 0.0)
        msg = types.SimpleNamespace(data=json.dumps({
            "source": "ask",
            "target": "dog toy",
            "results": [{"target_visible": False}],
            "depth_map": self._depth_map(0.17),
        }))
        self.node.on_vision(msg)
        occupancy = self.node.map_state.compose().copy()
        sources = self.node.map_state.compose_sources().copy()
        self.node.publish()
        searched = self.node.published["/map_searched"][-1]
        self.assertEqual(searched.data[100 * self.node.w + 101], 1)
        self.assertEqual(searched.data[100 * self.node.w + 103], 0)
        # Display-only layer must not change occupancy/provenance.
        np.testing.assert_array_equal(self.node.map_state.compose(), occupancy)
        np.testing.assert_array_equal(
            self.node.map_state.compose_sources(), sources)

    def test_background_depth_only_does_not_mark_searched(self):
        self.node.last_pose = (0.0, 0.0, 0.0)
        msg = types.SimpleNamespace(data=json.dumps({
            "source": "auto",
            "depth_only": True,
            "depth_map": self._depth_map(0.17),
        }))
        self.node.on_vision(msg)
        self.assertFalse(self.node.map_state.searched_mask.any())

    def test_explicit_no_toy_without_depth_falls_back_to_forward_wedge(self):
        self.node.last_pose = (0.0, 0.0, 0.0)
        msg = types.SimpleNamespace(data=json.dumps({
            "source": "ask",
            "target": "dog toy",
            "results": [{"target_visible": False}],
        }))
        self.node.on_vision(msg)
        self.assertTrue(self.node.map_state.searched_mask.any())
if __name__ == "__main__":
    unittest.main()

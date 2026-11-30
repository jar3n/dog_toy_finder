"""Background depth polls must not invoke the toy detector.

The tests replace rclpy, message classes, and the HTTP clients with stubs, so no
ROS runtime, camera, model, or service is needed.
"""

import importlib.util
import json
import sys
import types
import unittest
from pathlib import Path
from unittest import mock

REPO_ROOT = Path(__file__).resolve().parents[5]
SRC_ROOT = REPO_ROOT / "software" / "ros2_ws" / "src"
PKG = SRC_ROOT / "dog_toy_finder_vision" / "dog_toy_finder_vision"
DATA_PKG = SRC_ROOT / "dog_toy_finder_data" / "dog_toy_finder_data"

PARAMETERS = {
    "config_path": "", "pipeline": "stereo-net",
    "yolo_service_url": "", "stereo_service_url": "",
    "left_rect_topic": "", "right_rect_topic": "",
    "disparity_topic": "/stereo/disparity",
    "depth_map_stride": 8, "depth_map_block": 4,
    "depth_map_max_range": 5.0,
    "poll_enable": True, "poll_period": 2.0, "poll_target": "red ball",
}


class FakeNode:
    def __init__(self, *args, **kwargs):
        self.timers = []
        self.published = []
        self.publisher = types.SimpleNamespace(
            publish=lambda msg: self.published.append(msg))
        self.logger = types.SimpleNamespace(
            info=lambda *a, **k: None, warning=lambda *a, **k: None)

    def declare_parameter(self, name, value):
        PARAMETERS.setdefault(name, value)

    def get_parameter(self, name):
        return types.SimpleNamespace(value=PARAMETERS[name])

    def create_publisher(self, *args):
        return self.publisher

    def create_subscription(self, *args):
        return object()

    def create_timer(self, period, callback):
        self.timers.append((period, callback))
        return object()

    def get_clock(self):
        return types.SimpleNamespace(now=lambda: 0)

    def get_logger(self):
        return self.logger

    def destroy_node(self):
        return None


def _module(name, **attributes):
    module = types.ModuleType(name)
    for key, value in attributes.items():
        setattr(module, key, value)
    return module


class VisionNodePollTests(unittest.TestCase):
    def setUp(self):
        self.rclpy = _module(
            "rclpy", init=lambda: None, ok=mock.Mock(return_value=False),
            spin=lambda *a, **k: None, try_shutdown=lambda: None)
        rclpy_node = _module("rclpy.node", Node=FakeNode)
        rclpy_qos = _module("rclpy.qos", qos_profile_sensor_data=object())
        rclpy_time = _module(
            "rclpy.time",
            Time=types.SimpleNamespace(from_msg=lambda msg: 1_000_000_000))
        self.rclpy.node = rclpy_node
        self.rclpy.qos = rclpy_qos
        self.rclpy.time = rclpy_time

        pil_image = _module(
            "PIL.Image", frombytes=lambda *a, **k: object())
        pil = _module("PIL", Image=pil_image)
        pil.Image = pil_image

        image_msg = _module("sensor_msgs.msg", Image=type("Image", (), {}))
        sensor_msgs = _module("sensor_msgs", msg=image_msg)
        stereo_msg = _module(
            "stereo_msgs.msg", DisparityImage=type("DisparityImage", (), {}))
        stereo_msgs = _module("stereo_msgs", msg=stereo_msg)
        string_msg = _module("std_msgs.msg", String=type(
            "String", (), {"__init__": lambda self, data="": setattr(
                self, "data", data)}))
        std_msgs = _module("std_msgs", msg=string_msg)

        config = {
            "camera": {"left": {"fx": 250.0, "fy": 250.0,
                                "cx": 160.0, "cy": 120.0},
                       "baseline_m": 0.08, "depth_min_m": 0.25,
                       "depth_max_m": 3.0},
            "stereo-net": {"max_disparity": 192},
        }
        self.yolo = _module("dog_toy_finder_vision.yolo_client",
                            configure=mock.Mock())
        self.depth = _module(
            "dog_toy_finder_vision.depth_client",
            configure=mock.Mock(), sample=mock.Mock(), sample_grid=mock.Mock())
        self.disparity = _module(
            "dog_toy_finder_vision.disparity_depth",
            encode_disparity=mock.Mock(return_value={"format": "depth_map_v1"}),
            _stamp_dict=lambda header: {"sec": 1, "nanosec": 0})
        self.vision_config = _module(
            "dog_toy_finder_vision.vision_config",
            load_config=lambda path=None: config,
            eye_intrinsics=lambda cfg, eye="left", w=None, h=None: {
                "fx": 250.0, "fy": 250.0, "cx": 160.0, "cy": 120.0},
            stereo_disparity_offset_px=lambda cfg: 0.0,
            get=lambda cfg, *keys, default=None: default)
        self.pipelines = _module(
            "dog_toy_finder_vision.vision_pipelines",
            STEREO_NET="stereo-net", pipeline_name=lambda *a, **k: "stereo-net",
            run_pipeline=mock.Mock(return_value=[
                {"model": "detector-model", "target_visible": True}]))
        package = _module("dog_toy_finder_vision")
        package.__path__ = [str(PKG)]
        for name, module in (
            ("yolo_client", self.yolo), ("depth_client", self.depth),
            ("disparity_depth", self.disparity),
            ("vision_config", self.vision_config),
            ("vision_pipelines", self.pipelines),
        ):
            setattr(package, name, module)

        data_package = _module("dog_toy_finder_data")
        data_package.__path__ = [str(DATA_PKG)]
        depth_spec = importlib.util.spec_from_file_location(
            "dog_toy_finder_data.depth_map", DATA_PKG / "depth_map.py")
        depth_map = importlib.util.module_from_spec(depth_spec)
        depth_spec.loader.exec_module(depth_map)
        data_package.depth_map = depth_map
        sys.modules["dog_toy_finder_data.depth_map"] = depth_map

        modules = {
            "rclpy": self.rclpy, "rclpy.node": rclpy_node,
            "rclpy.qos": rclpy_qos, "rclpy.time": rclpy_time,
            "PIL": pil, "PIL.Image": pil_image,
            "sensor_msgs": sensor_msgs, "sensor_msgs.msg": image_msg,
            "stereo_msgs": stereo_msgs, "stereo_msgs.msg": stereo_msg,
            "std_msgs": std_msgs, "std_msgs.msg": string_msg,
            "dog_toy_finder_vision": package,
            "dog_toy_finder_vision.yolo_client": self.yolo,
            "dog_toy_finder_vision.depth_client": self.depth,
            "dog_toy_finder_vision.disparity_depth": self.disparity,
            "dog_toy_finder_vision.vision_config": self.vision_config,
            "dog_toy_finder_vision.vision_pipelines": self.pipelines,
            "dog_toy_finder_data": data_package,
            "dog_toy_finder_data.depth_map": depth_map,
        }
        patcher = mock.patch.dict(sys.modules, modules)
        patcher.start()
        self.addCleanup(patcher.stop)

        spec = importlib.util.spec_from_file_location(
            "dog_toy_finder_vision.vision_node", PKG / "vision_node.py")
        self.node_module = importlib.util.module_from_spec(spec)
        sys.modules[spec.name] = self.node_module
        spec.loader.exec_module(self.node_module)
        with mock.patch.object(self.node_module.os, "makedirs"):
            self.node = self.node_module.VisionNode()
        self.yolo.configure.reset_mock()
        self.depth.configure.reset_mock()
        self.depth.sample_grid.reset_mock()
        self.pipelines.run_pipeline.reset_mock()

    def _photo(self):
        header = types.SimpleNamespace(stamp=types.SimpleNamespace(
            sec=1, nanosec=0))
        return (types.SimpleNamespace(width=320, height=240, data=b"x",
                                      header=header),
                types.SimpleNamespace(width=320, height=240, data=b"y",
                                      header=header))

    def _run_one(self):
        self.rclpy.ok.side_effect = [True, False]
        try:
            self.node.worker()
        finally:
            self.rclpy.ok.side_effect = None
            self.rclpy.ok.return_value = False
        return json.loads(self.node.published[-1].data)

    def test_auto_poll_uses_only_depth_service(self):
        left, right = self._photo()
        points, cols, rows = self.node.depth_grid_points(320, 240)
        self.depth.sample_grid.return_value = {
            "model": "fast-stereo", "sample_count": len(points),
            "valid_count": len(points),
            "disparities": [20.0] * len(points),
        }
        self.node.questions.put(
            ({"id": "auto-1", "target": "", "source": "auto"}, 0))
        with mock.patch.object(self.node, "fresh_photo",
                               return_value=(left, right)), \
             mock.patch.object(self.node, "_to_jpeg", side_effect=[b"l", b"r"]), \
             mock.patch.object(self.node, "save") as save:
            published = self._run_one()

        self.yolo.configure.assert_not_called()
        self.pipelines.run_pipeline.assert_not_called()
        save.assert_not_called()
        self.depth.configure.assert_called_once()
        self.depth.sample_grid.assert_called_once()
        args = self.depth.sample_grid.call_args.args
        self.assertEqual(args[2], points)
        self.assertTrue(published["depth_only"])
        self.assertEqual(published["pipeline"], "depth-only")
        self.assertNotIn("results", published)
        grid = published["depth_map"]
        self.assertEqual((grid["width"], grid["height"]), (cols, rows))
        self.assertEqual(grid["format"], "depth_map_v1")
        self.assertEqual(published["depth_model"], "fast-stereo")

    def test_explicit_ask_runs_detector_and_not_depth_grid(self):
        left, right = self._photo()
        self.pipelines.run_pipeline.return_value = [
            {"model": "detector-model", "target_visible": True}]
        self.node.on_ask(types.SimpleNamespace(data=json.dumps({
            "id": "ask-1", "target": "red ball", "source": "auto"})))
        request, _ = self.node.questions.get()
        self.assertEqual(request["source"], "ask",
                         "only a real /vision/ask may run the detector")
        self.node.questions.put((request, 0))
        with mock.patch.object(self.node, "fresh_photo",
                               return_value=(left, right)), \
             mock.patch.object(self.node, "fresh_disparity",
                               return_value=object()), \
             mock.patch.object(self.node, "_to_jpeg", side_effect=[b"l", b"r"]), \
             mock.patch.object(self.node, "save", return_value="saved.jpg"):
            published = self._run_one()

        self.yolo.configure.assert_called_once()
        self.pipelines.run_pipeline.assert_called_once()
        self.assertEqual(self.pipelines.run_pipeline.call_args.args[1],
                         "red ball")
        self.depth.sample_grid.assert_not_called()
        self.assertEqual(published["results"][0]["model"], "detector-model")
        self.assertEqual(published["image"], "saved.jpg")


if __name__ == "__main__":
    unittest.main()

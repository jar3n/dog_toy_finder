"""Stubbed tests for the map webserver JSON endpoints."""

import importlib.util
import io
import json
import sys
import types
import unittest
from pathlib import Path
from unittest import mock

PKG = (Path(__file__).resolve().parents[1]
       / "dog_toy_finder_mapping" / "map_webserver.py")

PARAMETERS = {"port": 8765, "resolution": 0.05, "width": 20, "height": 20,
              "origin_x": -0.5, "origin_y": -0.5}


class FakeNode:
    def __init__(self, *args, **kwargs):
        self.subscriptions = []
        self.logger = types.SimpleNamespace(
            info=lambda *a, **k: None, warn=lambda *a, **k: None,
            warning=lambda *a, **k: None)

    def declare_parameter(self, name, value):
        PARAMETERS.setdefault(name, value)

    def get_parameter(self, name):
        return types.SimpleNamespace(value=PARAMETERS[name])

    def create_subscription(self, msg_type, topic, callback, *args):
        self.subscriptions.append((msg_type, topic, callback))
        return object()

    def get_logger(self):
        return self.logger


class FakeHTTPServer:
    def __init__(self, address, handler):
        self.address = address

    def serve_forever(self):
        return None

    def shutdown(self):
        return None


class FakeThread:
    def __init__(self, *args, **kwargs):
        pass

    def start(self):
        return None


class Int8MultiArrayStub:
    pass


def _module(name, **attributes):
    module = types.ModuleType(name)
    for key, value in attributes.items():
        setattr(module, key, value)
    return module


class MapWebServerTests(unittest.TestCase):
    def setUp(self):
        rclpy = _module("rclpy", init=lambda *a, **k: None,
                        spin=lambda *a, **k: None,
                        try_shutdown=lambda: None)
        rclpy.node = _module("rclpy.node", Node=FakeNode)
        rclpy.qos = _module("rclpy.qos", qos_profile_sensor_data=object())
        geometry_msg = _module("geometry_msgs.msg", PoseArray=type("PoseArray", (), {}))
        nav_msg = _module("nav_msgs.msg",
                          OccupancyGrid=type("OccupancyGrid", (), {}),
                          Odometry=type("Odometry", (), {}),
                          Path=type("Path", (), {}))
        std_msg = _module("std_msgs.msg", Int8MultiArray=Int8MultiArrayStub)
        modules = {
            "rclpy": rclpy,
            "rclpy.node": rclpy.node,
            "rclpy.qos": rclpy.qos,
            "geometry_msgs": _module("geometry_msgs", msg=geometry_msg),
            "geometry_msgs.msg": geometry_msg,
            "nav_msgs": _module("nav_msgs", msg=nav_msg),
            "nav_msgs.msg": nav_msg,
            "std_msgs": _module("std_msgs", msg=std_msg),
            "std_msgs.msg": std_msg,
        }
        patcher = mock.patch.dict(sys.modules, modules)
        patcher.start()
        self.addCleanup(patcher.stop)

        spec = importlib.util.spec_from_file_location("map_webserver", PKG)
        self.webserver = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(self.webserver)

        with mock.patch.object(self.webserver, "ThreadingHTTPServer",
                               FakeHTTPServer), \
                mock.patch.object(self.webserver.threading, "Thread",
                                  FakeThread), \
                mock.patch.object(self.webserver, "_local_ip",
                                  lambda: "127.0.0.1"):
            self.node = self.webserver.MapWebServer()

    def _get(self, path):
        handler_class = self.node._handler_factory()

        class LocalHandler(handler_class):
            def __init__(self, path):
                self.path = path
                self.wfile = io.BytesIO()
                self.status = None
                self.headers_sent = []

            def send_response(self, status, *args):
                self.status = status

            def send_header(self, key, value):
                self.headers_sent.append((key, value))

            def end_headers(self):
                return None

        handler = LocalHandler(path)
        handler.do_GET()
        return handler, json.loads(handler.wfile.getvalue().decode("utf-8"))

    def test_subscribes_to_map_sources(self):
        topics = [topic for _, topic, _ in self.node.subscriptions]
        self.assertIn("/map_sources", topics)

    def test_subscribes_to_map_searched(self):
        topics = [topic for _, topic, _ in self.node.subscriptions]
        self.assertIn("/map_searched", topics)

    def test_subscribes_to_frontier_target(self):
        topics = [topic for _, topic, _ in self.node.subscriptions]
        self.assertIn("/frontier_target", topics)

    def test_frontier_json_falls_back_to_null(self):
        handler, payload = self._get("/frontier.json")
        self.assertEqual(handler.status, 200)
        self.assertIsNone(payload["frontier"])

    def test_frontier_json_serves_latest_message(self):
        pose = types.SimpleNamespace(
            position=types.SimpleNamespace(x=1.5, y=-2.25))
        self.node.on_frontier(types.SimpleNamespace(poses=[pose]))
        _, payload = self._get("/frontier.json")
        self.assertEqual(payload["frontier"], {"x": 1.5, "y": -2.25})

        self.node.on_frontier(types.SimpleNamespace(poses=[]))
        _, payload = self._get("/frontier.json")
        self.assertIsNone(payload["frontier"])

    def test_sources_json_falls_back_to_zeros(self):
        handler, payload = self._get("/sources.json")
        self.assertEqual(handler.status, 200)
        self.assertTrue(payload["waiting"])
        self.assertEqual(payload["version"], 0)
        self.assertEqual(payload["data"],
                         [0] * (PARAMETERS["width"] * PARAMETERS["height"]))

    def test_sources_json_serves_latest_message(self):
        data = [0] * (PARAMETERS["width"] * PARAMETERS["height"])
        data[0] = 65
        self.node.on_sources(types.SimpleNamespace(data=data))
        _, payload = self._get("/sources.json")
        self.assertFalse(payload["waiting"])
        self.assertEqual(payload["version"], 1)
        self.assertEqual(payload["data"], data)

    def test_searched_json_falls_back_to_zeros(self):
        handler, payload = self._get("/searched.json")
        self.assertEqual(handler.status, 200)
        self.assertTrue(payload["waiting"])
        self.assertEqual(payload["version"], 0)
        self.assertEqual(payload["data"],
                         [0] * (PARAMETERS["width"] * PARAMETERS["height"]))

    def test_searched_json_serves_latest_message(self):
        data = [0] * (PARAMETERS["width"] * PARAMETERS["height"])
        data[3] = 1
        self.node.on_searched(types.SimpleNamespace(data=data))
        _, payload = self._get("/searched.json")
        self.assertFalse(payload["waiting"])
        self.assertEqual(payload["version"], 1)
        self.assertEqual(payload["data"], data)


if __name__ == "__main__":
    unittest.main()

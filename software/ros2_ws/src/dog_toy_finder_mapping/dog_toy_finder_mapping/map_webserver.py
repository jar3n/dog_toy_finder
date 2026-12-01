"""Live 2D browser view of the robot's map.

Subscribes to /map (nav_msgs/OccupancyGrid), /map_sources
(std_msgs/Int8MultiArray), /map_searched (std_msgs/Int8MultiArray),
/tracked_path (nav_msgs/Path), /detected_toys (geometry_msgs/PoseArray),
/frontier_target (geometry_msgs/PoseArray), and /odometry/filtered
(nav_msgs/Odometry), then serves a self-refreshing page on port 8765. The page
draws the occupancy probability ramp, obstacle provenance colours, the
toy-checked layer as an orange tint, travelled path, toy markers, the farthest
frontier target chosen by ROSA, and the robot's current position and heading. The page itself lives in
`web/` (HTML, CSS, and JavaScript) and uses Canvas2D only, with no WebGL,
Three.js, or third-party JavaScript dependency. Python only serves the map data
and files.

The page has a **Save PNG** button that downloads the current view to the
computer running the browser, and a **Reset view** button for the camera.

The server binds to 0.0.0.0, so any computer on the same network can open it
at http://<this-computer-ip>:8765. All page assets are served from the package
itself, so the viewing computer does not need internet access. This is the only
supported map viewer; it replaces the former terminal (ASCII) and PGM/YAML
export tools.

Usage:
    ros2 run dog_toy_finder_mapping map_webserver
    # open http://<computer-ip>:8765 in a browser
    # change the port with: --ros-args -p port:=9000
"""

import json
import math
import socket
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path as FilePath

import rclpy
from geometry_msgs.msg import PoseArray
from nav_msgs.msg import Odometry, OccupancyGrid, Path
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Int8MultiArray


WEB_DIR = FilePath(__file__).resolve().parent / "web"
STATIC_DIR = FilePath(__file__).resolve().parent / "static"

WEB_FILES = {
    "/": ("index.html", "text/html; charset=utf-8"),
    "/index.html": ("index.html", "text/html; charset=utf-8"),
    "/app.js": ("app.js", "text/javascript; charset=utf-8"),
    "/style.css": ("style.css", "text/css; charset=utf-8"),
}

STATIC_FILES = {
    "three.module.js": "text/javascript; charset=utf-8",
    "OrbitControls.js": "text/javascript; charset=utf-8",
    "LICENSE.three": "text/plain; charset=utf-8",
}


def _local_ip() -> str:
    """Return the LAN IP used for outbound traffic, or 127.0.0.1 offline."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.connect(("8.8.8.8", 80))
        return sock.getsockname()[0]
    except OSError:
        return "127.0.0.1"
    finally:
        sock.close()


class MapWebServer(Node):
    def __init__(self):
        super().__init__("map_webserver")
        self.declare_parameter("port", 8765)
        self.declare_parameter("resolution", 0.05)
        self.declare_parameter("width", 200)
        self.declare_parameter("height", 200)
        self.declare_parameter("origin_x", -5.0)
        self.declare_parameter("origin_y", -5.0)
        self.port = int(self.get_parameter("port").value)
        self.resolution = float(self.get_parameter("resolution").value)
        self.width = int(self.get_parameter("width").value)
        self.height = int(self.get_parameter("height").value)
        self.origin_x = float(self.get_parameter("origin_x").value)
        self.origin_y = float(self.get_parameter("origin_y").value)
        self._lock = threading.Lock()
        self._map = None
        self._sources = None
        self._sources_version = 0
        self._searched = None
        self._searched_version = 0
        self._path = None
        self._toys = None
        self._frontier = None
        self._robot = None

        self.create_subscription(OccupancyGrid, "/map", self.on_map,
                                 qos_profile_sensor_data)
        self.create_subscription(Int8MultiArray, "/map_sources", self.on_sources,
                                 qos_profile_sensor_data)
        self.create_subscription(Int8MultiArray, "/map_searched",
                                 self.on_searched, qos_profile_sensor_data)
        self.create_subscription(Path, "/tracked_path", self.on_path,
                                 qos_profile_sensor_data)
        self.create_subscription(PoseArray, "/detected_toys", self.on_toys,
                                 qos_profile_sensor_data)
        self.create_subscription(PoseArray, "/frontier_target", self.on_frontier,
                                 qos_profile_sensor_data)
        self.create_subscription(Odometry, "/odometry/filtered", self.on_robot,
                                 qos_profile_sensor_data)

        # Bind the requested port; if it is already in use (e.g. a stale
        # server), try the next few ports instead of crashing the node.
        bound_port = None
        last_error = None
        for candidate in range(self.port, self.port + 11):
            try:
                self.httpd = ThreadingHTTPServer(
                    ("0.0.0.0", candidate), self._handler_factory())
                bound_port = candidate
                break
            except OSError as error:
                last_error = error
                continue
        if bound_port is None:
            raise RuntimeError(
                "map webserver could not bind any port in %d..%d: %s"
                % (self.port, self.port + 10, last_error))
        if bound_port != self.port:
            self.get_logger().warn(
                "Port %d was busy; using %d instead." % (self.port, bound_port))
        self.port = bound_port
        self.http_thread = threading.Thread(target=self.httpd.serve_forever, daemon=True)
        self.http_thread.start()
        self.get_logger().info(
            f"Live map ready at http://{_local_ip()}:{self.port} "
            f"(listening on 0.0.0.0:{self.port})")

    def _handler_factory(self):
        node = self

        class Handler(BaseHTTPRequestHandler):
            def _send(self, status, body, content_type="text/plain; charset=utf-8"):
                self.send_response(status)
                self.send_header("Content-Type", content_type)
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.send_header("Access-Control-Allow-Origin", "*")
                self.end_headers()
                self.wfile.write(body)

            def _send_file(self, directory, name, content_type):
                try:
                    body = (directory / name).read_bytes()
                except OSError:
                    self._send(404, b"not found")
                    return
                self._send(200, body, content_type)

            def do_GET(self):
                path = self.path.split("?", 1)[0]

                if path in WEB_FILES:
                    name, content_type = WEB_FILES[path]
                    self._send_file(WEB_DIR, name, content_type)
                elif path == "/map.json":
                    with node._lock:
                        data = node._map
                    if data is None:
                        data = node.empty_map()
                    self._send(200, json.dumps(data).encode("utf-8"),
                               "application/json")
                elif path == "/sources.json":
                    with node._lock:
                        data = node._sources
                    if data is None:
                        data = node.empty_sources()
                    self._send(200, json.dumps(data).encode("utf-8"),
                               "application/json")
                elif path == "/searched.json":
                    with node._lock:
                        data = node._searched
                    if data is None:
                        data = node.empty_searched()
                    self._send(200, json.dumps(data).encode("utf-8"),
                               "application/json")
                elif path == "/path.json":
                    with node._lock:
                        data = node._path
                    if data is None:
                        data = {"points": []}
                    self._send(200, json.dumps(data).encode("utf-8"),
                               "application/json")
                elif path == "/toys.json":
                    with node._lock:
                        data = node._toys
                    if data is None:
                        data = {"toys": []}
                    self._send(200, json.dumps(data).encode("utf-8"),
                               "application/json")
                elif path == "/frontier.json":
                    with node._lock:
                        data = node._frontier
                    if data is None:
                        data = {"frontier": None}
                    self._send(200, json.dumps(data).encode("utf-8"),
                               "application/json")
                elif path == "/robot.json":
                    with node._lock:
                        data = node._robot
                    if data is None:
                        data = node.origin_robot()
                    self._send(200, json.dumps(data).encode("utf-8"),
                               "application/json")
                elif path.startswith("/static/"):
                    name = path[len("/static/"):]
                    content_type = STATIC_FILES.get(name)
                    if content_type is None:
                        self._send(404, b"not found")
                        return
                    self._send_file(STATIC_DIR, name, content_type)
                else:
                    self._send(404, b"not found")

            def log_message(self, *args):
                pass

        return Handler

    def empty_map(self):
        """Return a visible unknown grid before the first /map message."""
        return {
            "stamp": 0.0,
            "waiting": True,
            "resolution": self.resolution,
            "width": self.width,
            "height": self.height,
            "origin": {"x": self.origin_x, "y": self.origin_y},
            "data": [-1] * (self.width * self.height),
        }

    def empty_sources(self):
        """Return source labels 0 until the first /map_sources message."""
        return {
            "version": 0,
            "waiting": True,
            "data": [0] * (self.width * self.height),
        }

    def empty_searched(self):
        """Return no checked cells until the first /map_searched message."""
        return {
            "version": 0,
            "waiting": True,
            "data": [0] * (self.width * self.height),
        }

    @staticmethod
    def origin_robot():
        """Return the odometry origin until the first pose arrives."""
        return {"stamp": 0.0, "waiting": True, "x": 0.0, "y": 0.0, "yaw": 0.0}

    def on_map(self, msg):
        info = msg.info
        with self._lock:
            self._map = {
                "stamp": msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
                "resolution": info.resolution,
                "width": info.width,
                "height": info.height,
                "origin": {"x": info.origin.position.x,
                           "y": info.origin.position.y},
                "data": list(msg.data),
            }

    def on_sources(self, msg):
        with self._lock:
            self._sources_version += 1
            self._sources = {
                "version": self._sources_version,
                "waiting": False,
                "data": list(msg.data),
            }

    def on_searched(self, msg):
        with self._lock:
            self._searched_version += 1
            self._searched = {
                "version": self._searched_version,
                "waiting": False,
                "data": list(msg.data),
            }

    def on_path(self, msg):
        pts = []
        for ps in msg.poses:
            pts.append({"x": ps.pose.position.x, "y": ps.pose.position.y})
        with self._lock:
            self._path = {"points": pts}

    def on_toys(self, msg):
        toys = []
        for pose in msg.poses:
            toys.append({"x": pose.position.x, "y": pose.position.y})
        with self._lock:
            self._toys = {"toys": toys}

    def on_frontier(self, msg):
        """Store ROSA's chosen farthest-frontier coordinate, or clear it."""
        frontier = None
        if msg.poses:
            pose = msg.poses[0]
            frontier = {"x": pose.position.x, "y": pose.position.y}
        with self._lock:
            self._frontier = {"frontier": frontier}

    def on_robot(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )
        p = msg.pose.pose.position
        with self._lock:
            self._robot = {
                "stamp": msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
                "x": p.x,
                "y": p.y,
                "yaw": yaw,
            }

    def destroy_node(self):
        try:
            self.httpd.shutdown()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = MapWebServer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

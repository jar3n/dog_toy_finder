"""Shared ROS 2 session used by the ROSA tools.

ROSA tools are plain Python functions, so this module owns the rclpy node and
spins it on a background thread. Keeping it separate from ``tools.py`` means
the tool descriptions stay readable and the ROS lifecycle lives in one place.
It caches the occupancy probabilities on ``/map`` and source labels on
``/map_sources`` with a freshness timeout so open-space reporting never reads a
stale snapshot.
"""

import threading
import time

import rclpy
from geometry_msgs.msg import Pose, PoseArray
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import Int8MultiArray
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from rclpy.signals import SignalHandlerOptions

from dog_toy_finder_motion.mover import Mover

MAP_TOPIC = "/map"
MAP_SOURCES_TOPIC = "/map_sources"
MAP_TIMEOUT = 5.0
DETECTED_TOYS_TOPIC = "/detected_toys"


class RobotSession:
    """A spinning Mover node that the agent can call without blocking ROS."""

    def __init__(self):
        if not rclpy.ok():
            rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        self.mover = Mover(node_name="rosa_motion")
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.mover)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()
        self.waited = False
        self._grid_lock = threading.Lock()
        self._grid = None
        self._grid_time = 0.0
        self._grid_version = 0
        self.grid_sub = self.mover.create_subscription(
            OccupancyGrid, MAP_TOPIC, self._on_grid, qos_profile_sensor_data
        )
        self._sources_lock = threading.Lock()
        self._sources = None
        self._sources_time = 0.0
        self.sources_sub = self.mover.create_subscription(
            Int8MultiArray, MAP_SOURCES_TOPIC, self._on_sources,
            qos_profile_sensor_data
        )
        self._toys_lock = threading.Lock()
        self._toys = []  # [(x, y), ...] in odom frame
        self._impossible_toys = []  # [(x, y), ...] removed as impossible
        self.toys_sub = self.mover.create_subscription(
            PoseArray, DETECTED_TOYS_TOPIC, self._on_toys,
            qos_profile_sensor_data
        )

    def _on_grid(self, msg: OccupancyGrid) -> None:
        """Store the latest occupancy map for open-space reporting."""
        with self._grid_lock:
            self._grid = msg
            self._grid_time = time.time()
            self._grid_version += 1

    def grid(self):
        """Return a recent /map occupancy grid, or None when mapping is absent."""
        with self._grid_lock:
            if self._grid is None:
                return None
            if time.time() - self._grid_time > MAP_TIMEOUT:
                return None
            return self._grid

    def grid_version(self):
        """Return the number of /map messages received so far."""
        with self._grid_lock:
            return self._grid_version

    def _on_sources(self, msg: Int8MultiArray) -> None:
        """Store the latest /map_sources labels for depth-observed area queries."""
        with self._sources_lock:
            self._sources = msg
            self._sources_time = time.time()

    def sources(self):
        """Return a recent /map_sources message, or None when unavailable."""
        with self._sources_lock:
            if self._sources is None:
                return None
            if time.time() - self._sources_time > MAP_TIMEOUT:
                return None
            return self._sources

    def _is_impossible_toy(self, x, y, radius=0.20):
        for ix, iy in self._impossible_toys:
            if (x - ix) ** 2 + (y - iy) ** 2 <= radius * radius:
                return True
        return False

    def _on_toys(self, msg: PoseArray) -> None:
        """Store the latest detected-toy positions from the mapper."""
        with self._toys_lock:
            toys = []
            for pose in msg.poses:
                x, y = float(pose.position.x), float(pose.position.y)
                if not self._is_impossible_toy(x, y):
                    toys.append((x, y))
            self._toys = toys

    def known_toys(self):
        """Return known toy positions [(x, y), ...] in odom frame."""
        with self._toys_lock:
            return list(self._toys)

    def has_known_toy(self) -> bool:
        """Return true when at least one plausible toy location is known."""
        with self._toys_lock:
            return bool(self._toys)

    def remove_impossible_toy(self, x, y, radius=0.20) -> bool:
        """Forget a toy location that has been proven impossible."""
        with self._toys_lock:
            self._impossible_toys.append((float(x), float(y)))
            before = len(self._toys)
            self._toys = [(tx, ty) for tx, ty in self._toys
                          if (tx - x) ** 2 + (ty - y) ** 2 > radius * radius]
            return len(self._toys) != before

    def ready(self, timeout: float = 8.0) -> bool:
        """Return true once fused odometry has arrived."""
        if not self.waited:
            try:
                self.mover.wait_for_odom(timeout)
            except RuntimeError:
                return False
            self.waited = True
        return self.mover.pose() is not None

    def pose(self):
        """Return the latest fused (x, y, theta) or None."""
        return self.mover.pose()

    def close(self) -> None:
        """Stop the robot and stop spinning.

        The caller shuts down the shared rclpy context after every session has
        closed, so another spinning node does not see an external shutdown.
        """
        self.mover.stop()
        self.executor.shutdown()
        self.thread.join(timeout=2.0)
        self.mover.destroy_node()


_session = None


def get_robot() -> RobotSession:
    """Return the process-wide robot session, creating it on first use."""
    global _session
    if _session is None:
        _session = RobotSession()
    return _session


def close_robot() -> None:
    """Stop and release the process-wide robot session."""
    global _session
    if _session is not None:
        _session.close()
        _session = None

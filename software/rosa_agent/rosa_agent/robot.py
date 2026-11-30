"""Shared ROS 2 session used by the ROSA tools.

ROSA tools are plain Python functions, so this module owns the rclpy node and
spins it on a background thread. Keeping it separate from ``tools.py`` means
the tool descriptions stay readable and the ROS lifecycle lives in one place.
It caches both the occupancy probabilities on ``/map`` and the provenance labels
on ``/map_sources`` with the same freshness timeout.
"""

import threading
import time

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Int8MultiArray

from dog_toy_finder_motion.mover import Mover

MAP_TOPIC = "/map"
MAP_SOURCES_TOPIC = "/map_sources"
MAP_TIMEOUT = 5.0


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
        self._sources_version = 0
        self.sources_sub = self.mover.create_subscription(
            Int8MultiArray, MAP_SOURCES_TOPIC, self._on_sources,
            qos_profile_sensor_data,
        )

    def _on_grid(self, msg: OccupancyGrid) -> None:
        """Store the latest occupancy map for frontier and route planning."""
        with self._grid_lock:
            self._grid = msg
            self._grid_time = time.time()
            self._grid_version += 1

    def _on_sources(self, msg: Int8MultiArray) -> None:
        """Store the latest /map_sources provenance layer beside /map."""
        with self._sources_lock:
            self._sources = msg
            self._sources_time = time.time()
            self._sources_version += 1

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

    def sources(self):
        """Return a recent /map_sources layer, or None when mapping is absent.

        The array has the same length and cell order as /map; geometry comes
        from ``grid()`` and the same ``MAP_TIMEOUT`` expires this layer.
        """
        with self._sources_lock:
            if self._sources is None:
                return None
            if time.time() - self._sources_time > MAP_TIMEOUT:
                return None
            return self._sources

    def source_version(self):
        """Return the number of /map_sources messages received so far."""
        with self._sources_lock:
            return self._sources_version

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

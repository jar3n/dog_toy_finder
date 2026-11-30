"""Shared ROS 2 session used by the ROSA tools.

ROSA tools are plain Python functions, so this module owns the rclpy node and
spins it on a background thread. Keeping it separate from ``tools.py`` means
the tool descriptions stay readable and the ROS lifecycle lives in one place.
It caches the occupancy probabilities on ``/map`` with a freshness timeout so
frontier reporting never reads a stale snapshot, and publishes the selected
frontier coordinate on ``/frontier_target`` for the live map viewer.
"""

import threading
import time

import rclpy
from geometry_msgs.msg import Pose, PoseArray
from nav_msgs.msg import OccupancyGrid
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
MAP_TIMEOUT = 5.0
FRONTIER_TOPIC = "/frontier_target"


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
        self.frontier_pub = self.mover.create_publisher(
            PoseArray,
            FRONTIER_TOPIC,
            QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            ),
        )

    def _on_grid(self, msg: OccupancyGrid) -> None:
        """Store the latest occupancy map for frontier reporting."""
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

    def publish_frontier(self, x=None, y=None) -> None:
        """Publish one frontier coordinate, or clear it when x/y are missing.

        The map viewer subscribes to ``/frontier_target`` and draws the point
        as an orange crosshair. A transient-local publisher lets a viewer that
        starts after ROSA still receive the last target.
        """
        msg = PoseArray()
        msg.header.frame_id = "odom"
        msg.header.stamp = self.mover.get_clock().now().to_msg()
        if x is not None and y is not None:
            pose = Pose()
            pose.position.x = float(x)
            pose.position.y = float(y)
            pose.orientation.w = 1.0
            msg.poses.append(pose)
        self.frontier_pub.publish(msg)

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
        self.publish_frontier(None, None)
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

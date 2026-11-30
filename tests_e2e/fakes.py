"""Shared fake robot and vision nodes for the search workflow tests.

FakeRobot integrates /cmd_vel_auto (the Mover input) into /odometry/filtered
along the commanded heading, so straight/turn loops close properly. The real
robot's cmd_vel_mux is not needed here: these tests exercise the autonomous
nodes, and the mux has its own unit tests.

FakeVision answers /vision/ask from a scripted list (last answer repeats),
echoing the requested target like the real vision node.

FakeVisionPerTarget answers each target differently (counts asks per target),
for multi-target tests.
"""

import json
import math
import threading

import rclpy
from geometry_msgs.msg import PoseArray, Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool, Int8MultiArray, String


class FakeRobot(Node):
    """Integrates /cmd_vel_auto into /odometry/filtered.

    By default IR stays clear. With ``ir_block_on_forward`` the sensor latches
    blocked on the first forward command, which exercises the IR safety notice
    while the primitive still moves the fake robot.
    """

    def __init__(self, node_name="fake_robot", ir_block_on_forward=False):
        super().__init__(node_name)
        self.odom_pub = self.create_publisher(
            Odometry, "/odometry/filtered", 10)
        self.ir_pub = self.create_publisher(
            Bool, "/ir_obstacle/detected", 10)
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.v = 0.0
        self.w = 0.0
        self.ir_block_on_forward = bool(ir_block_on_forward)
        self.ir_blocked = False
        self.lock = threading.Lock()
        self.create_subscription(Twist, "/cmd_vel_auto", self.on_cmd, 10)
        self.create_timer(0.05, self.tick)

    def on_cmd(self, msg):
        with self.lock:
            self.v = float(msg.linear.x)
            self.w = float(msg.angular.z)
            if self.ir_block_on_forward and self.v > 0.0:
                self.ir_blocked = True

    def tick(self):
        with self.lock:
            self.x += self.v * math.cos(self.theta) * 0.05
            self.y += self.v * math.sin(self.theta) * 0.05
            self.theta += self.w * 0.05
            th, x, y = self.theta, self.x, self.y
            ir_blocked = self.ir_blocked
        msg = Odometry()
        msg.header.frame_id = "odom"
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.orientation.z = math.sin(th / 2.0)
        msg.pose.pose.orientation.w = math.cos(th / 2.0)
        self.odom_pub.publish(msg)
        self.ir_pub.publish(Bool(data=ir_blocked))


class FakeMap(Node):
    """Publishes a certain-free corridor plus IR/depth obstacle cells.

    ``/map`` now carries occupancy probability, so the obstacle cell is 100.
    The provenance goes on ``/map_sources`` as 85 (multi-sensor agreement) for
    the viewer's overlay.
    """

    RESOLUTION = 0.05
    WIDTH = 200
    HEIGHT = 200
    ORIGIN = -5.0
    DEPTH_HIT_RANGE = 0.45  # m ahead: toy depth merged with the IR hit

    def __init__(self, node_name="fake_map"):
        super().__init__(node_name)
        self.pub = self.create_publisher(
            OccupancyGrid, "/map", qos_profile_sensor_data)
        self.source_pub = self.create_publisher(
            Int8MultiArray, "/map_sources", qos_profile_sensor_data)
        self.pose = (0.0, 0.0, 0.0)
        self.ir_blocked = False
        self.create_subscription(Odometry, "/odometry/filtered", self.on_pose,
                                 qos_profile_sensor_data)
        self.create_subscription(Bool, "/ir_obstacle/detected", self.on_ir,
                                 qos_profile_sensor_data)
        self.timer = self.create_timer(0.2, self.publish)

    def on_pose(self, msg):
        x = float(msg.pose.pose.position.x)
        y = float(msg.pose.pose.position.y)
        z = float(msg.pose.pose.orientation.z)
        w = float(msg.pose.pose.orientation.w)
        self.pose = (x, y, 2.0 * math.atan2(z, w))

    def on_ir(self, msg):
        self.ir_blocked = bool(msg.data)

    def _cell(self, x, y):
        col = int((x - self.ORIGIN) / self.RESOLUTION)
        row = int((y - self.ORIGIN) / self.RESOLUTION)
        return row, col

    def publish(self):
        msg = OccupancyGrid()
        msg.header.frame_id = "odom"
        msg.info.resolution = self.RESOLUTION
        msg.info.width = self.WIDTH
        msg.info.height = self.HEIGHT
        msg.info.origin.position.x = self.ORIGIN
        msg.info.origin.position.y = self.ORIGIN
        data = [-1] * (self.WIDTH * self.HEIGHT)
        sources = [0] * (self.WIDTH * self.HEIGHT)
        for x_step in range(-10, 45):
            x = x_step * self.RESOLUTION
            for y_step in range(-8, 13):
                y = y_step * self.RESOLUTION
                row, col = self._cell(x, y)
                if 0 <= row < self.HEIGHT and 0 <= col < self.WIDTH:
                    data[row * self.WIDTH + col] = 0
        if self.ir_blocked:
            hit_x = self.pose[0] + self.DEPTH_HIT_RANGE * math.cos(self.pose[2])
            hit_y = self.pose[1] + self.DEPTH_HIT_RANGE * math.sin(self.pose[2])
            row, col = self._cell(hit_x, hit_y)
            if 0 <= row < self.HEIGHT and 0 <= col < self.WIDTH:
                data[row * self.WIDTH + col] = 100  # definite occupied
                sources[row * self.WIDTH + col] = 85  # IR + depth agreement
        msg.data = data
        self.pub.publish(msg)
        source_msg = Int8MultiArray()
        source_msg.data = sources
        self.source_pub.publish(source_msg)


class FakeFrontier(Node):
    """Records the latest /frontier_target coordinate published by ROSA."""

    def __init__(self, node_name="fake_frontier"):
        super().__init__(node_name)
        self.latest = None
        self.count = 0
        self.create_subscription(PoseArray, "/frontier_target", self.on_target,
                                 qos_profile_sensor_data)

    def on_target(self, msg):
        self.latest = ([(pose.position.x, pose.position.y)
                        for pose in msg.poses] or None)
        self.count += 1


class FakeVision(Node):
    """Answers /vision/ask from a scripted list, echoing the target."""

    def __init__(self, answers, node_name="fake_vision"):
        super().__init__(node_name)
        self.answers = list(answers)
        self.count = 0
        self.result_pub = self.create_publisher(String, "/vision/result", 10)
        self.create_subscription(String, "/vision/ask", self.on_ask,
                                 qos_profile_sensor_data)

    def on_ask(self, msg):
        try:
            req = json.loads(msg.data)
        except (json.JSONDecodeError, TypeError):
            req = {}
        self.count += 1
        answer = (self.answers.pop(0) if len(self.answers) > 1
                  else dict(self.answers[-1]))
        result = {"id": req.get("id", "fake"), "target": req.get("target", ""),
                  "target_visible": False,
                  "distance_m": 0.0, "obstacle_ahead": "none",
                  "path_clear": True, "seconds": 0.01}
        result.update(answer)
        self.result_pub.publish(String(data=json.dumps(result)))


class FakeVisionPerTarget(FakeVision):
    """Answers each target from its own script, counting asks per target."""

    def __init__(self, per_target, node_name="fake_vision"):
        super().__init__([{}], node_name)
        self.per_target = {k: list(v) for k, v in per_target.items()}
        self.counts = {}

    def on_ask(self, msg):
        req = json.loads(msg.data)
        target = req.get("target", "")
        self.count += 1
        self.counts[target] = self.counts.get(target, 0) + 1
        script = self.per_target.get(target, [{}])
        idx = self.counts[target] - 1
        answer = dict(script[idx] if idx < len(script) else script[-1])
        result = {"id": req.get("id", "f"), "target": target,
                  "target_visible": False,
                  "distance_m": 0.0,
                  "obstacle_ahead": "none", "path_clear": True,
                  "seconds": 0.01}
        result.update(answer)
        self.result_pub.publish(String(data=json.dumps(result)))

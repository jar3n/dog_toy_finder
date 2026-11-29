"""Occupancy mapper: builds a 2D map of where the robot has been.

Subscribes  /odometry/filtered    nav_msgs/Odometry
            /ir_obstacle/detected std_msgs/Bool   (optional)
            /vision/result        std_msgs/String (JSON, optional)
Publishes   /map                 nav_msgs/OccupancyGrid
            /tracked_path        nav_msgs/Path
            /detected_toys       geometry_msgs/PoseArray

Cells the robot has travelled through are marked free (0). Unknown cells stay
-1. Obstacle cells record which sensor reported them, so the browser view can
colour them separately:

    100  IR only
     70  vision only
     75  depth map only
     85  two or more sensors agree (IR, vision, or depth)
     60  toy (occupied by a detected toy)

When both sensors agree, both the near (IR) and far (vision) obstacle regions
are marked as "both". The toy location is estimated from each detector's
``target_visible``/``lateral_bearing_deg`` fields plus its ``distance_m``
estimate: distance cos(bearing) gives the forward offset and distance
sin(bearing) gives the lateral offset (positive left). Multiple model answers
in one /vision/result message are fused by median bearing and median distance.
When no model has a usable distance, ``toy_forward_distance`` is used. Each
toy also marks a small occupied
patch in the grid (value 60) so it is treated as occupied space, in addition to
being published on /detected_toys.

The mapper also carries a compact depth-map payload on ``/vision/result``. Its
rays replace the previous depth-derived cells in the new field of view rather
than accumulating them, so overlapping scans cannot stack stale depth noise.
Cells outside that field of view keep their earlier depth state.

The source grid, obstacle masks, and toy markers are saved atomically to
``map_file`` (default ``data/maps/occupancy_map.npz``) every ``save_period``
seconds and on shutdown. A matching saved map is loaded on startup so mapping
continues across restarts. Pass ``reset_map:=true`` to delete that file on
startup and begin a fresh map for the rerun.
"""

import json
import math
import time
from collections import deque

import numpy as np
from dog_toy_finder_data import depth_map, toy_geometry
import rclpy
from geometry_msgs.msg import Pose, PoseArray, PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool, String

try:
    from dog_toy_finder_mapping.map_storage import (
        MapState, as_bool, load_state, reset_state, save_state,
    )
except ImportError:  # direct script execution without the src directory on PYTHONPATH
    from map_storage import MapState, as_bool, load_state, reset_state, save_state

NO_OBSTACLE_LABELS = ("", "none", "nothing", "no", "n/a")


class OccupancyMapper(Node):
    def __init__(self):
        super().__init__("occupancy_mapper")

        self.declare_parameter("resolution", 0.05)      # m/cell
        self.declare_parameter("width", 200)             # cells
        self.declare_parameter("height", 200)            # cells
        self.declare_parameter("origin_x", -5.0)        # m
        self.declare_parameter("origin_y", -5.0)        # m
        # A hit is 0.12 m ahead of base_link at the sensor plus its ~0.05 m
        # detection reach, so mark the obstacle about 0.17 m ahead.
        self.declare_parameter("obstacle_range", 0.17)  # m ahead when IR fires
        self.declare_parameter("vision_obstacle_range", 0.8)  # m ahead for vision pipeline obstacles
        self.declare_parameter("vision_timeout", 5.0)   # s a vision result stays fresh
        self.declare_parameter("publish_period", 1.0)   # s
        self.declare_parameter("ir_topic", "/ir_obstacle/detected")
        self.declare_parameter("use_vision", True)
        self.declare_parameter("map_file", "data/maps/occupancy_map.npz")
        self.declare_parameter("save_period", 10.0)   # s between saves; 0 = shutdown only
        self.declare_parameter("load_on_start", True)
        self.declare_parameter("reset_map", False)

        # Toy marker estimate.
        self.declare_parameter("toy_forward_distance", 0.6)  # fallback m ahead
        self.declare_parameter("toy_max_distance", 5.0)      # clamp vision pipeline estimates
        self.declare_parameter("toy_merge_radius", 0.15)    # m
        self.declare_parameter("toy_occupancy_radius", 1)    # cells around toy
        self.declare_parameter("toy_max_count", 500)

        # Depth-map layer from the latest stereo pair processed by vision.
        self.declare_parameter("use_depth_map", True)
        self.declare_parameter("depth_map_pose_tolerance", 0.30)  # s
        self.declare_parameter("depth_map_occupied_radius", 0)    # cells
        self.declare_parameter("depth_map_min_range", 0.12)       # m
        self.declare_parameter("pose_history", 512)

        self.res = float(self.get_parameter("resolution").value)
        self.w = int(self.get_parameter("width").value)
        self.h = int(self.get_parameter("height").value)
        self.origin_x = float(self.get_parameter("origin_x").value)
        self.origin_y = float(self.get_parameter("origin_y").value)
        self.obs_range = float(self.get_parameter("obstacle_range").value)
        self.vision_obs_range = float(self.get_parameter("vision_obstacle_range").value)
        self.vision_timeout = float(self.get_parameter("vision_timeout").value)
        period = float(self.get_parameter("publish_period").value)
        ir_topic = self.get_parameter("ir_topic").value
        self.use_vision = as_bool(self.get_parameter("use_vision").value)
        self.map_file = str(self.get_parameter("map_file").value).strip()
        self.save_period = max(0.0, float(self.get_parameter("save_period").value))
        self.load_on_start = as_bool(self.get_parameter("load_on_start").value)
        self.reset_map = as_bool(self.get_parameter("reset_map").value)
        self.toy_forward = float(self.get_parameter("toy_forward_distance").value)
        self.toy_max_distance = float(self.get_parameter("toy_max_distance").value)
        self.toy_merge = float(self.get_parameter("toy_merge_radius").value)
        self.toy_occupancy_radius = int(self.get_parameter("toy_occupancy_radius").value)
        self.toy_max_count = int(self.get_parameter("toy_max_count").value)
        self.use_depth_map = as_bool(self.get_parameter("use_depth_map").value)
        self.depth_pose_tolerance = max(0.0, float(
            self.get_parameter("depth_map_pose_tolerance").value))
        self.depth_occupied_radius = max(0, int(
            self.get_parameter("depth_map_occupied_radius").value))
        self.depth_min_range = max(0.0, float(
            self.get_parameter("depth_map_min_range").value))
        self.pose_history = deque(maxlen=max(1, int(
            self.get_parameter("pose_history").value)))

        self.map_meta = {
            "resolution": self.res,
            "width": self.w,
            "height": self.h,
            "origin_x": self.origin_x,
            "origin_y": self.origin_y,
        }
        self.map_state = MapState(self.map_meta)
        self._saved_once = False
        self._reset_map()
        self._restore_map()

        self.obstacle_ahead = False
        self.vision_obstacle = None   # obstacle label from the vision pipeline, or None
        self.vision_stamp = None      # time.monotonic() of the last vision result

        self.create_subscription(Odometry, "/odometry/filtered", self.on_pose,
                                 qos_profile_sensor_data)
        self.create_subscription(Bool, ir_topic, self.on_ir,
                                 qos_profile_sensor_data)
        if self.use_vision:
            self.create_subscription(String, "/vision/result", self.on_vision,
                                     qos_profile_sensor_data)

        self.map_pub = self.create_publisher(OccupancyGrid, "/map", 10)
        self.path_pub = self.create_publisher(Path, "/tracked_path", 10)
        self.toy_pub = self.create_publisher(PoseArray, "/detected_toys", 10)
        self.path = Path()
        self.path.header.frame_id = "odom"

        self.prev_cell = None
        self.last_pose = None
        self.create_timer(period, self.publish)
        if self.map_file and self.save_period > 0.0:
            self.create_timer(self.save_period, self.save_map)

        self.get_logger().info(
            f"Occupancy mapper ready: {self.w}x{self.h} cells at {self.res} m, "
            f"origin ({self.origin_x}, {self.origin_y}); "
            f"map file {self.map_file or 'disabled'}")
        if self.reset_map and self.map_file:
            self.save_map()

    def _reset_map(self):
        """Delete the saved map at startup when ``reset_map`` is enabled."""
        if not self.reset_map:
            return
        if not self.map_file:
            self.get_logger().warn(
                "reset_map was requested but map_file is empty; nothing to reset"
            )
            return
        try:
            removed = reset_state(self.map_file)
        except OSError as error:
            self.get_logger().warn(
                "Could not reset saved map %s: %s" % (self.map_file, error)
            )
            return
        if removed:
            self.get_logger().warn(
                "Reset map: removed %d saved file(s) at %s"
                % (removed, self.map_file)
            )
        else:
            self.get_logger().info(
                "Reset map requested; no saved map at %s" % self.map_file
            )

    def _restore_map(self):
        """Reload a saved map when it matches the configured geometry."""
        if not self.map_file or not self.load_on_start or self.reset_map:
            return
        state, reason = load_state(self.map_file, expected_meta=self.map_meta)
        if state is None:
            if reason:
                self.get_logger().warn("Map not restored: %s" % reason)
            return
        self.map_state = MapState(self.map_meta, state=state)
        self.prev_cell = None
        self.last_pose = None
        self.get_logger().info(
            "Restored %d map cell(s) and %d toy marker(s) from %s (saved %.0f s ago)"
            % (int(np.count_nonzero(state["free_grid"] != -1)),
               len(state["toys"]), self.map_file,
               time.time() - state["saved_at"]))

    def save_map(self):
        """Write the current source map to disk atomically."""
        if not self.map_file:
            return False
        save_state(self.map_file, self.map_state.snapshot())
        if not self._saved_once:
            self.get_logger().info("Saved map to %s" % self.map_file)
            self._saved_once = True
        return True

    def world_to_cell(self, x, y):
        return self.map_state.world_to_cell(x, y)

    def bresenham(self, r0, c0, r1, c1):
        return MapState.bresenham(r0, c0, r1, c1)

    def mark_free(self, r, c):
        self.map_state.mark_free(r, c)

    def mark_patch(self, mask_name, x, y, radius):
        self.map_state.mark_patch(mask_name, x, y, radius)

    def mark_ahead(self, mask_name, x, y, yaw, distance, radius):
        self.map_state.mark_ahead(mask_name, x, y, yaw, distance, radius)

    def vision_is_active(self):
        if self.vision_obstacle is None or self.vision_stamp is None:
            return False
        if self.vision_timeout <= 0:
            return True
        return time.monotonic() - self.vision_stamp <= self.vision_timeout

    @staticmethod
    def _message_seconds(stamp):
        try:
            seconds = float(getattr(stamp, "sec", 0.0))
            nanos = float(getattr(stamp, "nanosec", 0.0))
        except (TypeError, ValueError):
            return None
        value = seconds + nanos * 1e-9
        return value if math.isfinite(value) else None

    def _pose_for_depth_map(self, decoded):
        """Choose the odometry pose nearest the depth map's camera stamp."""
        wanted = decoded.get("stamp_seconds") if decoded else None
        if wanted is not None and self.depth_pose_tolerance > 0.0:
            best = None
            best_delta = self.depth_pose_tolerance
            for stamp, pose in self.pose_history:
                delta = abs(stamp - wanted)
                if delta <= best_delta:
                    best = pose
                    best_delta = delta
            if best is not None:
                return best
        return self.last_pose

    def _apply_depth_map(self, payload):
        """Fuse one vision depth map into the depth layer of /map."""
        decoded = depth_map.decode(payload)
        if decoded is None:
            self.get_logger().warn("Ignored malformed depth map from vision")
            return
        pose = self._pose_for_depth_map(decoded)
        covered = self.map_state.apply_depth_map(
            pose, decoded,
            occupied_radius=self.depth_occupied_radius,
            min_range_m=self.depth_min_range,
        )
        if covered:
            self.get_logger().info(
                "Updated depth map layer from vision: %d cell(s) in the new "
                "field of view replaced" % covered)

    def on_pose(self, msg):
        p = msg.pose.pose.position
        x, y = p.x, p.y
        yaw = math.atan2(2.0 * (msg.pose.pose.orientation.w *
                                msg.pose.pose.orientation.z +
                                msg.pose.pose.orientation.x *
                                msg.pose.pose.orientation.y),
                         1.0 - 2.0 * (msg.pose.pose.orientation.y ** 2 +
                                      msg.pose.pose.orientation.z ** 2))
        stamp = self._message_seconds(getattr(msg.header, "stamp", None))
        if stamp is not None:
            self.pose_history.append((stamp, (x, y, yaw)))
        cell = self.world_to_cell(x, y)
        if cell is None:
            self.last_pose = (x, y, yaw)
            return
        self.map_state.mark_traversed(self.prev_cell, cell)
        self.mark_free(cell[0], cell[1])
        self.prev_cell = cell
        self.last_pose = (x, y, yaw)

        ir_active = bool(self.obstacle_ahead)
        vision_active = self.use_vision and self.vision_is_active()

        if ir_active and vision_active:
            # Both sensors agree: mark both the near and far regions as jointly
            # detected so the browser can show the fusion result.
            self.mark_ahead("both_mask", x, y, yaw, self.obs_range, 1)
            self.mark_ahead("both_mask", x, y, yaw, self.vision_obs_range, 2)
        elif ir_active:
            self.mark_ahead("ir_mask", x, y, yaw, self.obs_range, 1)
        elif vision_active:
            self.mark_ahead("vision_mask", x, y, yaw,
                            self.vision_obs_range, 2)

        # Append to tracked path.
        ps = PoseStamped()
        ps.header = msg.header
        ps.header.frame_id = "odom"
        ps.pose = msg.pose.pose
        self.path.header.stamp = msg.header.stamp
        self.path.poses.append(ps)
        # Keep path bounded.
        if len(self.path.poses) > 5000:
            self.path.poses = self.path.poses[-5000:]

    def on_ir(self, msg):
        self.obstacle_ahead = bool(msg.data)

    def on_vision(self, msg):
        try:
            data = json.loads(msg.data)
        except (json.JSONDecodeError, TypeError):
            return

        if self.use_depth_map and isinstance(data.get("depth_map"), dict):
            self._apply_depth_map(data["depth_map"])

        results = data.get("results")
        if not isinstance(results, list):
            results = [data]

        labels = []
        toys = []  # [(bearing_deg, distance_m or None), ...]
        for result in results:
            if not isinstance(result, dict):
                continue
            obs = result.get("obstacle_ahead", "none")
            if isinstance(obs, str) and obs.strip().lower() not in NO_OBSTACLE_LABELS:
                labels.append(obs)
            if result.get("target_visible") is True:
                toys.append((toy_geometry.bearing_deg(result),
                             self._toy_distance(result)))

        self.vision_obstacle = labels[0] if labels else None
        self.vision_stamp = time.monotonic()

        if toys:
            bearing = float(np.median([b for b, _ in toys]))
            distances = [d for _, d in toys if d is not None]
            distance = float(np.median(distances)) if distances else None
            self.record_toy(bearing, distance)

    def _toy_distance(self, result):
        """Return a sane vision pipeline distance in metres, or None to use the fallback."""
        value = result.get("distance_m", result.get("distance"))
        try:
            distance = float(value)
        except (TypeError, ValueError):
            return None
        if not math.isfinite(distance) or distance <= 0.0:
            return None
        return min(distance, self.toy_max_distance)

    def record_toy(self, bearing=0.0, distance=None):
        """Add one toy marker from its bearing and distance, deduplicated."""
        if self.last_pose is None:
            return
        x, y, yaw = self.last_pose
        ahead = self.toy_forward if distance is None else distance
        placement = toy_geometry.place(x, y, yaw, ahead, bearing)
        tx, ty = placement["x"], placement["y"]
        if self.world_to_cell(tx, ty) is None:
            return

        for ox, oy in self.map_state.toys:
            if (ox - tx) ** 2 + (oy - ty) ** 2 <= self.toy_merge ** 2:
                return

        self.map_state.record_toy(tx, ty, self.toy_occupancy_radius)
        if len(self.map_state.toys) > self.toy_max_count:
            self.map_state.toys = self.map_state.toys[-self.toy_max_count:]
        self.get_logger().info(
            f"Toy detected (bearing {bearing:+.1f} deg) at "
            f"({tx:.2f}, {ty:.2f}) in odom"
            f" [{placement['ahead_m']:.2f} m ahead, "
            f"{placement['side_m']:+.2f} m lateral]")

    def publish(self):
        data = self.map_state.compose()

        grid_msg = OccupancyGrid()
        grid_msg.header.stamp = self.get_clock().now().to_msg()
        grid_msg.header.frame_id = "odom"
        grid_msg.info.resolution = self.res
        grid_msg.info.width = self.w
        grid_msg.info.height = self.h
        grid_msg.info.origin.position.x = self.origin_x
        grid_msg.info.origin.position.y = self.origin_y
        grid_msg.info.origin.position.z = 0.0
        grid_msg.info.origin.orientation.w = 1.0
        grid_msg.data = data.flatten().tolist()
        self.map_pub.publish(grid_msg)
        self.path_pub.publish(self.path)

        toys_msg = PoseArray()
        toys_msg.header = grid_msg.header
        for tx, ty in self.map_state.toys:
            pose = Pose()
            pose.position.x = tx
            pose.position.y = ty
            pose.orientation.w = 1.0
            toys_msg.poses.append(pose)
        self.toy_pub.publish(toys_msg)

    def destroy_node(self):
        try:
            self.save_map()
        except Exception as error:
            self.get_logger().warn("Could not save map on shutdown: %s" % error)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = OccupancyMapper()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

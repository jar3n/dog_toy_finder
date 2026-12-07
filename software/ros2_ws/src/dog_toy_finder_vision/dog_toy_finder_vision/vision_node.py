"""Vision node answering ``/vision/ask`` with a selectable pipeline.

Both pipelines take the operator's text target and the rectified left/right
JPEGs, then return one answer entry with the object's location. The node reads
``vision_detectors.yaml`` for the camera intrinsics, baseline, valid depth
range, and open-vocabulary detector settings.

Subscribes  /stereo/{left,right}/image_rect_color  sensor_msgs/Image
             /stereo/disparity                    stereo_msgs/DisparityImage
             /vision/ask                         std_msgs/String
Publishes   /vision/result                       std_msgs/String (JSON,
            including the compact depth map from the latest processed pair)

Background polls are depth-only: they ask the host dense-stereo depth service
for a grid of disparities and publish a compact depth map for the occupancy
mapper. They never call the toy detector, write detection results, or move the
robot. Detector inference runs only for an explicit ``/vision/ask`` from a tool
or a manual command using this ROS package.

Parameters
----------
config_path       : str   detector YAML path (stereo_vision.launch.py config_path)
pipeline          : str   triangulation|stereo-net (empty = VISION_PIPELINE / YAML)
yolo_service_url  : str   host detector service (empty = env / YAML / default)
stereo_service_url: str   host dense-depth service (empty = env / YAML / default)
left_rect_topic   : str   override the left rectified-color topic
right_rect_topic : str   override the right rectified-color topic
disparity_topic   : str   override /stereo/disparity for the depth map
depth_map_stride  : int   downsample step for the depth map sent to mapping
depth_map_block   : int   disparity median window half-size in source pixels
depth_map_max_range: float maximum depth kept in the map payload (m)
poll_enable        : bool  periodically refresh the map from the depth service
poll_period        : float minimum seconds between automatic depth refreshes
poll_target        : str   legacy, ignored: background polls do not detect toys
"""

import io
import json
import os
import queue
import threading
import time
from collections import deque

import rclpy
from PIL import Image as PilImage
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from dog_toy_finder_data import depth_map
from sensor_msgs.msg import Image
from std_msgs.msg import String
from stereo_msgs.msg import DisparityImage

from . import depth_client, disparity_depth, vision_config, vision_pipelines, yolo_client

RESULTS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "results", "images")
FRESH_PHOTO_TIMEOUT = 5.0
FRESH_DEPTH_TIMEOUT = 1.0
DEPTH_STAMP_TOLERANCE = 0.5  # s; cameras are not hardware-synchronised
MAX_DEPTH_GRID_POINTS = 2000  # depth service limit is 5000; keep HTTP replies small

# Copied from a single pipeline answer to the top level of /vision/result for
# the mapping and planning consumers that expect them there.
TOP_LEVEL_KEYS = (
    "description", "target_visible", "lateral_bearing_deg",
    "center_offset_m", "distance_m", "obstacle_ahead", "path_clear", "seconds",
    "method", "distance_source", "model", "detector_model", "bbox_px",
    "bbox_right_px", "disparity_px", "center_source", "mask_centroid_px",
    "mask_area_px", "depth_sample_source", "depth_sample_count",
    "depth_valid_count", "depth_disparity_px",
)


def _as_bool(value):
    """ROS parameters arrive as bools or strings, so accept both."""
    if isinstance(value, bool):
        return value
    return str(value).strip().lower() not in ("", "0", "false", "no", "off")


class VisionNode(Node):
    def __init__(self):
        super().__init__("vision_node")
        self.declare_parameter("config_path", "")
        self.declare_parameter("pipeline", "")
        self.declare_parameter("yolo_service_url", "")
        self.declare_parameter("stereo_service_url", "")
        self.declare_parameter("left_rect_topic", "")
        self.declare_parameter("right_rect_topic", "")
        self.declare_parameter("disparity_topic", "/stereo/disparity")
        self.declare_parameter("depth_map_stride", 8)
        self.declare_parameter("depth_map_block", 4)
        self.declare_parameter("depth_map_max_range", 5.0)
        self.declare_parameter("poll_enable", True)
        self.declare_parameter("poll_period", 2.0)
        self.declare_parameter("poll_target", "")

        self.config = vision_config.load_config(
            self.get_parameter("config_path").value or None)
        service_url = self.get_parameter("yolo_service_url").value
        if service_url:
            self.config.setdefault("open_vocab", {})["service_url"] = service_url
        stereo_url = self.get_parameter("stereo_service_url").value
        if stereo_url:
            self.config.setdefault("stereo-net", {})["service_url"] = stereo_url
        self.pipeline = vision_pipelines.pipeline_name(
            self.get_parameter("pipeline").value, self.config)

        left_topic = self.get_parameter("left_rect_topic").value or \
            vision_config.get(self.config, "camera", "left_rectified_topic")
        right_topic = self.get_parameter("right_rect_topic").value or \
            vision_config.get(self.config, "camera", "right_rectified_topic")
        disparity_topic = str(
            self.get_parameter("disparity_topic").value or "/stereo/disparity")
        self.depth_map_stride = max(1, int(
            self.get_parameter("depth_map_stride").value))
        self.depth_map_block = max(1, int(
            self.get_parameter("depth_map_block").value))
        self.depth_map_max_range = float(
            self.get_parameter("depth_map_max_range").value)

        self.lock = threading.Lock()
        self.latest = None          # (left_msg, right_msg)
        self.disparity_history = deque(maxlen=16)
        self.questions = queue.Queue()

        # A sense-only poll keeps /vision/result and the mapping depth layer
        # fresh without moving the robot or calling the toy detector.
        self._busy = threading.Event()
        self.poll_enable = _as_bool(self.get_parameter("poll_enable").value)
        self.poll_period = max(0.1, float(self.get_parameter("poll_period").value))
        self.poll_target = str(self.get_parameter("poll_target").value).strip()
        self._poll_count = 0
        self._depth_configured = False

        self.result_pub = self.create_publisher(String, "/vision/result", 10)
        self.create_subscription(Image, left_topic, self.on_left,
                                 qos_profile_sensor_data)
        self.create_subscription(Image, right_topic, self.on_right,
                                 qos_profile_sensor_data)
        self.create_subscription(DisparityImage, disparity_topic,
                                 self.on_disparity, qos_profile_sensor_data)
        self.create_subscription(String, "/vision/ask", self.on_ask, 10)
        threading.Thread(target=self.worker, daemon=True).start()
        if self.poll_enable:
            self.create_timer(self.poll_period, self.auto_poll)
        os.makedirs(RESULTS, exist_ok=True)
        self.get_logger().info(
            "Vision node ready: pipeline=%s, rectified stereo %s + %s; "
            "depth-only background poll %s every %.1f s"
            % (self.pipeline, left_topic, right_topic,
               "on" if self.poll_enable else "off", self.poll_period))
        # No model is configured at startup: the detector service is touched
        # only by an explicit /vision/ask, and the depth service on first poll.

    def ensure_depth_configured(self):
        """Select the depth backend once; the model may load on first request."""
        if self._depth_configured:
            return
        depth_client.configure(self.config)
        self._depth_configured = True

    def configure_host_models(self):
        """Select detector/depth models for an explicit /vision/ask only."""
        yolo_client.configure(self.config)
        if self.pipeline == vision_pipelines.STEREO_NET:
            self.ensure_depth_configured()

    def on_left(self, msg):
        with self.lock:
            if isinstance(self.latest, tuple):
                self.latest = (msg, self.latest[1])
            else:
                self.latest = (msg, None)

    def on_right(self, msg):
        with self.lock:
            if isinstance(self.latest, tuple):
                self.latest = (self.latest[0], msg)
            else:
                self.latest = (None, msg)

    def on_disparity(self, msg):
        with self.lock:
            self.disparity_history.append(msg)

    def on_ask(self, msg):
        try:
            request = json.loads(msg.data)
        except json.JSONDecodeError:
            request = {"target": msg.data}
        request.setdefault("id", str(int(time.time() * 1000)))
        # Only a real /vision/ask may invoke the toy detector; never let a
        # caller label a request "auto" to bypass the depth-only poll path.
        request["source"] = "ask"
        request["target"] = str(request.get("target", "")).strip()
        self.questions.put((request, self.get_clock().now()))

    def auto_poll(self):
        """Queue a depth-only refresh when no request is already in flight."""
        if not self.poll_enable or self._busy.is_set() or not self.questions.empty():
            return
        self._poll_count += 1
        request = {
            "id": "auto-%d-%d" % (int(time.time() * 1000), self._poll_count),
            "target": "",
            "source": "auto",
        }
        self.questions.put((request, self.get_clock().now()))

    def fresh_photo(self, asked_at):
        end = time.time() + FRESH_PHOTO_TIMEOUT
        while time.time() < end:
            with self.lock:
                snap = self.latest
            if (isinstance(snap, tuple) and snap[0] is not None
                    and snap[1] is not None):
                left_stamp = Time.from_msg(snap[0].header.stamp)
                right_stamp = Time.from_msg(snap[1].header.stamp)
                if left_stamp >= asked_at or right_stamp >= asked_at:
                    return snap
            time.sleep(0.05)
        return None

    @staticmethod
    def _stamp_seconds(msg):
        try:
            return Time.from_msg(msg.header.stamp).nanoseconds / 1e9
        except (AttributeError, TypeError, ValueError):
            return None

    def fresh_disparity(self, left_msg, right_msg=None):
        """Return the disparity measured from the pair vision just processed.

        ``stereo_image_proc`` keeps the left image's stamp on its disparity
        output. The two cameras are not hardware-synchronised, so a small stamp
        tolerance also accepts a right-eye stamp. A frame from a later pair is
        never substituted for the processed one.
        """
        wanted = [value for value in (self._stamp_seconds(left_msg),
                                      self._stamp_seconds(right_msg))
                  if value is not None]
        end = time.time() + FRESH_DEPTH_TIMEOUT
        while time.time() < end:
            with self.lock:
                snapshots = list(self.disparity_history)
            if not wanted:
                if snapshots:
                    return snapshots[-1]
            else:
                best = None
                best_delta = DEPTH_STAMP_TOLERANCE
                for snap in snapshots:
                    stamp = self._stamp_seconds(snap)
                    if stamp is None:
                        continue
                    delta = min(abs(stamp - value) for value in wanted)
                    if delta <= best_delta:
                        best = snap
                        best_delta = delta
                if best is not None:
                    return best
            time.sleep(0.05)
        return None

    def _to_jpeg(self, msg):
        img = PilImage.frombytes("RGB", (msg.width, msg.height), bytes(msg.data))
        buf = io.BytesIO()
        img.save(buf, format="JPEG", quality=85)
        return buf.getvalue()

    def depth_grid_points(self, width, height):
        """Return ``(points, cols, rows)`` for a coarse map-sampling grid."""
        stride = max(1, self.depth_map_stride)
        cols = max(1, (int(width) + stride - 1) // stride)
        rows = max(1, (int(height) + stride - 1) // stride)
        while cols * rows > MAX_DEPTH_GRID_POINTS:
            stride += 1
            cols = max(1, (int(width) + stride - 1) // stride)
            rows = max(1, (int(height) + stride - 1) // stride)
        points = [
            [int((col + 0.5) * width / cols),
             int((row + 0.5) * height / rows)]
            for row in range(rows) for col in range(cols)
        ]
        return points, cols, rows

    def depth_only_result(self, request, asked_at):
        """Ask only the depth service and build a map payload; no toy detector."""
        result = {
            "id": request["id"],
            "target": "",
            "source": "auto",
            "pipeline": "depth-only",
            "depth_only": True,
            "models": [],
            "stereo": True,
        }
        try:
            photo = self.fresh_photo(asked_at)
            if photo is None:
                result["depth_map_error"] = (
                    "No new rectified stereo photo for depth refresh")
                return result

            left_msg, right_msg = photo
            width, height = int(left_msg.width), int(left_msg.height)
            points, cols, rows = self.depth_grid_points(width, height)
            jpegs = [self._to_jpeg(left_msg), self._to_jpeg(right_msg)]
            self.ensure_depth_configured()
            sampled = depth_client.sample_grid(jpegs[0], jpegs[1], points,
                                               self.config)

            intrinsics = vision_config.eye_intrinsics(
                self.config, "left", width, height)
            fx = float(intrinsics["fx"])
            baseline = float(vision_config.get(
                self.config, "camera", "baseline_m", default=0.08))
            min_depth = float(vision_config.get(
                self.config, "camera", "depth_min_m", default=0.0))
            max_depth = float(vision_config.get(
                self.config, "camera", "depth_max_m", default=0.0))
            if self.depth_map_max_range > 0:
                max_depth = (min(max_depth, self.depth_map_max_range)
                             if max_depth > 0 else self.depth_map_max_range)

            depths = []
            for disparity in sampled.get("disparities", []):
                value = None
                try:
                    corrected = float(disparity)
                except (TypeError, ValueError):
                    corrected = 0.0
                if corrected > 0 and fx > 0 and baseline > 0:
                    candidate = fx * baseline / corrected
                    if candidate >= min_depth and candidate <= max_depth:
                        value = candidate
                depths.append(value)

            result["depth_map"] = depth_map.encode(
                cols, rows, depths, [True] * len(depths),
                fx, intrinsics["fy"], intrinsics["cx"], intrinsics["cy"],
                baseline, image_width=width, image_height=height,
                min_depth_m=min_depth, max_depth_m=max_depth,
                stamp=disparity_depth._stamp_dict(
                    getattr(left_msg, "header", None)))
            result["depth_model"] = sampled.get("model")
            result["depth_sample_count"] = sampled.get("sample_count")
            result["depth_valid_count"] = sampled.get("valid_count")
        except Exception as error:
            result["depth_map_error"] = "Depth-only refresh failed: %s" % error
        return result

    def _answer_ask(self, request, asked_at):
        """Run the configured toy-detection pipeline for an explicit ask."""
        result = {
            "id": request["id"],
            "target": request["target"],
            "source": "ask",
            "pipeline": self.pipeline,
            "models": [],
            "stereo": True,
            "image_source": "rectified_color",
        }
        try:
            photo = self.fresh_photo(asked_at)
            if photo is None:
                result["error"] = (
                    "No new rectified stereo photo. Is the stereo pipeline running?")
            else:
                left_msg, right_msg = photo
                jpegs = [self._to_jpeg(left_msg), self._to_jpeg(right_msg)]
                result["image"] = self.save(left_msg, request["id"])
                disparity = self.fresh_disparity(left_msg, right_msg)
                if disparity is not None:
                    try:
                        result["depth_map"] = disparity_depth.encode_disparity(
                            disparity, self.config,
                            stride=self.depth_map_stride,
                            block=self.depth_map_block,
                            max_depth_m=self.depth_map_max_range)
                    except Exception as depth_error:
                        result["depth_map_error"] = str(depth_error)
                else:
                    result["depth_map_error"] = (
                        "No disparity frame matched this stereo pair")
                self.configure_host_models()
                entries = vision_pipelines.run_pipeline(
                    self.pipeline, request["target"],
                    jpegs[0], jpegs[1], self.config)
                result["results"] = entries
                result["models"] = [entry.get("model", "unknown")
                                    for entry in entries]
                if len(entries) == 1:
                    single = entries[0]
                    for key in TOP_LEVEL_KEYS:
                        if key in single:
                            result[key] = single[key]
        except Exception as error:
            result["error"] = f"Vision node error: {error}"
        return result

    def worker(self):
        while rclpy.ok():
            request, asked_at = self.questions.get()
            self._busy.set()
            source = request.get("source", "ask")
            try:
                if source == "auto":
                    result = self.depth_only_result(request, asked_at)
                else:
                    result = self._answer_ask(request, asked_at)
            except Exception as error:
                result = {
                    "id": request["id"], "source": source,
                    "error": f"Vision node error: {error}",
                }
            finally:
                try:
                    self.result_pub.publish(String(data=json.dumps(result)))
                    if source == "auto":
                        grid = result.get("depth_map") or {}
                        self.get_logger().info(
                            "[depth-only] %s grid %sx%s, %s/%s valid samples%s"
                            % (result.get("depth_model") or "depth service",
                               grid.get("width", "?"), grid.get("height", "?"),
                               result.get("depth_valid_count", 0),
                               result.get("depth_sample_count", 0),
                               "; " + result["depth_map_error"]
                               if result.get("depth_map_error") else ""))
                    else:
                        self.get_logger().info(
                            "[%s] %s produced %d answer(s)"
                            % (request["target"] or "scene", self.pipeline,
                               len(result.get("results", []))))
                finally:
                    self._busy.clear()

    def save(self, msg, request_id):
        os.makedirs(RESULTS, exist_ok=True)
        name = f"{time.strftime('%Y%m%d_%H%M%S')}_{request_id[-6:]}.jpg"
        with open(os.path.join(RESULTS, name), "wb") as f:
            f.write(self._to_jpeg(msg))
        return os.path.join("vision", "results", "images", name)


def main():
    rclpy.init()
    node = VisionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

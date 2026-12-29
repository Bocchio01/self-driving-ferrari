#!/usr/bin/env python3

import json
import math
import os
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import cv2
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rcl_interfaces.msg import Log
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, LaserScan
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from tf2_ros import Buffer, TransformListener

from ferrari_control.msg import TrackingError
from ferrari_control.srv import SetMode
from ferrari_planning.msg import Trajectory
from ferrari_vehicle.msg import VehicleStatus

LEASE_S = 3.0
LOG_BUFFER = 3000
GRID_LAYERS = ("map", "local_costmap", "global_costmap")
STATIC_FILES = {
    "/": ("index.html", "text/html; charset=utf-8"),
    "/index.html": ("index.html", "text/html; charset=utf-8"),
    "/style.css": ("style.css", "text/css; charset=utf-8"),
    "/util.js": ("util.js", "text/javascript; charset=utf-8"),
    "/app.js": ("app.js", "text/javascript; charset=utf-8"),
    "/map.js": ("map.js", "text/javascript; charset=utf-8"),
    "/charts.js": ("charts.js", "text/javascript; charset=utf-8"),
    "/logs.js": ("logs.js", "text/javascript; charset=utf-8"),
}


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def finite(value):
    return value if value is not None and math.isfinite(value) else None


def map_image(data):
    image = np.full(data.shape, 128, dtype=np.uint8)
    image[(data >= 0) & (data < 65)] = 235
    image[data >= 65] = 25
    return image


def costmap_image(data):
    image = np.zeros(data.shape + (4,), dtype=np.uint8)
    inflated = (data > 0) & (data < 99)
    ratio = data[inflated].astype(np.float32) / 98.0
    image[inflated] = np.stack([255 * (1.0 - ratio), np.zeros_like(ratio), 255 * ratio, 90 + 100 * ratio], axis=1).astype(np.uint8)
    image[data == 99] = (255, 220, 0, 210)
    image[data >= 100] = (200, 0, 255, 230)
    return image


class DashboardNode(Node):
    def __init__(self):
        super().__init__("dashboard_node")
        self.port = self.declare_parameter("port", 8080).value
        self.host = self.declare_parameter("host", "0.0.0.0").value
        camera_topic = self.declare_parameter("camera_topic", "/sensing/camera/image_raw/compressed").value
        self.footprint = {
            "front": self.declare_parameter("footprint_front", 0.307).value,
            "rear": self.declare_parameter("footprint_rear", 0.069).value,
            "width": self.declare_parameter("footprint_width", 0.170).value,
        }

        self.lock = threading.Lock()
        self.frame = "map"
        self.pose = None
        self.speed = 0.0
        self.yaw_rate = 0.0
        self.command = (0.0, 0.0)
        self.tracking = None
        self.tracking_stamp = 0.0
        self.mode = None
        self.modes = []
        self.vehicle = None
        self.vehicle_stamp = 0.0
        self.goal = None
        self.message = {"id": 0, "text": "", "ok": True}
        self.logs = deque(maxlen=LOG_BUFFER)
        self.log_seq = 0
        self.session = int(time.time())

        self.wanted = {}
        self.subscriptions_by_layer = {}
        self.data = {}
        self.data_stamp = {}
        self.grid_version = 0
        self.camera_frame = None
        self.camera_stamp = 0.0

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        log_qos = QoSProfile(depth=500, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)

        self.layers = {
            "map": (OccupancyGrid, "/mapping/map", latched, lambda m: self.on_grid("map", m, map_image)),
            "local_costmap": (OccupancyGrid, "/mapping/local_costmap_view", 1, lambda m: self.on_grid("local_costmap", m, costmap_image)),
            "global_costmap": (OccupancyGrid, "/mapping/global_costmap_view", latched, lambda m: self.on_grid("global_costmap", m, costmap_image)),
            "scan": (LaserScan, "/sensing/lidar/scan", qos_profile_sensor_data, lambda m: self.store("scan", m)),
            "global_path": (Path, "/planning/global_path", latched, lambda m: self.on_path("global_path", m)),
            "local_path": (Path, "/planning/local_path", 10, lambda m: self.on_path("local_path", m)),
            "trajectory": (Trajectory, "/planning/local_trajectory", 10, self.on_trajectory),
            "camera": (CompressedImage, camera_topic, qos_profile_sensor_data, self.on_camera),
        }

        self.create_subscription(Odometry, "/localization/odom", self.on_odom, 10)
        self.create_subscription(TrackingError, "/control/tracking_error", self.on_tracking_error, 10)
        self.create_subscription(String, "/control/mode", self.on_mode, latched)
        self.create_subscription(String, "/control/available_modes", self.on_modes, latched)
        self.create_subscription(AckermannDriveStamped, "/vehicle/ackermann_cmd", self.on_command, 10)
        self.create_subscription(VehicleStatus, "/vehicle/status", self.on_vehicle_status, qos_profile_sensor_data)
        self.create_subscription(PoseStamped, "/goal_pose", self.on_goal, 10)
        self.create_subscription(Log, "/rosout", self.on_log, log_qos)

        self.goal_pub = self.create_publisher(PoseStamped, "/goal_pose", 10)
        self.mode_client = self.create_client(SetMode, "/control/set_mode")
        self.actuators_client = self.create_client(SetBool, "/vehicle/set_actuators")

        self.create_timer(0.1, self.update_pose)
        self.create_timer(0.2, self.update_subscriptions)

    def on_odom(self, msg):
        with self.lock:
            self.speed = msg.twist.twist.linear.x
            self.yaw_rate = msg.twist.twist.angular.z

    def on_tracking_error(self, msg):
        with self.lock:
            self.tracking = msg
            self.tracking_stamp = time.time()

    def on_command(self, msg):
        with self.lock:
            self.command = (msg.drive.speed, msg.drive.steering_angle)

    def on_mode(self, msg):
        with self.lock:
            self.mode = msg.data

    def on_modes(self, msg):
        with self.lock:
            self.modes = [name for name in msg.data.split(",") if name]

    def on_vehicle_status(self, msg):
        with self.lock:
            self.vehicle = {"armed": msg.armed, "impact_count": msg.impact_count, "last_impact_g": finite(msg.last_impact_g)}
            self.vehicle_stamp = time.time()

    def on_goal(self, msg):
        with self.lock:
            self.goal = {"x": msg.pose.position.x, "y": msg.pose.position.y, "yaw": yaw_of(msg.pose.orientation), "frame": msg.header.frame_id or "map"}

    def on_log(self, msg):
        with self.lock:
            self.log_seq += 1
            self.logs.append({"seq": self.log_seq, "t": msg.stamp.sec + msg.stamp.nanosec * 1e-9, "level": msg.level, "node": msg.name, "text": msg.msg})

    def logs_since(self, seq):
        with self.lock:
            entries = [entry for entry in self.logs if entry["seq"] > seq]
            return {"session": self.session, "seq": self.log_seq, "entries": entries}

    def request_layers(self, names):
        now = time.time()
        with self.lock:
            for name in names:
                if name in self.layers:
                    self.wanted[name] = now

    def is_wanted(self, name):
        with self.lock:
            return time.time() - self.wanted.get(name, 0.0) < LEASE_S

    def update_subscriptions(self):
        for name, (msg_type, topic, qos, callback) in self.layers.items():
            wanted = self.is_wanted(name)
            subscription = self.subscriptions_by_layer.get(name)
            if wanted and subscription is None:
                self.subscriptions_by_layer[name] = self.create_subscription(msg_type, topic, callback, qos)
            elif not wanted and subscription is not None:
                self.destroy_subscription(subscription)
                del self.subscriptions_by_layer[name]
                with self.lock:
                    self.data.pop(name, None)
                    if name == "camera":
                        self.camera_frame = None
                        self.camera_stamp = 0.0

    def store(self, name, value):
        with self.lock:
            self.data[name] = value
            self.data_stamp[name] = time.time()

    def on_camera(self, msg):
        with self.lock:
            self.camera_frame = bytes(msg.data)
            self.camera_stamp = time.time()

    def on_path(self, name, msg):
        step = max(1, len(msg.poses) // 300)
        poses = list(msg.poses[::step])
        if msg.poses and (len(msg.poses) - 1) % step:
            poses.append(msg.poses[-1])
        points = [(p.pose.position.x, p.pose.position.y) for p in poses]
        self.store(name, {"frame": msg.header.frame_id, "points": points})

    def on_trajectory(self, msg):
        points = [(p.pose.position.x, p.pose.position.y, yaw_of(p.pose.orientation)) for p in msg.points]
        self.store("trajectory", {"frame": msg.header.frame_id, "points": points})

    def on_grid(self, name, msg, to_image):
        if msg.info.width == 0 or msg.info.height == 0:
            return
        data = np.array(msg.data, dtype=np.int8).reshape(msg.info.height, msg.info.width)
        ok, encoded = cv2.imencode(".png", cv2.flip(to_image(data), 0))
        if not ok:
            return
        self.grid_version += 1
        self.store(name, {
            "version": f"{self.session}-{self.grid_version}",
            "png": encoded.tobytes(),
            "frame": msg.header.frame_id,
            "x": msg.info.origin.position.x,
            "y": msg.info.origin.position.y,
            "yaw": yaw_of(msg.info.origin.orientation),
            "width": msg.info.width * msg.info.resolution,
            "height": msg.info.height * msg.info.resolution,
        })

    def lookup(self, target, source):
        try:
            return self.tf_buffer.lookup_transform(target, source, rclpy.time.Time()).transform
        except Exception:
            return None

    def planar_transform(self, source):
        if not source or source == self.frame:
            return (0.0, 0.0, 0.0)
        t = self.lookup(self.frame, source)
        if t is None:
            return None
        return (t.translation.x, t.translation.y, yaw_of(t.rotation))

    def transform_points(self, item):
        if item is None:
            return []
        transform = self.planar_transform(item["frame"])
        if transform is None:
            return []
        tx, ty, yaw = transform
        c, s = math.cos(yaw), math.sin(yaw)
        return [[round(tx + c * p[0] - s * p[1], 3), round(ty + s * p[0] + c * p[1], 3)] + [p[2] + yaw for _ in p[2:]] for p in item["points"]]

    def update_pose(self):
        transform = self.lookup("map", "base_link")
        frame = "map"
        if transform is None:
            transform = self.lookup("odom", "base_link")
            frame = "odom"
        pose = None
        if transform is not None:
            pose = {"x": transform.translation.x, "y": transform.translation.y, "yaw": yaw_of(transform.rotation)}
        with self.lock:
            self.frame = frame
            self.pose = pose

    def scan_points(self, scan):
        laser = self.lookup(self.frame, scan.header.frame_id or "lidar_link")
        if laser is None:
            return []
        q = laser.rotation
        r00, r01 = 1.0 - 2.0 * (q.y * q.y + q.z * q.z), 2.0 * (q.x * q.y - q.z * q.w)
        r10, r11 = 2.0 * (q.x * q.y + q.z * q.w), 1.0 - 2.0 * (q.x * q.x + q.z * q.z)
        points = []
        for i in range(0, len(scan.ranges), 2):
            r = scan.ranges[i]
            if math.isfinite(r) and scan.range_min < r < scan.range_max:
                a = scan.angle_min + i * scan.angle_increment
                px, py = r * math.cos(a), r * math.sin(a)
                points.append([round(laser.translation.x + r00 * px + r01 * py, 2), round(laser.translation.y + r10 * px + r11 * py, 2)])
        return points

    def snapshot(self):
        now = time.time()
        with self.lock:
            items = dict(self.data)
            stamps = dict(self.data_stamp)
            pose = self.pose
            tracking = self.tracking if now - self.tracking_stamp < 1.0 else None
            state = {
                "time": now,
                "frame": self.frame,
                "pose": pose,
                "speed": finite(self.speed),
                "yaw_rate": finite(self.yaw_rate),
                "cmd_speed": finite(self.command[0]),
                "cmd_steer": finite(self.command[1]),
                "mode": self.mode,
                "modes": self.modes,
                "vehicle": self.vehicle if now - self.vehicle_stamp < 1.0 else None,
                "message": self.message,
                "footprint": self.footprint,
                "camera": now - self.camera_stamp < 2.0,
                "goal": self.goal,
            }

        for name in ("target_speed", "lateral_error", "heading_error", "longitudinal_error"):
            state[name] = finite(getattr(tracking, name)) if tracking is not None else None

        if state["goal"] is not None:
            goal = state["goal"]
            points = self.transform_points({"frame": goal["frame"], "points": [(goal["x"], goal["y"], goal["yaw"])]})
            state["goal"] = {"x": points[0][0], "y": points[0][1], "yaw": points[0][2]} if points else None

        for name, max_age in (("local_path", 2.0), ("trajectory", 1.0)):
            if now - stamps.get(name, 0.0) > max_age:
                items.pop(name, None)

        for name in ("global_path", "local_path", "trajectory"):
            state[name] = self.transform_points(items.get(name))

        state["desired"] = None
        if pose is not None and state["trajectory"]:
            x, y, yaw = min(state["trajectory"], key=lambda p: (p[0] - pose["x"]) ** 2 + (p[1] - pose["y"]) ** 2)
            state["desired"] = {"x": x, "y": y, "yaw": yaw}

        scan = items.get("scan")
        state["scan"] = self.scan_points(scan) if scan is not None and now - stamps.get("scan", 0.0) < 2.0 else []

        state["grids"] = {}
        for name in GRID_LAYERS:
            grid = items.get(name)
            if grid is None:
                continue
            points = self.transform_points({"frame": grid["frame"], "points": [(grid["x"], grid["y"], grid["yaw"])]})
            if points:
                state["grids"][name] = {"version": grid["version"], "x": points[0][0], "y": points[0][1], "yaw": points[0][2], "width": grid["width"], "height": grid["height"]}
        return state

    def grid_png(self, name):
        with self.lock:
            grid = self.data.get(name)
        return grid["png"] if name in GRID_LAYERS and grid is not None else None

    def report(self, text, ok):
        with self.lock:
            self.message = {"id": self.message["id"] + 1, "text": text, "ok": ok}

    def publish_goal(self, x, y, yaw):
        msg = PoseStamped()
        msg.header.frame_id = self.frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x = float(x)
        msg.pose.position.y = float(y)
        msg.pose.orientation.z = math.sin(float(yaw) / 2.0)
        msg.pose.orientation.w = math.cos(float(yaw) / 2.0)
        self.goal_pub.publish(msg)
        self.report("Goal sent", True)

    def call(self, client, request, label):
        if not client.service_is_ready():
            self.report(f"{label}: service not available", False)
            return

        def done(future):
            try:
                result = future.result()
                self.report(result.message or f"{label}: {'ok' if result.success else 'failed'}", result.success)
            except Exception as error:
                self.report(f"{label}: {error}", False)

        client.call_async(request).add_done_callback(done)


def make_handler(node, files):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def send_bytes(self, body, content_type, status=200):
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def send_json(self, value, status=200):
            self.send_bytes(json.dumps(value).encode(), "application/json", status)

        def do_GET(self):
            url = urlparse(self.path)
            query = parse_qs(url.query)
            if url.path in STATIC_FILES:
                name, content_type = STATIC_FILES[url.path]
                self.send_bytes(files[name], content_type)
            elif url.path == "/api/state":
                node.request_layers(query.get("layers", [""])[0].split(","))
                self.send_json(node.snapshot())
            elif url.path == "/api/logs":
                since = query.get("since", ["0"])[0]
                self.send_json(node.logs_since(int(since) if since.isdigit() else 0))
            elif url.path.startswith("/grid/"):
                png = node.grid_png(url.path[len("/grid/"):].removesuffix(".png"))
                if png is None:
                    self.send_bytes(b"", "image/png", 404)
                else:
                    self.send_bytes(png, "image/png")
            elif url.path == "/camera.mjpg":
                self.stream_camera()
            else:
                self.send_bytes(b"not found", "text/plain", 404)

        def stream_camera(self):
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            last = 0.0
            try:
                while rclpy.ok() and node.is_wanted("camera"):
                    frame, stamp = node.camera_frame, node.camera_stamp
                    if frame is not None and stamp != last:
                        last = stamp
                        self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: " + str(len(frame)).encode() + b"\r\n\r\n" + frame + b"\r\n")
                    time.sleep(0.03)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def do_POST(self):
            if self.headers.get("Content-Type") != "application/json":
                self.send_json({"error": "expected application/json"}, 415)
                return
            try:
                body = json.loads(self.rfile.read(int(self.headers.get("Content-Length", 0))) or b"{}")
                if self.path == "/api/goal":
                    node.publish_goal(body["x"], body["y"], body.get("yaw", 0.0))
                elif self.path == "/api/set_mode":
                    node.call(node.mode_client, SetMode.Request(mode=str(body["mode"])), "Controller")
                elif self.path == "/api/set_actuators":
                    if not isinstance(body["armed"], bool):
                        raise ValueError("armed must be a boolean")
                    node.call(node.actuators_client, SetBool.Request(data=body["armed"]), "Actuators")
                else:
                    self.send_json({"error": "not found"}, 404)
                    return
            except (KeyError, TypeError, ValueError) as error:
                self.send_json({"error": str(error)}, 400)
                return
            self.send_json({})

    return Handler


def main(args=None):
    rclpy.init(args=args)
    node = DashboardNode()
    public = os.path.join(get_package_share_directory("ferrari_dashboard"), "public")
    files = {}
    for name, _ in STATIC_FILES.values():
        with open(os.path.join(public, name), "rb") as f:
            files[name] = f.read()

    server = ThreadingHTTPServer((node.host, node.port), make_handler(node, files))
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    node.get_logger().info(f"Ferrari dashboard on http://{node.host}:{node.port}")

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

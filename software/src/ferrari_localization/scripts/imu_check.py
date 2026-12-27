#!/usr/bin/env python3
import numpy as np
import rclpy
from geometry_msgs.msg import Point, TransformStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

GRAVITY = 9.80665
BASE_FRAME = "base_link"
WORLD_FRAME = "imu_check_world"
BODY_FRAME = "imu_check_body"


def multiply(a, b):
    return np.array([
        a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
        a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
        a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
        a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
    ])


def from_rotation_vector(v):
    angle = np.linalg.norm(v)
    if angle < 1e-12:
        return np.array([1.0, 0.0, 0.0, 0.0])
    return np.concatenate(([np.cos(angle / 2)], np.sin(angle / 2) * v / angle))


def matrix(q):
    w, x, y, z = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def angles(q):
    r = matrix(q)
    roll = np.arctan2(r[2, 1], r[2, 2])
    pitch = -np.arcsin(np.clip(r[2, 0], -1.0, 1.0))
    yaw = np.arctan2(r[1, 0], r[0, 0])
    return np.degrees([roll, pitch, yaw])


def word(value, positive, negative, threshold):
    if value > threshold:
        return positive
    if value < -threshold:
        return negative
    return "-"


class ImuCheck(Node):
    def __init__(self):
        super().__init__("imu_check")
        self.mounting = None
        self.q = None
        self.bias = np.zeros(3)
        self.samples = []
        self.last_stamp = None
        self.accel = np.zeros(3)
        self.rate = np.zeros(3)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.broadcaster = TransformBroadcaster(self)
        self.publisher = self.create_publisher(MarkerArray, "/imu_check/markers", 1)
        self.create_subscription(Imu, "/vehicle/imu_raw", self.imu_callback, qos_profile_sensor_data)
        self.create_timer(1.0 / 30.0, self.draw)
        self.create_timer(1.0, self.report)

    def imu_callback(self, msg):
        if self.mounting is None and not self.lookup_mounting(msg.header.frame_id):
            return

        a = msg.linear_acceleration
        w = msg.angular_velocity
        self.accel = self.mounting @ np.array([a.x, a.y, a.z])
        self.rate = self.mounting @ np.array([w.x, w.y, w.z])
        stamp = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec

        if self.q is None:
            self.initialise(stamp)
            return

        dt = stamp - self.last_stamp
        self.last_stamp = stamp
        if not 0.0 < dt < 0.5:
            return

        rotation = (self.rate - self.bias) * dt
        norm = np.linalg.norm(self.accel)
        if abs(norm - GRAVITY) < 1.0:
            up = matrix(self.q).T @ np.array([0.0, 0.0, 1.0])
            rotation += np.cross(self.accel / norm, up) * dt
        self.q = multiply(self.q, from_rotation_vector(rotation))
        self.q /= np.linalg.norm(self.q)

    def lookup_mounting(self, frame):
        try:
            r = self.buffer.lookup_transform(BASE_FRAME, frame, rclpy.time.Time()).transform.rotation
        except TransformException as error:
            self.get_logger().warning(f"Waiting for {BASE_FRAME} -> {frame}: {error}", throttle_duration_sec=3.0)
            return False
        self.mounting = matrix([r.w, r.x, r.y, r.z])
        self.get_logger().info(f"Mounting from URDF ({frame} in {BASE_FRAME}):\n{np.round(self.mounting, 3)}")
        self.get_logger().info("Keep the car still and level for 2 seconds")
        return True

    def initialise(self, stamp):
        self.samples.append((stamp, self.accel, self.rate))
        if stamp - self.samples[0][0] < 2.0:
            return

        accel = np.mean([s[1] for s in self.samples], axis=0)
        self.bias = np.mean([s[2] for s in self.samples], axis=0)
        up = accel / np.linalg.norm(accel)
        axis = np.cross(up, [0.0, 0.0, 1.0])
        sine = np.linalg.norm(axis)
        angle = np.arctan2(sine, up[2])
        axis = axis / sine if sine > 1e-9 else np.array([1.0, 0.0, 0.0])
        self.q = from_rotation_vector(axis * angle)
        self.last_stamp = stamp
        self.get_logger().info(
            f"At rest, in {BASE_FRAME}: accel {np.round(accel, 2)} m/s^2 (expected about [0, 0, +9.8]), "
            f"gyro bias {np.round(self.bias, 4)} rad/s")

    def description(self):
        roll, pitch, yaw = angles(self.q)
        return (
            f"yaw {yaw:+6.1f} deg   turning: {word(self.rate[2] - self.bias[2], 'LEFT', 'RIGHT', 0.3)}\n"
            f"pitch {pitch:+6.1f} deg   nose: {word(pitch, 'DOWN', 'UP', 8.0)}\n"
            f"roll {roll:+6.1f} deg   leaning: {word(roll, 'RIGHT', 'LEFT', 8.0)}\n"
            f"accel x {self.accel[0]:+5.1f}  y {self.accel[1]:+5.1f}  z {self.accel[2]:+5.1f} m/s^2"
        )

    def report(self):
        if self.q is not None:
            self.get_logger().info(" | ".join(self.description().split("\n")))

    def marker(self, ident, kind, scale, color, position=(0.0, 0.0, 0.0), frame=BODY_FRAME):
        marker = Marker()
        marker.header.frame_id = frame
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = "imu_check"
        marker.id = ident
        marker.type = kind
        marker.frame_locked = True
        marker.scale.x, marker.scale.y, marker.scale.z = scale
        marker.color.r, marker.color.g, marker.color.b = color
        marker.color.a = 1.0
        marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = position
        marker.pose.orientation.w = 1.0
        return marker

    def arrow(self, ident, vector, color):
        marker = self.marker(ident, Marker.ARROW, (0.012, 0.025, 0.03), color)
        marker.points = [Point(), Point(x=float(vector[0]), y=float(vector[1]), z=float(vector[2]))]
        return marker

    def draw(self):
        if self.q is None:
            return

        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = WORLD_FRAME
        transform.child_frame_id = BODY_FRAME
        rotation = transform.transform.rotation
        rotation.w, rotation.x, rotation.y, rotation.z = (float(v) for v in self.q)
        self.broadcaster.sendTransform(transform)

        text = self.marker(5, Marker.TEXT_VIEW_FACING, (0.0, 0.0, 0.025), (1.0, 1.0, 1.0), (0.0, 0.0, 0.32), WORLD_FRAME)
        text.text = self.description()
        self.publisher.publish(MarkerArray(markers=[
            self.marker(0, Marker.CUBE, (0.36, 0.16, 0.05), (0.75, 0.05, 0.05)),
            self.marker(1, Marker.CUBE, (0.05, 0.16, 0.055), (1.0, 1.0, 1.0), (0.165, 0.0, 0.0)),
            self.marker(2, Marker.CUBE, (0.36, 0.012, 0.056), (0.1, 0.8, 0.1), (0.0, 0.08, 0.0)),
            self.arrow(3, self.accel * 0.02, (1.0, 0.85, 0.0)),
            self.arrow(4, (self.rate - self.bias) * 0.08, (0.9, 0.1, 0.9)),
            text,
        ]))


def main():
    rclpy.init()
    try:
        rclpy.spin(ImuCheck())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
import math
from typing import Tuple

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy

from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu


def normalize_quat(x: float, y: float, z: float, w: float) -> Tuple[float, float, float, float]:
    """Return a unit quaternion. If invalid, return identity."""
    n2 = x*x + y*y + z*z + w*w
    if (not math.isfinite(n2)) or n2 < 1e-12:
        return 0.0, 0.0, 0.0, 1.0
    inv = 1.0 / math.sqrt(n2)
    return x * inv, y * inv, z * inv, w * inv


class QuaternionNormalizer(Node):
    """
    Subscribes to an input topic, normalizes orientation quaternion, republishes to output topic.
    Supported types: PoseStamped, PoseWithCovarianceStamped, Odometry, Imu
    """

    def __init__(self):
        super().__init__("quaternion_normalizer")

        self.declare_parameter("input", "/in")
        self.declare_parameter("output", "/out")
        self.declare_parameter("msg_type", "Odometry")  # PoseStamped | PoseWithCovarianceStamped | Odometry | Imu
        self.declare_parameter("warn_threshold", 1e-3)  # warn if |norm^2 - 1| > threshold
        self.declare_parameter("copy_header_stamp", True)

        in_topic = self.get_parameter("input").get_parameter_value().string_value
        out_topic = self.get_parameter("output").get_parameter_value().string_value
        msg_type = self.get_parameter("msg_type").get_parameter_value().string_value
        self.warn_threshold = float(self.get_parameter("warn_threshold").value)

        # QoS: reasonable default for pose/odom/imu
        qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self._type = msg_type.strip()

        if self._type == "PoseStamped":
            self.sub = self.create_subscription(PoseStamped, in_topic, self._cb_pose_stamped, qos)
            self.pub = self.create_publisher(PoseStamped, out_topic, qos)
        elif self._type == "PoseWithCovarianceStamped":
            self.sub = self.create_subscription(PoseWithCovarianceStamped, in_topic, self._cb_pose_cov, qos)
            self.pub = self.create_publisher(PoseWithCovarianceStamped, out_topic, qos)
        elif self._type == "Odometry":
            self.sub = self.create_subscription(Odometry, in_topic, self._cb_odom, qos)
            self.pub = self.create_publisher(Odometry, out_topic, qos)
        elif self._type == "Imu":
            # IMU is often BEST_EFFORT; but keep RELIABLE unless you need otherwise
            self.sub = self.create_subscription(Imu, in_topic, self._cb_imu, qos)
            self.pub = self.create_publisher(Imu, out_topic, qos)
        else:
            raise RuntimeError(f"Unsupported msg_type='{self._type}'. Use: PoseStamped | PoseWithCovarianceStamped | Odometry | Imu")

        self.get_logger().info(
            f"Normalizing quaternions: {in_topic} ({self._type}) -> {out_topic}"
        )

    def _warn_if_needed(self, x: float, y: float, z: float, w: float):
        n2 = x*x + y*y + z*z + w*w
        if (not math.isfinite(n2)) or abs(n2 - 1.0) > self.warn_threshold:
            self.get_logger().warn(f"Unnormalized quaternion detected: norm^2={n2:.6f} (x,y,z,w)=({x:.6g},{y:.6g},{z:.6g},{w:.6g})")

    def _fix_orientation(self, q):
        # q has fields x,y,z,w
        self._warn_if_needed(q.x, q.y, q.z, q.w)
        q.x, q.y, q.z, q.w = normalize_quat(q.x, q.y, q.z, q.w)

    def _cb_pose_stamped(self, msg: PoseStamped):
        self._fix_orientation(msg.pose.orientation)
        self.pub.publish(msg)

    def _cb_pose_cov(self, msg: PoseWithCovarianceStamped):
        self._fix_orientation(msg.pose.pose.orientation)
        self.pub.publish(msg)

    def _cb_odom(self, msg: Odometry):
        self._fix_orientation(msg.pose.pose.orientation)
        self.pub.publish(msg)

    def _cb_imu(self, msg: Imu):
        self._fix_orientation(msg.orientation)
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = QuaternionNormalizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

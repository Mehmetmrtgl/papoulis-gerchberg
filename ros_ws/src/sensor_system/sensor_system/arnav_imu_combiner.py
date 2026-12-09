#!/usr/bin/env python3
import math
import heapq
from typing import Any, List, Tuple

import rclpy
from rclpy.node import Node

from builtin_interfaces.msg import Time
from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus
from std_msgs.msg import Float64MultiArray

from ardiclabs_arnav_msgs.msg import Ins


def time_from_unix_ns(unix_ns: int) -> Time:
    t = Time()
    if unix_ns < 0:
        unix_ns = 0
    t.sec = int(unix_ns // 1_000_000_000)
    t.nanosec = int(unix_ns % 1_000_000_000)
    return t


def time_to_ns(t: Time) -> int:
    return int(t.sec) * 1_000_000_000 + int(t.nanosec)


def ns_to_time(ns: int) -> Time:
    if ns < 0:
        ns = 0
    t = Time()
    t.sec = int(ns // 1_000_000_000)
    t.nanosec = int(ns % 1_000_000_000)
    return t


def add_time_offset(stamp: Time, offset_sec: float) -> Time:
    base_ns = time_to_ns(stamp)
    off_ns = int(offset_sec * 1_000_000_000)
    return ns_to_time(base_ns + off_ns)


def quat_from_rpy(roll: float, pitch: float, yaw: float):
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)

    qw = cr * cp * cy + sr * sp * sy
    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy

    n2 = qx * qx + qy * qy + qz * qz + qw * qw
    if n2 <= 0.0 or not math.isfinite(n2):
        return 0.0, 0.0, 0.0, 1.0
    inv = 1.0 / math.sqrt(n2)
    return qx * inv, qy * inv, qz * inv, qw * inv


class InsAdapter(Node):
    """
    Adapts ardiclabs_arnav_msgs/Ins -> sensor_msgs/Imu + sensor_msgs/NavSatFix

    Adds time correction:
      - output header.stamp = input_stamp + time_offset_sec
      - messages are buffered and only published when node clock >= corrected stamp
        (works for sim time and wall time)
    """

    def __init__(self):
        super().__init__('ins_adapter')

        self.declare_parameter('ins_topic', '/ArdicLabs/Arnav/Gnss_Ins_data')
        self.declare_parameter('imu_topic', '/ins/imu')
        self.declare_parameter('fix_topic', '/ins/fix')
        self.declare_parameter('rtk_topic', '/arnav/rtk')
        self.declare_parameter('rtk_fix_topic', '/rtk/fix')

        self.declare_parameter('imu_frame_id', 'imu_link')
        self.declare_parameter('fix_frame_id', 'gps_link')

        self.declare_parameter('rpy_is_ned', True)
        self.declare_parameter('yaw_offset_rad', 0.0)

        # --- time correction ---
        self.declare_parameter('time_offset_sec', 0.0)
        self.declare_parameter('use_ins_time_stamp_ns', True)

        # Covariance defaults (tune later)
        self.declare_parameter('imu_orientation_stddev_rad', 0.05)  # ~3 deg
        self.declare_parameter('imu_angular_velocity_stddev_rad_s', 0.01)
        self.declare_parameter('imu_linear_accel_stddev_m_s2', 0.1)
        self.declare_parameter('gps_position_stddev_m', 3.0)

        self.ins_topic = self.get_parameter('ins_topic').value
        self.imu_topic = self.get_parameter('imu_topic').value
        self.fix_topic = self.get_parameter('fix_topic').value
        self.rtk_topic = self.get_parameter('rtk_topic').value
        self.rtk_fix_topic = self.get_parameter('rtk_fix_topic').value

        self.imu_frame_id = self.get_parameter('imu_frame_id').value
        self.fix_frame_id = self.get_parameter('fix_frame_id').value

        self.rpy_is_ned = bool(self.get_parameter('rpy_is_ned').value)
        self.yaw_offset = float(self.get_parameter('yaw_offset_rad').value)

        self.time_offset_sec = float(self.get_parameter('time_offset_sec').value)
        self.use_ins_time_stamp_ns = bool(self.get_parameter('use_ins_time_stamp_ns').value)

        # Read covariance params into attributes used by cb()
        self.ori_std = float(self.get_parameter('imu_orientation_stddev_rad').value)
        self.gyro_std = float(self.get_parameter('imu_angular_velocity_stddev_rad_s').value)
        self.acc_std = float(self.get_parameter('imu_linear_accel_stddev_m_s2').value)
        self.gps_std = float(self.get_parameter('gps_position_stddev_m').value)

        self.pub_imu = self.create_publisher(Imu, self.imu_topic, 50)
        self.pub_fix = self.create_publisher(NavSatFix, self.fix_topic, 10)
        self.pub_rtk_fix = self.create_publisher(NavSatFix, self.rtk_fix_topic, 10)

        self.sub = self.create_subscription(Ins, self.ins_topic, self.cb, 50)
        self.sub_rtk = self.create_subscription(Float64MultiArray, self.rtk_topic, self.rtk_cb, 10)

        # Priority queues: (publish_time_ns, seq, msg_obj, publisher)
        self._seq = 0
        self._pq: List[Tuple[int, int, Any, Any]] = []

        # Drain timer (fast enough to keep latency small)
        self._drain_timer = self.create_timer(0.005, self._drain_publish_queue)  # 200 Hz

        self.get_logger().info(
            f"Listening: {self.ins_topic}\nPublishing: {self.imu_topic}, {self.fix_topic}, {self.rtk_fix_topic}\n"
            f"rpy_is_ned={self.rpy_is_ned}, yaw_offset_rad={self.yaw_offset}\n"
            f"time_offset_sec={self.time_offset_sec}, use_ins_time_stamp_ns={self.use_ins_time_stamp_ns}\n"
            f"(Publishing uses node clock; sim time honored if use_sim_time=true)"
        )

    def _now_msg(self) -> Time:
        return self.get_clock().now().to_msg()

    def _choose_input_stamp(self, ins_msg: Ins) -> Time:
        """
        Pick a base timestamp:
          - Prefer ins_msg.time_stamp_ns if enabled and present
          - Else use node clock now (sim or wall)
        """
        if self.use_ins_time_stamp_ns and hasattr(ins_msg, 'time_stamp_ns'):
            try:
                v = float(ins_msg.time_stamp_ns)
                if math.isfinite(v):
                    return time_from_unix_ns(int(v))
            except Exception:
                pass
        return self._now_msg()

    def _enqueue_for_publish(self, corrected_stamp: Time, msg_obj: Any, publisher: Any):
        publish_ns = time_to_ns(corrected_stamp)
        self._seq += 1
        heapq.heappush(self._pq, (publish_ns, self._seq, msg_obj, publisher))

    def _drain_publish_queue(self):
        now_ns = time_to_ns(self._now_msg())
        # Publish everything whose corrected stamp time has arrived
        while self._pq and self._pq[0][0] <= now_ns:
            _, _, msg_obj, pub = heapq.heappop(self._pq)
            pub.publish(msg_obj)

    def rtk_cb(self, msg: Float64MultiArray):
        # Expect: [lat_deg, lon_deg, alt_m]
        if msg is None or msg.data is None or len(msg.data) < 3:
            return

        lat_deg = float(msg.data[0])
        lon_deg = float(msg.data[1])
        alt_m = float(msg.data[2])

        base_stamp = self._now_msg()
        corrected_stamp = add_time_offset(base_stamp, self.time_offset_sec)

        fix = NavSatFix()
        fix.header.stamp = corrected_stamp
        fix.header.frame_id = self.fix_frame_id

        fix.latitude = lat_deg
        fix.longitude = lon_deg
        fix.altitude = alt_m

        fix.status.service = NavSatStatus.SERVICE_GPS
        fix.status.status = NavSatStatus.STATUS_FIX

        fix.position_covariance = [
            self.gps_std * self.gps_std, 0.0, 0.0,
            0.0, self.gps_std * self.gps_std, 0.0,
            0.0, 0.0, (self.gps_std * 2.0) * (self.gps_std * 2.0),
        ]
        fix.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN

        self._enqueue_for_publish(corrected_stamp, fix, self.pub_rtk_fix)

    def cb(self, msg: Ins):
        # ----- Stamp -----
        base_stamp = self._choose_input_stamp(msg)
        corrected_stamp = add_time_offset(base_stamp, self.time_offset_sec)

        # ----- IMU -----
        imu = Imu()
        imu.header.stamp = corrected_stamp
        imu.header.frame_id = self.imu_frame_id

        # Orientation from INS roll/pitch/yaw
        roll = float(msg.roll_rad) if math.isfinite(float(msg.roll_rad)) else 0.0
        pitch = float(msg.pitch_rad) if math.isfinite(float(msg.pitch_rad)) else 0.0
        yaw = float(msg.yaw_rad) if math.isfinite(float(msg.yaw_rad)) else 0.0
        yaw += self.yaw_offset

        # Common NED -> ENU-ish practical conversion:
        # ENU_yaw = pi/2 - NED_yaw, ENU_pitch = -NED_pitch, roll same
        if self.rpy_is_ned:
            yaw = (math.pi / 2.0) - yaw
            pitch = -pitch

        # NOTE: keep your current "just yaw" example:
        qx, qy, qz, qw = quat_from_rpy(0.0, 0.0, yaw + math.pi)
        imu.orientation.x = qx
        imu.orientation.y = qy
        imu.orientation.z = qz
        imu.orientation.w = qw

        # TODO: fill these from msg if you have them.
        # gyro FRD -> FLU (your old code was remapping uninitialized zeros)
        # accel FRD -> FLU
        # If you DO have msg.gyro_* / msg.acc_* fields, map them here.

        # Covariances
        imu.orientation_covariance = [
            self.ori_std * self.ori_std, 0.0, 0.0,
            0.0, self.ori_std * self.ori_std, 0.0,
            0.0, 0.0, self.ori_std * self.ori_std,
        ]
        imu.angular_velocity_covariance = [
            self.gyro_std * self.gyro_std, 0.0, 0.0,
            0.0, self.gyro_std * self.gyro_std, 0.0,
            0.0, 0.0, self.gyro_std * self.gyro_std,
        ]
        imu.linear_acceleration_covariance = [
            self.acc_std * self.acc_std, 0.0, 0.0,
            0.0, self.acc_std * self.acc_std, 0.0,
            0.0, 0.0, self.acc_std * self.acc_std,
        ]

        self._enqueue_for_publish(corrected_stamp, imu, self.pub_imu)

        # ----- NavSatFix -----
        fix = NavSatFix()
        fix.header.stamp = corrected_stamp
        fix.header.frame_id = self.fix_frame_id

        if math.isfinite(float(msg.lat_rad)) and math.isfinite(float(msg.lon_rad)):
            fix.latitude = float(msg.lat_rad) * 180.0 / math.pi
            fix.longitude = float(msg.lon_rad) * 180.0 / math.pi
        else:
            fix.latitude = 0.0
            fix.longitude = 0.0

        fix.altitude = float(msg.h_m) if math.isfinite(float(msg.h_m)) else 0.0

        has_fix = False
        try:
            has_fix = bool(msg.status.gnss_fixed) or bool(msg.status.rtk_fixed)
        except Exception:
            has_fix = False

        fix.status.service = NavSatStatus.SERVICE_GPS
        fix.status.status = NavSatStatus.STATUS_FIX if has_fix else NavSatStatus.STATUS_NO_FIX

        fix.position_covariance = [
            self.gps_std * self.gps_std, 0.0, 0.0,
            0.0, self.gps_std * self.gps_std, 0.0,
            0.0, 0.0, (self.gps_std * 2.0) * (self.gps_std * 2.0),
        ]
        fix.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN

        self._enqueue_for_publish(corrected_stamp, fix, self.pub_fix)


def main():
    rclpy.init()
    node = InsAdapter()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

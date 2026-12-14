#!/usr/bin/env python3
"""Canlı hatta EKF girdileri için kovaryans aktarma düğümü (GORSEL_DENEY'de pg_ekf). Çevrimdışı denemedeki (ekf_bag.py) değerlerin
aynısını mesajlara yazar; ekf_node yalnız mesajdaki kovaryansı kullanır, pozlar elle ortalanmaz.
  /rtabmap/zed/odom                -> /ekf_lu/vo    : poz kovaryansı σ_hız² / (2·dt) (diferansiyel mod); iz kaybı (sıfır poz) atlanır
  /jackal_velocity_controller/odom -> /ekf_lu/teker : yalnız ileri hız; vx varyansı k · σ_vx,VO² · (f_tekerlek / f_VO)
  /zed2i/zed_node/imu/data         -> /ekf_lu/imu   : sabit jiroskop sapması çıkarılır; açısal hız kovaryansı ölçülen gürültü
Kullanım (container): python3 /app/scripts/lu_ekf/ekf_kovaryans.py --ros-args -p use_sim_time:=true [-p k:=10.0]
"""
import os
import sys

BURASI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, BURASI)
sys.path.insert(0, os.path.dirname(BURASI))

import numpy as np  # noqa: E402
import rclpy  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.executors import ExternalShutdownException  # noqa: E402
from rclpy.node import Node  # noqa: E402
from sensor_msgs.msg import Imu  # noqa: E402

import ekf_bag as eb  # noqa: E402
import gurultu  # noqa: E402


class Aktarma(Node):
    def __init__(self):
        super().__init__("ekf_kovaryans")
        k = float(self.declare_parameter("k", 10.0).value)
        R = gurultu.imu_dondurme()
        self.b_imu = R.T @ eb.JIRO_SAPMA_GOVDE
        self.C_imu = (R.T @ np.diag(eb.JIRO_SD_GOVDE ** 2) @ R).ravel().tolist()
        c = np.zeros(36)
        c[[0, 7, 14, 21, 28, 35]] = np.r_[eb.SIGMA_VO_LIN ** 2, eb.SIGMA_VO_ACI ** 2] / (2 * eb.DT_VO)
        self.pc_vo = c.tolist()
        self.buyuk6 = (np.eye(6).ravel() * 1e6).tolist()
        ct = np.eye(6).ravel() * 1e6
        ct[0] = k * eb.SIGMA_VO_LIN[0] ** 2 * eb.F_TEKER / eb.F_VO
        self.tc_teker = ct.tolist()
        self.buyuk3 = (np.eye(3).ravel() * 1e6).tolist()
        self.p_vo = self.create_publisher(Odometry, "/ekf_lu/vo", 50)
        self.p_teker = self.create_publisher(Odometry, "/ekf_lu/teker", 100)
        self.p_imu = self.create_publisher(Imu, "/ekf_lu/imu", 400)
        self.create_subscription(Odometry, "/rtabmap/zed/odom", self.vo, 50)
        self.create_subscription(Odometry, "/jackal_velocity_controller/odom", self.teker, 100)
        self.create_subscription(Imu, "/zed2i/zed_node/imu/data", self.imu, 400)
        self.get_logger().info(f"k = {k:g}; teker vx varyansı {ct[0]:.4g}; VO poz kovaryansı {np.round(c[[0, 7, 14, 21, 28, 35]], 5)}")

    def vo(self, m):
        p = m.pose.pose.position
        if p.x == 0.0 and p.y == 0.0 and p.z == 0.0:
            return
        m.pose.covariance = self.pc_vo
        m.twist.covariance = self.buyuk6
        self.p_vo.publish(m)

    def teker(self, m):
        m.twist.covariance = self.tc_teker
        m.pose.covariance = self.buyuk6
        self.p_teker.publish(m)

    def imu(self, m):
        w = m.angular_velocity
        w.x, w.y, w.z = w.x - float(self.b_imu[0]), w.y - float(self.b_imu[1]), w.z - float(self.b_imu[2])
        m.angular_velocity_covariance = self.C_imu
        m.linear_acceleration_covariance = self.buyuk3
        m.orientation_covariance = [-1.0] + [0.0] * 8
        self.p_imu.publish(m)


def main():
    rclpy.init()
    n = Aktarma()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()

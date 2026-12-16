#!/usr/bin/env python3
"""Tekerlek + Microstrain IMU EKF'sinin (GORSEL_DENEY'de pg_teker_imu) girdi düğümü. Görsel odometri kullanılmaz.
  /jackal_velocity_controller/odom -> /ekf_ti/teker : yalnız ileri hız kullanılır (EKF yapılandırması); vx varyansı
                                                      SIGMA_VX², poz ve öteki hızlar 1e6.
  Microstrain IMU (ayrı bag, /microstrain/imu/data) -> /ekf_ti/imu : ana bag'de olmadığı için bu düğüm onu kendi
     okur ve /clock'a uyarak yayınlar: her /clock iletisinde başlık damgası saatten büyük olmayan IMU iletileri gider
     (oynatıcı --clock 100 ile ≤ 10 ms gecikme; EKF smooth_lagged_data ile karşılar). Dururken ölçülen sabit jiroskop
     sapması çıkarılır (IMU çerçevesinde, dizi başına scripts/lu_ekf/microstrain_sapma.json'dan); açısal hız
     kovaryansı dururken ölçülen örnek başına gürültü (köşegen); ivme ve yönelim kullanılmaz. Çerçeve microstrain_link
     (citrusfarm_tf.launch.py'deki dönüşüm resmi kalibrasyon zinciriyle aynı; scripts/lu_ekf/microstrain_kontrol.py).
Parametreler: imu_bag (ör. /citrus/01_13B_Jackal_microstrain), dizi (ör. 01_13B_Jackal; sapma kaydının anahtarı).
Kullanım (container): python3 /app/scripts/lu_ekf/teker_imu_girdi.py --ros-args -p use_sim_time:=true \
                        -p imu_bag:=/citrus/01_13B_Jackal_microstrain -p dizi:=01_13B_Jackal
"""
import json
import os

import numpy as np
import rclpy
import rosbag2_py
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu

BURASI = os.path.dirname(os.path.abspath(__file__))
SIGMA_VX = 0.05          # m/s; EKF'de ileri hızın tek kaynağı, değeri yalnız süreç gürültüsüne göre yumuşatmayı belirler
IMU_KONU = "/microstrain/imu/data"


class Girdi(Node):
    def __init__(self):
        super().__init__("teker_imu_girdi")
        yol = self.declare_parameter("imu_bag", "").value
        dizi = self.declare_parameter("dizi", "").value
        kayit = json.load(open(os.path.join(BURASI, "microstrain_sapma.json")))[dizi]
        self.b = np.array(kayit["sapma_imu_rad_s"])
        self.C_w = np.diag(np.array(kayit["gurultu_sd_imu_rad_s"]) ** 2).ravel().tolist()
        self.buyuk3 = (np.eye(3).ravel() * 1e6).tolist()
        ct = np.eye(6).ravel() * 1e6
        ct[0] = SIGMA_VX ** 2
        self.tc, self.buyuk6 = ct.tolist(), (np.eye(6).ravel() * 1e6).tolist()
        self.r = rosbag2_py.SequentialReader()
        self.r.open(rosbag2_py.StorageOptions(uri=yol, storage_id="mcap"), rosbag2_py.ConverterOptions("cdr", "cdr"))
        self.r.set_filter(rosbag2_py.StorageFilter(topics=[IMU_KONU]))
        self.sira = None          # okunmuş ama henüz yayınlanmamış ileti
        self.n = self.atlanan = 0
        self.p_imu = self.create_publisher(Imu, "/ekf_ti/imu", 400)
        self.p_teker = self.create_publisher(Odometry, "/ekf_ti/teker", 100)
        self.create_subscription(Odometry, "/jackal_velocity_controller/odom", self.teker, 100)
        self.create_subscription(Clock, "/clock", self.saat, QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.get_logger().info(f"{yol} ({dizi}): sapma (IMU) {np.round(np.degrees(self.b), 4)} °/s; "
                               f"gürültü sd {np.round(np.degrees(kayit['gurultu_sd_imu_rad_s']), 4)} °/s; vx σ {SIGMA_VX} m/s")

    def teker(self, m):
        m.twist.covariance = self.tc
        m.pose.covariance = self.buyuk6
        self.p_teker.publish(m)

    def saat(self, c):
        simdi = c.clock.sec + c.clock.nanosec * 1e-9
        while True:
            if self.sira is None:
                if not self.r.has_next():
                    return
                _, d, _ = self.r.read_next()
                self.sira = deserialize_message(d, Imu)
            m = self.sira
            st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            if st > simdi:
                return
            self.sira = None
            if st < simdi - 0.5:          # oynatma IMU kaydından sonra başladıysa eski iletiler atlanır
                self.atlanan += 1
                continue
            w = m.angular_velocity
            w.x, w.y, w.z = w.x - float(self.b[0]), w.y - float(self.b[1]), w.z - float(self.b[2])
            m.angular_velocity_covariance = self.C_w
            m.linear_acceleration_covariance = self.buyuk3
            m.orientation_covariance = [-1.0] + [0.0] * 8
            m.header.frame_id = "microstrain_link"
            self.p_imu.publish(m)
            self.n += 1
            if self.n % 20000 == 0:
                self.get_logger().info(f"{self.n} IMU iletisi yayınlandı (atlanan {self.atlanan}); saat {simdi:.2f}")


def main():
    rclpy.init()
    n = Girdi()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""KITTI EKF girdisi (container, rclpy): bir dizinin eşzamanlı OXTS'sini /clock'la birlikte yayınlar, EKF çıktısını TUM'a
yazar. /clock 5 ms adımla, duvar saatinde --hiz kat hızla ilerler; her OXTS örneği kendi damgasında yayınlanır:
  /ekf_kitti/hiz (nav_msgs/Odometry): twist.linear.x = vf; kovaryans vx σ² = 0.05², öteki her şey 1e6;
  /ekf_kitti/imu (sensor_msgs/Imu): açısal hız = (wx, wy, wz) − sapma; kovaryans diag(gürültü²) (oxts_sapma.json);
  ivme kovaryansı 1e6, yönelim kullanılmaz (orientation_covariance[0] = −1).
Zaman = gün içi saniye (k_ortak.damga_oku; OXTS kendi damgaları). Çıktı: /ekf_kitti/odom -> <çıktı.tum>.
Eşzamanlı OXTS 10 Hz: bu sıklıkta EKF çıktısı ~0.1 s geride kalır (k_ekf_denetim.py); --ara_hz 100 ardışık örnekler arasında
doğrusal ara değerle girdiyi 100 Hz'e çıkarır (çevrimdışı, bir sonraki örneği kullanır).
Kullanım: python3 -I k_ekf_girdi.py <dizi> <çıktı.tum> [--hiz 4] [--ara_hz 100]"""
import os
import sys

if sys.flags.isolated:
    sys.path[:0] = [p for p in os.environ.get("PYTHONPATH", "").split(":") if p]
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import argparse  # noqa: E402
import json  # noqa: E402
import time  # noqa: E402

import numpy as np  # noqa: E402
import k_ortak as ko  # noqa: E402

SIGMA_VX = 0.05


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dizi")
    ap.add_argument("cikti")
    ap.add_argument("--hiz", type=float, default=4.0)
    ap.add_argument("--sapma", default=f"{ko.CIKTI}/oxts_sapma.json")
    ap.add_argument("--ara_hz", type=float, default=0.0,
                    help="0: eşzamanlı OXTS örnekleri olduğu gibi (10 Hz); > 0: ardışık örnekler arasında doğrusal ara değerle "
                         "bu sıklığa çıkarılır (çevrimdışı; aynı kovaryanslar)")
    a = ap.parse_args()
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
    from rosgraph_msgs.msg import Clock
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu
    from builtin_interfaces.msg import Time

    D = ko.Dizi(a.dizi)
    o = D.oxts()
    t = D.t_oxts
    if a.ara_hz > 0:
        tn = np.arange(t[0], t[-1] + 1e-9, 1.0 / a.ara_hz)
        o = np.stack([np.interp(tn, t, o[:, k]) for k in range(o.shape[1])], axis=1)
        t = tn
    sp = json.load(open(a.sapma))[a.dizi]
    b, g = np.array(sp["sapma"]), np.array(sp["gurultu"])
    print(f"{a.dizi}: {len(t)} OXTS örneği, {t[-1] - t[0]:.1f} s; sapma {np.degrees(b).round(4)} °/s ({sp['kaynak']}), "
          f"gürültü {g.round(5)} rad/s, vx σ {SIGMA_VX}", flush=True)

    def stamp(x):
        s = int(np.floor(x))
        return Time(sec=s, nanosec=int(round((x - s) * 1e9)) % 1000000000)

    rclpy.init()
    n = Node("k_ekf_girdi")
    qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)
    p_clk = n.create_publisher(Clock, "/clock", 10)
    p_hiz = n.create_publisher(Odometry, "/ekf_kitti/hiz", qos)
    p_imu = n.create_publisher(Imu, "/ekf_kitti/imu", qos)
    f = open(a.cikti, "w")
    say = [0]

    def al(m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        f.write(f"{m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec:.9f} {p.x:.6f} {p.y:.6f} {p.z:.6f} "
                f"{q.x:.9f} {q.y:.9f} {q.z:.9f} {q.w:.9f}\n")
        say[0] += 1

    # kayıt ayrı düğümde, kendi iş parçacığında sürekli döner (yayın döngüsü onu bekletmesin)
    import threading
    from rclpy.executors import SingleThreadedExecutor
    kayitci = Node("k_ekf_kayit")
    kayitci.create_subscription(Odometry, "/ekf_kitti/odom", al, QoSProfile(depth=5000, reliability=ReliabilityPolicy.RELIABLE,
                                                                             history=HistoryPolicy.KEEP_LAST))
    ex = SingleThreadedExecutor()
    ex.add_node(kayitci)
    threading.Thread(target=ex.spin, daemon=True).start()
    tc = [0.0] * 36
    pc = [0.0] * 36
    for k in range(6):
        tc[k * 7] = 1e6
        pc[k * 7] = 1e6
    tc[0] = SIGMA_VX ** 2
    Cw = [0.0] * 9
    for k in range(3):
        Cw[k * 4] = float(g[k] ** 2)
    buyuk3 = [1e6, 0.0, 0.0, 0.0, 1e6, 0.0, 0.0, 0.0, 1e6]
    # EKF'nin abone olmasını bekle
    t_bek = time.time()
    while (p_hiz.get_subscription_count() == 0 or p_imu.get_subscription_count() == 0) and time.time() - t_bek < 60:
        rclpy.spin_once(n, timeout_sec=0.1)
    time.sleep(1.0)
    saat = t[0] - 0.5
    son = t[-1] + 1.0
    j = 0
    duvar0, sim0 = time.time(), saat
    while saat <= son:
        p_clk.publish(Clock(clock=stamp(saat)))
        while j < len(t) and t[j] <= saat + 1e-9:
            m = Odometry()
            m.header.stamp = stamp(t[j]); m.header.frame_id = "odom_kitti"; m.child_frame_id = "imu_link"
            m.twist.twist.linear.x = float(o[j, 8])
            m.twist.covariance = tc; m.pose.covariance = pc
            p_hiz.publish(m)
            u = Imu()
            u.header.stamp = stamp(t[j]); u.header.frame_id = "imu_link"
            w = o[j, 17:20] - b
            u.angular_velocity.x, u.angular_velocity.y, u.angular_velocity.z = (float(x) for x in w)
            u.angular_velocity_covariance = Cw
            u.linear_acceleration_covariance = buyuk3
            u.orientation_covariance = [-1.0] + [0.0] * 8
            p_imu.publish(u)
            j += 1
        saat += 0.005
        bekle = duvar0 + (saat - sim0) / a.hiz - time.time()
        if bekle > 0:
            time.sleep(bekle)
    t_bit = time.time()
    while time.time() - t_bit < 3.0:
        time.sleep(0.05)
    ex.shutdown()
    f.close()
    print(f"bitti: {j} örnek yayınlandı, {say[0]} EKF pozu -> {a.cikti}", flush=True)
    n.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()

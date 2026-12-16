#!/usr/bin/env python3
"""KITTI odometri kaydı (container, rclpy): /rtabmap/<kol>/odom konularını kol başına TUM dosyasına yazar (başlık damgası;
iz kaybında yayınlanan boş poz sıfır olarak yazılır). SIGINT/SIGTERM ile kapanır.
Kullanım: python3 -I k_odom_kayit.py <çıktı klasörü> <kol> [<kol> ...]"""
import os
import signal
import sys

if sys.flags.isolated:
    sys.path[:0] = [p for p in os.environ.get("PYTHONPATH", "").split(":") if p]


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
    from nav_msgs.msg import Odometry
    cikti, kollar = sys.argv[1], sys.argv[2:]
    os.makedirs(cikti, exist_ok=True)
    rclpy.init(args=["--ros-args", "-p", "use_sim_time:=true"])
    n = Node("k_odom_kayit")
    qos = QoSProfile(depth=1000, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)
    dosya, say = {}, {}
    for k in kollar:
        dosya[k] = open(os.path.join(cikti, f"{k}.tum"), "w")
        say[k] = 0

        def al(m, k=k):
            p, q = m.pose.pose.position, m.pose.pose.orientation
            dosya[k].write(f"{m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec:.9f} {p.x:.6f} {p.y:.6f} {p.z:.6f} "
                           f"{q.x:.9f} {q.y:.9f} {q.z:.9f} {q.w:.9f}\n")
            say[k] += 1
        n.create_subscription(Odometry, f"/rtabmap/{k}/odom", al, qos)
    dur = [False]
    signal.signal(signal.SIGINT, lambda *a: dur.__setitem__(0, True))
    signal.signal(signal.SIGTERM, lambda *a: dur.__setitem__(0, True))
    while not dur[0]:
        rclpy.spin_once(n, timeout_sec=0.1)
    for f in dosya.values():
        f.close()
    print("kayıt: " + ", ".join(f"{k} {v}" for k, v in say.items()), flush=True)


if __name__ == "__main__":
    main()

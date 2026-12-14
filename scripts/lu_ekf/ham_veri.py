#!/usr/bin/env python3
"""LU aktarımı / EKF denemesi için ham veri (container'da, rosbag2_py): giriş kaydından ZED IMU'su (açısal hız, ivme, SDK
yönelimi), tekerlek odometrisi (poz, ileri hız, yön hızı), GPS-RTK; bir Aşama 2 koşusundan ZED kolunun görsel odometrisi
(/rtabmap/zed/odom: poz, hız, kovaryanslar). Çıktı tek npz; analiz ve EKF girdisi bundan.
Kullanım: python3 -I /app/scripts/lu_ekf/ham_veri.py --kosu /app/results/faz2_3 --cikti /app/results/lu_ekf/veri/ham.npz
"""
import argparse
import os
import sys

if sys.flags.isolated:
    sys.path[:0] = [p for p in os.environ.get("PYTHONPATH", "").split(":") if p]

import numpy as np  # noqa: E402


def okuyucu(uri, konular):
    import rosbag2_py
    import yaml
    depo = yaml.safe_load(open(os.path.join(uri, "metadata.yaml")))["rosbag2_bagfile_information"]["storage_identifier"]
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=uri, storage_id=depo), rosbag2_py.ConverterOptions("cdr", "cdr"))
    r.set_filter(rosbag2_py.StorageFilter(topics=list(konular)))
    return r


def damga(h):
    return h.stamp.sec + 1e-9 * h.stamp.nanosec


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--bag", default="/citrus/01_13B_Jackal")
    p.add_argument("--kosu", required=True)
    p.add_argument("--cikti", required=True)
    a = p.parse_args()
    from nav_msgs.msg import Odometry
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Imu
    imu, teker, gps, vo = [], [], [], []
    r = okuyucu(a.bag, ["/zed2i/zed_node/imu/data", "/jackal_velocity_controller/odom", "/gps/fix/odometry"])
    while r.has_next():
        t, d, _ = r.read_next()
        if t == "/zed2i/zed_node/imu/data":
            m = deserialize_message(d, Imu)
            w, ac, q = m.angular_velocity, m.linear_acceleration, m.orientation
            imu.append((damga(m.header), w.x, w.y, w.z, ac.x, ac.y, ac.z, q.x, q.y, q.z, q.w))
        else:
            m = deserialize_message(d, Odometry)
            ps, q, tw = m.pose.pose.position, m.pose.pose.orientation, m.twist.twist
            satir = (damga(m.header), ps.x, ps.y, ps.z, q.x, q.y, q.z, q.w, tw.linear.x, tw.linear.y, tw.linear.z,
                     tw.angular.x, tw.angular.y, tw.angular.z)
            (teker if t == "/jackal_velocity_controller/odom" else gps).append(satir)
    r = okuyucu(os.path.join(a.kosu, "odom"), ["/rtabmap/zed/odom"])
    while r.has_next():
        t, d, _ = r.read_next()
        m = deserialize_message(d, Odometry)
        ps, q, tw = m.pose.pose.position, m.pose.pose.orientation, m.twist.twist
        pc, tc = np.array(m.pose.covariance), np.array(m.twist.covariance)
        vo.append((damga(m.header), ps.x, ps.y, ps.z, q.x, q.y, q.z, q.w, tw.linear.x, tw.linear.y, tw.linear.z,
                   tw.angular.x, tw.angular.y, tw.angular.z, *pc[[0, 7, 14, 21, 28, 35]], *tc[[0, 7, 14, 21, 28, 35]]))
    srt = lambda x: np.array(x)[np.argsort(np.array(x)[:, 0], kind="stable")]  # noqa: E731
    os.makedirs(os.path.dirname(a.cikti), exist_ok=True)
    np.savez_compressed(a.cikti, imu=srt(imu), teker=srt(teker), gps=srt(gps), vo=srt(vo))
    print(f"IMU {len(imu)}, tekerlek {len(teker)}, GPS {len(gps)}, VO {len(vo)} -> {a.cikti}")


if __name__ == "__main__":
    main()

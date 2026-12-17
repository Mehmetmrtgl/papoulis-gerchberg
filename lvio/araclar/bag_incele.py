#!/usr/bin/env python3
"""ROS2 CitrusFarm bag'inin ilk mesajları: Velodyne alanları, görüntü/derinlik kodlaması, IMU çerçevesi ve yerçekimi.
Kullanım: bag_incele.py <bag klasörü> [...]  (her bag ayrı açılır)"""
import sys
from pathlib import Path

import numpy as np
from rosbags.highlevel import AnyReader

for yol in sys.argv[1:]:
    gor, acc = {}, {}
    with AnyReader([Path(yol)]) as r:
        n_top = len({c.topic for c in r.connections})
        for con, t, raw in r.messages():
            tp = con.topic
            imu = con.msgtype.endswith("Imu")
            if gor.get(tp, 0) >= (300 if imu else 1):
                if len(gor) == n_top and all(v >= (300 if "imu" in k else 1) for k, v in gor.items()):
                    break
                continue
            m = r.deserialize(raw, con.msgtype)
            gor[tp] = gor.get(tp, 0) + 1
            if imu:
                acc.setdefault(tp, []).append([m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z])
            if gor[tp] > 1:
                continue
            h = getattr(m, "header", None)
            print("==", tp, con.msgtype, "frame", getattr(h, "frame_id", None), "bag t", t / 1e9,
                  "header", None if h is None else h.stamp.sec + h.stamp.nanosec * 1e-9)
            if con.msgtype.endswith("PointCloud2"):
                print("   fields", [(f.name, f.offset, f.datatype) for f in m.fields], "w", m.width, "h", m.height, "step", m.point_step)
            elif con.msgtype.endswith("Image"):
                print("   ", m.encoding, m.width, "x", m.height)
            elif con.msgtype.endswith("CameraInfo"):
                print("   K", list(m.k), "D", list(m.d), m.distortion_model, m.width, m.height)
            elif imu:
                print("   q", m.orientation.x, m.orientation.y, m.orientation.z, m.orientation.w)
    for tp, a in acc.items():
        a = np.array(a)
        print(tp, f"ilk {len(a)} örnek: ortalama ivme {a.mean(0).round(3)}, norm {np.linalg.norm(a.mean(0)):.3f}")

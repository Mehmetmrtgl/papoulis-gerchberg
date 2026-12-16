#!/usr/bin/env python3
"""Bir koşunun odom kaydındaki bütün /rtabmap/<kol>/odom_info_lite konularını npz'e çıkarır (container, rosbag2_py).

Kol başına dizi: [damga, lost, features, inliers, matches, time_estimation] (damgaya göre sıralı).
features = derinliği geçerli ORB noktası (Vis/DepthAsMask), inliers = PnP inlier'ı.
Kullanım (container): python3 -I /app/scripts/analiz/odom_bilgi.py /app/results/ti04_1 [...]  → <koşu>/odom_bilgi.npz
"""
import os
import sys

import numpy as np

if sys.flags.isolated:
    sys.path[:0] = [q for q in os.environ.get("PYTHONPATH", "").split(":") if q]


def oku(bag):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rtabmap_msgs.msg import OdomInfo
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id="mcap"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    konu = {t.name: t.name.split("/")[2] for t in r.get_all_topics_and_types() if t.name.endswith("/odom_info_lite")}
    r.set_filter(rosbag2_py.StorageFilter(topics=list(konu)))
    d = {k: [] for k in konu.values()}
    while r.has_next():
        tp, data, _ = r.read_next()
        m = deserialize_message(data, OdomInfo)
        d[konu[tp]].append((m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec, float(m.lost), m.features, m.inliers,
                            m.matches, m.time_estimation))
    return {k: np.array(sorted(v)) for k, v in d.items() if v}


if __name__ == "__main__":
    for kosu in sys.argv[1:]:
        O = oku(os.path.join(kosu, "odom"))
        np.savez_compressed(os.path.join(kosu, "odom_bilgi.npz"), **O)
        print(os.path.basename(kosu), {k: len(v) for k, v in O.items()}, flush=True)

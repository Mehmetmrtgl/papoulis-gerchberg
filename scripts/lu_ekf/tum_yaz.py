#!/usr/bin/env python3
"""Bir kayıttaki nav_msgs/Odometry konusunu TUM dosyasına yazar (damga x y z qx qy qz qw; başlık damgası).
Kullanım (container): python3 -I tum_yaz.py <kayıt> <konu> <çıktı.tum>"""
import os
import sys

if sys.flags.isolated:
    sys.path[:0] = [p for p in os.environ.get("PYTHONPATH", "").split(":") if p]


def main():
    import rosbag2_py
    from nav_msgs.msg import Odometry
    from rclpy.serialization import deserialize_message
    uri, konu, cikti = sys.argv[1:4]
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=uri, storage_id="mcap"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    r.set_filter(rosbag2_py.StorageFilter(topics=[konu]))
    n = 0
    with open(cikti, "w") as f:
        while r.has_next():
            _, d, _ = r.read_next()
            m = deserialize_message(d, Odometry)
            p, q = m.pose.pose.position, m.pose.pose.orientation
            f.write(f"{m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec:.9f} {p.x:.6f} {p.y:.6f} {p.z:.6f} "
                    f"{q.x:.9f} {q.y:.9f} {q.z:.9f} {q.w:.9f}\n")
            n += 1
    print(f"{n} poz -> {cikti}")


if __name__ == "__main__":
    main()

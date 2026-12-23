#!/usr/bin/env python3
"""Microstrain jiroskobunun (LiDAR çerçevesinde z) teker odometrisi açısal hızına göre zaman kayması: çapraz ilinti,
bütün kayıt, |w| > 0.05 rad/s örneklerinde. pg_claude container'ında: zaman_kaymasi.py <04|01>"""
import json
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu

D = {"04": "/citrus/04_13D_Jackal", "01": "/citrus/01_13B_Jackal"}[sys.argv[1]]
Rvi = np.array(json.load(open("/app/results/lvio/disparam.json"))["T_velo_imu"]["R"])


def oku(uri, konu, tip, f):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=uri, storage_id="mcap"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    r.set_filter(rosbag2_py.StorageFilter(topics=[konu]))
    out = []
    while r.has_next():
        _, d, tb = r.read_next()
        m = deserialize_message(d, tip)
        out.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, tb * 1e-9) + f(m))
    return np.array(out)


od = oku(D, "/jackal_velocity_controller/odom", Odometry, lambda m: (m.twist.twist.angular.z,))
im = oku(D + "_microstrain", "/microstrain/imu/data", Imu, lambda m: (m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z))
wz = (Rvi @ im[:, 2:5].T)[2]
ok = np.abs(od[:, 2]) > 0.05
sonuc = {}
for ad, sut in (("baslik", 0), ("alis", 1)):
    en = None
    for dt in np.arange(-0.2, 0.2001, 0.002):
        wi = np.interp(od[:, sut] + dt, im[:, sut], wz)
        c = np.corrcoef(wi[ok], od[ok, 2])[0, 1]
        if en is None or c > en[1]:
            en = (dt, c)
    sonuc[ad] = {"kayma_s": round(float(en[0]), 3), "ilinti": round(float(en[1]), 4)}
sonuc["odom_alis_eksi_baslik_ms_medyan"] = round(1000 * float(np.median(od[:, 1] - od[:, 0])), 1)
sonuc["imu_alis_eksi_baslik_ms_medyan"] = round(1000 * float(np.median(im[:, 1] - im[:, 0])), 1)
sonuc["olcek_jiro_teker"] = round(float(np.polyfit(od[ok, 2], np.interp(od[ok, 0] + sonuc["baslik"]["kayma_s"], im[:, 0], wz), 1)[0]), 3)
print(json.dumps(sonuc))

#!/usr/bin/env python3
"""Koşu çıktısı -> tum.txt (damga x y z qx qy qz qw, veri zamanı) + cerceve.txt (pozun çerçevesi) + gecikme.json.
LVI-SAM: /lvi_sam/lidar/mapping/odometry (LiDAR çerçevesinin pozu; damga taramanın başlık damgası). Gecikme: kayıt (duvar)
zamanı - başlık damgası, en küçüğü çıkarılmış (oynatma başlangıcı sabiti düşer); kare başına gecikme bunun dağılımı.
FAST-LIVO2: Log/result/<ad>.txt (evo çıktısı; IMU durumunun pozu, VIO güncellemesi başına, veri zamanı)."""
import json
import os
import sys

import numpy as np

rd = sys.argv[1]
alg = open(f"{rd}/kol.txt").read().split()[0]
if alg == "lvisam":
    import rosbag
    satir, gec = [], []
    yol = f"{rd}/cikti.bag"
    if os.path.exists(yol):
        for tp, m, t in rosbag.Bag(yol).read_messages(["/lvi_sam/lidar/mapping/odometry"]):
            p, q = m.pose.pose.position, m.pose.pose.orientation
            s = m.header.stamp.to_sec()
            satir.append((s, p.x, p.y, p.z, q.x, q.y, q.z, q.w))
            gec.append(t.to_sec() - s)
    cer = "velodyne"
    g = np.array(gec)
    if len(g):
        g = g - g.min()
        json.dump({"n": len(g), "gecikme_ms_medyan": 1000 * float(np.median(g)), "gecikme_ms_p95": 1000 * float(np.percentile(g, 95))},
                  open(f"{rd}/gecikme.json", "w"), indent=1)
else:
    yol = f"{rd}/fastlivo2_poz.txt"
    satir = [tuple(map(float, l.split())) for l in open(yol)] if os.path.exists(yol) else []
    cer = "imu"
satir = sorted(set(satir))
np.savetxt(f"{rd}/tum.txt", np.array(satir).reshape(-1, 8), fmt="%.9f")
open(f"{rd}/cerceve.txt", "w").write(cer + "\n")
print(f"{len(satir)} poz, çerçeve {cer}")

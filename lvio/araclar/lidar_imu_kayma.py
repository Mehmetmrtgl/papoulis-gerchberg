#!/usr/bin/env python3
"""IMU-LiDAR zaman kayması: ardışık ham taramalar arasındaki sapma açısı (2B nokta-nokta ICP, yer üstü noktalar, 30 m içi),
tarama damgaları arası süreye bölünerek LiDAR sapma hızı; Microstrain jiroskobu (LiDAR çerçevesinde z) aynı aralıkta
ortalanır; kayma taraması. lvio_claude container'ında (rosbags + scipy): lidar_imu_kayma.py <04|01> <bas s> <son s>"""
import json
import sys

import numpy as np
from pathlib import Path

from rosbags.highlevel import AnyReader
from scipy.spatial import cKDTree

D = {"04": "/citrus/04_13D_Jackal", "01": "/citrus/01_13B_Jackal"}[sys.argv[1]]
B, S = float(sys.argv[2]), float(sys.argv[3])
Rvi = np.array(json.load(open("/lvio/results/lvio/disparam.json"))["T_velo_imu"]["R"])


def mesajlar(uri, konu):
    with AnyReader([Path(uri)]) as r:
        for c, tb, raw in r.messages(connections=[c for c in r.connections if c.topic == konu]):
            yield tb, r.deserialize(raw, c.msgtype)


def xy(m):
    f = {x.name: x.offset for x in m.fields}
    dt = np.dtype({"names": ["x", "y", "z"], "formats": ["<f4"] * 3, "offsets": [f["x"], f["y"], f["z"]], "itemsize": m.point_step})
    a = np.frombuffer(m.data, dt, m.width * m.height)
    p = np.stack([a["x"], a["y"], a["z"]], 1)
    p = p[np.isfinite(p).all(1)]
    r = np.linalg.norm(p[:, :2], axis=1)
    p = p[(p[:, 2] > -0.1) & (r > 1.0) & (r < 30)]
    return p[::3, :2].astype(np.float64)


def icp(A, B):
    """B'yi A'ya hizalayan 2B dönme açısı (rad)."""
    tr = cKDTree(A)
    R, t = np.eye(2), np.zeros(2)
    for _ in range(25):
        Bt = B @ R.T + t
        d, i = tr.query(Bt, distance_upper_bound=1.0)
        ok = np.isfinite(d)
        if ok.sum() < 50:
            return np.nan
        P, Q = Bt[ok], A[i[ok]]
        mp, mq = P.mean(0), Q.mean(0)
        U, _, Vt = np.linalg.svd((P - mp).T @ (Q - mq))
        dR = (U @ Vt).T
        if np.linalg.det(dR) < 0:
            Vt[1] *= -1
            dR = (U @ Vt).T
        R, t = dR @ R, dR @ (t - mp) + mq
    return np.arctan2(R[1, 0], R[0, 0])


t0, onceki, yaw = None, None, []
for tb, m in mesajlar(D, "/velodyne_points"):
    t0 = t0 or tb
    s = (tb - t0) * 1e-9
    if s < B:
        continue
    if s > S:
        break
    st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
    p = xy(m)
    if onceki is not None:
        a = icp(onceki[1], p)          # yeni taramayı eskiye hizalayan dönme = eskiden yeniye sapma
        yaw.append((onceki[0], st, a))
    onceki = (st, p)
yaw = np.array(yaw)
im = []
for tb, m in mesajlar(D + "_microstrain", "/microstrain/imu/data"):
    im.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z))
im = np.array(im)
wz = (Rvi @ im[:, 1:4].T)[2]
cz = np.concatenate([[0], np.cumsum(np.diff(im[:, 0]) * 0.5 * (wz[1:] + wz[:-1]))])
ok = np.isfinite(yaw[:, 2])
w_l = yaw[ok, 2] / (yaw[ok, 1] - yaw[ok, 0])
dur = (yaw[ok, 1] - yaw[ok, 0])
en, eg = None, []
for dt in np.arange(-0.2, 0.2001, 0.005):
    wi = (np.interp(yaw[ok, 1] + dt, im[:, 0], cz) - np.interp(yaw[ok, 0] + dt, im[:, 0], cz)) / dur
    sel = np.abs(wi) > 0.05
    c = np.corrcoef(wi[sel], w_l[sel])[0, 1]
    eg.append((round(float(dt), 3), round(float(c), 4)))
    if en is None or c > en[1]:
        en = (dt, c, float(np.polyfit(wi[sel], w_l[sel], 1)[0]), int(sel.sum()))
print(json.dumps({"dizi": sys.argv[1], "aralik_s": [B, S], "tarama_cifti": int(ok.sum()), "en_iyi_kayma_s": round(float(en[0]), 3),
                  "ilinti": round(en[1], 4), "egim_lidar_jiro": round(en[2], 3), "donus_ornegi": en[3],
                  "kayma_0_ilinti": dict(eg)[0.0]}))

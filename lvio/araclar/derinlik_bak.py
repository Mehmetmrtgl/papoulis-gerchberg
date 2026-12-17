#!/usr/bin/env python3
"""Bir karenin görüntü / stereo / birleşik derinliği ve birikmiş bulutun izdüşümü yan yana (lvio_noetic).
derinlik_bak.py <temel.bag> <onhesap.bag> <disparam.json> <çıktı.png> [kare sırası]"""
import json
import sys

import cv2
import numpy as np
import rosbag

tb, ob, dp, cik = sys.argv[1:5]
sira = int(sys.argv[5]) if len(sys.argv) > 5 else 200
D = json.load(open(dp))["T_velo_cam"]
T = np.eye(4); T[:3, :3], T[:3, 3] = np.array(D["R"]), np.array(D["t"])
Tcv = np.linalg.inv(T)
fused = [m for _, m, _ in rosbag.Bag(ob).read_messages(["/depth/fused"])]
fm = fused[sira]
s = fm.header.stamp.to_sec()
acc = min((m for _, m, _ in rosbag.Bag(ob).read_messages(["/points_acc10"])), key=lambda m: abs(m.header.stamp.to_sec() - s))
img = st = K = None
for tp, m, _ in rosbag.Bag(tb).read_messages(["/camera/image_raw", "/depth/stereo", "/camera/camera_info"]):
    if tp == "/camera/camera_info" and K is None:
        K = np.array(m.K).reshape(3, 3)
    if abs(m.header.stamp.to_sec() - s) < 1e-4:
        if tp == "/camera/image_raw":
            img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width)
        elif tp == "/depth/stereo":
            st = np.frombuffer(m.data, np.uint16).reshape(m.height, m.width)
fu = np.frombuffer(fm.data, np.uint16).reshape(fm.height, fm.width)


def renk(d):
    c = cv2.applyColorMap(np.clip(d / 20000.0 * 255, 0, 255).astype(np.uint8), cv2.COLORMAP_TURBO)
    c[d == 0] = 0
    return c


f = {x.name: x.offset for x in acc.fields}
a = np.frombuffer(acc.data, np.dtype({"names": ["x", "y", "z"], "formats": ["<f4"] * 3, "offsets": [f["x"], f["y"], f["z"]],
                                      "itemsize": acc.point_step}), acc.width)
p = np.stack([a["x"], a["y"], a["z"]], 1).astype(np.float64)
pc = p @ Tcv[:3, :3].T + Tcv[:3, 3]
pc = pc[pc[:, 2] > 0.5]
uv = pc @ K.T
u, v = (uv[:, 0] / uv[:, 2]).astype(int), (uv[:, 1] / uv[:, 2]).astype(int)
ic = (u >= 0) & (u < 1280) & (v >= 0) & (v < 720)
li = np.zeros((720, 1280), np.uint16)
li[v[ic], u[ic]] = np.clip(pc[ic, 2] * 1000, 0, 65535).astype(np.uint16)
ust = np.hstack([cv2.cvtColor(img, cv2.COLOR_GRAY2BGR), renk(li)])
alt = np.hstack([renk(st), renk(fu)])
for im_, y, t in ((ust, 0, "goruntu"), (ust, 1280, "birikim (10 tarama) izdusumu"), (alt, 0, "stereo (ZED)"), (alt, 1280, "birlesik (final)")):
    cv2.putText(im_, t, (y + 20, 50), cv2.FONT_HERSHEY_SIMPLEX, 1.4, (255, 255, 255), 3)
cv2.imwrite(cik, cv2.resize(np.vstack([ust, alt]), None, fx=0.5, fy=0.5))
print("kare", s, "geçerli piksel: stereo", int((st > 0).sum()), "birleşik", int((fu > 0).sum()),
      "| ortak piksellerde birleşik/stereo medyan", round(float(np.median(fu[(fu > 0) & (st > 0)] / st[(fu > 0) & (st > 0)])), 3))

#!/usr/bin/env python3
"""KITTI HDL-64 dikey açı düzeltmesi (KISS-ICP / CT-ICP'deki 0.205°): her noktanın yükselme açısı 0.205° artırılır, uzaklık aynı.
Konteyner (noetic): aci_duzelt.py <giriş bag> <çıkış bag> [derece]"""
import sys
import numpy as np
import rosbag
a = np.radians(float(sys.argv[3]) if len(sys.argv) > 3 else 0.205)
with rosbag.Bag(sys.argv[2], "w") as w:
    for tp, m, t in rosbag.Bag(sys.argv[1]).read_messages():
        of = {f.name: f.offset for f in m.fields}
        d = np.frombuffer(m.data, np.dtype({"names": ["x", "y", "z"], "formats": ["f4"] * 3, "offsets": [of[k] for k in "xyz"], "itemsize": m.point_step})).copy()
        ham = np.frombuffer(m.data, np.uint8).reshape(-1, m.point_step).copy()
        x, y, z = (d[k].astype(np.float64) for k in "xyz")
        r = np.hypot(x, y); s = np.where(r > 0, (r * np.cos(a) - z * np.sin(a)) / np.maximum(r, 1e-9), 1.0)
        n = np.stack([x * s, y * s, z * np.cos(a) + r * np.sin(a)], 1).astype(np.float32)
        for j, k in enumerate("xyz"):
            ham[:, of[k]:of[k] + 4] = n[:, j:j + 1].copy().view(np.uint8).reshape(-1, 4)
        m.data = ham.tobytes()
        w.write(tp, m, t)

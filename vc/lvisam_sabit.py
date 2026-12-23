#!/usr/bin/env python3
"""LVI-SAM biçimi, sabit desenli PG (konteyner, noetic): lvisam_sabit.py <çıkış bag> [--kaynak K] <s bag'leri ...>
s bag'indeki kaynak K (varsayılan 2: sabit desende final PG; bilesen.py --pg_ayar bulutunda 2j + 1; 64 kanalın nerede dönüş verdiği kullanılmaz) noktalarının aynısı, bilesen.py --lvisam'ın
biçimine çevrilir: gerçek nokta halkası 4q + 3, sanal noktanınki 63 - r (r: ışının yükselmesinden bulunur), sanal intensity -1000."""
import os, re, sys
import numpy as np
import rosbag
KOK = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
M = open(f"{KOK}/scripts/kitti/k_ortak.py", encoding="utf-8").read()
TH, KC = (np.array([float(x) for x in re.search(rf"^{ad} = np\.array\(\[(.*?)\]\)", M, re.M | re.S).group(1).split(",")]) for ad in ("KACIK_THETA", "KACIK_C"))
KL = np.array([k for k in range(64) if k % 4 and k < 60]); th, oz = TH[KL], np.radians(KC[KL])
DT = np.dtype({"names": ["x", "y", "z", "intensity", "ring", "time"], "formats": ["<f4", "<f4", "<f4", "<f4", "<u2", "<f4"], "offsets": [0, 4, 8, 12, 16, 18], "itemsize": 22})
A = sys.argv[2:]; KAY = 2
if A[0] == "--kaynak": KAY, A = int(A[1]), A[2:]
n = g = 0; enb = 0.0
with rosbag.Bag(sys.argv[1], "w") as w:
    for y in A:
        for _, m, t in rosbag.Bag(y).read_messages(["/points_raw"]):
            assert m.point_step == 22 and [f.offset for f in m.fields] == [0, 4, 8, 12, 16, 18]
            a = np.frombuffer(m.data, DT); sanal = a["intensity"] < -500
            a = a[~sanal | (a["ring"] >> 8 == KAY)].copy(); s = a["intensity"] < -500
            a["ring"][~s] = a["ring"][~s] * 4 + 3
            x, yy, z = (a[k][s].astype(float) for k in "xyz")
            f = np.abs(np.degrees(np.arctan2(z[:, None] - oz, np.hypot(x, yy)[:, None])) - th); i = f.argmin(1)
            if len(i): enb = max(enb, f[np.arange(len(i)), i].max())
            a["ring"][s] = 63 - KL[i]; a["intensity"][s] = -1000.0
            m.data = a.tobytes(); m.width = len(a); m.height = 1; m.row_step = 22 * len(a)
            w.write("/points_raw", m, t); n += 1; g += int(s.sum())
print(sys.argv[1], n, "kare, kare başına PG", g // max(n, 1), "en büyük yükselme artığı (derece) %.1e" % enb)

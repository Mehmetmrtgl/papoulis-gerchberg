#!/usr/bin/env python3
"""İki ROS1 LiDAR bag'inin ilk N bulutunu nokta kümesi olarak karşılaştırır (lvio_claude'te): başlık, nokta sayısı, sıra
eşitliği, (ring, time) ile eşlenen noktalarda en büyük konum farkı. bulut_karsilastir.py a.bag b.bag N"""
import sys
import numpy as np
import rosbag
dt = np.dtype({"names": ["x", "y", "z", "intensity", "ring", "time"], "formats": ["<f4", "<f4", "<f4", "<f4", "<u2", "<f4"],
               "offsets": [0, 4, 8, 12, 16, 18], "itemsize": 22})
def oku(y, n):
    out = []
    for _, m, t in rosbag.Bag(y).read_messages():
        out.append((t.to_nsec(), m.header.stamp.to_nsec(), np.frombuffer(m.data, dt)))
        if len(out) >= n:
            break
    return out
A, B = oku(sys.argv[1], int(sys.argv[3])), oku(sys.argv[2], int(sys.argv[3]))
for (ta, ha, a), (tb, hb, b) in zip(A, B):
    ka = np.lexsort((a["time"], a["ring"])); kb = np.lexsort((b["time"], b["ring"]))
    ayni_sira = len(a) == len(b) and bool(np.all(a == b))
    fark = np.nan
    if len(a) == len(b):
        fark = max(float(np.max(np.abs(a[ka][c] - b[kb][c]))) for c in ("x", "y", "z", "time"))
    print(ta == tb, ha == hb, len(a), len(b), ayni_sira, f"{fark:.2e}", bool(np.all(a[ka]["ring"] == b[kb]["ring"])) if len(a) == len(b) else "-")

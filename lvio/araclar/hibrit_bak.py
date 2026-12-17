#!/usr/bin/env python3
"""Hibrit bulutların kuşbakışı ve yandan görünüşü (lvio_noetic): hibrit_bak.py <hibrit.bag> <çıktı.png> [sıra]
Kırmızı: birleşik derinlikten gelen noktalar (halka >= 16), mavi: arka bölüm (ham ya da birikim)."""
import sys

import cv2
import numpy as np
import rosbag

yol, cik = sys.argv[1:3]
sira = int(sys.argv[3]) if len(sys.argv) > 3 else 200
pan = []
for konu in ("/points_hyb_a2", "/points_hyb_a3"):
    m = [m for _, m, _ in rosbag.Bag(yol).read_messages([konu])][sira]
    f = {x.name: x.offset for x in m.fields}
    a = np.frombuffer(m.data, np.dtype({"names": ["x", "y", "z", "r"], "formats": ["<f4", "<f4", "<f4", "<u2"],
                                        "offsets": [f["x"], f["y"], f["z"], f["ring"]], "itemsize": m.point_step}), m.width)
    S, olc = 800, 20.0
    im = np.zeros((S, S, 3), np.uint8)
    on = a["r"] >= 16
    for sec, renk in ((~on, (255, 160, 60)), (on, (60, 60, 255))):
        u = (S / 2 - a["y"][sec] * olc).astype(int)
        v = (S / 2 - a["x"][sec] * olc).astype(int)
        ok = (u >= 0) & (u < S) & (v >= 0) & (v < S)
        im[v[ok], u[ok]] = renk
    yan = np.zeros((300, S, 3), np.uint8)
    for sec, renk in ((~on, (255, 160, 60)), (on, (60, 60, 255))):
        u = (S / 2 + a["x"][sec] * olc).astype(int)
        v = (200 - a["z"][sec] * olc).astype(int)
        ok = (u >= 0) & (u < S) & (v >= 0) & (v < 300)
        yan[v[ok], u[ok]] = renk
    cv2.putText(im, f"{konu}  on {int(on.sum())}  arka {int((~on).sum())}  (20 px/m, ust = ileri)", (10, 25),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
    cv2.putText(yan, "yandan (sag = ileri)", (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
    pan.append(np.vstack([im, yan]))
cv2.imwrite(cik, np.hstack(pan))

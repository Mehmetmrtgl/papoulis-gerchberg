#!/usr/bin/env python3
"""10 tarama (boz) + PG (s) tek bulutta (konteyner, noetic): birlestir.py <çıkış bag> <PG adım>[:<kaynak>] -- <boz bag'leri> -- <s bag'leri>
Her karede boz iletisi (şimdiki tarama + yaşı 1–9 olan eski noktalar) aynen; ona s iletisindeki seçili kaynağın (0: son PG, 2: sabit desende son PG) her <adım>'da
biri eklenir (p1'in faz 0 seyreltmesiyle aynı noktalar), ring = 0 << 8 | 1 (bayrak süzgecinden geçsin). Zamana göre kararlı sıralanır.
boz yerine bp.bag da verilebilir: içindeki PG noktaları önce çıkarılır."""
import sys
import numpy as np
import rosbag
a = sys.argv[1:]; i = a.index("--"); j = a.index("--", i + 1)
cik, boz, sb = a[0], a[i + 1:j], a[j + 1:]
adim, kay = (int(x) for x in (a[1] + ":0").split(":")[:2])


def oku(yol):
    for y in yol:
        for _, m, t in rosbag.Bag(y).read_messages(["/points_raw"]):
            of = {f.name: f.offset for f in m.fields}
            dt = np.dtype({"names": ["intensity", "ring", "time"], "formats": ["f4", "u2", "f4"], "offsets": [of[k] for k in ("intensity", "ring", "time")], "itemsize": m.point_step})
            yield m, t, np.frombuffer(m.data, np.uint8).reshape(-1, m.point_step).copy(), dt


n = g = 0
S = oku(sb)
with rosbag.Bag(cik, "w") as w:
    for m, t, H, dt in oku(boz):
        ms, ts, Hs, dts = next(S)
        assert m.header.stamp == ms.header.stamp and dt == dts, (n, m.header.stamp, ms.header.stamp)
        kk = H.view(dt)[:, 0]; H = H[~((kk["intensity"] < -500) & (kk["ring"] >> 8 == 0))]   # girdi bp.bag ise içindeki PG çıkar (boz'da yok)
        k = Hs.view(dts)[:, 0]
        pg = np.flatnonzero((k["intensity"] < -500) & (k["ring"] >> 8 == kay))[::adim]
        P = Hs[pg]; v = P.view(dts)[:, 0]; v["ring"] = 1
        T = np.concatenate([H, P]); so = np.argsort(T.view(dt)[:, 0]["time"], kind="stable")
        m.data = T[so].tobytes(); m.width = len(T); m.height = 1; m.row_step = len(T) * m.point_step
        w.write("/points_raw", m, t); n += 1; g += len(P)
print(cik, n, "kare, kare başına PG", g // max(n, 1))

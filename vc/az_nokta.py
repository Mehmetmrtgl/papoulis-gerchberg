#!/usr/bin/env python3
"""Codex'in düzeniyle karşılaştırma bulutları (belge bölüm 3.2; lvio_claude konteynerinde): az_nokta.py <iş> <giriş.bag> <çıkış.bag> [faz]
  seyrelt   menzil.py bulutunun (m, e<ek>) eski noktalarından yalnız Codex'in seçimi kadarı kalır: şimdiki taramanın girmediği her 0,5 m hücreye en yeni nokta. Poz, zaman, PG aynı.
  codex     'seyrelt' çıktısı Codex'in kullanım biçimine çevrilir: şimdiki tarama önceden 1/3 (faz), eski noktalar işaretsiz (hem harita hem güncelleme), PG işaretli.
  isaretle  Codex'in kendi girdisinin kopyasında eski gerçek noktalara ve PG'ye kaynak numarası yazılır; noktaların yeri, zamanı, sırası değişmez.
Bulutlar: ms = seyrelt(m); mga, mgb = codex(ms, faz 0, 1); aze<x> = codex(seyrelt(e<x>), 0); cdx = Codex'in 09 girdisi; cdh = isaretle(cdx). Kollar vc/liste.py'de."""
import sys

import numpy as np
import rosbag

ALAN = ("x", "y", "z", "intensity", "ring", "time")


def huc(x): k = np.floor(x / 0.5).astype(np.int64); return (k[:, 0] * 2**21 + k[:, 1]) * 2**21 + k[:, 2]


def seyrelt(H, k, f):
    s = k["intensity"] < -500; kay = k["ring"] >> 8; tek = (k["ring"] & 1) == 1
    cur, es, pg = np.flatnonzero(~s), np.flatnonzero(s & (kay >= 1) & (kay <= 9) & tek), np.flatnonzero(s & (kay == 10) & tek)
    es = es[np.argsort(kay[es], kind="stable")]; X = np.stack([k["x"], k["y"], k["z"]], 1).astype(float); u, ilk = np.unique(huc(X[es]), return_index=True); al = es[ilk[~np.isin(u, huc(X[cur]))]]
    return H[np.sort(np.concatenate([cur, al, pg]))], (len(cur), len(al), len(pg))


def codex(H, k, f):
    s = k["intensity"] < -500; kay = k["ring"] >> 8; cur, es, pg = np.flatnonzero(~s)[f::3], np.flatnonzero(s & (kay >= 1) & (kay <= 9)), np.flatnonzero(s & (kay == 10))
    k["intensity"][es] = 0.0; k["ring"][es] = 0
    return H[np.sort(np.concatenate([cur, es, pg]))], (len(cur), len(es), len(pg))


def isaretle(H, k, f):
    pg = k["intensity"] < -500; tt = k["time"][pg][0]; assert (k["time"][pg] == tt).all()
    es = ~pg & (k["intensity"] == 0) & (k["time"] == tt); k["ring"][pg] = 10 << 8 | 1; k["intensity"][es] = -1002.0; k["ring"][es] = 1 << 8 | 1
    return H, (len(k) - es.sum() - pg.sum(), es.sum(), pg.sum())


if __name__ == "__main__":
    is_, gir, cik = sys.argv[1:4]; f = int(sys.argv[4]) if len(sys.argv) > 4 else 0; S = []
    with rosbag.Bag(cik, "w") as w:
        for _, m, t in rosbag.Bag(gir).read_messages(["/points_raw"]):
            of = {q.name: q.offset for q in m.fields}; dt = np.dtype({"names": ALAN, "formats": ["f4"] * 4 + ["u2", "f4"], "offsets": [of[k] for k in ALAN], "itemsize": m.point_step})
            H = np.frombuffer(m.data, np.uint8).reshape(-1, m.point_step).copy(); H, n = {"seyrelt": seyrelt, "codex": codex, "isaretle": isaretle}[is_](H, H.view(dt)[:, 0], f)
            m.data = H.tobytes(); m.width = len(H); m.row_step = m.width * m.point_step; w.write("/points_raw", m, t); S.append(n)
    print(cik.split("/")[-1], len(S), "kare | kare başına şimdiki %d, eski %d, PG %d" % tuple(np.mean(S, 0)))

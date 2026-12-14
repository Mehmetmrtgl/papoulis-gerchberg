#!/usr/bin/env python3
"""Aşama 1 seçim kuralı: iki satırın aynı noktalarda eşleştirilmiş ortalama |hata| farkı (A − B) ve PG A'nın daha iyi olduğu pay,
10 karelik bloklarla bootstrap %95. Varsayılan: geliştirme yarısı, düz bölümler, ana düzen, bütün kaynaklar.
Kullanım: faz1_secim.py '<kayıt glob>' A:B [A:B ...] [--bolum gelistirme|sinama] [--grup duz|donus] [--duzen ana|ikincil]"""
import argparse
import glob

import numpy as np

from faz1_ozet import YARI
from h8_ozet import bolum_turu

p = argparse.ArgumentParser()
p.add_argument("kayit")
p.add_argument("ciftler", nargs="+")
p.add_argument("--bolum", default="gelistirme")
p.add_argument("--grup", default="duz")
p.add_argument("--duzen", default="ana")
p.add_argument("--tekrar", type=int, default=1000)
a = p.parse_args()
dos = sorted(f for f in glob.glob(a.kayit) if not f.endswith("_kare.npz"))
gerek = {"t", "duzen", "z_ref"} | {x for c in a.ciftler for x in c.split(":")}
d = {k: np.concatenate([np.load(f)[k] for f in dos]) for k in gerek}
m = (d["t"] < YARI) if a.bolum == "gelistirme" else (d["t"] >= YARI)
m &= (d["duzen"] < 4) if a.duzen == "ana" else (d["duzen"] == 4)
tur = bolum_turu(d["t"])
m &= tur == a.grup
tk = np.unique(d["t"][m])
ki = np.searchsorted(tk, d["t"])
nk = len(tk)
bas = np.arange(0, nk, 10)
rng = np.random.default_rng(0)
W = np.zeros((a.tekrar, len(bas)))
for i in range(a.tekrar):
    np.add.at(W[i], rng.integers(0, len(bas), len(bas)), 1)
z = d["z_ref"]
for c in a.ciftler:
    A, B = c.split(":")
    s = m & np.isfinite(d[A]) & np.isfinite(d[B])
    fa = np.abs(d[A][s] - z[s]) - np.abs(d[B][s] - z[s])
    k = ki[s]
    b1 = np.add.reduceat(np.bincount(k, weights=fa, minlength=nk), bas)
    b2 = np.add.reduceat(np.bincount(k, weights=(fa < 0).astype(float), minlength=nk), bas)
    bc = np.add.reduceat(np.bincount(k, minlength=nk).astype(float), bas)
    bo, bp = (W @ b1) / (W @ bc), (W @ b2) / (W @ bc)
    lo, hi = np.percentile(bo, [2.5, 97.5])
    karar = "A iyi (aralık 0'ın altında)" if hi < 0 else ("B iyi" if lo > 0 else "fark yok (aralık 0'ı içeriyor)")
    print(f"{A:16s} − {B:16s} n={int(bc.sum()):8d} ort. |hata| farkı {b1.sum() / bc.sum():+.4f} m [{lo:+.4f}, {hi:+.4f}] | "
          f"A daha iyi %{100 * b2.sum() / bc.sum():.1f} [{100 * np.percentile(bp, 2.5):.1f}, {100 * np.percentile(bp, 97.5):.1f}] -> {karar}")

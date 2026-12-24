#!/usr/bin/env python3
"""Eklenen noktaların doğruluğu mu, yalnız orada bulunması mı işe yarıyor? hg kaydından (kameranın gördüğü hücrelerde GERÇEK uzaklık) iki bozuk kopya: neden_plasebo.py <dizi> <parça> <parça sayısı>
  x  gerçek uzaklık + PG'nin aynı karedeki hataları, hücreler arasında karıştırılmış (hata büyüklükleri PG'ninkiyle aynı, yerleri rastgele)
  y  uzaklıklar hücreler arasında karıştırılmış (tamamen anlamsız noktalar: plasebo)
Taban (16 kanal + 9 eski tarama), noktaların yönü, sayısı, zamanı ve işareti hg ile aynı. Çıktı: veri/bag/<dizi>/nh{x,y}<parça>.bag (faz b)"""
import glob, os, sys
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
import numpy as np
V = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path[:0] = [f"{V}/vc"]
import hoca_girdi as h, neden_girdi as ng
dz, a, n = sys.argv[1], int(sys.argv[2]), int(sys.argv[3]); D = h.ko.Dizi(dz); B = f"{h.V}/veri/bag/{dz}"; b0, b1 = D.n * a // n, D.n * (a + 1) // n; w = {k: h.o.Bag1(f"{B}/nh{k}{a}.bag.yarim") for k in "xy"}; rg = np.random.default_rng(1000 + a); S = []
par = lambda k: sorted(glob.glob(f"{B}/h{k}b[0-9]*.bag"), key=lambda s: int(s.rsplit(f"h{k}b", 1)[1][:-4]))
for i, ((m, t, g), (_, _, e)) in enumerate(zip(ng.parcali(par("g"), b0, b1), ng.parcali(par("e"), b0, b1)), b0):
    q, qe = g["intensity"] < -500, e["intensity"] < -500; assert q.sum() == qe.sum() and np.array_equal(g["xyz"][~q], e["xyz"][~qe]), i
    G, E = g["xyz"][q].astype(float), e["xyz"][qe].astype(float); rg_, re = np.linalg.norm(G, axis=1), np.linalg.norm(E, axis=1); aci = np.degrees(np.arccos(np.clip((G * E).sum(1) / np.maximum(rg_ * re, 1e-9), -1, 1))); S.append((len(G), np.median(aci), np.percentile(aci, 99), np.median(abs(re - rg_))))
    for k in "xy":
        z = g.copy(); p = rg.permutation(len(G)); r = rg_ * np.clip(1 + ((re - rg_) / rg_)[p], 0.05, 4) if k == "x" else rg_[p]; z["xyz"][q] = G * (r / rg_)[:, None]; m.width = len(z); m.row_step = m.width * m.point_step; m.data = z.view(np.uint8); w[k].yaz("/points_raw", m, t)
for k in "xy": w[k].kapat(); os.replace(f"{B}/nh{k}{a}.bag.yarim", f"{B}/nh{k}{a}.bag")
S = np.array(S); print(dz, a, b1 - b0, "kare | eklenen nokta", int(S[:, 0].mean()), "| iki koldaki yön farkı ortanca/%99", S[:, 1].mean().round(4), S[:, 2].mean().round(3), "° | PG hata ortancası", S[:, 3].mean().round(3), "m")

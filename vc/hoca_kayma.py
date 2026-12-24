#!/usr/bin/env python3
"""APE nereden geliyor: her koşunun yol boyunca biriken yön hatası (işaretli) ve bunun APE'deki payı. hoca_kayma.py  -> docs/hoca/kayma.json
  yön kayması  100 m'lik parçalarda referansa göre dönme farkının düşey eksen bileşeni (°/100 m, işaretli ortalama ve yayılım)
  yalnız yön   GT hareketi, yalnız koşunun yön hatasıyla yeniden toplanır; yatay APE'si koşununkine yakınsa hata yönden gelir
  boy          ileri yöndeki ölçek hatası (yol oranı - 1, %)"""
import glob
import json
import os
import sys

import numpy as np

V = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path.insert(0, f"{V}/vc")
import hoca_yorunge as hy  # noqa: E402

ko, kd = hy.ko, hy.kd; Rq = lambda q: ko.quat_matris(np.asarray(q, float))


def yon(R): return np.degrees(np.arctan2(R[..., 1, 0], R[..., 0, 0]))


def coz(D, G, yol, P, ok, adim=100.0):
    i = np.flatnonzero(ok); R, p = Rq(P[i, 4:8]), P[i, 1:4]; Rg, pg, s = G[i, :3, :3], G[i, :3, 3], yol[i]; j = np.searchsorted(s, s + adim); m = j < len(i); a, b = np.flatnonzero(m), j[m]
    f = yon(np.einsum("nji,njk->nik", np.einsum("nji,njk->nik", Rg[a], Rg[b]), np.einsum("nji,njk->nik", R[a], R[b]))); Q, t = hy.hizala(p, pg); h = (p @ Q.T + t - pg)[:, :2]; ape = np.sqrt((h ** 2).sum(1).mean())
    # yalnız yön: kareler arası GT adımı, koşunun o andaki yön hatası kadar döndürülür
    y = yon(np.einsum("nji,njk->nik", Rg, Q @ R)); y = np.radians(y - y.mean()); d = np.diff(pg, axis=0); c, n = np.cos(y[:-1]), np.sin(y[:-1]); z = np.r_[[[0, 0, 0]], np.cumsum(np.stack([c * d[:, 0] - n * d[:, 1], n * d[:, 0] + c * d[:, 1], d[:, 2]], 1), 0)]; Q2, t2 = hy.hizala(z, pg); h2 = (z @ Q2.T + t2 - pg)[:, :2]
    boy = np.linalg.norm(p[b] - p[a], axis=1) / np.maximum(np.linalg.norm(pg[b] - pg[a], axis=1), 1) - 1
    return dict(ape=float(ape), yon_ort=float(f.mean()), yon_std=float(f.std()), yalniz_yon=float(np.sqrt((h2 ** 2).sum(1).mean())), boy=float(np.median(boy) * 100), benzer=float(np.corrcoef(h.ravel(), h2.ravel())[0, 1]))


if __name__ == "__main__":
    C = {}
    for dz in ("05", "07", "09"):
        D = ko.Dizi(dz); G = D.gt(); yol = np.r_[0, np.cumsum(np.linalg.norm(np.diff(G[:, :3, 3], axis=0), axis=1))]; K = {"16 kanal": glob.glob(f"{hy.KN}/kk_fl_16_{dz}_*"), "gerçek 64": glob.glob(f"{hy.KN}/kk_fl_64_{dz}_*") + [hy.KOSU[dz]["k64"]], "PG (Codex)": [hy.KOSU[dz]["pg"]]}
        for k, ad in dict(t="16+10", p="16+10+PG", e="PG, ortak hücre", g="gerçek, ortak hücre", k="gerçek 64+10", i="LiDAR ara değeri", o="16+10, GPS'siz", q="16+10+PG, GPS'siz", c="yalnız kamera, aynı hücre").items(): K[ad] = glob.glob(f"{V}/sonuc/fl/h{k}_{dz}_f*")
        for k, ad in dict(k16="16 kanal, yeni koşu", tam="PG 64 satır", k64="gerçek 64, yeni koşu", k64a="gerçek 64, açı düzeltmeli").items(): K[ad] = glob.glob(f"{V}/sonuc/fl/{k}_{dz}_f*")
        E = ko.PozTablosu.tum(f"{ko.CIKTI}/ekf/{dz}.tum", T_ek=np.linalg.inv(D.kal["T_velo_imu"])); R, p = E.poz(D.t_tetik); S = {"EKF'nin kendisi": [coz(D, G, yol, np.c_[D.t_tetik, p, ko.matris_quat(R)], np.ones(D.n, bool))]}
        for ad, L in K.items():
            S[ad] = [coz(D, G, yol, *hy.yukle(y, D)) for y in sorted(L) if os.path.exists(f"{y}/olcu.json")]
        C[dz] = {k: v for k, v in S.items() if v}; print(f"== {dz}")
        for k, v in C[dz].items(): o = {q: np.median([x[q] for x in v]) for q in v[0]}; print(f"  {k:22s} ({len(v):2d}) APE {o['ape']:.2f} | yön kayması {o['yon_ort']:+.3f} ± {o['yon_std']:.3f} °/100 m | yalnız yön hatasıyla APE {o['yalniz_yon']:.2f} (benzerlik {o['benzer']:.2f}) | boy {o['boy']:+.2f} %")
    json.dump(C, open(f"{V}/docs/hoca/kayma.json", "w"), indent=1, ensure_ascii=False)

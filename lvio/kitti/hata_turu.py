#!/usr/bin/env python3
"""Doldurma yöntemlerinin hata türü (koşusuz; ana makinede, scipy). Kullanım: python3 hata_turu.py <dizi> [--kare_sayisi N]
Girdi: kamera_derinlik.py --dok çıktısı <dizi>_nokta.npz (başvuru noktalarının 64 kanal taramasındaki indisi; SGBM ve PG
  uzaklığı s). Başvuru noktaları kamera_derinlik.py ile aynı: r % 4 != 0 halkaları, EKF ile tetik zamanına deskew'li, cam2
  görüntüsünde. Deskew burada aynı k_ortak işlevleriyle yeniden hesaplanır.
Ara değer (zbag.py --sanal_uzaklik ara ile aynı): üstteki (r − r % 4) ve alttaki (+4) gerçek 16 kanal halkasında azimutça en yakın
  noktaların uzaklıkları gu, gl (iki halkada da kuşatan noktalar ≤ 0.5°); s = gu + (r % 4) / 4 (gl − gu).
e = s − g (g = başvuru noktasının deskew'li uzaklığı); her yöntem kendi geçerli noktalarında.
Kenar: başvuru noktasının tam 64 kanal taramasında aynı halkadaki iki azimut komşusu ve r ± 1 halkalarındaki azimutça en yakın
  noktası (≤ 0.5°) arasından herhangi birinin uzaklığı |g_n − g| / g > 0.1 ise; yoksa düz.
Düzlem uzaklığı: sorgu noktasının 0.5 m içindeki tam 64 kanal noktalarından en yakın 30'u (en az 5) ile PCA düzlemi; dik uzaklık.
  Sanal nokta = d · s (d başvuru noktasının yönü); başvuru satırı: gerçek başvuru noktasının kendisi.
Çıktı results/lvio/kitti_arama/kamera_derinlik/<dizi>_hata_turu.json.
--fs: yöntemler fs (FoundationStereo) ve pg_fs (16 kanal + FoundationStereo), girdi <dizi>_nokta_fs.npz (fs_pg.py; aynı başvuru
  noktaları, aynı sırada); çıktı <dizi>_hata_turu_fs.json."""
import argparse
import json
import os
import sys

import numpy as np
from scipy.spatial import cKDTree

sys.path.insert(0, "/home/mehmet/papoulis-gerchberg-version-claude/scripts/kitti")
import k_ortak as ko  # noqa: E402

KOK = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
Y = f"{KOK}/results/lvio/kitti_arama/kamera_derinlik"
KUTU = [("0-10", 0, 10), ("10-20", 10, 20), ("20-40", 20, 40), ("40+", 40, 1e9), ("tum", 0, 1e9)]
YONTEM = ("stereo", "pg_16_1", "ara")


def halka_sirali(az, r, R):
    idx = np.flatnonzero(r == R)
    o = np.argsort(az[idx], kind="stable")
    return idx[o], az[idx][o]


def en_yakin(ids, azs, q_az, en_fazla=0.5):
    """Azimutça en yakın nokta (indis) ve geçerlilik."""
    if len(ids) < 2:
        return np.zeros(len(q_az), np.int64), np.zeros(len(q_az), bool)
    j = np.clip(np.searchsorted(azs, q_az), 1, len(azs) - 1)
    ds, da = q_az - azs[j - 1], azs[j] - q_az
    k = np.where(np.abs(ds) <= np.abs(da), j - 1, j)
    return ids[k], np.minimum(np.abs(ds), np.abs(da)) <= en_fazla


def ara_deger(L, r, az, g, q):
    """zbag.halka_komsu + ara: q başvuru indisleri."""
    rr = r[q]
    ust = rr - rr % 4
    gu, gl = np.full(len(q), np.nan), np.full(len(q), np.nan)
    gec_u, gec_a = np.zeros(len(q), bool), np.zeros(len(q), bool)
    for R in range(0, 64, 4):
        ids, azs = halka_sirali(az, r, R)
        if len(ids) < 2:
            continue
        for hedef, gg, gc in ((ust == R, gu, gec_u), (ust + 4 == R, gl, gec_a)):
            m = np.flatnonzero(hedef)
            if not len(m):
                continue
            j = np.clip(np.searchsorted(azs, az[q[m]]), 1, len(azs) - 1)
            ds, da = az[q[m]] - azs[j - 1], azs[j] - az[q[m]]
            k = np.where(np.abs(ds) <= np.abs(da), ids[j - 1], ids[j])
            gg[m] = g[k]
            gc[m] = (np.abs(ds) <= 0.5) & (np.abs(da) <= 0.5)
    s = gu + (rr % 4) / 4.0 * (gl - gu)
    return np.where(gec_u & gec_a & (s > 0), s, np.nan)


def kenar_bayragi(L, r, az, g, q):
    ken = np.zeros(len(q), bool)
    rq = r[q]
    for R in range(64):
        ids, azs = halka_sirali(az, r, R)
        if len(ids) < 2:
            continue
        pos = np.empty(len(r), np.int64)
        pos[ids] = np.arange(len(ids))
        m = np.flatnonzero(rq == R)                                # aynı halka: iki azimut komşusu
        if len(m):
            p = pos[q[m]]
            for dp in (-1, 1):
                pn = np.clip(p + dp, 0, len(ids) - 1)
                ok = (pn != p) & (np.abs(azs[pn] - azs[p]) <= 0.5)
                rel = np.abs(g[ids[pn]] - g[q[m]]) / g[q[m]]
                ken[m] |= ok & (rel > 0.1)
        for dr in (-1, 1):                                         # komşu halkalar: R noktaları, r = R − dr olan sorgular
            m = np.flatnonzero(rq == R - dr)
            if not len(m):
                continue
            k, ok = en_yakin(ids, azs, az[q[m]])
            rel = np.abs(g[k] - g[q[m]]) / g[q[m]]
            ken[m] |= ok & (rel > 0.1)
    return ken


def duzlem_uzaklik(agac, L, X, k=30, yaricap=0.5, en_az=5):
    out = np.full(len(X), np.nan)
    if not len(X):
        return out
    dist, ind = agac.query(X, k=k, distance_upper_bound=yaricap, workers=4)
    var = np.isfinite(dist)
    n = var.sum(1)
    ok = n >= en_az
    if not ok.any():
        return out
    dist, ind, var, n, Xo = dist[ok], ind[ok], var[ok], n[ok], X[ok]
    P = L[np.where(var, ind, 0)]                                   # (m, k, 3)
    w = var[:, :, None].astype(np.float64)
    c = (P * w).sum(1) / n[:, None]
    Q = (P - c[:, None]) * w
    C = np.einsum("mki,mkj->mij", Q, Q)
    _, V = np.linalg.eigh(C)
    out[ok] = np.abs(np.einsum("mi,mi->m", Xo - c, V[:, :, 0]))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dizi")
    ap.add_argument("--kare_sayisi", type=int, default=0)
    ap.add_argument("--fs", action="store_true")
    a = ap.parse_args()
    dz = a.dizi
    global YONTEM
    Dn = np.load(f"{Y}/{dz}_nokta.npz")
    kare, idx = Dn["kare"], Dn["idx"]
    if a.fs:
        YONTEM = ("fs", "pg_fs")
        Df = np.load(f"{Y}/{dz}_nokta_fs.npz")
        assert len(Df["idx"]) == len(idx) and (Df["idx"] == idx).all() and (Df["kare"] == kare).all()
    D = ko.Dizi(dz)
    kal = D.kal
    ekf = ko.PozTablosu.tum(f"{ko.CIKTI}/ekf/{dz}.tum", T_ek=np.linalg.inv(kal["T_velo_imu"]))
    n = D.n if not a.kare_sayisi else min(D.n, a.kare_sayisi)
    sinir = np.searchsorted(kare, np.arange(n + 1))
    T = dict(g=[], ken=[], **{f"e_{y}": [] for y in YONTEM}, **{f"dz_{y}": [] for y in YONTEM}, dz_gercek=[])
    for i in range(n):
        b0, b1 = sinir[i], sinir[i + 1]
        if b1 == b0:
            continue
        q = idx[b0:b1].astype(np.int64)
        p = np.fromfile(f"{D.kok}/velodyne_points/data/{D.bas + i:010d}.bin", np.float32).reshape(-1, 4)[:, :3].astype(np.float64)
        r = ko.halkalar(p)
        tn = ko.nokta_zamani(p, D.t_bas[i], D.t_son[i])
        L = ko.sensore(ko.dunyaya(p, tn, ekf), ekf, D.t_tetik[i])
        g = np.linalg.norm(L, axis=1)
        az = ko.azimut(L)
        gq = g[q]
        d = L[q] / gq[:, None]
        if a.fs:
            s = dict(fs=Df["fs"][b0:b1].astype(np.float64), pg_fs=Df["pg_fs"][b0:b1].astype(np.float64))
        else:
            s = dict(stereo=Dn["stereo"][b0:b1].astype(np.float64), pg_16_1=Dn["pg_16_1"][b0:b1].astype(np.float64),
                     ara=ara_deger(L, r, az, g, q))
        agac = cKDTree(L)
        T["g"].append(gq.astype(np.float32))
        T["ken"].append(kenar_bayragi(L, r, az, g, q))
        T["dz_gercek"].append(duzlem_uzaklik(agac, L, L[q]).astype(np.float32))
        for y in YONTEM:
            T[f"e_{y}"].append((s[y] - gq).astype(np.float32))
            v = np.isfinite(s[y])
            dd = np.full(len(q), np.nan)
            dd[v] = duzlem_uzaklik(agac, L, d[v] * s[y][v][:, None])
            T[f"dz_{y}"].append(dd.astype(np.float32))
        if i % 200 == 0:
            print(f"{dz} {i}/{n}", flush=True)
    T = {k: np.concatenate(v) for k, v in T.items()}
    g, ken = T["g"], T["ken"]
    out = dict(dizi=dz, kare=n, n_basvuru=int(len(g)), kenar_payi=float(ken.mean()))
    for y in YONTEM:
        e = T[f"e_{y}"].astype(np.float64)
        v = np.isfinite(e)
        o = dict(n=int(v.sum()))
        for ad, m in (("kenar", ken), ("duz", ~ken)):
            mm = v & m
            em, gm = e[mm], g[mm]
            o[ad] = dict(n=int(mm.sum()), ortanca_bagil=float(np.median(np.abs(em) / gm)), ortalama_abs_m=float(np.abs(em).mean()),
                         ortanca_isaretli_m=float(np.median(em)), pay_abs_gt_1m=float((np.abs(em) > 1).mean()))
        for ad, lo, hi in KUTU:
            mm = v & (g >= lo) & (g < hi)
            em = e[mm]
            o[ad] = dict(n=int(mm.sum()), ortanca_isaretli_m=float(np.median(em)),
                         yuzdelik=[float(x) for x in np.percentile(em, [5, 25, 50, 75, 95])])
        dd = T[f"dz_{y}"][v & np.isfinite(T[f"dz_{y}"])].astype(np.float64)
        o["duzlem"] = dict(n=int(len(dd)), ortanca_m=float(np.median(dd)), p90_m=float(np.percentile(dd, 90)))
        out[y] = o
    dd = T["dz_gercek"][np.isfinite(T["dz_gercek"])].astype(np.float64)
    out["gercek64"] = dict(duzlem=dict(n=int(len(dd)), ortanca_m=float(np.median(dd)), p90_m=float(np.percentile(dd, 90))))
    ek = ("_fs" if a.fs else "") + ("" if not a.kare_sayisi else f"_deneme{a.kare_sayisi}")
    json.dump(out, open(f"{Y}/{dz}_hata_turu{ek}.json", "w"), indent=1)
    print("bitti", json.dumps(out)[:400], flush=True)


if __name__ == "__main__":
    main()

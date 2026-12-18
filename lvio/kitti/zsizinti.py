#!/usr/bin/env python3
"""KITTI zengin deneyi, GPS sızıntısı kanıtı (ana makinede): Aşama 1 LVI-SAM 16+10 tarama (z16x10, OXTS EKF pozlarıyla
birikim) tahminleri ile OXTS EKF yörüngesi, GT'ye göre.
  - Tüm yörüngeler velo çerçevesinde, kamera tetik zamanlarında (KITTI kare zamanı): kestirim keval.ara_deger ile (LVI-SAM
    ~her 2. taramada poz verir, arası ara değer), EKF k_ortak.PozTablosu ile (T_ek = T_imu_velo; zbag.py ile aynı).
  - Hata eğrisi: konumlar GT'ye tek SE(3) Umeyama ile hizalanır (keval / k_odom_degerlendir ile aynı), kare başına yatay
    hata |Δxy|.
  - Benzerlik: ardışık kareler arası göreli hareket rel_A(i) = A_i^-1 A_{i+1}; iki yörünge için fark
    rel_A^-1 rel_B'nin öteleme normu (mm) ve dönme açısı (°/1000); kare ortalaması ve ortancası. Ayrıca kare başına
    göreli öteleme hata vektörlerinin (A − GT ile B − GT, 3 bileşen birlikte) Pearson korelasyonu.
  - Başvuru: aynı algoritmanın K3 gerçek 16 kanal koşusu kk_lv_16_<D>_1 (birikim yok).
Çıktı: results/lvio/kitti_zengin/sizinti.json, sekil/sizinti_hata.png.  Kullanım: zsizinti.py"""
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import keval  # noqa: E402

ko, kd = keval.ko, keval.kd
BAZ = keval.BAZ
Z = f"{keval.KOK}/results/lvio/kitti_zengin"
K3 = f"{keval.KOK}/results/lvio/kitti_kanal/runs"
RENK = {"ekf": "#f47230", "z": "#257de0", "k3": "#9c9c9c"}


def kestirim(rd, D):
    e = np.loadtxt(f"{rd}/tum.txt").reshape(-1, 8)
    e[:, 0] -= BAZ
    e = e[np.argsort(e[:, 0])]
    e = keval.velo_cercevesi(e, open(f"{rd}/cerceve.txt").read(), D.kal["T_velo_imu"])
    E = keval.ara_deger(e, D.t_tetik)
    return kd.matris(E), ~kd.bos(E)


def ekf_matris(dz, D):
    ekf = ko.PozTablosu.tum(f"{ko.CIKTI}/ekf/{dz}.tum", T_ek=np.linalg.inv(D.kal["T_velo_imu"]))
    R, p = ekf.poz(D.t_tetik)
    T = np.tile(np.eye(4), (len(p), 1, 1))
    T[:, :3, :3], T[:, :3, 3] = R, p
    return T


def yatay_hata(T, gec, G):
    i = np.flatnonzero(gec)
    R, t = kd.bd.umeyama(T[i, :3, 3], G[i, :3, 3])
    f = T[i, :3, 3] @ R.T + t - G[i, :3, 3]
    h = np.full(len(G), np.nan)
    h[i] = np.linalg.norm(f[:, :2], axis=1)
    return h


def goreli(T):
    return np.linalg.inv(T[:-1]) @ T[1:]


def fark(A, B, gec):
    d = np.linalg.inv(goreli(A)) @ goreli(B)
    ok = gec[:-1] & gec[1:]
    tr = np.linalg.norm(d[ok, :3, 3], axis=1)
    ac = np.degrees(np.arccos(np.clip((np.trace(d[ok, :3, :3], axis1=1, axis2=2) - 1) / 2, -1, 1)))
    return dict(oteleme_mm_ort=1e3 * float(tr.mean()), oteleme_mm_ortanca=1e3 * float(np.median(tr)),
                donme_mdeg_ort=1e3 * float(ac.mean()), donme_mdeg_ortanca=1e3 * float(np.median(ac)), n=int(ok.sum()))


def korelasyon(A, B, G, gec):
    ok = gec[:-1] & gec[1:]
    eA = (np.linalg.inv(goreli(G)) @ goreli(A))[ok, :3, 3].ravel()
    eB = (np.linalg.inv(goreli(G)) @ goreli(B))[ok, :3, 3].ravel()
    return float(np.corrcoef(eA, eB)[0, 1])


def main():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    out = {}
    fig, ax = plt.subplots(3, 1, figsize=(11, 10), constrained_layout=True)
    for j, dz in enumerate(("05", "07", "09")):
        D = ko.Dizi(dz)
        G = D.gt()
        tt = D.t_tetik - D.t_tetik[0]
        TE = ekf_matris(dz, D)
        tum = np.ones(len(G), bool)
        hE = yatay_hata(TE, tum, G)
        o = {"ekf": dict(ape_yatay=float(np.sqrt(np.nanmean(hE ** 2))), gt_fark=fark(TE, G, tum))}
        a = ax[j]
        a.plot(tt, hE, color=RENK["ekf"], lw=2, label="OXTS EKF", zorder=3)
        T3, g3 = kestirim(f"{K3}/kk_lv_16_{dz}_1", D)
        h3 = yatay_hata(T3, g3, G)
        o["k3_16_1"] = dict(ape_yatay=float(np.sqrt(np.nanmean(h3 ** 2))), ekf_fark=fark(T3, TE, g3), gt_fark=fark(T3, G, g3),
                            gt_hata_korelasyon_ekf=korelasyon(T3, TE, G, g3))
        a.plot(tt, h3, color=RENK["k3"], lw=1.2, ls="--", label="LVI-SAM gerçek 16 (K3, kk_lv_16_1)", zorder=2)
        for k in (1, 2, 3):
            rd = f"{Z}/runs/kz_lv_z16x10_{dz}_{k}"
            T, g = kestirim(rd, D)
            hz = yatay_hata(T, g, G)
            o[f"z16x10_{k}"] = dict(ape_yatay=float(np.sqrt(np.nanmean(hz ** 2))), ekf_fark=fark(T, TE, g),
                                    gt_fark=fark(T, G, g), gt_hata_korelasyon_ekf=korelasyon(T, TE, G, g))
            a.plot(tt, hz, color=RENK["z"], lw=1.2, alpha=1.0 if k == 1 else 0.55,
                   label="LVI-SAM 16+10 tarama (Aşama 1, koşu 1–3)" if k == 1 else None, zorder=4)
        a.set_title(f"Dizi {dz}", loc="left", fontsize=11)
        a.set_ylabel("yatay hata (m)")
        a.grid(color="#e6e6e6", lw=0.6)
        for s in ("top", "right"):
            a.spines[s].set_visible(False)
        out[dz] = o
    ax[-1].set_xlabel("zaman (s)")
    ax[0].legend(loc="upper left", frameon=False, fontsize=9)
    fig.suptitle("GT'ye göre kare başına yatay hata (tek SE(3) Umeyama hizalaması)", x=0.01, ha="left")
    os.makedirs(f"{Z}/sekil", exist_ok=True)
    fig.savefig(f"{Z}/sekil/sizinti_hata.png", dpi=130)
    json.dump(out, open(f"{Z}/sizinti.json", "w"), indent=1)
    for dz, o in out.items():
        for k, v in o.items():
            print(dz, k, json.dumps(v))


if __name__ == "__main__":
    main()

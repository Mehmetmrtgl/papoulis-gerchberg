#!/usr/bin/env python3
"""KITTI 09: birikim (Fused 16 + 10 tarama) neden APE'yi artırıyor? Bölüm (20 karelik derinlik bloğu = 2 s) başına:
  - ORB noktası sapması (ortalama d − g, saklı halkalara karşı; k_derinlik.py blok toplamları): pg_16_1, pg_16_10 (EKF),
    pg_16_10_gt (aynı birikim GT pozlarıyla; yalnız derinlik başvurusu), seyrek_16_10(_gt), stereo;
  - yol oranı: koşu başına kestirimin bölümdeki ardışık geçerli kareler arası yolu / GT'ninki (rijit hizalamadan bağımsız),
    10 koşunun ortancası;
  - EKF birikim hatası: 1 s pencerede (10 tarama) göreli hareketin GT'ye göre öteleme hatası (m) ve dönme hatası (°),
    bölüm içi ortalama (k_ekf_denetim.py ile aynı tanım);
  - hız ve sapma (yaw) hızı (GT).
Sonra bölümler arası ilişki: Δyol oranı (16+10 − 16) ile Δsapma, EKF hatası, (EKF − GT) birikim sapması.
Ana makinede. Kullanım: k09_inceleme.py [--dizi 09] [--json …]"""
import argparse
import glob
import json
import os
import re
import sys

import numpy as np

_B = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, _B)
sys.path.insert(0, os.path.join(_B, ".."))
import k_ortak as ko  # noqa: E402
import bolum_degerlendir as bd  # noqa: E402
from k_odom_degerlendir import bos, matris  # noqa: E402

KOLLAR_D = ["stereo", "pg_16_1", "pg_16_10", "pg_16_10_gt", "seyrek_16_10", "seyrek_16_10_gt"]
KOLLAR_O = ["stereo", "pg_16_1", "pg_16_10", "pg_32_1"]


def spearman(x, y):
    m = np.isfinite(x) & np.isfinite(y)
    rx, ry = np.argsort(np.argsort(x[m])), np.argsort(np.argsort(y[m]))
    return float(np.corrcoef(rx, ry)[0, 1]), int(m.sum())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dizi", default="09")
    ap.add_argument("--json", default=None)
    ap.add_argument("--onek", default=None)        # koşu klasörü öneki (varsayılan k<dizi>_); GT birikim koşuları: k09gt_
    ap.add_argument("--kollar", default=",".join(KOLLAR_O))
    a = ap.parse_args()
    d = a.dizi
    D = ko.Dizi(d)
    G = D.gt()
    t = D.t_tetik
    n = D.n
    Z = np.load(f"{ko.CIKTI}/derinlik/{d}.npz")
    bilgi = json.loads(str(Z["bilgi"]))
    blok = bilgi["blok"]
    anahtar = list(Z["anahtar"])
    V = Z["deger"].astype(np.float64)
    nb = V.shape[1]
    kare_blok = np.arange(n) // blok

    # 1) ORB ve tüm noktalar sapması, blok başına
    sap = {}
    for kol in KOLLAR_D:
        for kume in ("orb", "tum"):
            k = f"{kol}|{kume}"
            if k in anahtar:
                v = V[anahtar.index(k)]
                with np.errstate(invalid="ignore", divide="ignore"):
                    sap[k] = np.where(v[:, 0] > 0, v[:, 2] / v[:, 0], np.nan)
                    sap[k + "|n"] = v[:, 0]
    # 2) GT hız / sapma hızı / yol
    p = G[:, :3, 3]
    adim = np.r_[0, np.linalg.norm(np.diff(p[:, :2], axis=0), axis=1)]
    yaw = np.unwrap(np.arctan2(G[:, 1, 0], G[:, 0, 0]))
    dt = np.r_[np.nan, np.diff(t)]
    hiz = np.array([adim[kare_blok == b].sum() / max(t[kare_blok == b][-1] - t[kare_blok == b][0], 1e-6) for b in range(nb)])
    yaw_hiz = np.array([np.degrees(abs(yaw[kare_blok == b][-1] - yaw[kare_blok == b][0])) /
                        max(t[kare_blok == b][-1] - t[kare_blok == b][0], 1e-6) for b in range(nb)])
    gt_yol = np.array([adim[kare_blok == b][1:].sum() for b in range(nb)])
    # 3) EKF 1 s pencere hatası (k_ekf_denetim.py tanımı), bitiş karesinin bloğuna
    ekf = ko.PozTablosu.tum(f"{ko.CIKTI}/ekf/{d}.tum", T_ek=np.linalg.inv(D.kal["T_velo_imu"]))
    R, pe = ekf.poz(t)
    E = np.tile(np.eye(4), (n, 1, 1))
    E[:, :3, :3], E[:, :3, 3] = R, pe
    e_ot, e_dr, e_rp = np.full(n, np.nan), np.full(n, np.nan), np.full(n, np.nan)
    for i in range(9, n):
        Ag = np.linalg.inv(G[i - 9]) @ G[i]
        Ae = np.linalg.inv(E[i - 9]) @ E[i]
        F = np.linalg.inv(Ag) @ Ae
        e_dr[i] = np.degrees(np.arccos(np.clip((np.trace(F[:3, :3]) - 1) / 2, -1, 1)))
        e_ot[i] = np.linalg.norm(F[:3, 3])
        e_rp[i] = np.degrees(np.arccos(np.clip(F[2, 2], -1, 1)))
    ekf_ot = np.array([np.nanmean(e_ot[kare_blok == b]) for b in range(nb)])
    ekf_dr = np.array([np.nanmean(e_dr[kare_blok == b]) for b in range(nb)])
    ekf_rp = np.array([np.nanmean(e_rp[kare_blok == b]) for b in range(nb)])
    # 4) yol oranı ve hizalanmış yatay hata, koşu başına, blok başına
    KOLLAR_O[:] = a.kollar.split(",")
    onek = a.onek or f"k{d}_"
    kosular = sorted(glob.glob(f"{ko.CIKTI}/odom/{onek}*/bitti"), key=lambda s: int(re.search(r"_(\d+)/bitti", s).group(1)))
    yo = {k: [] for k in KOLLAR_O}
    hata = {k: [] for k in KOLLAR_O}
    yaw_h = {k: [] for k in KOLLAR_O}
    for b_ in kosular:
        for kol in KOLLAR_O:
            f = os.path.join(os.path.dirname(b_), f"{kol}.tum")
            if not (os.path.exists(f) and os.path.getsize(f) > 0):
                continue
            e = bd.tum_oku(f)
            k = np.clip(np.searchsorted(t, e[:, 0]), 1, n - 1)
            k = np.where(np.abs(t[k - 1] - e[:, 0]) < np.abs(t[k] - e[:, 0]), k - 1, k)
            ok = (np.abs(t[k] - e[:, 0]) < 0.005) & ~bos(e)
            gec = np.zeros(n, bool)
            gec[k[ok]] = True
            P = np.full((n, 3), np.nan)
            P[k[ok]] = matris(e[ok])[:, :3, 3]
            i = np.flatnonzero(gec)
            Rr, tt = bd.umeyama(P[i], p[i])
            Ph = P @ Rr.T + tt
            st = np.r_[np.nan, np.linalg.norm(np.diff(Ph[:, :2], axis=0), axis=1)]
            ard = np.r_[False, gec[1:] & gec[:-1]]
            r = np.full(nb, np.nan)
            for b in range(nb):
                m = (kare_blok == b) & ard
                if m.sum() >= blok // 2 and adim[m].sum() > 1.0:
                    r[b] = st[m].sum() / adim[m].sum()
            yo[kol].append(r)
            # bölüm başına yaw hatası (°): kestirimin bölüm içi yaw değişimi − GT'ninki (ardışık geçerli kareler)
            Re = np.full((n, 3, 3), np.nan)
            Re[k[ok]] = matris(e[ok])[:, :3, :3]
            ye = np.unwrap(np.where(gec, np.arctan2(Re[:, 1, 0], Re[:, 0, 0]), 0.0))
            dye = np.r_[np.nan, np.diff(ye)] - np.r_[np.nan, np.diff(yaw)]
            dye[~ard] = np.nan
            yh = np.array([np.degrees(np.nansum(dye[kare_blok == b])) for b in range(nb)])
            yaw_h[kol].append(yh)
            hv = np.linalg.norm((Ph - p)[:, :2], axis=1)
            hata[kol].append(np.array([np.nanmean(hv[kare_blok == b]) if gec[kare_blok == b].any() else np.nan for b in range(nb)]))
    yo_med = {k: np.nanmedian(np.array(v), axis=0) for k, v in yo.items() if v}
    hata_med = {k: np.nanmedian(np.array(v), axis=0) for k, v in hata.items() if v}
    yaw_med = {k: np.nanmedian(np.array(v), axis=0) for k, v in yaw_h.items() if v}
    # 5) çıktı
    S = dict(blok=blok, n_blok=nb, gt_yol=gt_yol.tolist(), hiz=hiz.tolist(), yaw_hiz=yaw_hiz.tolist(),
             ekf_ot=ekf_ot.tolist(), ekf_dr=ekf_dr.tolist(), ekf_rp=ekf_rp.tolist(),
             sapma={k: v.tolist() for k, v in sap.items()}, yol_orani={k: v.tolist() for k, v in yo_med.items()},
             hata={k: v.tolist() for k, v in hata_med.items()}, yaw_hata={k: v.tolist() for k, v in yaw_med.items()},
             yaw_hata_kosu={k: np.array(v).tolist() for k, v in yaw_h.items()},
             yol_orani_kosu={k: np.array(v).tolist() for k, v in yo.items()})
    # koşu başına APE ve eşli testler
    from k_odom_degerlendir import kol_degerlendir
    from faz2_ozet import isaret_p, permutasyon_p
    gt_tum = np.c_[t, p]
    ape = {kol: [] for kol in KOLLAR_O}
    for b_ in kosular:
        for kol in KOLLAR_O:
            f = os.path.join(os.path.dirname(b_), f"{kol}.tum")
            r = kol_degerlendir(bd.tum_oku(f), G, t, D.kal["T_cam0_velo"], gt_tum) if os.path.exists(f) and os.path.getsize(f) > 0 else {}
            ape[kol].append(r.get("ape_yatay", np.nan))
    S_ape = {kol: v for kol, v in ape.items()}
    testler = []
    for A_, B_ in (("pg_16_10", "pg_16_1"), ("pg_16_10_gt", "pg_16_1"), ("pg_16_10_gt", "pg_16_10"), ("stereo", "pg_16_10")):
        if A_ in ape and B_ in ape:
            x = np.array(ape[A_]) - np.array(ape[B_])
            x = x[np.isfinite(x)]
            if len(x):
                testler.append(dict(a=A_, b=B_, ort_fark=float(x.mean()), a_kucuk=int((x < 0).sum()), n=len(x),
                                    isaret_p=float(isaret_p(x)), perm_p=float(permutasyon_p(x))))
    print("yatay APE koşu başına (m):", {k: [round(float(x), 2) for x in v] for k, v in ape.items()})
    print("ortanca:", {k: round(float(np.nanmedian(v)), 2) for k, v in ape.items()})
    for tt_ in testler:
        print(f"  {tt_['a']} − {tt_['b']}: ort. fark {tt_['ort_fark']:+.2f} m, A < B {tt_['a_kucuk']}/{tt_['n']}, "
              f"işaret p {tt_['isaret_p']:.3f}, permütasyon p {tt_['perm_p']:.4f}")
    S["ape_kosu"], S["testler"] = S_ape, testler
    dyo = yo_med["pg_16_10"] - yo_med["pg_16_1"]
    dsap = sap["pg_16_10|orb"] - sap["pg_16_1|orb"]
    dsap_ekf = sap["pg_16_10|orb"] - sap["pg_16_10_gt|orb"]
    iliski = {}
    for ad, x in (("Δsapma ORB (16+10 − 16)", dsap), ("Δsapma ORB (EKF − GT birikim)", dsap_ekf), ("EKF öteleme hatası", ekf_ot),
                  ("EKF dönme hatası", ekf_dr), ("hız", hiz), ("yaw hızı", yaw_hiz)):
        iliski[ad] = spearman(x, dyo)
    S["iliski_dyo"] = iliski
    dyaw = yaw_med["pg_16_10"] - yaw_med["pg_16_1"]
    S["iliski_dyaw"] = {ad: spearman(x, dyaw) for ad, x in (
        ("Δsapma ORB (16+10 − 16)", dsap), ("Δsapma ORB (EKF − GT birikim)", dsap_ekf), ("EKF öteleme hatası", ekf_ot),
        ("EKF dönme hatası", ekf_dr), ("hız", hiz), ("yaw hızı", yaw_hiz))}
    w = gt_yol
    ozet = {}
    for k in ("pg_16_1", "pg_16_10", "pg_16_10_gt", "seyrek_16_10", "seyrek_16_10_gt", "stereo"):
        for kume in ("orb", "tum"):
            kk = f"{k}|{kume}"
            if kk in sap:
                nn = sap[kk + "|n"]
                ozet[kk] = float(np.nansum(sap[kk] * nn) / nn[np.isfinite(sap[kk])].sum())
    S["sapma_dizi"] = ozet
    S["yol_orani_dizi"] = {k: float(np.nansum(v * w) / w[np.isfinite(v)].sum()) for k, v in yo_med.items()}
    yol = a.json or f"{ko.CIKTI}/odom/{onek}inceleme.json"
    json.dump(S, open(yol, "w"), indent=1)
    print(f"{d}: {nb} bölüm ({blok} kare), {len(kosular)} koşu -> {yol}")
    print("dizi sapması (m):", {k: round(v, 3) for k, v in ozet.items()})
    print("dizi yol oranı (yola ağırlıklı ortanca):", {k: round(v, 4) for k, v in S["yol_orani_dizi"].items()})
    print("Δyol oranı ile Spearman (ρ, n):", {k: (round(r, 2), m) for k, (r, m) in iliski.items()})
    print("Δyaw hatası ile Spearman (ρ, n):", {k: (round(r, 2), m) for k, (r, m) in S["iliski_dyaw"].items()})
    for kol in KOLLAR_O:
        Y = np.array(yaw_h[kol])
        print(f"{kol}: toplam yaw hatası koşu başına (°): {np.round(np.nansum(Y, axis=1), 2).tolist()}; |yaw| bölüm toplamı ortancası "
              f"{np.nanmedian(np.nansum(np.abs(Y), axis=1)):.2f}")
    print("\nbölüm | GT yol m | hız m/s | yaw °/s | EKF öt m | EKF dön ° | sap16 | sap16+10 | sap16+10gt | yo16 | yo16+10 | hata16 | hata16+10 | yaw16 ° | yaw16+10 °")
    for b in range(nb):
        print(f"{b:3d} | {gt_yol[b]:5.1f} | {hiz[b]:4.1f} | {yaw_hiz[b]:5.1f} | {ekf_ot[b]:.3f} | {ekf_dr[b]:.3f} | "
              f"{sap['pg_16_1|orb'][b]:+.3f} | {sap['pg_16_10|orb'][b]:+.3f} | {sap['pg_16_10_gt|orb'][b]:+.3f} | "
              f"{yo_med['pg_16_1'][b]:.4f} | {yo_med['pg_16_10'][b]:.4f} | {hata_med['pg_16_1'][b]:5.1f} | {hata_med['pg_16_10'][b]:5.1f} | {yaw_med['pg_16_1'][b]:+.3f} | {yaw_med['pg_16_10'][b]:+.3f}")


if __name__ == "__main__":
    main()

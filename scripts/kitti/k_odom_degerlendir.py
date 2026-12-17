#!/usr/bin/env python3
"""KITTI odometri değerlendirmesi (adım 6), GT'ye karşı. Ana makinede.
Koşu klasörü /home/mehmet/veri/kitti/odom/k<dizi>_<n>/<kol>.tum (k_odom_kayit.py; damga = bag'deki tetik zamanı).
GT: odometri poses dosyası, velo çerçevesine (T_w_velo = Tr⁻¹ P_i Tr; dünya = ilk karenin velo'su, z yukarı).
Kol başına (boş pozlar = iz kaybı, publish_null_when_lost; yedi alanı da sıfır):
  - yatay APE (birincil): geçerli pozlar GT'ye zamanla eşlenir, tek Umeyama SE(3) hizalaması (ölçeksiz, 3B), artığın
    xy parçasının RMSE'si (CitrusFarm'daki bolum_degerlendir.py ape_yatay ile aynı tanım); 3B APE aynı hizalamayla.
  - KITTI çevirme (%) ve dönme (°/m) hataları: devkit evaluate_odometry.cpp gibi, 100, 200, …, 800 m'lik bölümler, her 10
    karede bir başlangıç, cam0 çerçevesinde (P = Tr · T · Tr⁻¹); iki ucu da geçerli olan bölümler (iz kaybını aşan bölümler
    dahil: sıfırlamadan sonra odometri son pozdan sürer, kayıptaki hareket hataya girer).
  - yol oranı: hizalanmış kestirimin ardışık geçerli pozları arasındaki yatay yol / aynı aralıklarda GT'nin yatay yolu.
  - iz kaybı: rpe_ozet.kayiplar (bölüm sayısı, süre, GT yolu); kayıp payı = kayıp süresi / dizi süresi.
  - RPE: rpe_ozet.rpe, GT konumlarıyla (10 m'lik bölümler, kayıpsız; öteleme %, yön °/10 m).
Eşli testler (koşu başına A − B, aynı oynatma): işaret testi ve kesin permütasyon (işaret çevirme) p'si.
Kullanım: k_odom_degerlendir.py [--hepsi] [--diziler 05,07,09] [--json …] [--md …]"""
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
import rpe_ozet as ro  # noqa: E402
from faz2_ozet import isaret_p, permutasyon_p  # noqa: E402

KOLLAR = ["stereo", "seyrek_16_1", "seyrek_32_1", "seyrek_64_1", "seyrek_16_10", "pg_16_1", "pg_16_10", "pg_32_1", "pg_64_1"]
AD = {"stereo": "Stereo (SGBM)", "seyrek_16_1": "Sparse LiDAR 16 rings, 1 scan", "seyrek_32_1": "Sparse LiDAR 32 rings, 1 scan",
      "seyrek_64_1": "Sparse LiDAR 64 rings, 1 scan", "seyrek_16_10": "Sparse LiDAR 16 rings + 10 scans",
      "pg_16_1": "Fused 16 rings, 1 scan", "pg_16_10": "Fused 16 rings + 10 scans", "pg_32_1": "Fused 32 rings, 1 scan",
      "pg_64_1": "Fused 64 rings, 1 scan"}
SORULAR = [("S1a: 16 + birikim − 32 (PG yok)", "seyrek_16_10", "seyrek_32_1"),
           ("S1b: 16 + birikim − 32 (PG ile)", "pg_16_10", "pg_32_1"),
           ("S2a: final PG 16 + birikim − seyrek 32", "pg_16_10", "seyrek_32_1"),
           ("S2b: final PG 16 + birikim − seyrek 64", "pg_16_10", "seyrek_64_1"),
           ("S3: final PG 16 + birikim − Stereo (SGBM)", "pg_16_10", "stereo")]
UZUNLUK = [100, 200, 300, 400, 500, 600, 700, 800]
KAYIP_ESIK = 0.05


def bos(e):
    return np.all(e[:, 1:8] == 0, axis=1)


def kayiplar_kitti(e, t0):
    """İz kaybı bölümleri [(t_son_iyi, t_ilk_iyi, kare, toparlandı)], null poza göre (publish_null_when_lost: sıfır
    kuaterniyon). rpe_ozet.kayiplar'dan farkı: (1) boş = null poz, konumun sıfır olması değil (sıfırlamadan sonraki
    yeniden başlatma pozu hiç hareket etmemiş kolda orijinde kalır ve geçerlidir); (2) ilk karedeki boşlar da kayıp:
    KITTI'de her kol ilk kareden itibaren aynı veriyi alır, başlangıç beklemesi yok."""
    b_ = bos(e)
    out, i = [], 0
    while i < len(e):
        if b_[i]:
            j = i
            while j < len(e) and b_[j]:
                j += 1
            a = e[i - 1, 0] if i > 0 else t0
            b = e[j, 0] if j < len(e) else e[-1, 0]
            out.append((float(a), float(b), j - i, j < len(e)))
            i = j
        else:
            i += 1
    return out


def kitti_hata(Tg, Te, gecerli):
    """devkit calcSequenceErrors: (t_err oranı, r_err rad/m) listeleri."""
    dist = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(Tg[:, :3, 3], axis=0), axis=1))]
    te, re_, nn = [], [], 0
    for f in range(0, len(Tg), 10):
        for L in UZUNLUK:
            ls = np.searchsorted(dist, dist[f] + L, side="right")
            if ls >= len(Tg):
                continue
            if not (gecerli[f] and gecerli[ls]):
                nn += 1
                continue
            dg = np.linalg.inv(Tg[f]) @ Tg[ls]
            de = np.linalg.inv(Te[f]) @ Te[ls]
            E = np.linalg.inv(de) @ dg
            re_.append(np.arccos(np.clip(0.5 * (np.trace(E[:3, :3]) - 1), -1, 1)) / L)
            te.append(np.linalg.norm(E[:3, 3]) / L)
    return np.array(te), np.array(re_), nn


def matris(e):
    T = np.tile(np.eye(4), (len(e), 1, 1))
    q = e[:, 4:8].copy()
    q[np.linalg.norm(q, axis=1) == 0] = [0, 0, 0, 1]
    T[:, :3, :3] = ko.quat_matris(q)
    T[:, :3, 3] = e[:, 1:4]
    return T


def kol_degerlendir(e, G, t, Tr, gt_tum):
    n = len(t)
    sure = float(t[-1] - t[0])
    if len(e) == 0:
        return dict(n_poz=0)
    # damgayı kareye eşle
    k = np.clip(np.searchsorted(t, e[:, 0]), 1, n - 1)
    k = np.where(np.abs(t[k - 1] - e[:, 0]) < np.abs(t[k] - e[:, 0]), k - 1, k)
    ok_t = np.abs(t[k] - e[:, 0]) < 0.005
    e, k = e[ok_t], k[ok_t]
    b = bos(e)
    gec = np.zeros(n, bool)
    gec[k[~b]] = True
    Te_k = np.tile(np.eye(4), (n, 1, 1))
    Te_k[k[~b]] = matris(e[~b])
    K = kayiplar_kitti(e, float(t[0]))
    kayip_s = float(sum(bb - aa for aa, bb, _, _ in K))
    out = dict(n_poz=int(len(e)), kare_orani=len(e) / n, gecerli_pay=float(gec.mean()), kayip_bolum=len(K),
               kayip_sure_s=kayip_s, kayip_pay=kayip_s / sure, kayip_yol_m=float(sum(ro.gps_yolu(gt_tum, aa, bb) for aa, bb, _, _ in K)))
    if gec.sum() < 10:
        return out
    i = np.flatnonzero(gec)
    PE, PG = Te_k[i, :3, 3], G[i, :3, 3]
    R, tt = bd.umeyama(PE, PG)
    PEh = PE @ R.T + tt
    f = PEh - PG
    out["ape_yatay"] = float(np.sqrt(np.mean(np.sum(f[:, :2] ** 2, axis=1))))
    out["ape_3b"] = float(np.sqrt(np.mean(np.sum(f ** 2, axis=1))))
    # yol oranı: ardışık geçerli kareler (arada kayıp yok)
    ard = np.flatnonzero(np.diff(i) == 1)
    de = np.linalg.norm(np.diff(PEh[:, :2], axis=0)[ard], axis=1).sum()
    dg = np.linalg.norm(np.diff(PG[:, :2], axis=0)[ard], axis=1).sum()
    out["yol_orani"] = float(de / dg) if dg > 0 else None
    # KITTI: cam0 çerçevesi
    Tinv = np.linalg.inv(Tr)
    Gc = Tr @ G @ Tinv
    Ec = Tr @ Te_k @ Tinv
    te, re_, nn = kitti_hata(Gc, Ec, gec)
    out.update(kitti_t_yuzde=float(100 * te.mean()) if len(te) else None,
               kitti_r_derece_m=float(np.degrees(re_.mean())) if len(re_) else None, kitti_bolum=int(len(te)),
               kitti_bolum_atlanan=int(nn))
    try:
        r = ro.rpe(e, gt_tum, K)
        out.update(rpe_n=r["n"], rpe_oteleme=r["oteleme_ort"], rpe_yon=r["yon_ort"])
    except (np.linalg.LinAlgError, ValueError, IndexError, ZeroDivisionError):
        out.update(rpe_n=0, rpe_oteleme=None, rpe_yon=None)      # geçerli 10 m'lik bölüm yok (iz neredeyse hep kayıp)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--hepsi", action="store_true")
    ap.add_argument("--diziler", default="05,07,09")
    ap.add_argument("--json", default=f"{ko.CIKTI}/odom/degerlendirme.json")
    ap.add_argument("--md", default=f"{ko.CIKTI}/odom/degerlendirme.md")
    a = ap.parse_args()
    sonuc = {}
    satir = ["# KITTI odometri değerlendirmesi", ""]
    for d in a.diziler.split(","):
        D = ko.Dizi(d)
        G = D.gt()
        t = D.t_tetik
        gt_tum = np.c_[t, G[:, :3, 3]]
        Tr = D.kal["T_cam0_velo"]
        kosular = sorted(glob.glob(f"{ko.CIKTI}/odom/k{d}_*/bitti"), key=lambda s: int(re.search(r"_(\d+)/bitti", s).group(1)))
        R = {}
        for b_ in kosular:
            ad = os.path.basename(os.path.dirname(b_))
            R[ad] = {}
            for kol in KOLLAR:
                f = os.path.join(os.path.dirname(b_), f"{kol}.tum")
                if os.path.exists(f) and os.path.getsize(f) > 0:
                    R[ad][kol] = kol_degerlendir(bd.tum_oku(f), G, t, Tr, gt_tum)
        sonuc[d] = R
        satir += [f"## Dizi {d} ({D.surus}, {D.n} kare, GT yolu {np.linalg.norm(np.diff(G[:, :3, 3], axis=0), axis=1).sum():.0f} m); "
                  f"{len(R)} koşu", "",
                  "| kol | yatay APE (m) | 3B APE (m) | KITTI t (%) | KITTI r (°/m) | yol oranı | kayıp payı | kayıp bölümü | RPE öteleme (%) | RPE yön (°/10 m) | kare oranı |",
                  "|---|---|---|---|---|---|---|---|---|---|---|"]

        def ozet(kol, m):
            v = [R[k][kol].get(m) for k in R if kol in R[k] and R[k][kol].get(m) is not None]
            return (np.mean(v), np.min(v), np.max(v), len(v)) if v else None

        def h(kol, m, fmt="{:.2f}"):
            o = ozet(kol, m)
            return "—" if o is None else (fmt.format(o[0]) + f" [{fmt.format(o[1])}–{fmt.format(o[2])}]" + ("" if o[3] == len(R) else f" (n={o[3]})"))
        for kol in KOLLAR:
            satir.append(f"| {AD[kol]} | {h(kol, 'ape_yatay')} | {h(kol, 'ape_3b')} | {h(kol, 'kitti_t_yuzde')} | "
                         f"{h(kol, 'kitti_r_derece_m', '{:.4f}')} | {h(kol, 'yol_orani', '{:.3f}')} | {h(kol, 'kayip_pay', '{:.3f}')} | "
                         f"{h(kol, 'kayip_bolum', '{:.1f}')} | {h(kol, 'rpe_oteleme')} | {h(kol, 'rpe_yon', '{:.3f}')} | {h(kol, 'kare_orani', '{:.3f}')} |")
        satir += ["", "Eşli testler (koşu başına A − B; işaret testi p / kesin permütasyon p; kayıp payı > %5 olan koşu-kol APE'si yine de dahil, ayrıca belirtilir):", "",
                  "| soru | ölçü | ortalama fark | A < B koşu | n | işaret p | permütasyon p | kayıplı koşu (A veya B) |", "|---|---|---|---|---|---|---|---|"]
        for ad_s, A_, B_ in SORULAR:
            for m in ("ape_yatay", "kitti_t_yuzde", "kitti_r_derece_m"):
                f = [R[k][A_][m] - R[k][B_][m] for k in R if A_ in R[k] and B_ in R[k]
                     and R[k][A_].get(m) is not None and R[k][B_].get(m) is not None]
                if not f:
                    satir.append(f"| {ad_s} | {m} | — | — | 0 | — | — | — |")
                    continue
                kayipli = sum(1 for k in R if A_ in R[k] and B_ in R[k] and max(R[k][A_].get("kayip_pay", 1), R[k][B_].get("kayip_pay", 1)) > KAYIP_ESIK)
                satir.append(f"| {ad_s} | {m} | {np.mean(f):+.4f} | {sum(x < 0 for x in f)}/{len(f)} | {len(f)} | {isaret_p(f):.3f} | "
                             f"{permutasyon_p(f):.4f} | {kayipli} |")
        satir.append("")
    json.dump(sonuc, open(a.json, "w"), indent=1)
    open(a.md, "w").write("\n".join(satir) + "\n")
    print("\n".join(satir))


if __name__ == "__main__":
    main()

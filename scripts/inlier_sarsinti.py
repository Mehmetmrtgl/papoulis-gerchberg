#!/usr/bin/env python3
"""Sıfırlama anları ve sarsıntılı bölümlerde kare başına inlier (yeni koşu yok). Container'da (rosbag2_py, rtabmap_msgs).

Girdi: koşu klasörleri (<koşu>/odom: odom_info_lite; <koşu>/degerlendirme: TUM'lar) ve lu_kayma.py cikar'ın npz'si
(jiroskop, base_link'te).
- Sıfırlama anı: referans kolun (varsayılan zed) TUM'unda boş poz bölümlerinin başı (kaydın başındaki boşlar hariç).
  Pencereler: önce [t − 3 s, t), kayıp [t, kaybın sonu], sonra (kaybın sonu, + 3 s]. Her pencerede her kolun kare başına
  inlier ortalaması (o kolun iz kaybettiği kareler hariç: lost = 1) ve kolun kendisinin o pencerede kayıpta olduğu kare payı.
- Sarsıntı: jiroskobun roll–pitch açısal hızının büyüklüğü |ω_xy|, ±0.25 s'lik pencerede kök ortalama kare; bütün kayıtta
  üst %10 "sarsıntılı", alt %50 "sakin". Kare başına inlier ortalaması (kayıp kareler hariç) iki grupta, kol başına.
Kullanım: python3 -I /app/scripts/inlier_sarsinti.py <koşu> [...] --jiro /app/results/lu_kayma/g04.npz
          [--kollar zed pg_teker pg_son pg pg_teker_olcek] [--ref zed] [--json çıktı]
"""
import argparse
import json
import os
import sys

if sys.flags.isolated:
    sys.path[:0] = [p for p in os.environ.get("PYTHONPATH", "").split(":") if p]
import numpy as np  # noqa: E402

BURASI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, BURASI)
from faz2_ozet import odom_bilgi_oku  # noqa: E402
from rpe_ozet import kayiplar  # noqa: E402
import bolum_degerlendir as bd  # noqa: E402

PENCERE = 3.0


def sarsinti(imu, t):
    w2 = imu[:, 1] ** 2 + imu[:, 2] ** 2
    c = np.r_[0.0, np.cumsum(w2)]
    a = np.searchsorted(imu[:, 0], t - 0.25)
    b = np.searchsorted(imu[:, 0], t + 0.25)
    return np.degrees(np.sqrt((c[b] - c[a]) / np.maximum(b - a, 1)))


def main():
    p = argparse.ArgumentParser()
    p.add_argument("klasor", nargs="+")
    p.add_argument("--jiro", required=True)
    p.add_argument("--kollar", nargs="+", default=["zed", "pg_teker", "pg_son", "pg", "pg_teker_olcek"])
    p.add_argument("--ref", default="zed")
    p.add_argument("--json")
    a = p.parse_args()
    imu = np.load(a.jiro)["imu"]
    R = {}
    for k in a.klasor:
        ad = os.path.basename(os.path.normpath(k))
        O = odom_bilgi_oku(os.path.join(k, "odom"))
        d = os.path.join(k, "degerlendirme")
        gps = bd.tum_oku(os.path.join(d, "gps_fix_odometry.tum"))
        e = bd.tum_oku(os.path.join(d, f"rtabmap_{a.ref}_odom.tum"))
        K = kayiplar(e, gps)
        r = {"sifirlama": len(K)}
        # tüm karelerin sarsıntısı (ref kolun damgalarıyla), eşikler
        s_ref = sarsinti(imu, O[a.ref][:, 0])
        esik_ust, esik_alt = np.percentile(s_ref, 90), np.percentile(s_ref, 50)
        r["esik_ust_dps"], r["esik_alt_dps"] = float(esik_ust), float(esik_alt)
        for kol in a.kollar:
            if kol not in O:
                continue
            o = O[kol]
            t, lost, inl = o[:, 0], o[:, 1] > 0, o[:, 3]
            x = {}
            for pen in ("once", "kayip", "sonra"):
                m = np.zeros(len(t), bool)
                for t0, t1, _, _ in K:      # t0: son iyi poz, t1: ilk iyi poz
                    if pen == "once":
                        m |= (t >= t0 - PENCERE) & (t <= t0)
                    elif pen == "kayip":
                        m |= (t > t0) & (t < t1)
                    else:
                        m |= (t >= t1) & (t <= t1 + PENCERE)
                ok = m & ~lost
                x[f"{pen}_inlier"] = float(inl[ok].mean()) if ok.any() else None
                x[f"{pen}_kayip_payi"] = float(lost[m].mean()) if m.any() else None
                x[f"{pen}_n"] = int(m.sum())
            s = sarsinti(imu, t)
            for grup, m in (("sarsintili", s >= esik_ust), ("sakin", s <= esik_alt)):
                ok = m & ~lost
                x[f"{grup}_inlier"] = float(inl[ok].mean()) if ok.any() else None
                x[f"{grup}_kayip_payi"] = float(lost[m].mean()) if m.any() else None
            x["hepsi_inlier"] = float(inl[~lost].mean())
            r[kol] = x
        R[ad] = r
    kol_ = [k for k in a.kollar if all(k in r for r in R.values())]
    print(f"{len(R)} koşu; referans {a.ref} sıfırlamaları: " + ", ".join(str(r['sifirlama']) for r in R.values())
          + f"; sarsıntı eşikleri (|ω_xy| RMS) üst %10 ≥ {np.mean([r['esik_ust_dps'] for r in R.values()]):.1f} °/s, "
          f"alt %50 ≤ {np.mean([r['esik_alt_dps'] for r in R.values()]):.1f} °/s")
    alanlar = [("hepsi_inlier", "bütün kareler"), ("sakin_inlier", "sakin (alt %50)"), ("sarsintili_inlier", "sarsıntılı (üst %10)"),
               ("sarsintili_kayip_payi", "sarsıntılıda kayıp payı"), ("once_inlier", f"{a.ref} kaybından önceki 3 s"),
               ("kayip_inlier", f"{a.ref} kayıpken"), ("kayip_kayip_payi", f"{a.ref} kayıpken kolun kayıp payı"),
               ("sonra_inlier", f"{a.ref} kaybından sonraki 3 s")]
    print(f"  {'kare başına inlier (ort. [en az, en çok])':42s}" + "".join(f"{k:>22s}" for k in kol_))
    for al, et in alanlar:
        sat = f"  {et:42s}"
        for k in kol_:
            v = [r[k][al] for r in R.values() if r[k][al] is not None]
            sat += f"{np.mean(v):10.3f} [{min(v):.2f}, {max(v):.2f}]" if v else f"{'-':>22s}"
        print(sat)
    if "zed" in kol_ and "pg_teker" in kol_:
        print("  pg_teker / zed inlier oranı (koşu başına ortalama):")
        for al, et in alanlar:
            if not al.endswith("_inlier"):
                continue
            v = [r["pg_teker"][al] / r["zed"][al] for r in R.values() if r["pg_teker"][al] and r["zed"][al]]
            if v:
                print(f"    {et:40s} {np.mean(v):.2f} [{min(v):.2f}, {max(v):.2f}]")
    if a.json:
        json.dump(R, open(a.json, "w"), indent=1, ensure_ascii=False)


if __name__ == "__main__":
    main()

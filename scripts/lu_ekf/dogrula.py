#!/usr/bin/env python3
"""EKF çıktılarını LU'da kullanmadan önce GPS-RTK'ya göre doğrular (ana makinede). Karşılaştırma: ZED kolunun VO'su (EKF'nin
girdisi) ve tekerlek odometrisi. bolum_degerlendir.py'nin tanımlarıyla: yatay APE, yatay yol oranı, dönüş oranı; U dönüşlerinde
(|Γ| >= 90°) bölüm başına yön hatası (dphi: medyan |dphi|, sol ve sağ ortalaması, dphi·işaret(Γ)). Ek olarak kısa vadeli
dönme: 0.1 s'lik artışların jiroskop tümlevinden farkı (sd; IMU'nun gerçekten kullanıldığını gösterir) ve 1 s'lik pencerelerde
VO / EKF / jiroskop roll-pitch değişimlerinin farkı.
Kullanım: python3 dogrula.py --ekf k10=<tum> --ekf k100=<tum> ... [--cikti results/lu_ekf/dogrulama]
"""
import argparse
import csv
import json
import os
import shutil
import sys

import numpy as np

BURASI = os.path.dirname(os.path.abspath(__file__))
KOK = os.path.dirname(os.path.dirname(BURASI))
sys.path.insert(0, BURASI)
sys.path.insert(0, os.path.join(KOK, "scripts"))
import bolum_degerlendir as bd  # noqa: E402
import gurultu as g  # noqa: E402

A = argparse.Namespace(esik=5.0, parca=2.0, pay=1, tmax=0.05, bosluk=0.5, dizin="degerlendirme")


def tum_yaz(yol, T):
    np.savetxt(yol, T, fmt="%.9f %.6f %.6f %.6f %.9f %.9f %.9f %.9f")


def kisa_vade(T, imu, wb, pencere):
    """Pozlardan pencere uzunluğundaki dönme artışı ile jiroskop tümlevinin farkı (eksen başına sd, °)."""
    t = np.arange(T[0, 0] + 1, T[-1, 0] - 1, pencere)
    q = lambda tt: g.quat_rot(np.stack([np.interp(tt, T[:, 0], T[:, 4 + k]) for k in range(4)], axis=1))  # noqa: E731
    d = np.degrees(g.rotvec(np.einsum("nji,njk->nik", q(t), q(t + pencere))))
    dj = np.degrees(g.tumlev(imu[:, 0], wb, t, t + pencere))
    return (d - dj).std(0).round(3).tolist()


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--ekf", action="append", default=[])
    p.add_argument("--kosu", default=os.path.join(KOK, "results/faz2_3"))
    p.add_argument("--ham", default=os.path.join(KOK, "results/lu_ekf/veri/ham.npz"))
    p.add_argument("--cikti", default=os.path.join(KOK, "results/lu_ekf/dogrulama"))
    a = p.parse_args()
    d = os.path.join(a.cikti, A.dizin)
    os.makedirs(d, exist_ok=True)
    shutil.copy(os.path.join(a.kosu, "degerlendirme", "gps_fix_odometry.tum"), os.path.join(d, "gps_fix_odometry.tum"))
    z = np.load(a.ham)
    tk = z["teker"]
    tum_yaz(os.path.join(d, "rtabmap_teker_odom.tum"), tk[:, :8])
    shutil.copy(os.path.join(a.kosu, "degerlendirme", "rtabmap_zed_odom.tum"), os.path.join(d, "rtabmap_vo_odom.tum"))
    kaynak = {"teker": os.path.join(d, "rtabmap_teker_odom.tum"), "vo": os.path.join(d, "rtabmap_vo_odom.tum")}
    for e in a.ekf:
        ad, yol = e.split("=", 1)
        shutil.copy(yol, os.path.join(d, f"rtabmap_ekf{ad}_odom.tum"))
        kaynak[f"ekf{ad}"] = os.path.join(d, f"rtabmap_ekf{ad}_odom.tum")
    bd.kos_isle(a.cikti, A)
    S = {r["kol"]: r for r in csv.DictReader(open(os.path.join(d, "bolumler.csv"))) if r["tur"] == "hepsi"}
    L = list(csv.DictReader(open(os.path.join(d, "bolum_listesi.csv"))))
    imu = z["imu"]
    wb = imu[:, 1:4] @ g.imu_dondurme().T
    out = {}
    for kol, yol in kaynak.items():
        U = [(float(r["gps_aci_derece"]), float(r["dphi_derece"])) for r in L if r["kol"] == kol and r["tur"] == "donus"
             and abs(float(r["gps_aci_derece"])) >= 90]
        U = np.array(U)
        T = bd.tum_oku(yol)
        T = T[~np.all(T[:, 1:4] == 0, axis=1)]
        out[kol] = dict(ape_yatay=float(S[kol]["ape_yatay"]), ape_dikey=float(S[kol]["ape_dikey"]),
                        yol_orani=float(S[kol]["yol_orani"]), donus_orani=float(S[kol]["donus_orani"] or "nan"),
                        u_donus=int(len(U)), u_medyan_mutlak_dphi=float(np.median(np.abs(U[:, 1]))),
                        u_sol_ort=float(U[U[:, 0] > 0, 1].mean()), u_sag_ort=float(U[U[:, 0] < 0, 1].mean()),
                        u_dphi_isaret=float(np.mean(U[:, 1] * np.sign(U[:, 0]))),
                        jiroya_gore_0p1s_sd=kisa_vade(T, imu, wb, 0.1), jiroya_gore_1s_sd=kisa_vade(T, imu, wb, 1.0))
    print(f"{'kaynak':9s} {'yatay APE':>9s} {'dikey':>7s} {'yol oranı':>9s} {'dönüş oranı':>11s} | U dönüşü: {'medyan |dphi|':>13s} "
          f"{'sol ort':>8s} {'sağ ort':>8s} {'dphi·işaret':>11s} | jiroskoba göre sd 0.1 s (r,p,y) | 1 s")
    for k, v in out.items():
        print(f"{k:9s} {v['ape_yatay']:9.2f} {v['ape_dikey']:7.2f} {v['yol_orani']:9.4f} {v['donus_orani']:11.4f} | "
              f"{v['u_medyan_mutlak_dphi']:13.2f} {v['u_sol_ort']:+8.2f} {v['u_sag_ort']:+8.2f} {v['u_dphi_isaret']:+11.2f} | "
              f"{v['jiroya_gore_0p1s_sd']} | {v['jiroya_gore_1s_sd']}")
    json.dump(out, open(os.path.join(a.cikti, "dogrulama.json"), "w"), indent=1)


if __name__ == "__main__":
    main()

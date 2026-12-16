#!/usr/bin/env python3
"""LU aktarım kaynaklarının kısa vadeli dönme doğruluğu (ana makinede, numpy + scipy): tekerlek odometrisi, tekerlek +
Microstrain IMU EKF'si ve başvuru poz yumuşatıcısı (scripts/ref_poz/yumusat.py ref_C; GPS + Microstrain + tekerlek,
ileri–geri, çevrimdışı).

1 s'lik pencerelerde (0.5 s adım):
- Doğrultu değişimi GPS'e karşı: GPS doğrultusu konumların 1 s'lik farkından (pencere uçlarında, ±0.5 s; hız ≥ 0.3 m/s
  iki uçta da). Hata = kaynağın dünya yaw değişimi − GPS doğrultu değişimi. Başvuru yumuşatıcısı doğrultuyu yavaşça
  GPS'e bağladığı için bu karşılaştırmada ondan bağımsız değil.
- Yuvarlanma / yunuslama değişimi ZED jiroskobuna karşı (bağımsız sensör; EKF ve başvuru Microstrain'i kullanıyor):
  kaynağın göreli dönmesi R(t)ᵀR(t+1)'in dönme vektörü ile ZED jiroskobunun (base_link, dururken ölçülen sapması
  çıkmış) aynı aralıktaki tümlevi; x (yuvarlanma) ve y (yunuslama) bileşenleri. Tekerlek odometrisi 2B olduğu için
  onun hatası gerçek eğim değişiminin kendisi.
Girdiler: --dizi 01|04 → results/ref_poz/<dizi>/{teker,ref_C}.tum, results/lu_kayma/g<dizi>.npz (GPS, ZED jiroskobu
base_link'te, tekerlek), --ekf TUM (teker_imu_kos.sh çıktısı). Çıktı: tablo ve --cikti JSON.
Kullanım: python3 scripts/lu_ekf/aktarim_denetim.py --dizi 04 --ekf results/microstrain/ekf/04.tum --cikti results/microstrain/aktarim_04.json
"""
import argparse
import json
import os

import numpy as np
from scipy.spatial.transform import Rotation as Rot
from scipy.spatial.transform import Slerp

KOK = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


def tum(yol):
    T = np.loadtxt(yol, ndmin=2)
    T = T[np.argsort(T[:, 0], kind="stable")]
    T = T[np.r_[True, np.diff(T[:, 0]) > 0]]
    return T[~np.all(T[:, 1:4] == 0.0, axis=1)]


def duragan(odo, v=0.02, w=0.02, en_az=1.0, pay=0.2):
    d = (np.abs(odo[:, 1]) < v) & (np.abs(odo[:, 2]) < w)
    out, i = [], 0
    while i < len(d):
        if d[i]:
            j = i
            while j < len(d) and d[j]:
                j += 1
            if odo[j - 1, 0] - odo[i, 0] >= en_az:
                out.append((odo[i, 0] + pay, odo[j - 1, 0] - pay))
            i = j
        else:
            i += 1
    return out


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--dizi", required=True)
    p.add_argument("--ekf", required=True)
    p.add_argument("--cikti", required=True)
    p.add_argument("--pencere", type=float, default=1.0)
    a = p.parse_args()
    g = np.load(os.path.join(KOK, f"results/lu_kayma/g{a.dizi}.npz"))
    gps, imu, odo_ham = g["gps"], g["imu"], g["odo"]
    # tekerlek hız sütunları: lu_kayma.py'deki odo (t, x, y, z, qx, qy, qz, qw, vx, wz)
    odo = odo_ham[:, [0, 8, 9]]
    ar = duragan(odo)
    sec = np.zeros(len(imu), bool)
    for t0, t1 in ar:
        sec |= (imu[:, 0] >= t0) & (imu[:, 0] <= t1)
    b_zed = imu[sec, 1:4].mean(axis=0)
    wz = imu[:, 1:4] - b_zed
    kaynak = {"teker": tum(os.path.join(KOK, f"results/ref_poz/{a.dizi}/teker.tum")), "teker_imu": tum(a.ekf),
              "basvuru": tum(os.path.join(KOK, f"results/ref_poz/{a.dizi}/ref_C.tum"))}
    t_bas = max(T[0, 0] for T in kaynak.values()) + 1.0
    t_son = min(T[-1, 0] for T in kaynak.values()) - 2.0
    tt = np.arange(t_bas, t_son, 0.5)
    W = a.pencere
    # GPS doğrultusu: t anında [t−W/2, t+W/2] konum farkı
    def gps_konum(t):
        return np.stack([np.interp(t, gps[:, 0], gps[:, k]) for k in (1, 2)], 1)
    d0 = gps_konum(tt + W / 2) - gps_konum(tt - W / 2)
    d1 = gps_konum(tt + W + W / 2) - gps_konum(tt + W - W / 2)
    hizli = (np.linalg.norm(d0, axis=1) >= 0.3 * W) & (np.linalg.norm(d1, axis=1) >= 0.3 * W)
    dpsi_gps = np.angle(np.exp(1j * (np.arctan2(d1[:, 1], d1[:, 0]) - np.arctan2(d0[:, 1], d0[:, 0]))))
    # ZED jiroskobu tümlevi [t, t+W]
    dt = np.diff(imu[:, 0], prepend=imu[0, 0])
    adim = Rot.from_rotvec(wz * dt[:, None])
    rv_g = []
    for t in tt:
        i0, i1 = np.searchsorted(imu[:, 0], [t, t + W])
        R = Rot.identity()
        for k in range(i0 + 1, i1):
            R = R * adim[k]
        rv_g.append(R.as_rotvec())
    rv_g = np.array(rv_g)
    gercek = np.degrees(np.abs(rv_g[:, :2]))
    S = dict(dizi=a.dizi, pencere_s=W, pencere=int(len(tt)), gps_hizli_pencere=int(hizli.sum()),
             zed_sapma_base_derece_s=np.degrees(b_zed).tolist(),
             gercek_egim_degisimi_derece=dict(yuvarlanma_medyan=float(np.median(gercek[:, 0])),
                                             yunuslama_medyan=float(np.median(gercek[:, 1])),
                                             yuvarlanma_p95=float(np.percentile(gercek[:, 0], 95)),
                                             yunuslama_p95=float(np.percentile(gercek[:, 1], 95))), kaynak={})
    print(f"dizi {a.dizi}: {len(tt)} pencere ({W:g} s), GPS'le hızlı {hizli.sum()}; ZED jiroskobunun gerçek eğim değişimi "
          f"|Δyuvarlanma| medyan {np.median(gercek[:, 0]):.3f}°, |Δyunuslama| medyan {np.median(gercek[:, 1]):.3f}° "
          f"(p95 {np.percentile(gercek[:, 0], 95):.2f}°, {np.percentile(gercek[:, 1], 95):.2f}°)")
    print(f"{'kaynak':10s} | doğrultu − GPS: medyan |e|, RMS, dönüşte (|ΔψGPS|>10°) RMS (°) | yuvarlanma − ZED: medyan, RMS | "
          f"yunuslama − ZED: medyan, RMS | yaw − ZED RMS")
    for ad, T in kaynak.items():
        sl = Slerp(T[:, 0], Rot.from_quat(T[:, 4:8]))
        R0, R1 = sl(tt), sl(tt + W)
        yaw0, yaw1 = R0.as_euler("ZYX")[:, 0], R1.as_euler("ZYX")[:, 0]
        e_psi = np.degrees(np.angle(np.exp(1j * (yaw1 - yaw0 - dpsi_gps))))[hizli]
        don = np.abs(np.degrees(dpsi_gps[hizli])) > 10
        rv = (R0.inv() * R1).as_rotvec()
        e = np.degrees(rv - rv_g)
        r = dict(dogrultu_medyan=float(np.median(np.abs(e_psi))), dogrultu_rms=float(np.sqrt(np.mean(e_psi ** 2))),
                 dogrultu_donus_rms=float(np.sqrt(np.mean(e_psi[don] ** 2))), donus_pencere=int(don.sum()),
                 yuvarlanma_medyan=float(np.median(np.abs(e[:, 0]))), yuvarlanma_rms=float(np.sqrt(np.mean(e[:, 0] ** 2))),
                 yunuslama_medyan=float(np.median(np.abs(e[:, 1]))), yunuslama_rms=float(np.sqrt(np.mean(e[:, 1] ** 2))),
                 yaw_zed_rms=float(np.sqrt(np.mean(e[:, 2] ** 2))))
        S["kaynak"][ad] = r
        print(f"{ad:10s} | {r['dogrultu_medyan']:6.3f} {r['dogrultu_rms']:6.3f} {r['dogrultu_donus_rms']:6.3f} | "
              f"{r['yuvarlanma_medyan']:6.3f} {r['yuvarlanma_rms']:6.3f} | {r['yunuslama_medyan']:6.3f} {r['yunuslama_rms']:6.3f} | "
              f"{r['yaw_zed_rms']:6.3f}")
    os.makedirs(os.path.dirname(os.path.abspath(a.cikti)), exist_ok=True)
    json.dump(S, open(a.cikti, "w"), indent=1)


if __name__ == "__main__":
    main()

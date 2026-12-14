#!/usr/bin/env python3
"""EKF kovaryanslarını seçmek için ölçülen gürültüler ve roll/pitch denetimi (ana makinede; veri ham_veri.py'nin npz'si).

1. Jiroskop (ZED IMU, base_link'e zed_imu_govde=true dönüşümüyle): dururken eksen başına ortalama (sapma) ve sd (gürültü).
2. Görsel odometri (RTAB-Map, ZED kolu): kare başına dönme artışı (base_link'te dönme vektörü) ile aynı aralıktaki jiroskop
   tümlevinin farkı (eksen başına sd); VO ileri hızı ile tekerlek ileri hızının (aynı aralığın ortalaması) farkı ve oranı.
3. Roll/pitch hipotezi: düz bölümlerde 1 s'lik pencerelerde jiroskoptan Δroll ve Δpitch (|Δ| medyan, p90); görüntüde kayma:
   pitch için fy·Δθ (piksel, derinlikten bağımsız; dönme merkezi kamerada değilse ek terim fy·r·Δθ/d), roll için görüntü
   merkezinden ρ piksel uzaktaki noktada ρ·Δθ; 10 ve 20 m'deki noktanın metrik kayması d·Δθ. Aynı pencerelerde VO'nun Δroll,
   Δpitch'i (VO'nun kendi titreşimi) ve tekerlek odometrisinin (2B; roll/pitch hep 0) farkı.
Kullanım: python3 gurultu.py [--ham results/lu_ekf/veri/ham.npz] [--json çıktı]
"""
import argparse
import ast
import json
import os
import sys

import numpy as np

KOK = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(KOK, "scripts"))
import bolum_degerlendir as bd  # noqa: E402

FX, FY, W = 525.03, 525.03, 1280


def quat_rot(q):
    x, y, z, w = (np.asarray(q, float).T / np.linalg.norm(q, axis=-1)) if np.ndim(q) == 2 else np.asarray(q) / np.linalg.norm(q)
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                  [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    return np.moveaxis(R, -1, 0) if R.ndim == 3 else R


def imu_dondurme():
    """citrusfarm_tf.launch.py'den (ROS içe aktarmadan, ast ile) zed2i_imu_link → base_link dönmesi, zed_imu_govde=true."""
    agac = ast.parse(open(os.path.join(KOK, "ros_ws/src/sensor_system/launch/citrusfarm_tf.launch.py")).read())
    deg = {}
    for n in agac.body:
        if isinstance(n, ast.Assign) and isinstance(n.targets[0], ast.Name) and n.targets[0].id in ("TRANSFORMS", "ZED_IMU_GOVDE"):
            deg[n.targets[0].id] = ast.literal_eval(n.value)
    ebeveyn = {c: (p, quat_rot(np.array(q))) for p, c, _x, _y, _z, *q in list(deg["TRANSFORMS"]) + [deg["ZED_IMU_GOVDE"]]}
    R, c = np.eye(3), "zed2i_imu_link"
    while c != "base_link":
        p, Rp = ebeveyn[c]
        R = Rp @ R
        c = p
    return R


def rotvec(R):
    """Dönme matrislerinden (N,3,3) dönme vektörü (N,3)."""
    tr = np.clip((np.trace(R, axis1=1, axis2=2) - 1) / 2, -1, 1)
    a = np.arccos(tr)
    v = np.stack([R[:, 2, 1] - R[:, 1, 2], R[:, 0, 2] - R[:, 2, 0], R[:, 1, 0] - R[:, 0, 1]], axis=1)
    s = np.where(a > 1e-9, a / (2 * np.sin(np.maximum(a, 1e-9))), 0.5)
    return v * s[:, None]


def tumlev(t, y, t0, t1):
    """y'nin [t0, t1] aralıklarında yamuk tümlevi (vektörel), kümülatif toplamla."""
    C = np.vstack([np.zeros(y.shape[1]), np.cumsum((y[1:] + y[:-1]) / 2 * np.diff(t)[:, None], axis=0)])
    return np.stack([np.interp(t1, t, C[:, k]) - np.interp(t0, t, C[:, k]) for k in range(y.shape[1])], axis=1)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--ham", default=os.path.join(KOK, "results/lu_ekf/veri/ham.npz"))
    p.add_argument("--json")
    a = p.parse_args()
    z = np.load(a.ham)
    imu, tk, gps, vo = z["imu"], z["teker"], z["gps"], z["vo"]
    vo = vo[~np.all(vo[:, 1:4] == 0, axis=1)]                     # iz kaybı / ilk boş poz
    R = imu_dondurme()
    wb = imu[:, 1:4] @ R.T
    out = {}
    # 1) jiroskop dururken
    dur = (np.abs(tk[:, 8]) < 0.02) & (np.abs(tk[:, 13]) < 0.02)
    m = np.zeros(len(imu), bool)
    for b0, b1 in bd.kosular(dur):
        if dur[b0] and tk[b1 - 1, 0] - tk[b0, 0] >= 1.0:
            m |= (imu[:, 0] >= tk[b0, 0] + 0.2) & (imu[:, 0] <= tk[b1 - 1, 0] - 0.2)
    out["jiro_dururken"] = dict(ornek=int(m.sum()), ort_derece_s=np.degrees(wb[m].mean(0)).round(4).tolist(),
                                sd_derece_s=np.degrees(wb[m].std(0)).round(4).tolist())
    # 2) VO kare başına dönme artışı ile jiroskop tümlevi
    Rv = quat_rot(vo[:, 4:8])
    dR = np.einsum("nji,njk->nik", Rv[:-1], Rv[1:])                # R_{k-1}^T R_k (gövdede)
    dv = rotvec(dR)
    dg = tumlev(imu[:, 0], wb, vo[:-1, 0], vo[1:, 0])
    dt = np.diff(vo[:, 0])
    ok = (dt > 0.05) & (dt < 0.2)
    fark = np.degrees(dv[ok] - dg[ok])
    out["vo_eksi_jiro_kare_basina_derece"] = dict(sd=fark.std(0).round(4).tolist(), medyan_mutlak=np.median(np.abs(fark), 0).round(4).tolist(),
                                                 kare=int(ok.sum()))
    # VO hızından (twist) beklenen artış = twist·dt ile pozdan gelen artış aynı mı?
    out["vo_twist_dt_ile_poz_artisi_fark_derece_sd"] = np.degrees((vo[1:, 11:14][ok] * dt[ok, None]) - dv[ok]).std(0).round(4).tolist()
    # Doğrusal: VO ileri hızı ile tekerlek ileri hızı (aralık ortalaması)
    vt = tumlev(tk[:, 0], tk[:, 8:9], vo[:-1, 0], vo[1:, 0])[:, 0] / np.maximum(dt, 1e-6)
    hareket = ok & (vt > 0.3)
    vv = vo[1:, 8]
    out["vo_eksi_teker_ileri_hiz"] = dict(sd_m_s=float(np.std(vv[hareket] - vt[hareket])), oran_medyan=float(np.median(vv[hareket] / vt[hareket])),
                                          kare=int(hareket.sum()))
    out["vo_yan_ve_dikey_hiz_sd_m_s"] = [float(vo[1:, 9][hareket].std()), float(vo[1:, 10][hareket].std())]
    # GPS hızıyla ölçek (1 s pencereler): tekerlek ve VO
    tg = gps[:, 0]
    pencere = np.arange(tg[0] + 1, tg[-1] - 1, 1.0)
    gy = np.hypot(np.interp(pencere + 0.5, tg, gps[:, 1]) - np.interp(pencere - 0.5, tg, gps[:, 1]),
                  np.interp(pencere + 0.5, tg, gps[:, 2]) - np.interp(pencere - 0.5, tg, gps[:, 2]))
    ty = tumlev(tk[:, 0], tk[:, 8:9], pencere - 0.5, pencere + 0.5)[:, 0]
    vy_ = tumlev(vo[:, 0], vo[:, 8:9], pencere - 0.5, pencere + 0.5)[:, 0]
    hm = gy > 0.5
    out["ileri_yol_orani_gps_1s"] = dict(teker=float(np.sum(ty[hm]) / np.sum(gy[hm])), vo=float(np.sum(vy_[hm]) / np.sum(gy[hm])))
    # 3) Roll/pitch hipotezi: düz bölümler (GPS'ten), 1 s pencereler
    B = bd.gps_bolumle(gps[:, 0], gps[:, 1:4], argparse.Namespace(esik=5.0, parca=2.0, pay=1))
    duz_ar = [(B["tk"][b0], B["tk"][b1]) for b0, b1 in bd.kosular(B["don"]) if not B["don"][b0]]
    bas = np.concatenate([np.arange(t0, t1 - 1.0, 1.0) for t0, t1 in duz_ar if t1 - t0 > 1.0])
    dj = np.degrees(tumlev(imu[:, 0], wb, bas, bas + 1.0))        # roll, pitch, yaw değişimi (gövde ekseni), °
    # VO'nun aynı pencerelerdeki dönme değişimi
    Rva = quat_rot(np.stack([np.interp(bas, vo[:, 0], vo[:, 4 + k]) for k in range(4)], axis=1))
    Rvb = quat_rot(np.stack([np.interp(bas + 1.0, vo[:, 0], vo[:, 4 + k]) for k in range(4)], axis=1))
    dvo = np.degrees(rotvec(np.einsum("nji,njk->nik", Rva, Rvb)))
    rp = {}
    for i, ad in ((0, "roll"), (1, "pitch"), (2, "yaw")):
        x = np.abs(dj[:, i])
        rp[ad] = dict(jiro_medyan_derece=float(np.median(x)), jiro_p90_derece=float(np.percentile(x, 90)),
                      vo_medyan_derece=float(np.median(np.abs(dvo[:, i]))), vo_p90_derece=float(np.percentile(np.abs(dvo[:, i]), 90)),
                      vo_eksi_jiro_sd_derece=float(np.std(dvo[:, i] - dj[:, i])))
    for ad in ("roll", "pitch"):
        for q in ("medyan", "p90"):
            th = np.radians(rp[ad][f"jiro_{q}_derece"])
            if ad == "pitch":
                rp[ad][f"kayma_px_{q}"] = float(FY * th)
            else:
                rp[ad][f"kayma_px_kenarda_{q}"] = float((W / 2) * th)        # merkezden 640 px'te teğetsel
            for dmesafe in (10, 20):
                rp[ad][f"metrik_kayma_{dmesafe}m_cm_{q}"] = float(100 * dmesafe * th)
                rp[ad][f"kaldirac_terimi_px_{dmesafe}m_{q}"] = float(FY * 0.3 * th / dmesafe)   # dönme merkezi kameradan ~0.3 m
    out["roll_pitch_duz_1s"] = dict(pencere=int(len(bas)), **rp)
    out["halka_araligi_px"] = float(FY * np.radians(2.0))
    print(json.dumps(out, ensure_ascii=False, indent=1))
    if a.json:
        json.dump(out, open(a.json, "w"), ensure_ascii=False, indent=1)


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""Referans poz yumuşatıcısı: GPS-RTK (konum) + Microstrain GX5 (jiroskop, ivmeölçer) + tekerlek odometrisi (ileri hız).

İdeal LiDAR girdisinin (I16: şimdiki tarama + önceki taramalar, referans pozla taşınmış ve deskew'lü) pozları buradan.
Gereken şey taramalar arası GÖRELİ poz (en çok ~0.4 s); LiDAR'dan ve kameradan bağımsız olmalı (döngüsellik yok).

Yöntem (çevrimdışı, ileri–geri):
  1. GX5 → base_link dönmesi TF zincirinden (citrusfarm_tf.launch.py: velodyne → flir_blackfly → microstrain_link);
     yerçekimi ve ZED jiroskobuyla (gövde kuralı, imu_kontrol.py ile doğrulanmış) denetlenir.
  2. Jiroskop sapması: tekerleğe göre dururken ölçülür, duruşlar arasında doğrusal.
  3. Yönelim: sapması düzeltilmiş jiroskobun integrali R_g(t). Yavaş düzeltme C(t) (Gauss, sigma = --duzeltme_sigma s):
     yuvarlanma/yunuslama ivmeölçerden (merkezcil ve ileri ivme tekerlek hızıyla çıkarılır, dönüşler dışarıda),
     doğrultu GPS izinin gidişinden (düz ve ≥ 0.3 m/s). R = C · R_g. C yavaş değiştiği için 0.4 s'lik göreli dönme
     jiroskobundur.
  4. Konum: anten konumundan (kol: base_link'e göre gps_rtk) base_link konumu; tekerlek ileri hızı R ile döndürülüp
     girdi olarak, eksen başına Kalman + RTS yumuşatıcı (100 Hz ızgara). GPS gecikmesi tekerlek hızıyla çapraz
     ilintiden, tekerlek ölçeği düz kesimlerden kestirilir.
  Ayrıca A seçeneğinin izi (doğrultu GPS gidişinden, 1 s taban) ve tekerlek odometrisinin izi yazılır.

Girdiler: cikar_ros1.py'nin npz'i (GX5, Piksi, tekerlek) ve results/lu_kayma/gNN.npz (GPS /gps/fix/odometry, ZED
jiroskobu gövde çerçevesinde; lu_kayma.py cikar). Çıktılar --cikti dizinine: ref_C.tum, ref_A.tum, teker.tum (base_link,
100 Hz / tekerlek 50 Hz), rapor.json, rapor.txt.

Kullanım (host, numpy + scipy): python3 scripts/ref_poz/yumusat.py --ham results/ref_poz/04/ham_ros1.npz \
    --kayma results/lu_kayma/g04.npz --cikti results/ref_poz/04
"""
import argparse
import ast
import json
import os

import numpy as np
from scipy.spatial.transform import Rotation as Rot

KOK = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
LAUNCH = os.path.join(KOK, "ros_ws/src/sensor_system/launch/citrusfarm_tf.launch.py")
G = 9.80665


def tf_tablosu():
    agac = ast.parse(open(LAUNCH).read())
    for d in agac.body:
        if isinstance(d, ast.Assign) and getattr(d.targets[0], "id", "") == "TRANSFORMS":
            return list(ast.literal_eval(d.value))
    raise SystemExit("TRANSFORMS bulunamadı")


def zincir(donusumler, cocuk, kok="base_link"):
    eb = {c: (p, np.array([x, y, z]), Rot.from_quat(q)) for p, c, x, y, z, *q in donusumler}
    R, t = Rot.identity(), np.zeros(3)
    while cocuk != kok:
        p, tp, Rp = eb[cocuk]
        t = Rp.apply(t) + tp
        R = Rp * R
        cocuk = p
    return R, t


def yaw_of(R):
    x = R.apply([1.0, 0.0, 0.0])
    return np.arctan2(x[..., 1], x[..., 0])


def sar(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def gauss_duzelt(t_olc, e, w, t_hedef, sigma):
    """Ağırlıklı Gauss çekirdekli yumuşatma (Nadaraya–Watson); ölçü olmayan yerde en yakın değere doğru."""
    out = np.zeros(len(t_hedef))
    # ızgarada ikili toplama: 1 s kutulara topla, sonra çekirdek
    if len(t_olc) == 0:
        return out
    t0 = min(t_olc.min(), t_hedef.min()) - 1
    nb = int((max(t_olc.max(), t_hedef.max()) - t0) / 1.0) + 3
    ib = ((t_olc - t0) / 1.0).astype(int)
    sw = np.bincount(ib, w, nb)
    swe = np.bincount(ib, w * e, nb)
    k = np.arange(-int(4 * sigma) - 1, int(4 * sigma) + 2)
    ker = np.exp(-0.5 * (k / sigma) ** 2)
    sw_s = np.convolve(sw, ker, mode="same")
    swe_s = np.convolve(swe, ker, mode="same")
    tb = t0 + (np.arange(nb) + 0.5) * 1.0
    val = np.where(sw_s > 1e-9, swe_s / np.maximum(sw_s, 1e-12), np.nan)
    ok = np.isfinite(val)
    val = np.interp(tb, tb[ok], val[ok])
    return np.interp(t_hedef, tb, val)


def caprazilinti_gecikme(t_a, a, t_b, b, araliklar=np.arange(-0.3, 0.3001, 0.002)):
    """b(t + d) ile a(t) arasındaki ilintiyi en büyük yapan d (s)."""
    tg = np.arange(max(t_a[0], t_b[0]) + 1, min(t_a[-1], t_b[-1]) - 1, 0.01)
    A = np.interp(tg, t_a, a)
    A = A - A.mean()
    r = []
    for d in araliklar:
        B = np.interp(tg + d, t_b, b)
        B = B - B.mean()
        r.append(float(A @ B / np.sqrt((A @ A) * (B @ B))))
    r = np.array(r)
    i = int(np.argmax(r))
    if 0 < i < len(r) - 1:
        y0, y1, y2 = r[i - 1], r[i], r[i + 1]
        dd = 0.5 * (y0 - y2) / (y0 - 2 * y1 + y2) * (araliklar[1] - araliklar[0])
    else:
        dd = 0.0
    return float(araliklar[i] + dd), float(r[i])


def duragan_araliklar(odo, en_az=1.0):
    dur = (np.abs(odo[:, 8]) < 0.01) & (np.abs(odo[:, 9]) < 0.01)
    b = np.flatnonzero(np.diff(np.r_[0, dur.astype(int), 0]))
    out = []
    for i in range(0, len(b), 2):
        t0, t1 = odo[b[i], 0] + 0.3, odo[b[i + 1] - 1, 0] - 0.3
        if t1 - t0 >= en_az:
            out.append((t0, t1))
    return out


def rts_1b(n, u, z_idx, z, r2, q):
    """x_{k+1} = x_k + u_k + w (var q_k); ölçü z (indeks z_idx) var r2. Kalman + RTS, tek eksen."""
    x = np.zeros(n)
    P = np.zeros(n)
    xp = np.zeros(n)
    Pp = np.zeros(n)
    olc = np.full(n, np.nan)
    olc_r = np.full(n, np.nan)
    olc[z_idx] = z
    olc_r[z_idx] = r2
    xk, Pk = (z[0], r2[0]) if len(z) else (0.0, 1e6)
    for k in range(n):
        if k > 0:
            xk = xk + u[k - 1]
            Pk = Pk + q[k - 1]
        xp[k], Pp[k] = xk, Pk
        if not np.isnan(olc[k]):
            K = Pk / (Pk + olc_r[k])
            xk = xk + K * (olc[k] - xk)
            Pk = (1 - K) * Pk
        x[k], P[k] = xk, Pk
    xs = x.copy()
    for k in range(n - 2, -1, -1):
        Ck = P[k] / Pp[k + 1]
        xs[k] = x[k] + Ck * (xs[k + 1] - xp[k + 1])
    return xs


def tum_yaz(yol, t, p, R):
    q = R.as_quat()
    with open(yol, "w") as f:
        for i in range(len(t)):
            f.write(f"{t[i]:.6f} {p[i, 0]:.6f} {p[i, 1]:.6f} {p[i, 2]:.6f} {q[i, 0]:.9f} {q[i, 1]:.9f} {q[i, 2]:.9f} {q[i, 3]:.9f}\n")


def goreli_yaw(t, yaw, t_bas, aralik):
    """[t_bas, t_bas + aralik] arasındaki doğrultu değişimi (açılmış yaw ile)."""
    yu = np.unwrap(yaw)
    return np.interp(t_bas + aralik, t, yu) - np.interp(t_bas, t, yu)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ham", required=True)
    ap.add_argument("--kayma", required=True)
    ap.add_argument("--cikti", required=True)
    ap.add_argument("--duzeltme_sigma", type=float, default=20.0)
    ap.add_argument("--sigma_v", type=float, default=0.10, help="tekerlek hız girdisinin belirsizliği, m/s")
    ap.add_argument("--sigma_gps_yatay", type=float, default=0.015)
    ap.add_argument("--sigma_gps_dusey", type=float, default=0.03)
    ap.add_argument("--gps_gecikme", type=float, default=None, help="s; verilmezse hız ilintisinden")
    a = ap.parse_args()
    os.makedirs(a.cikti, exist_ok=True)
    H = np.load(a.ham)
    K = np.load(a.kayma)
    imu, fix, odo = H["imu"], H["fix"], H["odo"]
    gps, zimu = K["gps"], K["imu"]
    rap = {}

    # 1. GX5 → base_link
    TR = tf_tablosu()
    R_bi, _ = zincir(TR, "microstrain_link")
    _, l_ant = zincir(TR, "gps_rtk")
    rap["l_anten_m"] = l_ant.round(4).tolist()
    t_i = imu[:, 0]
    w_b = R_bi.apply(imu[:, 2:5])
    a_b = R_bi.apply(imu[:, 5:8])
    dur = duragan_araliklar(odo)
    md = np.zeros(len(t_i), bool)
    for t0, t1 in dur:
        md |= (t_i >= t0) & (t_i <= t1)
    a_dur = a_b[md].mean(axis=0)
    rap["duragan_sure_s"] = round(float(sum(t1 - t0 for t0, t1 in dur)), 1)
    rap["yercekimi_govdede"] = a_dur.round(3).tolist()
    rap["yercekimi_z_acisi_derece"] = round(float(np.degrees(np.arccos(a_dur[2] / np.linalg.norm(a_dur)))), 2)
    # ZED jiroskobu (gövde) ile zaman ve eksen denetimi
    d_zed, r_zed = caprazilinti_gecikme(zimu[:, 0], zimu[:, 3], t_i, w_b[:, 2])
    d_tek, r_tek = caprazilinti_gecikme(odo[:, 0], odo[:, 9], t_i, w_b[:, 2])
    rap["gx5_gecikme_zed_jiro_s"] = round(d_zed, 4)
    rap["gx5_zed_ilinti"] = round(r_zed, 4)
    rap["gx5_gecikme_teker_wz_s"] = round(d_tek, 4)
    tg = np.arange(t_i[0] + 2, t_i[-1] - 2, 0.02)
    WZ = np.stack([np.interp(tg, zimu[:, 0], zimu[:, k]) for k in (1, 2, 3)], 1)
    WG = np.stack([np.interp(tg + d_zed, t_i, w_b[:, k]) for k in range(3)], 1)
    hareket = np.linalg.norm(WZ, axis=1) > 0.05
    U, S, Vt = np.linalg.svd(WG[hareket].T @ WZ[hareket])
    Rk = U @ np.diag([1, 1, np.sign(np.linalg.det(U @ Vt))]) @ Vt   # WZ ≈ (Rk^T) ... yalnız açı rapor edilir
    rap["gx5_zed_kabsch_aci_derece"] = round(float(np.degrees(Rot.from_matrix(Rk).magnitude())), 3)

    # zamanı ZED jiroskobuna hizala (LiDAR/kamera saatine en yakın IMU; aynı bilgisayar)
    t_i = t_i - d_zed

    # 2. sapma
    bs_t, bs = [], []
    for t0, t1 in dur:
        m = (t_i >= t0) & (t_i <= t1)
        if m.sum() > 100:
            bs_t.append(0.5 * (t0 + t1))
            bs.append(w_b[m].mean(axis=0))
    bs_t, bs = np.array(bs_t), np.array(bs)
    rap["sapma_derece_s"] = {"n_durus": len(bs_t), "ortalama": np.degrees(bs.mean(0)).round(4).tolist(),
                             "std": np.degrees(bs.std(0)).round(4).tolist()}
    b_t = np.stack([np.interp(t_i, bs_t, bs[:, k]) for k in range(3)], 1) if len(bs_t) else np.zeros_like(w_b)
    w_c = w_b - b_t

    # 3. yönelim: jiroskop integrali
    dt = np.diff(t_i, append=t_i[-1] + np.median(np.diff(t_i)))
    dt = np.clip(dt, 0, 0.05)
    m0 = md & (t_i < t_i[0] + 60)
    a0 = a_b[m0].mean(0) if m0.any() else a_b[:200].mean(0)
    # başlangıç: yerçekimi +z'ye
    R0 = Rot.align_vectors([[0, 0, 1]], [a0 / np.linalg.norm(a0)])[0]
    inc = Rot.from_rotvec(w_c * dt[:, None])
    q = np.zeros((len(t_i), 4))
    Rk_ = R0
    for k in range(len(t_i)):
        q[k] = Rk_.as_quat()
        Rk_ = Rk_ * inc[k]
    Rg = Rot.from_quat(q)

    # tekerlek hızı ve GPS
    v_t = np.interp(t_i, odo[:, 0], odo[:, 8])
    wz_t = np.interp(t_i, odo[:, 0], odo[:, 9])
    acc_v = np.gradient(np.convolve(v_t, np.ones(20) / 20, mode="same"), t_i)
    tg_, pg_ = gps[:, 0], gps[:, 1:4]
    # Gecikmeler ZED jiroskobunun zaman çizgisine göre (GX5 oraya kaydırıldı). Tekerlek: wz ↔ jiroskop z.
    # GPS: anten gidişinin değişim hızı (0.5 s taban) ↔ jiroskop z (dönüşlerden gelir).
    d_w, r_w = caprazilinti_gecikme(t_i, w_c[:, 2], odo[:, 0], odo[:, 9])
    # GPS: yatay hız büyüklüğü ↔ (gecikmesi düzeltilmiş) tekerlek hızı büyüklüğü. --gps_gecikme verilirse o kullanılır.
    vg = np.linalg.norm(np.gradient(pg_, tg_, axis=0)[:, :2], axis=1)
    d_gt, r_gps = caprazilinti_gecikme(odo[:, 0] - d_w, np.abs(odo[:, 8]), tg_, vg)
    d_gps = d_gt if a.gps_gecikme is None else a.gps_gecikme
    rap["gps_gecikme_hiz_ilintisi_s"] = round(d_gt, 4)
    rap["teker_gecikme_jiro_s"] = round(d_w, 4)
    rap["teker_jiro_ilinti"] = round(r_w, 4)
    rap["gps_gecikme_jiro_s"] = round(d_gps, 4)
    rap["gps_teker_hiz_ilinti"] = round(r_gps, 4)
    tg_ = tg_ - d_gps   # GPS damgası, konumun geçerli olduğu andan d_gps sonra
    v_t = np.interp(t_i + d_w, odo[:, 0], odo[:, 8])
    acc_v = np.gradient(np.convolve(v_t, np.ones(20) / 20, mode="same"), t_i)

    C = Rot.identity(len(t_i))
    for _ in range(3):
        R = C * Rg
        # yuvarlanma/yunuslama: merkezcil ve ileri ivme çıkarılmış ivmeölçer
        a_c = a_b - np.stack([acc_v, v_t * w_c[:, 2], np.zeros_like(v_t)], 1)
        nrm = np.maximum(np.linalg.norm(a_c, axis=1), 1e-6)
        ok = (np.abs(nrm - G) < 0.5) & (np.abs(w_c[:, 2]) < 0.15)
        u = R.apply(a_c / nrm[:, None])
        ex = u[:, 1]       # yukarı ölçüsünün dünya y bileşeni → x ekseni etrafında -ex
        ey = -u[:, 0]
        sel = np.flatnonzero(ok)[::4]
        dx = gauss_duzelt(t_i[sel], ex[sel], np.ones(len(sel)), t_i, a.duzeltme_sigma)
        dy = gauss_duzelt(t_i[sel], ey[sel], np.ones(len(sel)), t_i, a.duzeltme_sigma)
        C = Rot.from_rotvec(np.stack([dx, dy, np.zeros_like(dx)], 1)) * C
        R = C * Rg
        # doğrultu: GPS gidişi (anten; düz kesim, ≥0.3 m/s, 1 s taban)
        tm = np.arange(tg_[0] + 0.5, tg_[-1] - 0.5, 0.1)
        p1 = np.stack([np.interp(tm + 0.5, tg_, pg_[:, k]) for k in range(2)], 1)
        p0 = np.stack([np.interp(tm - 0.5, tg_, pg_[:, k]) for k in range(2)], 1)
        dp = p1 - p0
        sp = np.linalg.norm(dp, axis=1)
        wz_m = np.interp(tm, t_i, w_c[:, 2])
        v_m = np.interp(tm, t_i, v_t)
        okp = (sp > 0.3) & (np.abs(wz_m) < 0.05) & (v_m > 0.2)
        psi_g = np.arctan2(dp[:, 1], dp[:, 0])
        idx = np.clip(np.searchsorted(t_i, tm), 0, len(t_i) - 1)
        psi_r = yaw_of(R[idx])
        e = sar(psi_g - psi_r)
        dpsi = gauss_duzelt(tm[okp], e[okp], np.ones(okp.sum()), t_i, a.duzeltme_sigma)
        C = Rot.from_rotvec(np.stack([np.zeros_like(dpsi), np.zeros_like(dpsi), dpsi], 1)) * C
    R = C * Rg
    psi_r = yaw_of(R[idx])
    e = np.degrees(sar(psi_g - psi_r))[okp]
    rap["dogrultu_gps_gidisi_farki_derece"] = {"n": int(okp.sum()), "ortanca": round(float(np.median(e)), 3),
                                               "ortanca_mutlak": round(float(np.median(np.abs(e))), 3),
                                               "p95_mutlak": round(float(np.percentile(np.abs(e), 95)), 3)}
    # C'nin 0.4 s'deki değişimi (göreli dönmeye karışan kısmı)
    j4 = np.searchsorted(t_i, t_i + 0.4).clip(0, len(t_i) - 1)
    dC4 = np.degrees((C[j4] * C.inv()).magnitude())
    rap["duzeltme_C_04s_degisim_derece"] = {"ortanca": round(float(np.median(dC4)), 5),
                                            "en_cok": round(float(dC4.max()), 5)}

    # 4. konum: 100 Hz ızgara, RTS
    t_gr = np.arange(np.ceil(max(t_i[0], tg_[0]) * 100) / 100, min(t_i[-1], tg_[-1]), 0.01)
    n = len(t_gr)
    iq = np.clip(np.searchsorted(t_i, t_gr), 1, len(t_i) - 1)
    Rq = Rot.from_quat(q[iq])  # yer tutucu, aşağıda gerçek R
    # ızgarada yönelim: en yakın IMU örnekleri arasında slerp yerine 200 Hz'de en yakın (≤2.5 ms)
    ib = np.where(np.abs(t_i[iq - 1] - t_gr) < np.abs(t_i[iq] - t_gr), iq - 1, iq)
    Rgr = R[ib]
    v_gr = np.interp(t_gr + d_w, odo[:, 0], odo[:, 8])
    # tekerlek ölçeği: düz kesimlerde 2 s'lik GPS yol / tekerlek yol
    tw = np.arange(t_gr[0], t_gr[-1] - 2, 2.0)
    gl = np.linalg.norm(np.stack([np.interp(tw + 2, tg_, pg_[:, k]) - np.interp(tw, tg_, pg_[:, k]) for k in range(2)], 1), axis=1)
    cw = np.cumsum(np.abs(v_gr)) * 0.01
    wl = np.interp(tw + 2, t_gr, cw) - np.interp(tw, t_gr, cw)
    wz_yum = np.convolve(w_c[:, 2], np.ones(40) / 40, mode="same")
    wzw = np.array([np.abs(np.interp(np.arange(x, x + 2, 0.1), t_i, wz_yum)).max() for x in tw])
    oks = (wl > 1.0) & (wzw < 0.05)
    rap["teker_olcek_n_pencere"] = int(oks.sum())
    s = float(np.median(gl[oks] / wl[oks])) if oks.any() else 1.0
    rap["teker_olcek_duz"] = round(s, 4)
    u3 = Rgr.apply(np.stack([s * v_gr, np.zeros(n), np.zeros(n)], 1)) * 0.01
    q3 = (a.sigma_v * 0.01) ** 2 + 0.02 ** 2 * 0.01
    # GPS ölçüsü: anten − R l, en yakın ızgara noktasına girdiyle taşınmış
    jg = np.clip(np.round((tg_ - t_gr[0]) / 0.01).astype(int), 0, n - 1)
    icer = (tg_ >= t_gr[0]) & (tg_ <= t_gr[-1])
    jg, tgi, pgi = jg[icer], tg_[icer], pg_[icer]
    Rg_at = Rgr[jg]
    pb = pgi - Rg_at.apply(l_ant)
    kayma = (t_gr[jg] - tgi)[:, None] * Rg_at.apply(np.stack([s * v_gr[jg], 0 * jg, 0 * jg], 1))
    pb = pb + kayma
    _, ilk = np.unique(jg, return_index=True)
    jg, pb = jg[ilk], pb[ilk]
    P = np.zeros((n, 3))
    for k in range(3):
        r2 = np.full(len(jg), (a.sigma_gps_yatay if k < 2 else a.sigma_gps_dusey) ** 2)
        P[:, k] = rts_1b(n, u3[:, k], jg, pb[:, k], r2, np.full(n, q3))
    # GPS artıkları (anten)
    ant = P[jg] + Rgr[jg].apply(l_ant)
    res = (pgi[ilk] + kayma[ilk]) - ant
    rh = np.linalg.norm(res[:, :2], axis=1)
    rap["gps_artik_m"] = {"yatay_ortanca": round(float(np.median(rh)), 4), "yatay_p95": round(float(np.percentile(rh, 95)), 4),
                          "yatay_en_cok": round(float(rh.max()), 4),
                          "dusey_ortanca_mutlak": round(float(np.median(np.abs(res[:, 2]))), 4),
                          "dusey_p95_mutlak": round(float(np.percentile(np.abs(res[:, 2]), 95)), 4)}
    tum_yaz(os.path.join(a.cikti, "ref_C.tum"), t_gr, P, Rgr)

    # A seçeneği: doğrultu GPS gidişinden (1 s taban, durunca son değer), yuvarlanma/yunuslama C'den, konum C'den
    tmA = np.arange(tg_[0] + 0.5, tg_[-1] - 0.5, 0.05)
    p1 = np.stack([np.interp(tmA + 0.5, tg_, pg_[:, k]) for k in range(2)], 1)
    p0 = np.stack([np.interp(tmA - 0.5, tg_, pg_[:, k]) for k in range(2)], 1)
    dpA = p1 - p0
    psiA = np.arctan2(dpA[:, 1], dpA[:, 0])
    gecerli = np.linalg.norm(dpA, axis=1) > 0.2
    psiA_u = np.unwrap(psiA[gecerli])
    psiA_gr = np.interp(t_gr, tmA[gecerli], psiA_u)
    psiC_gr = yaw_of(Rgr)
    RA = Rot.from_euler("z", psiA_gr - psiC_gr) * Rgr
    tum_yaz(os.path.join(a.cikti, "ref_A.tum"), t_gr, P, RA)
    # tekerlek izi (odom çerçevesi, 50 Hz)
    tum_yaz(os.path.join(a.cikti, "teker.tum"), odo[:, 0], odo[:, 1:4], Rot.from_quat(odo[:, 4:8]))

    # 5. denetim: 0.4 s göreli doğrultu, bağımsız ZED jiroskobuna karşı
    zb = np.median(zimu[(zimu[:, 0] < zimu[0, 0] + 1e9)][:, 3][np.abs(np.interp(zimu[:, 0], odo[:, 0], odo[:, 8])) < 0.005]) \
        if True else 0.0
    zt = zimu[:, 0]
    zyaw = np.cumsum((zimu[:, 3] - zb) * np.diff(zt, prepend=zt[0]))
    tb = np.arange(t_gr[0] + 1, t_gr[-1] - 2, 0.37)
    dz = np.interp(tb + 0.4, zt, zyaw) - np.interp(tb, zt, zyaw)
    dC = goreli_yaw(t_gr, psiC_gr, tb, 0.4)
    dA = goreli_yaw(t_gr, psiA_gr, tb, 0.4)
    tyaw = yaw_of(Rot.from_quat(odo[:, 4:8]))
    dW = goreli_yaw(odo[:, 0], tyaw, tb, 0.4)
    donus = np.abs(dz) > np.radians(2)
    rap["goreli_dogrultu_04s_zed_jiro_farki_derece"] = {}
    for ad, dd in (("C", dC), ("A", dA), ("teker", dW)):
        f = np.degrees(np.abs(dd - dz))
        rap["goreli_dogrultu_04s_zed_jiro_farki_derece"][ad] = {
            "ortanca": round(float(np.median(f)), 4), "p95": round(float(np.percentile(f, 95)), 4),
            "donus_ortanca": round(float(np.median(f[donus])), 4) if donus.any() else None}
    # 0.4 s göreli öteleme: C ↔ GPS (base'e çevrilmiş), yatay
    pgb = P  # C
    pC0 = np.stack([np.interp(tb, t_gr, pgb[:, k]) for k in range(2)], 1)
    pC1 = np.stack([np.interp(tb + 0.4, t_gr, pgb[:, k]) for k in range(2)], 1)
    jb = np.clip(np.round((pb[:, 0] * 0)).astype(int), 0, 0)  # noqa: F841
    tg_b = t_gr[jg]
    pG0 = np.stack([np.interp(tb, tg_b, pb[:, k]) for k in range(2)], 1)
    pG1 = np.stack([np.interp(tb + 0.4, tg_b, pb[:, k]) for k in range(2)], 1)
    fo = np.linalg.norm((pC1 - pC0) - (pG1 - pG0), axis=1)
    rap["goreli_oteleme_04s_C_gps_farki_m"] = {"ortanca": round(float(np.median(fo)), 4),
                                               "p95": round(float(np.percentile(fo, 95)), 4)}
    rap["fix_durumu"] = {str(int(k)): int(v) for k, v in zip(*np.unique(fix[:, 5], return_counts=True))}
    if len(H["rs_mod"]):
        rap["piksi_fix_mode"] = {str(k): int(v) for k, v in zip(*np.unique(H["rs_mod"], return_counts=True))}
    json.dump(rap, open(os.path.join(a.cikti, "rapor.json"), "w"), indent=1, ensure_ascii=False)
    print(json.dumps(rap, indent=1, ensure_ascii=False))


if __name__ == "__main__":
    main()

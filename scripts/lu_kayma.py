#!/usr/bin/env python3
"""LU = 10 kollarındaki düz kaymasının kaynağı: biriktirilen taramaların aktarımı (yeni koşu yok).

İki adım:
  cikar (container'da, rosbag2_py): giriş kaydından tekerlek odometrisi (poz, hız), ZED jiroskobu (base_link'te,
     zed_imu_govde=true zinciriyle), GPS-RTK, bütün LiDAR taramalarının damgası; her ADIM taramada bir (n − 9, n) tarama
     çiftinin noktaları; kamera iç parametreleri ve LiDAR → kamera dönüşümü (citrusfarm_tf.launch.py zinciri).
       python3 -I /app/scripts/lu_kayma.py cikar --bag /citrus/04_13D_Jackal --cikti /app/results/lu_kayma/g04.npz
  analiz (ana makinede, scipy):
       python3 scripts/lu_kayma.py analiz results/lu_kayma/g04.npz [--ekf ad=<TUM> ...] [--json çıktı]

Tanımlar (yalnız düz bölümler: bolum_degerlendir'in GPS bölümlemesi, 2 m parça, 5 °/s, pay 1; tarama penceresi bütünüyle
aynı düzün içinde):
  LU (lu.cpp, harness'in LU sınıfı gibi): tarama, damgasına zamanca en yakın tekerlek odometrisi pozuyla dünyaya taşınır,
  en eski tarama en yenisinin çerçevesine z = R_nᵀ (R_i x + p_i − p_n) ile getirilir (LiDAR noktaları base_link'teymiş gibi;
  lidar_offset kapalı). EKF aktarımında poz, TUM'dan tarama damgasına ara değerle (faz1.py'nin H<n>@<ad> girdisi gibi).
  1) Pencere yönü: en eski (n − 9) ile en yeni (n) tarama arasında aktarımın yön değişimi − jiroskop tümlevi (°; + saat
     yönü tersi). Jiroskop sapması dururken ölçülür (tekerlek |v| < 0.02 m/s, |ω| < 0.02 rad/s, en az 1 s) ve çıkarılır;
     dururken aralık yoksa ham verilir.
  2) Uzun vade: her düz bölümde (en az 3 parça) aktarımın ve jiroskobun yön değişimi − GPS'in parça yönü değişimi,
     bölümün GPS yoluna bölünür (°/100 m; yol ağırlıklı ortalama). Görsel odometrinin "düz net °/100 m"siyle aynı birim.
  3) ICP (nokta–düzlem, 6 serbestlik, kırpılmış): aktarılmış en eski tarama en yeni taramaya hizalanır; düzeltme T_c.
     Gerçek göreli dönme ≈ aktarımınki − δψ (δψ: T_c'nin yaw'ı). Görüntüde işaretli yatay kayma: eski taramanın kameraya
     düşen noktalarının T_c ile ve T_c'siz izdüşümlerinin u farkı (piksel; +: sağa), çift başına medyan; görüntünün sol ve
     sağ yarısında ayrı ayrı, ve aynı noktaların kamera derinliği farkı (aktarılmış − hizalanmış; +: eski tarama nesneyi
     olduğundan uzak gösteriyor). Sol ile sağ arasındaki işaretli derinlik farkı görsel odometrinin yaw'ını saptırabilir
     (sınanmadı). Ayrıca T_c'nin
     yanal ötelemesi δy ile pencerede gidilen yol d arasındaki eğim: LiDAR'ın base_link'e göre gerçek yaw'ı TF'teki
     (0°) değilse δy ≈ −d·sin ε olur.
     T_c'nin roll ve pitch'i: aktarımın taşımadığı eğim değişimi (tekerlek odometrisi 2B; EKF roll/pitch'i jiroskoptan).
  Aralıklar: düz bölümler üzerinden blok bootstrap (bölüm başına yeniden örnekleme), %95.
"""
import argparse
import ast
import json
import os
import sys

if sys.flags.isolated:
    sys.path[:0] = [p for p in os.environ.get("PYTHONPATH", "").split(":") if p]
import numpy as np  # noqa: E402

BURASI = os.path.dirname(os.path.abspath(__file__))
KOK = os.path.dirname(BURASI)
sys.path.insert(0, BURASI)
LAUNCH = os.path.join(KOK, "ros_ws/src/sensor_system/launch/citrusfarm_tf.launch.py")
T_VLP, T_ODOM, T_IMU, T_GPS, T_CI = ("/velodyne_points", "/jackal_velocity_controller/odom", "/zed2i/zed_node/imu/data",
                                     "/gps/fix/odometry", "/zed2i/zed_node/left/camera_info")
H, ADIM = 10, 20
A = argparse.Namespace(esik=5.0, parca=2.0, pay=1)


def quat_rot(qx, qy, qz, qw):
    n = np.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    x, y, z, w = qx / n, qy / n, qz / n, qw / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def tf_tablosu():
    agac = ast.parse(open(LAUNCH).read())
    T, govde = None, None
    for d in agac.body:
        if isinstance(d, ast.Assign) and getattr(d.targets[0], "id", "") == "TRANSFORMS":
            T = ast.literal_eval(d.value)
        if isinstance(d, ast.Assign) and getattr(d.targets[0], "id", "") == "ZED_IMU_GOVDE":
            govde = ast.literal_eval(d.value)
    return list(T), govde


def T4(x, y, z, qx, qy, qz, qw):
    M = np.eye(4)
    M[:3, :3], M[:3, 3] = quat_rot(qx, qy, qz, qw), (x, y, z)
    return M


def zincir_R(donusumler, cocuk, kok="base_link"):
    eb = {c: (p, quat_rot(*q)) for p, c, _x, _y, _z, *q in donusumler}
    R = np.eye(3)
    while cocuk != kok:
        p, Rp = eb[cocuk]
        R = Rp @ R
        cocuk = p
    return R


def cikar(a):
    import rosbag2_py
    from nav_msgs.msg import Odometry
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import CameraInfo, Imu, PointCloud2
    TR, govde = tf_tablosu()
    R_imu = zincir_R(TR + [govde], "zed2i_imu_link")
    Z = {(t[0], t[1]): t[2:] for t in TR}
    T_vo = T4(*Z[("velodyne", "flir_blackfly")]) @ T4(*Z[("flir_blackfly", "zed2i_base_link")]) @ \
        T4(*Z[("zed2i_base_link", "zed2i_left_camera_optical_frame")])
    T_cl = np.linalg.inv(T_vo)                                   # p_kamera = R p_lidar + t
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=a.bag, storage_id="mcap"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    r.set_filter(rosbag2_py.StorageFilter(topics=[T_VLP, T_ODOM, T_IMU, T_GPS, T_CI]))
    odo, imu, gps, tv, nok, K = [], [], [], [], {}, None
    sayac = 0
    while r.has_next():
        tp, dat, _ = r.read_next()
        if tp == T_ODOM:
            m = deserialize_message(dat, Odometry)
            p, q = m.pose.pose.position, m.pose.pose.orientation
            odo.append((m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec, p.x, p.y, p.z, q.x, q.y, q.z, q.w,
                        m.twist.twist.linear.x, m.twist.twist.angular.z))
        elif tp == T_IMU:
            m = deserialize_message(dat, Imu)
            w = m.angular_velocity
            imu.append((m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec, w.x, w.y, w.z))
        elif tp == T_GPS:
            m = deserialize_message(dat, Odometry)
            p = m.pose.pose.position
            gps.append((m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec, p.x, p.y, p.z))
        elif tp == T_CI:
            if K is None:
                m = deserialize_message(dat, CameraInfo)
                K = (np.array(m.k, float).reshape(3, 3), int(m.width), int(m.height))
        else:
            m = deserialize_message(dat, PointCloud2)
            st = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
            tv.append(st)
            i = sayac
            sayac += 1
            if i % ADIM == 0 or (i + H - 1) % ADIM == 0:
                off = {f.name: f.offset for f in m.fields}
                arr = np.frombuffer(m.data, dtype=np.dtype({"names": ["x", "y", "z"], "formats": ["<f4"] * 3,
                                                            "offsets": [off["x"], off["y"], off["z"]],
                                                            "itemsize": m.point_step}), count=m.width * m.height)
                P = np.stack([arr["x"], arr["y"], arr["z"]], axis=1)
                P = P[np.isfinite(P).all(axis=1)]
                rr = np.linalg.norm(P[:, :2], axis=1)
                nok[i] = P[(rr > 1.0) & (rr < 40.0)].astype(np.float32)
    odo, imu, gps = (np.array(x)[np.argsort(np.array(x)[:, 0], kind="stable")] for x in (odo, imu, gps))
    wb = imu[:, 1:4] @ R_imu.T
    tv = np.array(tv)
    assert np.all(np.diff(tv) > 0), "tarama damgaları sıralı değil"
    ids = np.array(sorted(nok))
    np.savez_compressed(a.cikti, odo=odo, imu=np.c_[imu[:, 0], wb], gps=gps, tv=tv, ids=ids,
                        **{f"p{i}": nok[i] for i in ids}, K=K[0], wh=np.array(K[1:]), R_cl=T_cl[:3, :3], t_cl=T_cl[:3, 3])
    print(f"{a.cikti}: {len(tv)} tarama, {len(ids)} saklanan, {len(odo)} odometri, {len(imu)} IMU, {len(gps)} GPS")


# ---------------------------------------------------------------- analiz (ana makine)
def yaw(R):
    return np.arctan2(R[1, 0], R[0, 0])


def sar(x):
    return (x + np.pi) % (2 * np.pi) - np.pi


def tum_poz_fn(T):
    from scipy.spatial.transform import Rotation, Slerp
    Rt = Rotation.from_quat(T[:, 4:8])
    sl = Slerp(T[:, 0], Rt)

    def f(st):
        st = float(np.clip(st, T[0, 0], T[-1, 0]))
        p = np.array([np.interp(st, T[:, 0], T[:, k]) for k in (1, 2, 3)])
        return sl([st]).as_matrix()[0], p
    return f


def teker_poz_fn(odo):
    def f(st):                                   # lu.cpp: zamanca en yakın odometri mesajı
        i = int(np.clip(np.searchsorted(odo[:, 0], st), 1, len(odo) - 1))
        i = i - 1 if abs(odo[i - 1, 0] - st) <= abs(odo[i, 0] - st) else i
        return quat_rot(*odo[i, 4:8]), odo[i, 1:4].copy()
    return f


def jiro_sapma(odo, imu):
    """Dururken (imu_kontrol.duragan_araliklar ile aynı ölçütler) jiroskobun z ortalaması (rad/s) ve toplam süre."""
    dur = (np.abs(odo[:, 8]) < 0.02) & (np.abs(odo[:, 9]) < 0.02)
    b = np.r_[0, np.nonzero(np.diff(dur.astype(int)))[0] + 1, len(dur)]
    top, n, sure = 0.0, 0, 0.0
    for i in range(len(b) - 1):
        if not dur[b[i]]:
            continue
        t0, t1 = odo[b[i], 0] + 0.2, odo[b[i + 1] - 1, 0] - 0.2
        if t1 - t0 < 1.0:
            continue
        m = (imu[:, 0] >= t0) & (imu[:, 0] <= t1)
        top += imu[m, 3].sum()
        n += int(m.sum())
        sure += t1 - t0
    return (top / n if n else None), sure


def tumlev(imu, t0, t1, b):
    m = (imu[:, 0] >= t0) & (imu[:, 0] <= t1)
    t, w = imu[m, 0], imu[m, 3] - b
    return float(np.sum((w[1:] + w[:-1]) / 2 * np.diff(t)))


def duzler(gps):
    import bolum_degerlendir as bd
    B = bd.gps_bolumle(gps[:, 0], gps[:, 1:4], A)
    tm = (B["tk"][:-1] + B["tk"][1:]) / 2
    psi = np.unwrap(B["psi"])
    out = []
    for b0, b1 in bd.kosular(B["don"]):
        if B["don"][b0] or b1 - b0 < 3:
            continue
        out.append(dict(t0=float(tm[b0]), t1=float(tm[b1 - 1]), dpsi_gps=float(psi[b1 - 1] - psi[b0]),
                        yol=float(B["lg"][b0:b1].sum())))
    return out


def voksel(P, v=0.15):
    k = np.floor(P / v).astype(np.int64)
    _, i = np.unique(k, axis=0, return_index=True)
    return P[np.sort(i)]


def icp(src, dst, iters=30):
    """Nokta–düzlem ICP; src'yi dst'ye götüren 4x4 dönüşüm. Yakınlık 0.5 → 0.25 m, en kötü %20 atılır."""
    from scipy.spatial import cKDTree
    agac = cKDTree(dst)
    _, nb = agac.query(dst, k=10)
    Q = dst[nb] - dst[nb].mean(axis=1, keepdims=True)
    C = np.einsum("nki,nkj->nij", Q, Q)
    _, V = np.linalg.eigh(C)
    N = V[:, :, 0]
    T = np.eye(4)
    S = src.copy()
    for it in range(iters):
        dmax = 0.5 if it < 10 else 0.25
        d, j = agac.query(S, distance_upper_bound=dmax)
        ok = np.isfinite(d)
        if ok.sum() < 200:
            return None
        s, q, n = S[ok], dst[j[ok]], N[j[ok]]
        r = np.einsum("ij,ij->i", s - q, n)
        keep = np.abs(r) <= np.quantile(np.abs(r), 0.8)
        s, n, r = s[keep], n[keep], r[keep]
        J = np.c_[np.cross(s, n), n]
        x = np.linalg.lstsq(J, -r, rcond=None)[0]
        from scipy.spatial.transform import Rotation
        dT = np.eye(4)
        dT[:3, :3] = Rotation.from_rotvec(x[:3]).as_matrix()
        dT[:3, 3] = x[3:]
        S = S @ dT[:3, :3].T + dT[:3, 3]
        T = dT @ T
        if np.linalg.norm(x) < 1e-6:
            break
    return T, int(keep.sum())


def izdusum(P, Rcl, tcl, K, wh, derinlik=False):
    c = P @ Rcl.T + tcl
    ok = c[:, 2] > 0.5
    u = K[0, 0] * c[:, 0] / np.where(ok, c[:, 2], 1) + K[0, 2]
    v = K[1, 1] * c[:, 1] / np.where(ok, c[:, 2], 1) + K[1, 2]
    ok &= (u >= 0) & (u < wh[0]) & (v >= 0) & (v < wh[1])
    return (u, v, ok, c[:, 2]) if derinlik else (u, v, ok)


def bootstrap(degerler, gruplar, n=2000, tohum=0):
    g = np.unique(gruplar)
    idx = [np.nonzero(gruplar == k)[0] for k in g]
    rng = np.random.default_rng(tohum)
    ort = []
    for _ in range(n):
        sec = rng.integers(0, len(g), len(g))
        ort.append(np.mean(np.concatenate([degerler[idx[k]] for k in sec])))
    return float(np.mean(degerler)), float(np.percentile(ort, 2.5)), float(np.percentile(ort, 97.5))


def analiz(a):
    D = np.load(a.npz)
    odo, imu, gps, tv, ids = D["odo"], D["imu"], D["gps"], D["tv"], D["ids"]
    K, wh, Rcl, tcl = D["K"], D["wh"], D["R_cl"], D["t_cl"]
    b, sure = jiro_sapma(odo, imu)
    print(f"{os.path.basename(a.npz)}: {len(tv)} tarama; jiroskop z sapması dururken "
          + (f"{np.degrees(b):+.4f} °/s ({sure:.0f} s)" if b is not None else "ölçülemedi (durma yok); ham"))
    b = b or 0.0
    DZ = duzler(gps)
    print(f"  düz bölüm {len(DZ)}, toplam yol {sum(x['yol'] for x in DZ):.0f} m, süre {sum(x['t1'] - x['t0'] for x in DZ):.0f} s")
    akt = {"teker": teker_poz_fn(odo)}
    for e in a.ekf or []:
        ad, f = e.split("=", 1)
        akt[ad] = tum_poz_fn(np.loadtxt(f))
    sonuc = dict(jiro_sapma_dps=float(np.degrees(b)), duragan_s=sure, aktarimlar={})

    def hangi_duz(t0, t1):
        for k, z in enumerate(DZ):
            if t0 >= z["t0"] and t1 <= z["t1"]:
                return k
        return -1

    # 2) uzun vade: düz bölümlerde yön değişimi − GPS
    def uzun(fn):
        v, w = [], []
        for z in DZ:
            R0, _ = fn(z["t0"])
            R1, _ = fn(z["t1"])
            v.append(np.degrees(sar(yaw(R1) - yaw(R0)) - z["dpsi_gps"]) / z["yol"] * 100)
            w.append(z["yol"])
        v, w = np.array(v), np.array(w)
        return float(np.sum(v * w) / np.sum(w)), v, w
    jg = []
    for z in DZ:
        jg.append(np.degrees(tumlev(imu, z["t0"], z["t1"], b) - z["dpsi_gps"]) / z["yol"] * 100)
    jg = np.array(jg)
    wy = np.array([z["yol"] for z in DZ])
    sonuc["jiro_uzun_derece_100m"] = float(np.sum(jg * wy) / np.sum(wy))
    print(f"  uzun vade (düz bölümlerde − GPS, °/100 m, yol ağırlıklı): jiroskop {sonuc['jiro_uzun_derece_100m']:+.2f}")

    for ad, fn in akt.items():
        S = {}
        u_ort, _, _ = uzun(fn)
        S["uzun_derece_100m"] = u_ort
        # 1) pencere yönü (bütün taramalar)
        dw, gw, yol = [], [], []
        for n in range(H - 1, len(tv)):
            t0, t1 = tv[n - H + 1], tv[n]
            k = hangi_duz(t0, t1)
            if k < 0:
                continue
            R0, p0 = fn(t0)
            R1, p1 = fn(t1)
            dw.append(np.degrees(sar(yaw(R1) - yaw(R0)) - tumlev(imu, t0, t1, b)))
            gw.append(k)
            yol.append(np.linalg.norm(p1[:2] - p0[:2]))
        dw, gw, yol = np.array(dw), np.array(gw), np.array(yol)
        S["pencere_n"] = int(len(dw))
        S["pencere_fark_derece"] = bootstrap(dw, gw)
        S["pencere_fark_sd"] = float(dw.std())
        S["pencere_yol_m"] = float(np.median(yol))
        # 3) ICP
        satir = []
        for n in ids:
            if n % ADIM or n - H + 1 < 0 or f"p{n - H + 1}" not in D.files:
                continue
            t0, t1 = tv[n - H + 1], tv[n]
            k = hangi_duz(t0, t1)
            if k < 0:
                continue
            Ri, pi = fn(t0)
            Rn, pn = fn(t1)
            eski = D[f"p{n - H + 1}"].astype(float)
            z = (eski @ Ri.T + pi - pn) @ Rn                   # LU: R_nᵀ (R_i x + p_i − p_n)
            yeni = D[f"p{n}"].astype(float)
            sec = lambda P: P[(np.linalg.norm(P[:, :2], axis=1) > 2) & (np.linalg.norm(P[:, :2], axis=1) < 25)]  # noqa: E731
            r = icp(voksel(sec(z)), voksel(sec(yeni)))
            if r is None:
                continue
            Tc, nk = r
            u0, _, ok0, d0 = izdusum(z, Rcl, tcl, K, wh, True)
            z2 = z @ Tc[:3, :3].T + Tc[:3, 3]
            u1, _, ok1, d1 = izdusum(z2, Rcl, tcl, K, wh, True)
            ok = ok0 & ok1
            if ok.sum() < 50:
                continue
            sol, sag = ok & (u0 < K[0, 2]), ok & (u0 >= K[0, 2])
            md = lambda x, m: float(np.median(x[m])) if m.sum() >= 20 else np.nan  # noqa: E731
            d_akt = np.degrees(sar(yaw(Rn) - yaw(Ri)))
            satir.append((n, k, np.degrees(yaw(Tc[:3, :3])), Tc[0, 3], Tc[1, 3], float(np.median(u1[ok] - u0[ok])),
                          np.linalg.norm(pn[:2] - pi[:2]), d_akt - np.degrees(yaw(Tc[:3, :3])),
                          np.degrees(tumlev(imu, t0, t1, b)), int(ok.sum()), nk, md(u1 - u0, sol), md(u1 - u0, sag),
                          md(d0 - d1, sol), md(d0 - d1, sag), np.degrees(np.arctan2(Tc[2, 1], Tc[2, 2])),
                          np.degrees(-np.arcsin(np.clip(Tc[2, 0], -1, 1)))))
        X = np.array(satir)
        if len(X):
            g = X[:, 1]
            S["icp_n"] = int(len(X))
            S["icp_dpsi_derece"] = bootstrap(X[:, 2], g)
            S["icp_dy_m"] = bootstrap(X[:, 4], g)
            S["icp_dx_m"] = bootstrap(X[:, 3], g)
            S["goruntu_du_px"] = bootstrap(X[:, 5], g)
            for j, ad_ in ((11, "du_sol_px"), (12, "du_sag_px"), (13, "dz_sol_m"), (14, "dz_sag_m")):
                m_ = np.isfinite(X[:, j])
                S[ad_] = bootstrap(X[m_, j], g[m_])
            S["icp_roll_derece"], S["icp_pitch_derece"] = bootstrap(X[:, 15], g), bootstrap(X[:, 16], g)
            S["icp_roll_mutlak"], S["icp_pitch_mutlak"] = float(np.mean(np.abs(X[:, 15]))), float(np.mean(np.abs(X[:, 16])))
            sl = np.polyfit(X[:, 6], X[:, 4], 1)
            S["dy_yol_egimi"] = float(sl[0])
            S["lidar_yaw_kestirim_derece"] = float(np.degrees(np.arcsin(np.clip(-sl[0], -1, 1))))
            S["icp_gercek_eksi_jiro_derece"] = bootstrap(X[:, 7] - X[:, 8], g)
            S["icp_gercek_eksi_jiro_sd"] = float(np.std(X[:, 7] - X[:, 8]))
        sonuc["aktarimlar"][ad] = S
        print(f"  [{ad}] uzun vade {u_ort:+.2f} °/100 m | pencere (n−9 → n, ~{S['pencere_yol_m']:.2f} m): aktarım − jiroskop "
              f"{S['pencere_fark_derece'][0]:+.4f}° [{S['pencere_fark_derece'][1]:+.4f}, {S['pencere_fark_derece'][2]:+.4f}] "
              f"(sd {S['pencere_fark_sd']:.3f}, n {S['pencere_n']})")
        if len(X):
            print(f"      ICP ({S['icp_n']} çift): δψ {S['icp_dpsi_derece'][0]:+.4f}° [{S['icp_dpsi_derece'][1]:+.4f}, "
                  f"{S['icp_dpsi_derece'][2]:+.4f}], δy {100 * S['icp_dy_m'][0]:+.2f} cm [{100 * S['icp_dy_m'][1]:+.2f}, "
                  f"{100 * S['icp_dy_m'][2]:+.2f}], δx {100 * S['icp_dx_m'][0]:+.2f} cm; görüntüde Δu "
                  f"{S['goruntu_du_px'][0]:+.3f} px [{S['goruntu_du_px'][1]:+.3f}, {S['goruntu_du_px'][2]:+.3f}]")
            print(f"      görüntünün sol / sağ yarısı: Δu {S['du_sol_px'][0]:+.3f} [{S['du_sol_px'][1]:+.3f}, {S['du_sol_px'][2]:+.3f}] / "
                  f"{S['du_sag_px'][0]:+.3f} [{S['du_sag_px'][1]:+.3f}, {S['du_sag_px'][2]:+.3f}] px; eski taramanın derinlik hatası "
                  f"(aktarılmış − hizalanmış) {100 * S['dz_sol_m'][0]:+.2f} [{100 * S['dz_sol_m'][1]:+.2f}, {100 * S['dz_sol_m'][2]:+.2f}] / "
                  f"{100 * S['dz_sag_m'][0]:+.2f} [{100 * S['dz_sag_m'][1]:+.2f}, {100 * S['dz_sag_m'][2]:+.2f}] cm")
            print(f"      ICP roll {S['icp_roll_derece'][0]:+.3f}° [{S['icp_roll_derece'][1]:+.3f}, {S['icp_roll_derece'][2]:+.3f}] "
                  f"(mutlak ort. {S['icp_roll_mutlak']:.3f}), pitch {S['icp_pitch_derece'][0]:+.3f}° [{S['icp_pitch_derece'][1]:+.3f}, "
                  f"{S['icp_pitch_derece'][2]:+.3f}] (mutlak ort. {S['icp_pitch_mutlak']:.3f})")
            print(f"      δy–yol eğimi {S['dy_yol_egimi']:+.4f} (LiDAR yaw kestirimi {S['lidar_yaw_kestirim_derece']:+.2f}°); "
                  f"ICP'nin gerçek dönmesi − jiroskop {S['icp_gercek_eksi_jiro_derece'][0]:+.4f}° "
                  f"(sd {S['icp_gercek_eksi_jiro_sd']:.3f})")
    if a.json:
        json.dump(sonuc, open(a.json, "w"), indent=1, ensure_ascii=False)


def main():
    p = argparse.ArgumentParser()
    alt = p.add_subparsers(dest="komut", required=True)
    c = alt.add_parser("cikar")
    c.add_argument("--bag", required=True)
    c.add_argument("--cikti", required=True)
    n = alt.add_parser("analiz")
    n.add_argument("npz")
    n.add_argument("--ekf", nargs="*")
    n.add_argument("--json")
    a = p.parse_args()
    cikar(a) if a.komut == "cikar" else analiz(a)


if __name__ == "__main__":
    main()

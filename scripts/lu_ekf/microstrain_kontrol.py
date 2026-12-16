#!/usr/bin/env python3
"""Microstrain GX5 IMU'sunu (/microstrain/imu/data, çerçevesi microstrain_link) LU aktarımı için denetler ve sapmasını çıkarır.

IMU ham ROS 1 base_*.bag'lerinde; dönüştürülmüş ana bag'de yok. scripts/lu_ekf/microstrain_cevir.sh onu ayrı bir mcap'e
(/citrus/<dizi>_microstrain) çevirir.
- base_link -> microstrain_link: resmi kalibrasyon zinciri 05 (base_link -> velodyne, CAD) · 03 (velodyne -> FLIR cam0,
  LiDAR–kamera) · 02 (cam0 -> IMU, Kalibr T_cam_imu). citrusfarm_tf.launch.py'deki flir_blackfly -> microstrain_link
  bununla karşılaştırılır (EKF dönüşümü TF'ten alır).
- Kalibr'in zaman kayması (t_imu = t_cam + 5.7 ms) IMU'yu FLIR kamerasına bağlar; FLIR hatta yok. Hattaki saatlere
  (tekerlek, LiDAR, ZED) göre kayma burada çapraz korelasyonla ölçülür: IMU ω_z ile tekerlek ω_z ve ZED jiroskobu ω_z.
- Denetimler: (a) dururken (tekerlek |v| < 0.02 m/s, |ω| < 0.02 rad/s, en az 1 s) özgül kuvvet base_link'te +z'ye yakın
  olmalı; (b) GPS-RTK'nın U dönüşlerinde (|açı| >= 90°, bolum_degerlendir.py bölümleri) base_link ω_z'nin işareti GPS'in
  yön değişimiyle aynı, bütün 2 s parçalarda korelasyon ve eğim, U dönüşlerinde jiroskop açısı / GPS açısı.
- Sapma: duran aralıklardaki ortalama açısal hız (IMU çerçevesi ve base_link), aralık başına dağılımla; örnek başına
  gürültü (sd) kovaryans için.
Çıktı: --cikti JSON (dönme, sapma, gürültü, kayma, denetim sonuçları).
Container'da: python3 -I /app/scripts/lu_ekf/microstrain_kontrol.py --bag /citrus/01_13B_Jackal \
                --imu_bag /citrus/01_13B_Jackal_microstrain --cikti /app/results/microstrain/01.json
"""
import argparse
import ast
import json
import os
import sys

if sys.flags.isolated:
    sys.path[:0] = [p for p in os.environ.get("PYTHONPATH", "").split(":") if p]
BURASI = os.path.dirname(os.path.abspath(__file__))
KOK = os.path.dirname(os.path.dirname(BURASI))
sys.path.insert(0, os.path.join(KOK, "scripts"))

import numpy as np  # noqa: E402
import yaml  # noqa: E402

import bolum_degerlendir as bd  # noqa: E402
from imu_kontrol import duragan_araliklar, quat_rot  # noqa: E402

MS, ZED, ODOM, GPS = "/microstrain/imu/data", "/zed2i/zed_node/imu/data", "/jackal_velocity_controller/odom", "/gps/fix/odometry"
KALIB = os.path.join(KOK, "results/citrusfarm_kalibrasyon")
LAUNCH = os.path.join(KOK, "ros_ws/src/sensor_system/launch/citrusfarm_tf.launch.py")


def T(x, y, z, qx, qy, qz, qw):
    M = np.eye(4)
    M[:3, :3] = quat_rot(qx, qy, qz, qw)
    M[:3, 3] = (x, y, z)
    return M


def satir_xyzq(yol):
    for s in open(yol):
        if s.strip().startswith("x, y, z, qx"):
            return [float(v) for v in s.split("=")[1].split(",")]
    raise RuntimeError(f"{yol}: 'x, y, z, qx, qy, qz, qw =' satırı yok")


def resmi_zincir():
    T_b_l = T(*satir_xyzq(os.path.join(KALIB, "05-baselink-lidar-result.txt")))
    T_l_c = T(*satir_xyzq(os.path.join(KALIB, "03-lidar-cam-result.txt")))
    k = yaml.safe_load(open(os.path.join(KALIB, "02-imu-cam-result.yaml")))["cam0"]
    return T_b_l @ T_l_c @ np.array(k["T_cam_imu"]), float(k["timeshift_cam_imu"])


def launch_zinciri(cocuk="microstrain_link"):
    agac = ast.parse(open(LAUNCH).read())
    TR = [ast.literal_eval(d.value) for d in agac.body
          if isinstance(d, ast.Assign) and getattr(d.targets[0], "id", "") == "TRANSFORMS"][0]
    eb = {c: (p, T(*v)) for p, c, *v in TR}
    M = np.eye(4)
    while cocuk != "base_link":
        p, Tp = eb[cocuk]
        M = Tp @ M
        cocuk = p
    return M


def aci(R):
    return float(np.degrees(np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1))))


def oku(bag, konular):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id="mcap"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    r.set_filter(rosbag2_py.StorageFilter(topics=list(konular)))
    out = {k: [] for k in konular}
    cer = {k: set() for k in konular}

    def st(h):
        return h.stamp.sec + h.stamp.nanosec * 1e-9
    while r.has_next():
        t, d, tb = r.read_next()
        if t in (MS, ZED):
            m = deserialize_message(d, Imu)
            w, a = m.angular_velocity, m.linear_acceleration
            out[t].append((st(m.header), tb * 1e-9, w.x, w.y, w.z, a.x, a.y, a.z))
        elif t == ODOM:
            m = deserialize_message(d, Odometry)
            out[t].append((st(m.header), tb * 1e-9, m.twist.twist.linear.x, m.twist.twist.angular.z))
        else:
            m = deserialize_message(d, Odometry)
            p = m.pose.pose.position
            out[t].append((st(m.header), tb * 1e-9, p.x, p.y, p.z))
        cer[t].add(m.header.frame_id)
    return {k: (lambda a: a[np.argsort(a[:, 0], kind="stable")])(np.array(v)) for k, v in out.items()}, cer


def kayma(t_a, y_a, t_b, y_b, f=50.0, en=0.3):
    """y_a'yı (t_a) y_b'ye (t_b) en iyi oturtan gecikme: y_a(t + g) ≈ y_b(t). Dönüş: (g s, korelasyon)."""
    tt = np.arange(max(t_a[0], t_b[0]) + 1, min(t_a[-1], t_b[-1]) - 1, 1 / f)
    b = np.interp(tt, t_b, y_b)
    gl = np.arange(-en, en + 1e-9, 1 / f / 4)
    c = [np.corrcoef(np.interp(tt + g, t_a, y_a), b)[0, 1] for g in gl]
    i = int(np.argmax(c))
    return float(gl[i]), float(c[i])


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("--bag", required=True)
    p.add_argument("--imu_bag", required=True)
    p.add_argument("--cikti", required=True)
    a = p.parse_args()
    S = {}

    Tr, kalibr_kayma = resmi_zincir()
    Tl = launch_zinciri()
    S["T_base_imu_resmi"] = Tr.tolist()
    S["launch_farki"] = dict(donme_derece=aci(Tr[:3, :3].T @ Tl[:3, :3]), oteleme_m=float(np.linalg.norm(Tr[:3, 3] - Tl[:3, 3])))
    S["kalibr_timeshift_cam_imu_s"] = kalibr_kayma
    R = Tr[:3, :3]
    print(f"base_link -> microstrain_link (05·03·02):\n{np.round(Tr, 4)}\nlaunch TF'ten farkı: dönme "
          f"{S['launch_farki']['donme_derece']:.4f}°, öteleme {1000 * S['launch_farki']['oteleme_m']:.3f} mm; "
          f"Kalibr timeshift_cam_imu {1000 * kalibr_kayma:.2f} ms (FLIR'e göre)")

    D, cer = oku(a.imu_bag, [MS])
    ms = D[MS]
    D2, cer2 = oku(a.bag, [ZED, ODOM, GPS])
    zed, odo, gps = D2[ZED], D2[ODOM], D2[GPS]
    S["cerceve"] = sorted(cer[MS])
    dt = np.diff(ms[:, 0])
    S["imu"] = dict(n=len(ms), hz=float(1 / np.median(dt)), en_buyuk_bosluk_s=float(dt.max()),
                    bag_eksi_damga_ms=float(1000 * np.median(ms[:, 1] - ms[:, 0])),
                    tekerlek_bag_eksi_damga_ms=float(1000 * np.median(odo[:, 1] - odo[:, 0])),
                    zed_bag_eksi_damga_ms=float(1000 * np.median(zed[:, 1] - zed[:, 0])),
                    gps_bag_eksi_damga_ms=float(1000 * np.median(gps[:, 1] - gps[:, 0])))
    print(f"IMU: {len(ms)} ileti, {S['imu']['hz']:.1f} Hz, çerçeve {S['cerceve']}, en büyük boşluk {dt.max() * 1000:.1f} ms; "
          f"bag zamanı − başlık damgası (medyan): IMU {S['imu']['bag_eksi_damga_ms']:.1f} ms, tekerlek "
          f"{S['imu']['tekerlek_bag_eksi_damga_ms']:.1f}, ZED IMU {S['imu']['zed_bag_eksi_damga_ms']:.1f}, GPS "
          f"{S['imu']['gps_bag_eksi_damga_ms']:.1f}")

    # (a) dururken özgül kuvvet ve jiroskop sapması
    ar = duragan_araliklar(odo[:, [0, 2, 3]])
    sec = np.zeros(len(ms), bool)
    ara = []
    for t0, t1 in ar:
        m = (ms[:, 0] >= t0) & (ms[:, 0] <= t1)
        sec |= m
        if m.sum() > 50:
            ara.append((t0 - ms[0, 0], t1 - t0, *(ms[m, 2:5].mean(axis=0) @ R.T)))
    f_imu = ms[sec, 5:8].mean(axis=0)
    f_b = R @ f_imu
    b_imu = ms[sec, 2:5].mean(axis=0)
    sd_imu = np.sqrt(np.mean([ms[(ms[:, 0] >= t0) & (ms[:, 0] <= t1), 2:5].var(axis=0) for t0, t1 in ar
                              if ((ms[:, 0] >= t0) & (ms[:, 0] <= t1)).sum() > 50], axis=0))
    ara = np.array(ara)
    S["duragan"] = dict(aralik=len(ar), toplam_s=float(sum(t1 - t0 for t0, t1 in ar)), ornek=int(sec.sum()),
                        ozgul_kuvvet_base=f_b.tolist(), z_ile_aci_derece=float(np.degrees(np.arccos(f_b[2] / np.linalg.norm(f_b)))),
                        sapma_imu_rad_s=b_imu.tolist(), sapma_base_derece_s=np.degrees(R @ b_imu).tolist(),
                        gurultu_sd_imu_rad_s=sd_imu.tolist(),
                        aralik_sapma_base_derece_s=[[float(x) for x in r] for r in np.c_[ara[:, :2], np.degrees(ara[:, 2:])]])
    print(f"\n(a) duran aralık {len(ar)}, toplam {S['duragan']['toplam_s']:.1f} s, örnek {int(sec.sum())}")
    print(f"    özgül kuvvet base_link'te {np.round(f_b, 3)} m/s² (|f| {np.linalg.norm(f_b):.3f}); +z ile açı "
          f"{S['duragan']['z_ile_aci_derece']:.2f}°")
    print(f"    jiroskop sapması base_link'te {np.round(np.degrees(R @ b_imu), 4)} °/s; örnek başına gürültü sd (IMU) "
          f"{np.round(np.degrees(sd_imu), 4)} °/s")
    for r in ara:
        print(f"      aralık t={r[0]:7.1f} s, {r[1]:5.1f} s: sapma {np.round(np.degrees(r[2:]), 4)} °/s")

    w_b = (ms[:, 2:5] - b_imu) @ R.T                 # sapması çıkmış, base_link
    # zaman kayması: IMU ω_z ile tekerlek ω_z ve ZED jiroskobu (base_link z; ZED IMU'su gövde kuralında, z yukarı)
    g_t, c_t = kayma(ms[:, 0], w_b[:, 2], odo[:, 0], odo[:, 3])
    g_z, c_z = kayma(ms[:, 0], w_b[:, 2], zed[:, 0], zed[:, 4])
    S["kayma"] = dict(tekerlek_s=g_t, tekerlek_kor=c_t, zed_s=g_z, zed_kor=c_z)
    print(f"\nzaman kayması (IMU damgası + g ≈ öteki): tekerlek ω_z'ye g = {1000 * g_t:+.1f} ms (korelasyon {c_t:.3f}); "
          f"ZED jiroskobuna g = {1000 * g_z:+.1f} ms (korelasyon {c_z:.3f})")

    # (b) GPS U dönüşleri ve parçalar
    ns = argparse.Namespace(esik=5.0, parca=2.0, pay=1)
    B = bd.gps_bolumle(gps[:, 0], gps[:, 2:5], ns)
    tk, don, dpsi = B["tk"], B["don"], B["dpsi"]
    u = [(b0, b1, float(np.degrees(dpsi[b0:b1].sum()))) for b0, b1 in bd.kosular(don) if don[b0]]
    u = [x for x in u if abs(x[2]) >= 90.0]
    t_orta = (tk[:-1] + tk[1:]) / 2
    gps_hiz = dpsi[1:] / np.diff(t_orta)
    isaret, oran, pay_z = 0, [], []
    for b0, b1, gg in u:
        m = (ms[:, 0] >= tk[b0]) & (ms[:, 0] < tk[b1])
        w = w_b[m].mean(axis=0)
        pay_z.append(abs(w[2]) / np.linalg.norm(w))
        isaret += int(np.sign(w[2]) == np.sign(gg))
        wz, tz = w_b[m, 2], ms[m, 0]
        oran.append(np.degrees(np.sum((wz[1:] + wz[:-1]) / 2 * np.diff(tz))) / gg)
    ip = np.array([w_b[(ms[:, 0] >= t_orta[k]) & (ms[:, 0] < t_orta[k + 1]), 2].mean()
                   if ((ms[:, 0] >= t_orta[k]) & (ms[:, 0] < t_orta[k + 1])).any() else np.nan for k in range(len(gps_hiz))])
    ok = np.isfinite(ip)
    ud = np.array([abs(x[2]) >= 90 for x in u])
    S["gps"] = dict(u_donusu=len(u), isaret_ayni=isaret, z_payi_medyan=float(np.median(pay_z)),
                    aci_orani_medyan=float(np.median(oran)), aci_orani_aralik=[float(np.min(oran)), float(np.max(oran))],
                    parca=int(ok.sum()), korelasyon=float(np.corrcoef(ip[ok], gps_hiz[ok])[0, 1]),
                    egim=float(np.polyfit(gps_hiz[ok], ip[ok], 1)[0]))
    print(f"\n(b) GPS U dönüşü {len(u)}: ω_z işareti GPS'le aynı {isaret}/{len(u)}; |ω_z|/|ω| medyan {np.median(pay_z):.3f}; "
          f"jiroskop açısı / GPS açısı medyan {np.median(oran):.3f} ({np.min(oran):.3f}–{np.max(oran):.3f})")
    print(f"    bütün 2 s parçalar ({ok.sum()}): base_link ω_z ile GPS yön hızı korelasyon {S['gps']['korelasyon']:+.3f}, "
          f"eğim {S['gps']['egim']:+.3f}")
    del ud
    os.makedirs(os.path.dirname(a.cikti), exist_ok=True)
    json.dump(S, open(a.cikti, "w"), indent=1)
    print(f"\n-> {a.cikti}")


if __name__ == "__main__":
    main()

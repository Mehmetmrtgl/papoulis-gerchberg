#!/usr/bin/env python3
"""KITTI kanal deneyi (LVI-SAM / FAST-LIVO2) için ROS1 bag'leri. Tek seferlik container'da çalışır (pg_ros2 imajı: numpy,
cv2, /opt/arac'taki rosbags 0.11.2; bkz. kbag_hepsi.sh):
  kbag.py <05|07|09>  ->  results/lvio/kitti_kanal/bag/<D>/{imu.bag, kamera.bag, lidar_64.bag, lidar_48.bag, lidar_32.bag,
                          lidar_24.bag, lidar_16.bag, kayit.json}
  kbag.py <D> --maske 24b,24c  ->  yalnız kaydırılmış 24 kanal maskelerinin LiDAR bag'leri (EK_MASKE), kayit.json'a eklenir
Veri (k_ortak, ana depo, salt okunur içe aktarma):
  - LiDAR: sync sürüşünün ham, hareket düzeltmesiz taramaları. Halka no k_ortak.halkalar (tarama sırası + kaçıklıkla
    düzeltilmiş yükselme denetimi; 0 = en üst). Nokta zamanı k_ortak.nokta_zamani (saat yönü, arkada başlar,
    timestamps_start / _end). Başlık damgası = tarama başı; time = nokta zamanı − başlık (s, ≥ 0); noktalar zamana göre
    sıralı (LVI-SAM taramanın sonunu son noktanın zamanından alıyor). Bag zamanı = tarama sonu.
    Maske başına bag (MASKE, gerçek 64 halkadan, saklı halka yok); seçilen halkalar alttan 0..N−1 diye yeniden
    numaralanıyor (Velodyne kuralı: 0 = en alt).
  - IMU: extract sürümünün 100 Hz OXTS'si. Açısal hız (wx, wy, wz) ve ivme (ax, ay, az): gövde çerçevesi (x ileri,
    y sol, z yukarı; dataformat.txt). af/al/au ve wf/wl/wu yere paralel eksenlerde, kullanılmıyor. GPS destekli OXTS yönelimi yalnız ilk örnekte kullanılıyor: yayınlanan yönelim = ilk örneğin
    roll/pitch/yaw'ı, sonra yalnız jiroskopun integrali (ivme ya da GPS düzeltmesi yok). Damga düzeltmeleri: (1) extract'ta
    birkaç yerde bir örnek bloğu 60 ms geç damgalı (+70 ms, sonra −50 ms adım; veri sürekli): blok 60 ms geri alınıyor;
    (2) 05'te t ≈ 156 s'de 1.62 s gerçek boşluk: 10 ms aralıkla doğrusal ara değer (sync verisi bu karelerde aynı şekilde
    doğrusal ara değerli).
  - Kamera: image_02 (sol renkli, düzeltilmiş), bgr8, damga image_02/timestamps.txt; camera_info P_rect_02'den (D = 0).
Zaman: k_ortak gün içi saniye + 2011-09-30 00:00 UTC (BAZ)."""
import json
import os
import sys
import time

import cv2
import numpy as np

sys.path.append("/opt/arac/lib/python3.10/site-packages")
KOK = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(KOK, "lvio", "onhesap"))
sys.path.insert(0, os.path.join(KOK, "lvio", "kos"))
sys.path.insert(0, "/home/mehmet/papoulis-gerchberg/scripts/kitti")
import k_ortak as ko  # noqa: E402
import ortak as o  # noqa: E402
from yapilandir import quat  # noqa: E402

BAZ = 1317340800.0                         # 2011-09-30 00:00:00 UTC
MASKE = {
    64: lambda r: np.ones_like(r, bool),
    48: lambda r: r % 4 != 3,
    32: lambda r: r % 2 == 0,
    24: lambda r: np.isin(r % 8, [0, 3, 5]),
    16: lambda r: r % 4 == 0,
}
# Kaydırılmış 24 kanal maskeleri (yalnız --maske ile; varsayılan çalıştırma bunları yazmaz)
EK_MASKE = {
    "24b": lambda r: np.isin(r % 8, [1, 4, 6]),
    "24c": lambda r: np.isin(r % 8, [2, 5, 7]),
}


def ext_oku(dz):
    s = ko.ESLEME[dz][0]
    E = f"{ko.HAM}/{s[:10]}/{s}_extract/oxts"
    t = ko.damga_oku(f"{E}/timestamps.txt")
    X = np.array([np.loadtxt(f"{E}/data/{i:010d}.txt") for i in range(len(t))])
    return t, X


def imu_damga_duzelt(t, X):
    t = t.copy()
    dt = np.diff(t)
    med = float(np.median(dt))
    blok = []
    for i in np.flatnonzero((dt > 3 * med) & (dt < 0.5)):
        j = next((j for j in range(i + 1, min(i + 10, len(dt))) if dt[j] < 0), None)
        if j is not None:
            kay = dt[i] - med
            t[i + 1:j + 1] -= kay
            blok.append(dict(i=int(i + 1), j=int(j), kayma_ms=round(1e3 * kay, 1)))
    dt = np.diff(t)
    bosluk = []
    parca_t, parca_X = [t[:1]], [X[:1]]
    for i in range(len(dt)):
        if dt[i] > 0.5:
            n = int(round(dt[i] / med))
            a = np.linspace(0, 1, n + 1)[1:-1]
            parca_t.append(t[i] + a * dt[i])
            parca_X.append(X[i] + a[:, None] * (X[i + 1] - X[i]))
            bosluk.append(dict(i=int(i), sure_s=round(float(dt[i]), 3), eklenen=int(n - 1)))
        parca_t.append(t[i + 1:i + 2])
        parca_X.append(X[i + 1:i + 2])
    t, X = np.concatenate(parca_t), np.concatenate(parca_X)
    assert np.all(np.diff(t) > 0), "IMU damgası hâlâ artan değil"
    return t, X, blok, bosluk


def rpy_R(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def exp_so3(w):
    a = np.linalg.norm(w)
    K = np.array([[0, -w[2], w[1]], [w[2], 0, -w[0]], [-w[1], w[0], 0]])
    if a < 1e-12:
        return np.eye(3) + K
    return np.eye(3) + np.sin(a) / a * K + (1 - np.cos(a)) / a ** 2 * K @ K


def jiro_yonelim(t, X):
    """İlk örneğin OXTS yönelimi, sonra jiroskop integrali (orta nokta oranı)."""
    R = rpy_R(*X[0, 3:6])
    out = [R]
    for k in range(1, len(t)):
        w = 0.5 * (X[k - 1, 17:20] + X[k, 17:20])        # wx wy wz, gövde (dataformat: 17-19 wx wy wz; 20-22 wf wl wu yere paralel)
        R = R @ exp_so3(w * (t[k] - t[k - 1]))
        out.append(R)
    return np.array(out)


def lidar_yaz(d, cik, maskeler, t0, sure=None):
    """Maske başına bir LiDAR bag'i (lidar_<ad>.bag). Dönüş: ad -> {nokta_medyan, halka}."""
    bags = {}
    for N in maskeler:
        yol = f"{cik}/lidar_{N}.bag"
        if os.path.exists(yol):
            os.remove(yol)
        bags[N] = o.Bag1(yol)
    say = {N: [] for N in maskeler}
    for i in range(d.n):
        p4 = np.fromfile(f"{d.kok}/velodyne_points/data/{d.bas + i:010d}.bin", np.float32).reshape(-1, 4)
        p = p4[:, :3].astype(np.float64)
        r = ko.halkalar(p)
        assert r is not None, f"halka denetimi: kare {i}"
        tn = ko.nokta_zamani(p, d.t_bas[i], d.t_son[i]) - d.t_bas[i]
        sira = np.argsort(tn, kind="stable")
        p4, r, tn = p4[sira], r[sira], tn[sira]
        if sure is not None:
            sure.append(d.t_son[i] - d.t_bas[i])
        s = d.t_bas[i] + BAZ
        for N, f in maskeler.items():
            secilen = np.flatnonzero(f(np.arange(64)))          # 0 = en üst
            m = np.isin(r, secilen)
            yeni = {int(h): int(len(secilen) - 1 - k) for k, h in enumerate(secilen)}   # alttan 0..N−1
            rr = np.vectorize(yeni.get, otypes=[np.uint16])(r[m]) if m.any() else np.zeros(0, np.uint16)
            msg = o.bulut_msg(s, "velodyne", p4[m, :3], p4[m, 3], rr, tn[m], i)
            bags[N].yaz("/points_raw", msg, int(round((d.t_son[i] + BAZ) * 1e9)))
            say[N].append(int(m.sum()))
        if i % 500 == 0:
            print(f"  lidar {i}/{d.n} {time.time() - t0:.0f} s", flush=True)
    for b in bags.values():
        b.kapat()
    return {str(N): dict(nokta_medyan=int(np.median(v)), halka=int(maskeler[N](np.arange(64)).sum())) for N, v in say.items()}


def main():
    dz = sys.argv[1]
    cik = f"{KOK}/results/lvio/kitti_kanal/bag/{dz}"
    os.makedirs(cik, exist_ok=True)
    d = ko.Dizi(dz)
    kayit = dict(dizi=dz, surus=d.surus, kare=d.n, baz=BAZ)
    t0 = time.time()
    if "--maske" in sys.argv:
        # yalnız istenen ek maskelerin LiDAR bag'leri (IMU, kamera ve var olan maskeler değişmez); kayit.json'a eklenir
        adlar = sys.argv[sys.argv.index("--maske") + 1].split(",")
        k_eski = json.load(open(f"{cik}/kayit.json"))
        k_eski["lidar"].update(lidar_yaz(d, cik, {a: EK_MASKE[a] for a in adlar}, t0))
        for a in adlar:                  # kkos.sh'in okuduğu klasör: k<ad>/{imu,kamera,temel}.bag (k24 ile aynı düzen)
            os.makedirs(f"{cik}/k{a}", exist_ok=True)
            for ad, hedef in (("imu.bag", "../imu.bag"), ("kamera.bag", "../kamera.bag"), ("temel.bag", f"../lidar_{a}.bag")):
                if not os.path.lexists(f"{cik}/k{a}/{ad}"):
                    os.symlink(hedef, f"{cik}/k{a}/{ad}")
        json.dump(k_eski, open(f"{cik}/kayit.json", "w"), indent=1, ensure_ascii=False)
        print(f"bitti {time.time() - t0:.0f} s: {json.dumps({a: k_eski['lidar'][a] for a in adlar})}", flush=True)
        return

    # --- IMU
    te, X = ext_oku(dz)
    te, X, blok, bosluk = imu_damga_duzelt(te, X)
    sec = (te >= d.t_bas[0] - 1.0) & (te <= d.t_son[-1] + 1.0)
    te, X = te[sec], X[sec]
    Rw = jiro_yonelim(te, X)
    # karşılaştırma için: jiroskop yönelimi ile OXTS (GPS destekli) yönelimi arasındaki açı, son örnekte
    Rlast = rpy_R(*X[-1, 3:6])
    kayit["imu"] = dict(ornek=int(len(te)), damga_blok_duzeltme=blok, bosluk_ara_deger=bosluk,
                        jiro_yonelim_oxts_fark_son_der=float(np.degrees(np.arccos(np.clip((np.trace(Rlast.T @ Rw[-1]) - 1) / 2, -1, 1)))))
    yol = f"{cik}/imu.bag"
    if os.path.exists(yol):
        os.remove(yol)
    b = o.Bag1(yol)
    Q = o.T["geometry_msgs/msg/Quaternion"]
    V = o.T["geometry_msgs/msg/Vector3"]
    for k in range(len(te)):
        q = quat(Rw[k])
        s = te[k] + BAZ
        m = o.T["sensor_msgs/msg/Imu"](
            header=o.baslik(s, "imu_link", k), orientation=Q(x=q[0], y=q[1], z=q[2], w=q[3]),
            orientation_covariance=np.zeros(9), angular_velocity=V(x=X[k, 17], y=X[k, 18], z=X[k, 19]),
            angular_velocity_covariance=np.zeros(9), linear_acceleration=V(x=X[k, 11], y=X[k, 12], z=X[k, 13]),
            linear_acceleration_covariance=np.zeros(9))
        b.yaz("/imu_raw", m, int(round(s * 1e9)))
    b.kapat()
    print(f"imu bitti {time.time() - t0:.0f} s: {kayit['imu']}", flush=True)
    if "--yalniz-imu" in sys.argv:
        k_eski = json.load(open(f"{cik}/kayit.json")) if os.path.exists(f"{cik}/kayit.json") else {}
        k_eski["imu"] = kayit["imu"]
        json.dump(k_eski, open(f"{cik}/kayit.json", "w"), indent=1, ensure_ascii=False)
        return

    # --- kamera
    yol = f"{cik}/kamera.bag"
    if os.path.exists(yol):
        os.remove(yol)
    b = o.Bag1(yol)
    kal = d.kal
    P2 = kal["P2"]
    for i in range(d.n):
        im = cv2.imread(d.goruntu_yolu(i, "02"), cv2.IMREAD_COLOR)
        s = d.t_kam[i] + BAZ
        b.yaz("/camera/image_raw", o.goruntu_msg(s, "camera", im, "bgr8", i), int(round(s * 1e9)))
        ci = o.T["sensor_msgs/msg/CameraInfo"](
            header=o.baslik(s, "camera", i), height=im.shape[0], width=im.shape[1], distortion_model="plumb_bob",
            D=np.zeros(5), K=P2[:, :3].ravel(), R=np.eye(3).ravel(), P=P2.ravel(), binning_x=0, binning_y=0,
            roi=o.T["sensor_msgs/msg/RegionOfInterest"](x_offset=0, y_offset=0, height=0, width=0, do_rectify=False))
        b.yaz("/camera/camera_info", ci, int(round(s * 1e9)))
        if i == 0:
            kayit["goruntu"] = [int(im.shape[1]), int(im.shape[0])]
    b.kapat()
    print(f"kamera bitti {time.time() - t0:.0f} s", flush=True)

    # --- LiDAR, maske başına
    sure = []
    kayit["lidar"] = lidar_yaz(d, cik, MASKE, t0, sure)
    kayit["tarama_suresi_ms_medyan"] = float(1e3 * np.median(sure))
    kayit["sure_s"] = round(time.time() - t0, 1)
    json.dump(kayit, open(f"{cik}/kayit.json", "w"), indent=1, ensure_ascii=False)
    print(f"bitti {kayit['sure_s']} s: {json.dumps(kayit['lidar'])}", flush=True)


if __name__ == "__main__":
    main()

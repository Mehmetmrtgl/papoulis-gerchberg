#!/usr/bin/env python3
"""KITTI kanal deneyi, adım 3–5: derinlik kolları, saklı halkalara karşı derinlik değerlendirmesi ve odometri bag'i.
Container'da, GPU ile (HARNESS_GPU=1): PG ve görünürlük denetimi sfitc/pg.py'nin kendi fonksiyonları
(scripts/pg_harness/pg_harness.py üstünden, scripts/tartanground/tg_pg.py gibi). Parametreler paper/methods_params.md.

Her kare i (kamera zamanı = velodyne tetik zamanı, timestamps.txt; görüntüler image_02 / image_03, düzeltilmiş renkli):
- Halkalar k_ortak.halkalar (tarama sırası, yükselmeyle sıralı; 0 = en üst). Saklı halkalar r % 8 == 7 hiçbir girdiye girmez;
  girdi kümeleri 16 (r % 4 == 0), 32 (r % 2 == 0), 64 (saklanmayan 56 halka).
- Nokta zamanı azimuttan (k_ortak.nokta_zamani), her nokta kendi zamanındaki pozla dünyaya (1 ms kutular), sonra kamera
  zamanındaki velo çerçevesine (deskew). Pozlar: EKF (k_ekf_kos.sh; OXTS ileri hız + açısal hızlar, final yöntemin EKF'si),
  ayrıca yalnız derinlik başvurusu için GT pozları ("_gt" kolları).
- Birikim: son n tarama (kare 0'dan başta eldekiler). n > 1 ise görünürlük denetimi: pg.visible_mask, tau 0.2, başvuru
  en yeni taramanın aynı halka kümesi (deskew'li, aynı çerçevede), açı adımı HDL-64E'nin halka içi azimut adımı 0.1793°
  (k_halka.py) -> 2008 bölme (VLP-16'da 0.2°, 1800).
- Düğümdeki gibi x > 0 ve |azimut| < 51° (zed_h_angle 102°) olan noktalar, z-tamponuyla (en yakın) cam2'ye düşürülür.
- Stereo: SGBM (tg_pg.py'nin TartanGround ayarı: MODE_SGBM_3WAY, numDisparities 128, blockSize 5, P1 200, P2 800,
  disp12MaxDiff 1, uniquenessRatio 10, speckleWindowSize 100, speckleRange 2; gri görüntü); Z = fx · B / d.
  KITTI'de fx·B ≈ 379 px·m: 128 fark ≥ 3.0 m derinliği kapsar (en yakın zemin görüntünün altında ~6 m). Başka değişiklik yok.
- PG: pg_harness.pg_calistir(S, zed_preproc(S), LiDAR, "B", "lidar", maskeli, zed_agirlik 0.25, iterasyon 5): extrinsic,
  nearest, auto_crop, final_force, keep_lidar, lpf_pad 32, gaussian 0.16, diff_max 50, zed_max 20. Stereo ZED'in yerini alır.
- Kollar: stereo; seyrek_R_n (yalnız LiDAR pikselleri) ve pg_R_n; R ∈ {16, 32, 64}, n ∈ {1, 2, 5, 10} (--kollar).
- Doğruluk kaynağı (CitrusFarm saklı halka testiyle aynı kural): bu taramanın saklı halkaları, GT pozlarıyla kamera zamanına
  deskew, cam2'ye düşürülmüş; örtülü olanlar çıkar (örtülü: son 10 taramanın bütün halkalarının z-tamponunda 3 px içinde
  %10'dan yakın bir nokta); aynı piksele düşenlerden en yakını.
- Ölçüler (kol başına, kaynak pikselinde): kapsam, |e|/g'nin ortancası (log ızgara histogramı), ortalama |e|, işaretli
  sapma; kümeler: tum, uzak (kolun kendi girdi LiDAR'ına > 2 px; stereo her girdi kümesininkinde), orb (kolun maskesiyle
  ORB 2000 noktasına ≤ 2 px kaynaklar); en yakın girdi LiDAR pikseline uzaklık kutuları (stereo ve PG, stereo-geçerli ortak
  kaynaklarda). Kare blokları (--blok kare) ayrı saklanır: bootstrap güven aralığı için.
- --bag: odometri kollarının derinliği (32FC1, geçersiz NaN), image_02 (bgr8) ve camera_info tek bag'de (mcap), damga tetik
  zamanı (gün içi saniye).
- --bag_kollar: bag'e yazılan kollar (virgüllü; varsayılan BAG_KOLLARI). Örn. GT pozlu birikim başvurusu için pg_16_10_gt.
- --dok <npz>: işlenen her karenin RGB'si, kaynak pikselleri ve derinliği, kol derinlikleri ve girdi LiDAR'ları (float16),
  nitel paneller için (scripts/paper_figures/fig_kitti.py). Varsayılan kapalı.
Kullanım: k_derinlik.py <dizi> <çıktı.npz> [--bag <yol>] [--kare_sayisi N] [--adim 1] [--blok 20] [--dok <npz>]
"""
import argparse
import array
import json
import os
import sys
import time

if sys.flags.isolated:
    sys.path[:0] = [p for p in os.environ.get("PYTHONPATH", "").split(":") if p]
_B = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(_B, "..", "pg_harness"))
sys.path.insert(0, _B)
import pg_harness as h  # noqa: E402  (os.nice(19), cupy)
import k_ortak as ko  # noqa: E402
import numpy as np  # noqa: E402
import cv2  # noqa: E402
from types import SimpleNamespace  # noqa: E402

xp, pgm = h.xp, h.pgm
ndi_x = pgm.cupyx.scipy.ndimage
SGBM = cv2.StereoSGBM_create(minDisparity=0, numDisparities=128, blockSize=5, P1=8 * 25, P2=32 * 25, disp12MaxDiff=1,
                             uniquenessRatio=10, speckleWindowSize=100, speckleRange=2, mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY)
PG_AYAR = dict(maskeli=True, zed_agirlik=0.25, iterasyon=5)
VIS_TAU = 0.2
AZ_BINS = 2008                    # 360° / 0.1793° (HDL-64E halka içi azimut adımı, k_halka.py)
H_ACI = 102.0                     # zed_h_angle: düğümün LiDAR açı kapısı ±51°
KENAR = np.logspace(-5, 1, 601)
NV = 5 + len(KENAR) + 1           # n, Σ|e|, Σe, Σ|e|/g, küme büyüklüğü, histogram
UZ_KUTU = [("0", -1, 0), ("0-1", 0, 1), ("1-2", 1, 2), ("2-3", 2, 3), ("3-5", 3, 5), ("5-10", 5, 10), ("10-20", 10, 20),
           (">20", 20, 1e9)]
BAG_KOLLARI = ["stereo", "seyrek_16_1", "seyrek_32_1", "seyrek_64_1", "seyrek_16_10", "pg_16_1", "pg_16_10", "pg_32_1",
               "pg_64_1"]
VARSAYILAN_KOLLAR = ("seyrek_16_1,seyrek_32_1,seyrek_64_1,seyrek_16_2,seyrek_16_5,seyrek_16_10,seyrek_16_10_gt,"
                     "pg_16_1,pg_32_1,pg_64_1,pg_16_2,pg_16_5,pg_16_10,pg_16_10_gt")


def kol_coz(k):
    p = k.split("_")
    return dict(tur=p[0], R=p[1], n=int(p[2]), poz="gt" if len(p) > 3 and p[3] == "gt" else "ekf")


class Toplam:
    """Blok başına anahtar -> NV vektörü."""

    def __init__(self):
        self.t = {}

    def ekle(self, blok, k, d, g, kume_n):
        d, g = np.asarray(d, np.float64), np.asarray(g, np.float64)
        e = d - g
        v = self.t.setdefault(k, {}).setdefault(blok, np.zeros(NV))
        v[0] += len(e)
        v[1] += np.abs(e).sum()
        v[2] += e.sum()
        v[3] += (np.abs(e) / g).sum() if len(e) else 0.0
        v[4] += kume_n
        if len(e):
            v[5:] += np.bincount(np.searchsorted(KENAR, np.abs(e) / g), minlength=len(KENAR) + 1)

    def yaz(self, yol, bilgi, n_blok):
        anahtar = sorted(self.t)
        deger = np.zeros((len(anahtar), n_blok, NV), np.float32)
        for a, k in enumerate(anahtar):
            for b, v in self.t[k].items():
                deger[a, b] = v
        np.savez_compressed(yol, anahtar=np.array(["|".join(k) for k in anahtar]), deger=deger, kenar=KENAR,
                            bilgi=np.array(json.dumps(bilgi)))


def izdusum(pts_x, CI, HW, T):
    return pgm.cart_pts_to_depth_image(pts_x, CI, HW, T_cam_lidar=T, nearest=True)


def kapi(p):
    """Düğümün LiDAR kapısı: x > 0, |azimut| < zed_h_angle / 2."""
    az = np.degrees(np.arctan2(p[:, 1], p[:, 0]))
    return (p[:, 0] > 0) & (np.abs(az) < H_ACI / 2)


def ros_mesajlari():
    from sensor_msgs.msg import Image, CameraInfo
    from builtin_interfaces.msg import Time
    return Image, CameraInfo, Time


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dizi")
    ap.add_argument("cikti")
    ap.add_argument("--bag", default="")
    ap.add_argument("--kollar", default=VARSAYILAN_KOLLAR)
    ap.add_argument("--kare_sayisi", type=int, default=0)
    ap.add_argument("--bas", type=int, default=0)
    ap.add_argument("--adim", type=int, default=1)
    ap.add_argument("--blok", type=int, default=20)
    ap.add_argument("--ekf", default="")
    ap.add_argument("--bag_kollar", default=",".join(BAG_KOLLARI))   # bag'e yazılan kollar (varsayılan: odometri kolları)
    ap.add_argument("--dok", default="")      # nitel paneller: işlenen karelerin görüntüsü, kaynağı ve kol derinlikleri (npz)
    a = ap.parse_args()
    assert h.GPU, "HARNESS_GPU=1 gerekli"
    D = ko.Dizi(a.dizi)
    kal = D.kal
    H, W = kal["H"], kal["W"]
    fx, B = kal["fx"], kal["taban"]
    K = kal["K"]
    CI = SimpleNamespace(k=[K[0, 0], 0.0, K[0, 2], 0.0, K[1, 1], K[1, 2], 0.0, 0.0, 1.0])
    Tc = kal["T_cam2_velo"]
    T_X = (xp.asarray(Tc[:3, :3].astype(np.float32)), xp.asarray(Tc[:3, 3].astype(np.float32)))
    T_iv = np.linalg.inv(kal["T_velo_imu"])                       # imu -> velo kaldıracı (T_imu_velo)
    poz = {"ekf": ko.PozTablosu.tum(a.ekf or f"{ko.CIKTI}/ekf/{a.dizi}.tum", T_ek=T_iv),
           "gt": ko.PozTablosu.matrislerden(D.t_tetik, D.gt())}
    kollar = a.kollar.split(",")
    kc = {k: kol_coz(k) for k in kollar}
    bag_kollari = a.bag_kollar.split(",")
    if a.bag:
        eksik = [k for k in bag_kollari if k != "stereo" and k not in kollar]
        assert not eksik, f"bag için eksik kollar: {eksik}"
    n_max = max([c["n"] for c in kc.values()] + [10])
    kumeler = {R: ko.halka_kumesi(R) for R in ("16", "32", "64")}
    sakli = ko.halka_kumesi("sakli")
    gerek_poz = sorted({c["poz"] for c in kc.values()} | {"gt"})

    yazici = None
    if a.bag:
        import rosbag2_py
        from rclpy.serialization import serialize_message
        Image, CameraInfo, Time = ros_mesajlari()
        yazici = rosbag2_py.SequentialWriter()
        yazici.open(rosbag2_py.StorageOptions(uri=a.bag, storage_id="mcap"), rosbag2_py.ConverterOptions("cdr", "cdr"))
        konular = {"/kitti/image_02": "sensor_msgs/msg/Image", "/kitti/camera_info": "sensor_msgs/msg/CameraInfo"}
        for k in bag_kollari:
            konular[f"/kitti/derinlik/{k}"] = "sensor_msgs/msg/Image"
        for i_, (k, t_) in enumerate(konular.items()):
            yazici.create_topic(rosbag2_py.TopicMetadata(name=k, type=t_, serialization_format="cdr"))

        def damga(x):
            s = int(np.floor(x))
            return Time(sec=s, nanosec=int(round((x - s) * 1e9)) % 1000000000)

        def goruntu(arr, enc, st):
            m = Image()
            m.header.stamp = st
            m.header.frame_id = "kitti_cam2"
            m.height, m.width = arr.shape[:2]
            m.encoding = enc
            m.is_bigendian = 0
            m.step = int(arr.strides[0])
            m.data = array.array("B", np.ascontiguousarray(arr).tobytes())
            return m

        ci_m = CameraInfo()
        ci_m.header.frame_id = "kitti_cam2"
        ci_m.height, ci_m.width = H, W
        ci_m.distortion_model = "plumb_bob"
        ci_m.d = [0.0] * 5
        ci_m.k = [float(x) for x in K.reshape(-1)]
        ci_m.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        ci_m.p = [float(K[0, 0]), 0.0, float(K[0, 2]), 0.0, 0.0, float(K[1, 1]), float(K[1, 2]), 0.0, 0.0, 0.0, 1.0, 0.0]

    top = Toplam()
    dok = {}
    gecmis = []        # (kare, p, r, t, {poz: dünya noktaları})
    sure = {}
    no = 0
    t_bas = time.time()
    son = D.n if not a.kare_sayisi else min(D.n, a.bas + a.kare_sayisi * a.adim)
    istatistik = dict(gor_atilan={}, gor_yeni_atilan={}, kaynak=0, kaynak_ortulu=0, orb_gecerli={})
    print(f"{a.dizi} ({D.surus}): kareler {a.bas}–{son - 1}, adım {a.adim}; {W}x{H}, fx {fx:.2f}, taban {B:.4f} m; "
          f"kollar {kollar}; bag {a.bag or '-'}", flush=True)
    ilk_okuma = max(0, a.bas - (n_max - 1))
    for i in range(ilk_okuma, son):
        t0 = time.time()
        p = D.velo(i)
        r = ko.halkalar(p)
        if r is None:
            print(f"  kare {i}: halka denetimi geçmedi, tarama atlandı", flush=True)
            continue
        tn = ko.nokta_zamani(p, D.t_bas[i], D.t_son[i])
        dw = {pz: ko.dunyaya(p, tn, poz[pz]) for pz in gerek_poz}
        gecmis.append((i, p, r, tn, dw))
        gecmis = [g for g in gecmis if g[0] > i - n_max]
        sure["okuma"] = sure.get("okuma", 0) + time.time() - t0
        if i < a.bas or (i - a.bas) % a.adim:
            continue
        blok = (i - a.bas) // (a.adim * a.blok)
        tk = D.t_tetik[i]
        # kamera zamanındaki velo çerçevesine
        yerel = {}

        def yerel_al(j, pz):
            if (j, pz) not in yerel:
                g = next(g for g in gecmis if g[0] == j)
                yerel[(j, pz)] = ko.sensore(g[4][pz], poz[pz], tk)
            return yerel[(j, pz)]

        t0 = time.time()
        sol = cv2.imread(D.goruntu_yolu(i, "02"), cv2.IMREAD_COLOR)
        sag = cv2.imread(D.goruntu_yolu(i, "03"), cv2.IMREAD_COLOR)
        gs, gg = cv2.cvtColor(sol, cv2.COLOR_BGR2GRAY), cv2.cvtColor(sag, cv2.COLOR_BGR2GRAY)
        disp = SGBM.compute(gs, gg).astype(np.float32) / 16.0
        S = np.where(disp > 0, fx * B / np.maximum(disp, 1e-6), np.nan).astype(np.float32)
        S_x = xp.asarray(S)
        S_pre = pgm.zed_preproc(S_x.copy(), h.ZED_MAX)
        sure["sgbm"] = sure.get("sgbm", 0) + time.time() - t0
        # doğruluk kaynağı
        t0 = time.time()
        js = [g[0] for g in gecmis if g[0] > i - 10]
        hep = np.concatenate([yerel_al(j, "gt") for j in js])
        Zall = h.np_(izdusum(xp.asarray(hep.astype(np.float32)), CI, (H, W), T_X))
        Zmin = h.np_(ndi_x.minimum_filter(xp.asarray(np.where(np.isfinite(Zall), Zall, np.inf)), size=7))
        g_i = next(g for g in gecmis if g[0] == i)
        ks = sakli[g_i[2]]
        Tv = izdusum(xp.asarray(yerel_al(i, "gt")[ks].astype(np.float32)), CI, (H, W), T_X)
        Tv = h.np_(Tv)
        kay = np.isfinite(Tv)
        ortulu = kay & (Zmin < 0.9 * np.where(kay, Tv, np.inf))
        kay &= ~ortulu
        istatistik["kaynak"] += int(kay.sum())
        istatistik["kaynak_ortulu"] += int(ortulu.sum())
        vk, uk = np.nonzero(kay)
        gk = Tv[vk, uk].astype(np.float64)
        sure["kaynak"] = sure.get("kaynak", 0) + time.time() - t0
        # kollar
        derin = {"stereo": S}
        girdi_mask = {}
        uzaklik = {}
        for k in kollar:
            c = kc[k]
            anahtar = (c["R"], c["n"], c["poz"])
            t0 = time.time()
            if anahtar not in girdi_mask:
                hm = kumeler[c["R"]]
                js_k = [g[0] for g in gecmis if g[0] > i - c["n"]]
                parca = []
                for j in js_k:
                    g = next(g for g in gecmis if g[0] == j)
                    parca.append(yerel_al(j, c["poz"])[hm[g[2]]])
                pts = np.concatenate(parca)
                pts = pts[kapi(pts)].astype(np.float32)
                pts_x = xp.asarray(pts)
                if c["n"] > 1:
                    ref = yerel_al(i, c["poz"])[hm[g_i[2]]]
                    ref_r = g_i[2][hm[g_i[2]]]
                    gor = pgm.visible_mask(pts_x, xp.asarray(ref.astype(np.float32)), xp.asarray(ref_r.astype(np.int32)),
                                           VIS_TAU, az_bins=AZ_BINS)
                    n_yeni = int(kapi(ref).sum())                 # en yeni tarama birikimin sonunda
                    gor_h = h.np_(gor)
                    v = istatistik["gor_atilan"].setdefault("_".join(map(str, anahtar)), [0, 0])
                    v[0] += int((~gor_h).sum()); v[1] += len(gor_h)
                    v = istatistik["gor_yeni_atilan"].setdefault("_".join(map(str, anahtar)), [0, 0])
                    v[0] += int((~gor_h[-n_yeni:]).sum()) if n_yeni else 0; v[1] += n_yeni
                    pts_x = pts_x[gor]
                vlp = izdusum(pts_x, CI, (H, W), T_X)
                V = h.np_(vlp)
                girdi_mask[anahtar] = (vlp, V)
                uz = h.np_(ndi_x.distance_transform_edt(xp.asarray(~np.isfinite(V))))
                uzaklik[anahtar] = uz
            vlp, V = girdi_mask[anahtar]
            if c["tur"] == "seyrek":
                derin[k] = V
            else:
                yay, _, _, _ = h.pg_calistir(S_x.copy(), S_pre.copy(), vlp.copy(), "B", "lidar", **PG_AYAR)
                derin[k] = yay
            sure[c["tur"]] = sure.get(c["tur"], 0) + time.time() - t0
        # değerlendirme
        t0 = time.time()
        orb_yakin = {}
        for k, Dm in derin.items():
            Dn = np.where(np.isfinite(Dm), Dm, 0).astype(np.float32)
            x, y, _ = h.orb(gs, Dn) if (Dn > 0).any() else (np.zeros(0), np.zeros(0), None)
            istatistik["orb_gecerli"].setdefault(k, []).append(len(x))
            yak = np.zeros((H, W), bool)
            if len(x):
                xi, yi = np.round(np.asarray(x)).astype(int), np.round(np.asarray(y)).astype(int)
                yak[np.clip(yi, 0, H - 1), np.clip(xi, 0, W - 1)] = True
                yak = cv2.dilate(yak.astype(np.uint8), np.ones((5, 5), np.uint8)).astype(bool)
            orb_yakin[k] = yak[vk, uk]
        for k, Dm in derin.items():
            d = Dm[vk, uk].astype(np.float64)
            ok = np.isfinite(d) & (d > 0)
            top.ekle(blok, (k, "tum"), d[ok], gk[ok], len(gk))
            m = ok & orb_yakin[k]
            top.ekle(blok, (k, "orb"), d[m], gk[m], int(orb_yakin[k].sum()))
            if k == "stereo":
                for an, uz in uzaklik.items():
                    u = uz[vk, uk] > 2
                    top.ekle(blok, (k, "uzak_" + "_".join(map(str, an))), d[ok & u], gk[ok & u], int(u.sum()))
            else:
                c = kc[k]
                an = (c["R"], c["n"], c["poz"])
                u = uzaklik[an][vk, uk] > 2
                top.ekle(blok, (k, "uzak"), d[ok & u], gk[ok & u], int(u.sum()))
        st_ok = np.isfinite(S[vk, uk])
        for k in derin:
            if not k.startswith("pg"):
                continue
            c = kc[k]
            an = (c["R"], c["n"], c["poz"])
            uzv = uzaklik[an][vk, uk]
            d = derin[k][vk, uk].astype(np.float64)
            ds = S[vk, uk].astype(np.float64)
            for ad, lo, hi in UZ_KUTU:
                m = st_ok & np.isfinite(d) & (uzv > lo) & (uzv <= hi)
                top.ekle(blok, (k, "uzaklik_" + ad), d[m], gk[m], int(m.sum()))
                top.ekle(blok, ("stereo@" + k, "uzaklik_" + ad), ds[m], gk[m], int(m.sum()))
        sure["olcum"] = sure.get("olcum", 0) + time.time() - t0
        if a.dok:
            dok[f"{i}|rgb"] = sol[..., ::-1].copy()
            dok[f"{i}|kaynak"] = np.stack([vk, uk]).astype(np.int16)
            dok[f"{i}|kaynak_g"] = gk.astype(np.float32)
            for k, Dm in derin.items():
                dok[f"{i}|{k}"] = Dm.astype(np.float16)
            for an, (_, V) in girdi_mask.items():
                dok[f"{i}|girdi_" + "_".join(map(str, an))] = V.astype(np.float16)
        if yazici is not None:
            t0 = time.time()
            st = damga(tk)
            ns = int(round(tk * 1e9))
            yazici.write("/kitti/image_02", serialize_message(goruntu(sol, "bgr8", st)), ns)
            ci_m.header.stamp = st
            yazici.write("/kitti/camera_info", serialize_message(ci_m), ns)
            for k in bag_kollari:
                yazici.write(f"/kitti/derinlik/{k}", serialize_message(goruntu(derin[k].astype(np.float32), "32FC1", st)), ns)
            sure["bag"] = sure.get("bag", 0) + time.time() - t0
        no += 1
        if no % 50 == 0:
            print(f"  {no} kare (kare {i}), {time.time() - t_bas:.0f} s; " +
                  ", ".join(f"{k} {v / no:.3f}" for k, v in sure.items()) + " s/kare", flush=True)
    n_blok = (son - 1 - a.bas) // (a.adim * a.blok) + 1
    bilgi = dict(dizi=a.dizi, surus=D.surus, kare=no, bas=a.bas, son=son, adim=a.adim, blok=a.blok, kollar=kollar,
                 W=W, H=H, fx=fx, taban=B, az_bins=AZ_BINS, vis_tau=VIS_TAU, pg=PG_AYAR,
                 sure_s=time.time() - t_bas, sure_kare={k: v / max(no, 1) for k, v in sure.items()},
                 istatistik={k: v for k, v in istatistik.items() if k != "orb_gecerli"},
                 orb_gecerli_ortanca={k: float(np.median(v)) for k, v in istatistik["orb_gecerli"].items()})
    top.yaz(a.cikti, bilgi, n_blok)
    if a.dok:
        np.savez_compressed(a.dok, **dok)
    if yazici is not None:
        del yazici
    print(json.dumps(bilgi, ensure_ascii=False)[:3000], flush=True)


if __name__ == "__main__":
    main()

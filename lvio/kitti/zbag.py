#!/usr/bin/env python3
"""KITTI zenginleştirilmiş 16 kanal deneyi: LiDAR bag'leri, derinlik doğrulaması ve örnek kareler.
Tek seferlik container'da (pg_claude imajı, GPU; ROS 2 humble kaynaklı; bkz. zbag_hepsi.sh):
  zbag.py <05|07|09> [--kare_sayisi N] [--ornek <kare>]
  -> results/lvio/kitti_zengin/bag/<D>/{pg64.bag, z16x10.bag, kayit.json, dogrulama.npz, ornek_<kare>.npz}
     ve kpg64/, kz16x10/ klasörleri (imu.bag, kamera.bag: K3'ün bag'lerine bağ; temel.bag: kolun LiDAR bag'i).
Ortak (K3 ile aynı): ham, hareket düzeltmesiz taramalar; halka k_ortak.halkalar (0 = en üst); nokta zamanı
k_ortak.nokta_zamani; 16 kanal = r % 4 == 0. Deskew: her nokta kendi zamanındaki EKF pozuyla dünyaya (1 ms kutular), sonra
kamera tetik zamanındaki (velodyne timestamps.txt) velo çerçevesine (k_derinlik.py'deki yerel_al ile aynı; EKF
{CIKTI}/ekf/<D>.tum, T_ek = T_imu_velo). GT poz kullanılmıyor.
pg64: bulut = gerçek 16 kanal noktaları (ham konum, ham zaman, intensity korunur) + sanal noktalar. Sanal nokta: gerçek
  64 kanal taramasının r % 4 != 0 halkalarındaki her nokta deskew'le tetik zamanına, cam2'ye düşürülür (pg.py'deki gibi
  yuvarlama); görüntü dışı atılır. Pikselde mevcut pg_16_1 derinliği (k_derinlik.py --bag, /kitti/bag/<D>, damga = tetik)
  varsa: yön = deskew'li noktanın yönü d, uzaklık s = (Z − t_z) / (R d)_z (kamera z'si Z olan ışın noktası; R, t =
  T_cam2_velo); yoksa atılır. Gerçek uzaklık yalnız doğrulamada kullanılır. Sanal noktanın konumu tetik zamanındaki
  çerçevede, time = tetik − başlık, intensity 0. Halka: gerçek halka (Velodyne kuralı 63 − r, 0 = en alt; K3 64 bag'iyle
  aynı). Başlık = tarama başı, noktalar zamana göre sıralı, bag zamanı = tarama sonu (K3 ile aynı).
z16x10: son 10 taramanın (baştaki karelerde eldekiler) 16 kanal noktaları, deskew'le en yeni taramanın tetik zamanındaki
  çerçevesine; görünürlük denetimi pg.visible_mask (tau 0.2, başvuru en yeni taramanın 16 halkası, 2008 açı bölmesi;
  k_derinlik.py ile aynı) 360° bulutun bütününe (k_derinlik.py'de yalnız kamera kapısındaki noktalara). En yeni tarama önde (LVI-SAM menzil görüntüsünde hücre başına ilk nokta
  kalıyor; CitrusFarm A1 ile aynı). Halka: K3 16 bag'indeki gibi alttan 0..15. Başlık = tetik zamanı, time = 0 (CitrusFarm
  A1 kuralı; FAST-LIVO2'de zero_time_given), intensity korunur, bag zamanı = tarama sonu.
Varyantlar (Aşama 1 kontrolleri; --varyant AD --tur pg64|z16x10, yalnız o bulut yazılır, doğrulama/örnek yazılmaz,
  bag <AD>.bag, klasör k<AD>/, kayıt kayit_<AD>.json; Aşama 1 dosyalarına dokunulmaz):
  --sanal_enfazla M (pg64): uzaklığı s > M m olan sanal noktalar atılır; gerçek 16 kanal noktaları değişmez.
  --poz TUM --poz_cerceve velo|imu (z16x10): birikimde (her taramanın deskew'i ve tetik çerçevesine taşıma) EKF yerine bu
    yörünge (damga − BAZ; imu ise T_ek = T_imu_velo); kapsam dışında PozTablosu'nun doğrusal uzatması.
  --voxel V (z16x10): görünürlük denetiminden sonra V m küp voxel (köken tetik çerçevesinin kökeni); her voxel'de dizideki
    ilk nokta kalır: bulut en yeni tarama önde sıralı olduğundan en yeni taramadan nokta varsa o; noktanın konumu, halkası,
    intensity'si değişmez; sıra korunur.
  --voxel_tara V1,V2,.. --adim K (z16x10): bag yazmadan her K. karede voxel boyutu başına nokta sayısı -> voxel_tara_<AD>.json.
FAST-LIVO2 teşhis varyantları (varsayılan kapalı):
  --sanal_uzaklik gercek|sapma|gurultu (pg64): sanal noktaların seçimi (doldurulan noktalar, yön, halka, zaman) pg64 ile
    aynı, uzaklık: gercek = aynı ışındaki gerçek (deskew'li) 64 kanal uzaklığı g; sapma = g + PG'nin kutu ortalama sapması
    (--sapma_kutu, kutu g'ye göre); gurultu = g + PG'nin kutudaki merkezlenmiş hatasının (e − kutu sapması) aynı karede aynı
    kutudaki noktalar arasında rastgele permütasyonu (tohum --tohum + kare).
  --kenar O (pg64): PG görüntüsünde 4 komşudan (geçerli derinliği olan) biriyle bağıl farkı |Z_k − Z| / Z > O olan pikselden
    gelen sanal nokta atılır.
  --sanal_isaret (pg64): sanal noktaların intensity'si −1000 (FAST-LIVO2 teşhis yamasında "işaretli").
  --eski_isaret (z16x10): en yeni tarama dışındaki noktaların intensity'si I − 1000 ("işaretli").
  --poz gt (z16x10): birikimde GT pozları (yalnız teşhis; D.gt(), tetik zamanlarında, velo).
  --tekrar_say (z16x10): her ham noktanın kaç birikimli bulutta yer aldığı (bag'e yazılan bulut; ayrıca FAST-LIVO2'nin
    point_filter_num = 3 indis seyreltmesinin benzetimiyle), tam 10 pencereden geçmiş taramalar için histogram.
  Varyantlarda doğrulama (s − g) varyantın kendi sanal noktalarıyla hesaplanıp kayit_<ad>.json'a yazılır.
FoundationStereo kolları (varsayılan kapalı):
  --stereo_png KLASÖR (pg64): kamera derinliği SGBM konusu yerine KLASÖR/<kare:06d>.png (fark × 256, uint16, 0 geçersiz;
    fs_kos.py), Z = fx · B / d; {D} dizi adıyla değişir. --pg_hesap ile PG bu derinlikten hesaplanır.
  --pg_yok (pg64, --stereo_png ile): sanal noktaların uzaklığı doğrudan bu kamera derinliğinden (PG yok).
  --gercek_kamera (pg64): sanal nokta yerine gizli halkaların (r % 4 != 0) gerçek 64 kanal noktalarından cam2 görüntüsüne
    düşenlerin hepsi (seçim pg64'teki gibi deskew'li konumun izdüşümüyle); noktalar değişmez (ham konum, ham zaman, gerçek
    halka 63 − r, intensity). Bulut K3 64 bag'i gibi: ham sıra, zamana göre kararlı sıralı. Kare başına sayı sayim_<ad>.npz
    (gizli_kamera, gk_toplam64).
--menzil_npy DOSYA (pg64; {D} dizi adıyla değişir): sanal noktalar uzaklık görüntüsü PG'sinden (menzil_pg.py --bulut;
  (n, 64, 2008) float32, yayımlanan hücreler sonlu). Hücre (r, c), değer s: ışın köken (0, 0, h_r), yön yükselme
  KACIK_THETA[r], azimut sütun ortası (c + 0.5) · 2π / 2008 − π; nokta o + d t, |o + d t| = s (ham çerçeve, deskew yok);
  time = k_ortak.nokta_zamani(nokta) − başlık, halka 63 − r, intensity 0. Gerçek 16 kanal ham; zamana göre kararlı sıralı.
Doğrulama (pg64): sanal noktanın uzaklığı s ile aynı ışındaki gerçek (deskew'li) uzaklık g; e = s − g. Kutular g'ye göre.
  Doldurma oranı: gizlenen halkaların kamera görüntüsüne düşen noktalarından sanal nokta olanların payı."""
import argparse
import json
import os
import sys
import time

import cv2

sys.path.insert(0, "/home/mehmet/papoulis-gerchberg-version-claude/scripts/pg_harness")
sys.path.insert(0, "/home/mehmet/papoulis-gerchberg-version-claude/scripts/kitti")
import pg_harness as h  # noqa: E402  (HARNESS_GPU=1: cupy)
import k_ortak as ko  # noqa: E402
import numpy as np  # noqa: E402
import rosbag2_py  # noqa: E402
from rclpy.serialization import deserialize_message  # noqa: E402
from sensor_msgs.msg import Image  # noqa: E402

KOK = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(KOK, "lvio", "onhesap"))
import ortak as o  # noqa: E402  (rosbags, ROS1 bag yazımı)

BAZ = 1317340800.0                         # kbag.py ile aynı (2011-09-30 00:00:00 UTC)
VIS_TAU, AZ_BINS, N_BIRIKIM = 0.2, 2008, 10
KUTU = [("0-10", 0, 10), ("10-20", 10, 20), ("20-40", 20, 40), ("40+", 40, 1e9), ("tum", 0, 1e9)]
KENAR = np.logspace(-5, 1, 601)            # |e|/g histogramı (ortanca için)
xp = h.xp


class Dogrulama:
    def __init__(self):
        self.v = {k[0]: np.zeros(5 + len(KENAR) + 1) for k in KUTU}   # n, Σ|e|, Σe, n(|e|>1), Σ|e|/g, hist

    def ekle(self, s, g):
        e = s - g
        for ad, lo, hi in KUTU:
            m = (g >= lo) & (g < hi)
            if not m.any():
                continue
            v = self.v[ad]
            em, gm = e[m], g[m]
            v[0] += m.sum()
            v[1] += np.abs(em).sum()
            v[2] += em.sum()
            v[3] += (np.abs(em) > 1.0).sum()
            v[4] += (np.abs(em) / gm).sum()
            v[5:] += np.bincount(np.searchsorted(KENAR, np.abs(em) / gm), minlength=len(KENAR) + 1)

    def ozet(self):
        out = {}
        for ad, v in self.v.items():
            n = v[0]
            if n == 0:
                out[ad] = dict(n=0)
                continue
            c = np.cumsum(v[5:])
            k = int(np.searchsorted(c, n / 2))
            med = float(KENAR[min(k, len(KENAR) - 1)])
            out[ad] = dict(n=int(n), ortanca_bagil=med, ortalama_abs_m=float(v[1] / n), isaretli_m=float(v[2] / n),
                           pay_abs_gt_1m=float(v[3] / n), ortalama_bagil=float(v[4] / n))
        return out


def pg_okuyucu(dz, konu="pg_16_1"):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=f"{ko.CIKTI}/bag/{dz}", storage_id="mcap"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    r.set_filter(rosbag2_py.StorageFilter(topics=[f"/kitti/derinlik/{konu}"]))
    while r.has_next():
        _, veri, _ = r.read_next()
        m = deserialize_message(veri, Image)
        assert m.encoding == "32FC1"
        yield m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec, np.asarray(m.data, np.uint8).view(np.float32).reshape(m.height, m.width)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dizi")
    ap.add_argument("--kare_sayisi", type=int, default=0)
    ap.add_argument("--ornek", default="")
    ap.add_argument("--varyant", default="")
    ap.add_argument("--tur", default="")
    ap.add_argument("--sanal_enfazla", type=float, default=0.0)
    ap.add_argument("--poz", default="")
    ap.add_argument("--poz_cerceve", default="velo")
    ap.add_argument("--voxel", type=float, default=0.0)
    ap.add_argument("--voxel_tara", default="")
    ap.add_argument("--adim", type=int, default=1)
    ap.add_argument("--sanal_uzaklik", default="pg")
    ap.add_argument("--sapma_kutu", default="0.6706,0.2873,-0.1089,-0.5842")
    ap.add_argument("--tohum", type=int, default=0)
    ap.add_argument("--kenar", type=float, default=0.0)
    ap.add_argument("--sanal_isaret", action="store_true")
    ap.add_argument("--eski_isaret", action="store_true")
    ap.add_argument("--tekrar_say", action="store_true")
    # arama kolları (docs/lvio_arama.md; hepsi varsayılan kapalı)
    ap.add_argument("--kok", default="kitti_zengin")
    ap.add_argument("--pg_konu", default="pg_16_1")
    ap.add_argument("--lidar_px", type=float, default=0.0)
    ap.add_argument("--stereo_gecerli", action="store_true")
    ap.add_argument("--duzlem_mutlak", type=float, default=0.0)
    ap.add_argument("--duzlem_bagil", type=float, default=0.0)
    ap.add_argument("--halka_arasi", action="store_true")
    ap.add_argument("--sanal_halka", default="")
    ap.add_argument("--seyrelt", type=int, default=1)
    ap.add_argument("--zamansal", default="")
    ap.add_argument("--zamansal_poz", default="")
    ap.add_argument("--desen", default="gercek")
    ap.add_argument("--sanal_zaman", default="tetik")
    ap.add_argument("--kopya_hepsi", action="store_true")
    ap.add_argument("--kopya_360", action="store_true")
    ap.add_argument("--pg_hesap", default="")
    ap.add_argument("--pg_n", type=int, default=10)
    ap.add_argument("--pg_denetle", action="store_true")
    ap.add_argument("--stereo_png", default="")
    ap.add_argument("--pg_yok", action="store_true")
    ap.add_argument("--gercek_kamera", action="store_true")
    ap.add_argument("--menzil_npy", default="")
    a = ap.parse_args()
    var = a.varyant
    assert not a.pg_yok or (a.stereo_png and not a.pg_hesap)
    assert not var or a.tur in ("pg64", "z16x10")
    yap_pg = not var or a.tur == "pg64"
    yap_ac = not var or a.tur == "z16x10"
    tara = [float(x) for x in a.voxel_tara.split(",") if x]
    assert not tara or (var and a.tur == "z16x10")
    assert h.GPU, "HARNESS_GPU=1 gerekli"
    dz = a.dizi
    D = ko.Dizi(dz)
    kal = D.kal
    H, W, K = kal["H"], kal["W"], kal["K"]
    Tc = kal["T_cam2_velo"]
    Rc, tc = Tc[:3, :3], Tc[:3, 3]
    ekf = ko.PozTablosu.tum(f"{ko.CIKTI}/ekf/{dz}.tum", T_ek=np.linalg.inv(kal["T_velo_imu"]))
    poz_ac = ekf
    if a.poz == "gt":
        poz_ac = ko.PozTablosu.matrislerden(D.t_tetik, D.gt())
    elif a.poz:
        d_ = np.loadtxt(a.poz).reshape(-1, 8)
        d_ = d_[np.argsort(d_[:, 0], kind="stable")]
        poz_ac = ko.PozTablosu(d_[:, 0] - BAZ, d_[:, 1:4], d_[:, 4:8],
                               T_ek=np.linalg.inv(kal["T_velo_imu"]) if a.poz_cerceve == "imu" else None)
    cik = f"{KOK}/results/lvio/{a.kok}/bag/{dz}"
    zpoz = None
    if a.zamansal:
        assert a.zamansal in ("ortanca", "tutarli") and a.zamansal_poz
        d_ = np.loadtxt(a.zamansal_poz).reshape(-1, 8)
        d_ = d_[np.argsort(d_[:, 0], kind="stable")]
        zpoz = ko.PozTablosu(d_[:, 0] - BAZ, d_[:, 1:4], d_[:, 4:8], T_ek=np.linalg.inv(kal["T_velo_imu"]))
    shalka = {int(x) for x in a.sanal_halka.split(",") if x}
    pgh = None
    if a.pg_hesap:                                                  # B6: PG'yi burada hesapla (k_derinlik.py'nin pg_16_n kolu)
        import k_derinlik as kd
        from types import SimpleNamespace
        T_iv = np.linalg.inv(kal["T_velo_imu"])
        if a.pg_hesap == "ekf":
            pz_ = ko.PozTablosu.tum(f"{ko.CIKTI}/ekf/{dz}.tum", T_ek=T_iv)
        else:
            d_ = np.loadtxt(a.pg_hesap).reshape(-1, 8)
            d_ = d_[np.argsort(d_[:, 0], kind="stable")]
            pz_ = ko.PozTablosu(d_[:, 0] - BAZ, d_[:, 1:4], d_[:, 4:8], T_ek=T_iv)
        pgh = dict(kd=kd, poz=pz_, gecmis=[], hm=ko.halka_kumesi("16"),
                   CI=SimpleNamespace(k=[K[0, 0], 0.0, K[0, 2], 0.0, K[1, 1], K[1, 2], 0.0, 0.0, 1.0]),
                   T_X=(xp.asarray(Tc[:3, :3].astype(np.float32)), xp.asarray(Tc[:3, 3].astype(np.float32))))
    os.makedirs(cik, exist_ok=True)
    k3 = f"../../../../kitti_kanal/bag/{dz}"
    for kol in ((var,) if var and not tara else () if var else ("pg64", "z16x10")):
        os.makedirs(f"{cik}/k{kol}", exist_ok=True)
        for ad, hedef in (("imu.bag", f"{k3}/imu.bag"), ("kamera.bag", f"{k3}/kamera.bag"), ("temel.bag", f"../{kol}.bag")):
            if not os.path.lexists(f"{cik}/k{kol}/{ad}"):
                os.symlink(hedef, f"{cik}/k{kol}/{ad}")
    ornek = {int(x) for x in a.ornek.split(",") if x} if not var else set()
    n = D.n if not a.kare_sayisi else min(D.n, a.kare_sayisi)
    ad_pg, ad_ac = (var, var) if var else ("pg64", "z16x10")
    bag_pg = bag_ac = None
    if yap_pg:
        if os.path.exists(f"{cik}/{ad_pg}.bag"):
            os.remove(f"{cik}/{ad_pg}.bag")
        bag_pg = o.Bag1(f"{cik}/{ad_pg}.bag")
    if yap_ac and not tara:
        if os.path.exists(f"{cik}/{ad_ac}.bag"):
            os.remove(f"{cik}/{ad_ac}.bag")
        bag_ac = o.Bag1(f"{cik}/{ad_ac}.bag")
    tara_say = {v: [] for v in tara}
    tara_say["once"] = []
    sec16 = np.flatnonzero(np.arange(64) % 4 == 0)                 # 0 = en üst
    yeni16 = np.zeros(64, np.uint16)
    yeni16[sec16] = 15 - np.arange(16)                             # alttan 0..15 (kbag.lidar_yaz ile aynı)
    dog = Dogrulama()
    say = dict(pg_nokta=[], pg_sanal=[], gizli_kamera=[], gizli_dolu=[], gizli_pg_yok=[], gizli_s_negatif=[],
               ac_nokta=[], ac_gor_atilan=[], ac_yeni_atilan=[], ac_tarama=[], pg_damga_fark_ms=[], pg_sanal_uzak_atilan=[],
               ac_voxel_oncesi=[], pg_kenar_atilan=[])
    gecmis = []                                                    # (kare, dünya noktaları, yeni halka, intensity, kimlik)
    sapma = np.array([float(x) for x in a.sapma_kutu.split(",")])
    tekrar = {}                                                    # kare -> (bulut sayısı, seyreltme benzetimiyle sayı)
    pg_it = pg_okuyucu(dz, a.pg_konu) if yap_pg else None
    mz_ = np.load(a.menzil_npy.format(D=dz), mmap_mode="r") if a.menzil_npy else None
    assert mz_ is None or mz_.shape == (D.n, 64, AZ_BINS)
    st_it = pg_okuyucu(dz, "stereo") if yap_pg and (a.stereo_gecerli or a.pg_hesap) and not a.stereo_png else None
    say["pg_denetim_fark"], say["pg_denetim_gecerli_fark"] = [], []
    pg_gecmis = []                                                 # zamansal: (tetik, PG) son 3 kare
    for k_ in ("pg_lidar_px_atilan", "pg_stereo_atilan", "pg_duzlem_atilan", "pg_halka_arasi_atilan", "pg_halka_atilan",
               "pg_seyrelt_atilan", "pg_zamansal_atilan", "pg_komsu_yok", "pg_dogrulama_eslesmeyen"):
        say[k_] = []
    def pg_kare(i, p, p4, r, tn, tk, L, m16, i16):
        # --- PG görüntüsü (damga = tetik)
        ts, PG = next(pg_it)
        while ts < tk - 1e-4:
            ts, PG = next(pg_it)
        assert abs(ts - tk) < 1e-4, f"kare {i}: pg damgası {ts} ≠ tetik {tk}"
        say["pg_damga_fark_ms"].append(1e3 * (ts - tk))
        if a.gercek_kamera:
            gk_ = np.flatnonzero(~m16)
            Pc = L[gk_] @ Rc.T + tc
            with np.errstate(divide="ignore", invalid="ignore"):
                u = np.round(Pc[:, 0] * K[0, 0] / Pc[:, 2] + K[0, 2])
                v = np.round(Pc[:, 1] * K[1, 1] / Pc[:, 2] + K[1, 2])
            gk_ = gk_[(Pc[:, 2] > 0) & (u >= 0) & (u < W) & (v >= 0) & (v < H)]
            m_ = m16.copy()
            m_[gk_] = True
            tt = tn - D.t_bas[i]
            so = np.argsort(tt, kind="stable")
            so = so[m_[so]]
            bag_pg.yaz("/points_raw", o.bulut_msg(D.t_bas[i] + BAZ, "velodyne", p4[so, :3], p4[so, 3],
                                                  (63 - r[so]).astype(np.uint16), tt[so], i),
                       int(round((D.t_son[i] + BAZ) * 1e9)))
            for k_, v_ in (("gizli_kamera", len(gk_)), ("gizli_dolu", len(gk_)), ("gizli_pg_yok", 0), ("gizli_s_negatif", 0),
                           ("pg_nokta", int(m_.sum())), ("pg_sanal", len(gk_))):
                say[k_].append(v_)
            say.setdefault("gk_toplam64", []).append(len(p))
            return p4[so, :3], p4[gk_, :3]
        if mz_ is not None:                                        # uzaklık görüntüsü PG'si (menzil_pg.py --bulut)
            M_ = np.asarray(mz_[i])
            rr_, cc_ = np.nonzero(np.isfinite(M_))
            s_ = M_[rr_, cc_].astype(np.float64)
            th_ = np.radians(ko.KACIK_THETA[rr_])
            az_ = (cc_ + 0.5) * (2 * np.pi / AZ_BINS) - np.pi
            d_ = np.stack([np.cos(th_) * np.cos(az_), np.cos(th_) * np.sin(az_), np.sin(th_)], 1)
            hk_ = np.radians(ko.KACIK_C[rr_])
            od_ = hk_ * d_[:, 2]
            t_ = -od_ + np.sqrt(np.maximum(od_ ** 2 - hk_ ** 2 + s_ ** 2, 0.0))
            Xs = d_ * t_[:, None]
            Xs[:, 2] += hk_
            tv = ko.nokta_zamani(Xs, D.t_bas[i], D.t_son[i])
            xyz = np.concatenate([p[i16], Xs]).astype(np.float32)
            inten = np.concatenate([p4[i16, 3], np.zeros(len(Xs), np.float32)])
            ring = np.concatenate([(63 - r[i16]).astype(np.uint16), (63 - rr_).astype(np.uint16)])
            tt = np.concatenate([tn[i16] - D.t_bas[i], tv - D.t_bas[i]])
            so = np.argsort(tt, kind="stable")
            bag_pg.yaz("/points_raw", o.bulut_msg(D.t_bas[i] + BAZ, "velodyne", xyz[so], inten[so], ring[so], tt[so], i),
                       int(round((D.t_son[i] + BAZ) * 1e9)))
            for k_, v_ in (("gizli_kamera", 0), ("gizli_dolu", 0), ("gizli_pg_yok", 0), ("gizli_s_negatif", 0),
                           ("pg_nokta", len(xyz)), ("pg_sanal", len(Xs))):
                say[k_].append(v_)
            return xyz, Xs
        ST = None
        if st_it is not None:
            ts2, ST = next(st_it)
            while ts2 < tk - 1e-4:
                ts2, ST = next(st_it)
            assert abs(ts2 - tk) < 1e-4, f"kare {i}: stereo damgası {ts2} ≠ tetik {tk}"
        if a.stereo_png:
            fd_ = cv2.imread(f"{a.stereo_png.format(D=dz)}/{i:06d}.png", cv2.IMREAD_UNCHANGED)
            assert fd_ is not None and fd_.shape == (H, W), f"kare {i}: {a.stereo_png} okunamadı"
            fd_ = fd_.astype(np.float32) / 256.0
            ST = np.where(fd_ > 0, kal["fx"] * kal["taban"] / np.maximum(fd_, 1e-6), np.nan).astype(np.float32)
            if a.pg_yok:
                PG = ST
        L16, r16 = L[i16], r[i16]
        if pgh is not None:
            hm = pgh["hm"]
            sec_ = hm[r]
            pgh["gecmis"].append((i, ko.dunyaya(p[sec_], tn[sec_], pgh["poz"]), r[sec_]))
            pgh["gecmis"][:] = [x for x in pgh["gecmis"] if x[0] > i - a.pg_n]
            parca = [ko.sensore(x[1], pgh["poz"], tk) for x in pgh["gecmis"]]
            pts = np.concatenate(parca)
            pts = pts[pgh["kd"].kapi(pts)].astype(np.float32)
            pts_x = xp.asarray(pts)
            if a.pg_n > 1:
                gor = h.pgm.visible_mask(pts_x, xp.asarray(parca[-1].astype(np.float32)),
                                         xp.asarray(pgh["gecmis"][-1][2].astype(np.int32)), VIS_TAU, az_bins=AZ_BINS)
                pts_x = pts_x[gor]
            vlp = pgh["kd"].izdusum(pts_x, pgh["CI"], (H, W), pgh["T_X"])
            S_x = xp.asarray(ST)
            S_pre = h.pgm.zed_preproc(S_x.copy(), h.ZED_MAX)
            yay, _, _, _ = h.pg_calistir(S_x.copy(), S_pre.copy(), vlp.copy(), "B", "lidar", **pgh["kd"].PG_AYAR)
            PGh = h.np_(yay).astype(np.float32)
            if a.pg_denetle:
                fa, fb = np.isfinite(PG) & (PG > 0), np.isfinite(PGh) & (PGh > 0)
                say["pg_denetim_gecerli_fark"].append(int((fa != fb).sum()))
                say["pg_denetim_fark"].append(float(np.max(np.abs(PG[fa & fb] - PGh[fa & fb]))) if (fa & fb).any() else 0.0)
            PG = PGh
        kopya = a.kopya_360 or a.kopya_hepsi
        if a.desen == "sabit":
            # --- sabit desen: gizli halkaların kaçıklık modeli yönleri × 0.18° azimut adımı (64 kanal yer bilgisi yok)
            c_ = sabit_desen(PG, L, r, Rc, tc, K, H, W)
            gi = None
            rr, az, o_, d, u, v, s, iyi, g = (c_[k] for k in ("rr", "az", "o", "d", "u", "v", "s", "iyi", "g"))
            say["gizli_kamera"].append(int(c_["aday"]))
            say["gizli_pg_yok"].append(int(c_["pg_yok"]))
            say["gizli_s_negatif"].append(0)
            say["gizli_dolu"].append(int(iyi.sum()))
            say["pg_dogrulama_eslesmeyen"].append(int((iyi & ~np.isfinite(g)).sum()))
        else:
            # --- pg64: gizlenen halkalar
            gi = np.flatnonzero(~m16)
            Lg = L[gi]
            if a.kopya_360:
                ic = np.ones(len(gi), bool)
                u = v = np.zeros(len(gi), int)
            else:
                Pc = Lg @ Rc.T + tc
                with np.errstate(divide="ignore", invalid="ignore"):
                    u = np.round(Pc[:, 0] * K[0, 0] / Pc[:, 2] + K[0, 2])
                    v = np.round(Pc[:, 1] * K[1, 1] / Pc[:, 2] + K[1, 2])
                ic = (Pc[:, 2] > 0) & (u >= 0) & (u < W) & (v >= 0) & (v < H)
            gi, Lg, u, v = gi[ic], Lg[ic], u[ic].astype(int), v[ic].astype(int)
            Z = PG[v, u].astype(np.float64)
            var_ = np.isfinite(Z) & (Z > 0)
            g = np.linalg.norm(Lg, axis=1)
            d = Lg / g[:, None]
            dz_ = d @ Rc[2]
            with np.errstate(divide="ignore", invalid="ignore"):
                s = (Z - tc[2]) / dz_
            iyi = var_ & np.isfinite(s) & (s > 0)
            if kopya:
                s, iyi = g.copy(), np.ones(len(g), bool)
            say["gizli_kamera"].append(int(len(gi)))
            say["gizli_pg_yok"].append(int((~var_).sum()))
            say["gizli_s_negatif"].append(int((var_ & ~iyi).sum()))
            say["gizli_dolu"].append(int(iyi.sum()))
            rr = r[gi]
            az = ko.azimut(Lg)
            o_ = np.zeros_like(d)
        if a.kenar > 0:
            Zk = np.where(np.isfinite(PG) & (PG > 0), PG, np.nan).astype(np.float64)
            kenar = np.zeros(Zk.shape, bool)
            with np.errstate(invalid="ignore"):
                for dy, dx in ((0, 1), (0, -1), (1, 0), (-1, 0)):
                    K_ = np.full(Zk.shape, np.nan)
                    K_[max(dy, 0):Zk.shape[0] + min(dy, 0), max(dx, 0):Zk.shape[1] + min(dx, 0)] = \
                        Zk[max(-dy, 0):Zk.shape[0] + min(-dy, 0), max(-dx, 0):Zk.shape[1] + min(-dx, 0)]
                    kenar |= np.abs(K_ - Zk) / Zk > a.kenar
            kn = kenar[v, u] & iyi
            say["pg_kenar_atilan"].append(int(kn.sum()))
            iyi &= ~kn
        if a.lidar_px > 0:
            Pc16 = L16 @ Rc.T + tc
            with np.errstate(divide="ignore", invalid="ignore"):
                u16 = np.round(Pc16[:, 0] * K[0, 0] / Pc16[:, 2] + K[0, 2])
                v16 = np.round(Pc16[:, 1] * K[1, 1] / Pc16[:, 2] + K[1, 2])
            ic16 = (Pc16[:, 2] > 0) & (u16 >= 0) & (u16 < W) & (v16 >= 0) & (v16 < H)
            im = np.full((H, W), 255, np.uint8)
            im[v16[ic16].astype(int), u16[ic16].astype(int)] = 0
            uz_px = cv2.distanceTransform(im, cv2.DIST_L2, 5)
            kn = iyi & (uz_px[v, u] > a.lidar_px)
            say["pg_lidar_px_atilan"].append(int(kn.sum()))
            iyi &= ~kn
        if ST is not None and a.stereo_gecerli:
            kn = iyi & ~(np.isfinite(ST[v, u]) & (ST[v, u] > 0))
            say["pg_stereo_atilan"].append(int(kn.sum()))
            iyi &= ~kn
        if shalka:
            kn = iyi & ~np.isin(rr % 4, list(shalka))
            say["pg_halka_atilan"].append(int(kn.sum()))
            iyi &= ~kn
        if a.sanal_uzaklik != "pg":
            kb = np.searchsorted([10.0, 20.0, 40.0], g, side="right")
            if a.sanal_uzaklik == "gercek":
                s = g.copy()
            elif a.sanal_uzaklik == "sapma":
                s = g + sapma[kb]
            elif a.sanal_uzaklik == "gurultu":
                ec = (s - g) - sapma[kb]
                rng = np.random.default_rng(a.tohum * 100000 + i)
                s2 = g.copy()
                for b in range(4):
                    m_ = np.flatnonzero(iyi & (kb == b))
                    s2[m_] = g[m_] + ec[rng.permutation(m_)]
                s = s2
            elif a.sanal_uzaklik == "ara":
                pass
            else:
                raise SystemExit("bilinmeyen --sanal_uzaklik")
            if a.sanal_uzaklik != "ara":
                iyi &= s > 0
        if a.duzlem_mutlak > 0 or a.duzlem_bagil > 0 or a.halka_arasi or a.sanal_uzaklik == "ara":
            kc = halka_komsu(L16, r16, az, rr)
            say["pg_komsu_yok"].append(int((iyi & ~kc["gec"]).sum()))
            iyi &= kc["gec"]
            gu = np.linalg.norm(L16[kc["uy"]], axis=1)
            gl = np.linalg.norm(L16[kc["ay"]], axis=1)
            if a.sanal_uzaklik == "ara":
                s = gu + (rr % 4) / 4.0 * (gl - gu)
                iyi &= s > 0
            X_ = o_ + d * s[:, None]
            menzil = np.linalg.norm(X_, axis=1)
            if a.halka_arasi:
                kn = iyi & ~((menzil >= np.minimum(gu, gl)) & (menzil <= np.maximum(gu, gl)))
                say["pg_halka_arasi_atilan"].append(int(kn.sum()))
                iyi &= ~kn
            if a.duzlem_mutlak > 0 or a.duzlem_bagil > 0:
                P4 = L16[np.stack([kc["us"], kc["ua"], kc["as"], kc["aa"]], 1)]          # (n, 4, 3)
                c4 = P4.mean(1)
                C4 = np.einsum("nki,nkj->nij", P4 - c4[:, None], P4 - c4[:, None])
                _, V4 = np.linalg.eigh(C4)
                nrm = V4[:, :, 0]
                uz = np.abs(np.einsum("ni,ni->n", X_ - c4, nrm))
                esik = a.duzlem_mutlak if a.duzlem_mutlak > 0 else a.duzlem_bagil * menzil
                kn = iyi & ~(uz <= esik)
                say["pg_duzlem_atilan"].append(int(kn.sum()))
                iyi &= ~kn
        if zpoz is not None:
            Rn, pn = zpoz.poz([tk])
            sk = []
            for tk_, PGk in pg_gecmis:
                Rk, pk = zpoz.poz([tk_])
                A_ = Rk[0].T @ Rn[0]
                al = (d @ A_.T) @ Rc[2]
                be = ((o_ @ Rn[0].T + pn[0] - pk[0]) @ Rk[0]) @ Rc[2] + tc[2]
                Xk = (o_ + d * s[:, None]) @ A_.T + Rk[0].T @ (pn[0] - pk[0])
                Pk = Xk @ Rc.T + tc
                with np.errstate(divide="ignore", invalid="ignore"):
                    uk = np.round(Pk[:, 0] * K[0, 0] / Pk[:, 2] + K[0, 2])
                    vk = np.round(Pk[:, 1] * K[1, 1] / Pk[:, 2] + K[1, 2])
                okk = iyi & (Pk[:, 2] > 0) & (uk >= 0) & (uk < W) & (vk >= 0) & (vk < H)
                Zk_ = np.full(len(s), np.nan)
                Zk_[okk] = PGk[vk[okk].astype(int), uk[okk].astype(int)]
                with np.errstate(divide="ignore", invalid="ignore"):
                    s_ = np.where(np.isfinite(Zk_) & (Zk_ > 0), (Zk_ - be) / al, np.nan)
                s_[~(s_ > 0)] = np.nan
                sk.append(s_)
            pg_gecmis.append((tk, PG))
            del pg_gecmis[:-3]
            if a.zamansal == "ortanca":
                if sk:
                    s = np.nanmedian(np.stack([s] + sk), axis=0)
            else:
                tut = np.zeros(len(s), bool)
                if len(sk) == 3:
                    S_ = np.stack(sk)
                    with np.errstate(invalid="ignore"):
                        tut = np.all(np.abs(S_ - s) / s < 0.03, axis=0)
                kn = iyi & ~tut
                say["pg_zamansal_atilan"].append(int(kn.sum()))
                iyi &= ~kn
        Xall = o_ + d * s[:, None]
        menzil = np.linalg.norm(Xall, axis=1)
        if a.sanal_enfazla > 0:
            uz = iyi & (menzil > a.sanal_enfazla)
            say["pg_sanal_uzak_atilan"].append(int(uz.sum()))
            iyi &= ~uz
        if a.seyrelt > 1:
            sec = np.zeros(len(iyi), bool)
            for k_ in np.unique(rr[iyi]):
                q = np.flatnonzero(iyi & (rr == k_))
                q = q[np.argsort(az[q], kind="stable")]
                sec[q[::a.seyrelt]] = True
            say["pg_seyrelt_atilan"].append(int((iyi & ~sec).sum()))
            iyi &= sec
        dm = iyi & np.isfinite(g)                                  # doğrulama: bag'e yazılan sanal noktalar
        dog.ekle(menzil[dm], g[dm])
        Xs = Xall[iyi]
        hs = (63 - rr[iyi]).astype(np.uint16)
        if a.sanal_zaman == "kendi":
            tv = tn[gi[iyi]] if gi is not None else ko.nokta_zamani(Xs, D.t_bas[i], D.t_son[i])
            Rt, pt = ekf.poz([tk])
            Xw = Xs @ Rt[0].T + pt[0]                              # L = sensore(., ekf, tk) tersi (tam tk)
            tb = np.round(tv / 0.001) * 0.001
            uq, inv = np.unique(tb, return_inverse=True)
            Rq, pq = ekf.poz(uq)
            Xs = np.einsum("nji,nj->ni", Rq[inv], Xw - pq[inv])
        else:
            tv = np.full(len(Xs), tk)
        # gerçek 16 kanal: ham konum, ham zaman
        xyz = np.concatenate([p[i16], Xs]).astype(np.float32)
        isn = p4[gi[iyi], 3] if kopya else np.full(len(Xs), -1000.0 if a.sanal_isaret else 0.0, np.float32)
        inten = np.concatenate([p4[i16, 3], isn])
        ring = np.concatenate([(63 - r[i16]).astype(np.uint16), hs])
        tt = np.concatenate([tn[i16] - D.t_bas[i], tv - D.t_bas[i]])
        so = np.argsort(tt, kind="stable")
        if a.sanal_zaman == "kendi" and gi is not None:              # K3 bag'i gibi: ham sıra, sonra zamana göre kararlı
            o1 = np.argsort(np.concatenate([i16, gi[iyi]]), kind="stable")
            so = o1[np.argsort(tt[o1], kind="stable")]
        bag_pg.yaz("/points_raw", o.bulut_msg(D.t_bas[i] + BAZ, "velodyne", xyz[so], inten[so], ring[so], tt[so], i),
                   int(round((D.t_son[i] + BAZ) * 1e9)))
        say["pg_nokta"].append(int(len(xyz)))
        say["pg_sanal"].append(int(len(Xs)))
        return xyz, Xs

    def ac_kare(i, p, p4, r, tn, tk, i16, ornekle=False):
        # --- z16x10
        gecmis.append((i, ko.dunyaya(p[i16], tn[i16], poz_ac), yeni16[r[i16]], p4[i16, 3],
                       np.c_[np.full(len(i16), i), np.arange(len(i16))]))
        gecmis[:] = [x for x in gecmis if x[0] > i - N_BIRIKIM]
        parca = [ko.sensore(x[1], poz_ac, tk) for x in reversed(gecmis)]   # en yeni önde
        pts = np.concatenate(parca)
        hr = np.concatenate([x[2] for x in reversed(gecmis)])
        it_ = np.concatenate([x[3] - (1000.0 if (a.eski_isaret and x is not gecmis[-1]) else 0.0) for x in reversed(gecmis)])
        kim = np.concatenate([x[4] for x in reversed(gecmis)])
        ref, ref_r = parca[0], gecmis[-1][2]
        gor = h.np_(h.pgm.visible_mask(xp.asarray(pts.astype(np.float32)), xp.asarray(ref.astype(np.float32)),
                                       xp.asarray(ref_r.astype(np.int32)), VIS_TAU, az_bins=AZ_BINS))
        say["ac_yeni_atilan"].append(int((~gor[:len(ref)]).sum()))  # en yeni taramadan atılan (pg.py'ye göre 0 olmalı)
        pts, hr, it_, kim = pts[gor], hr[gor], it_[gor], kim[gor]
        say["ac_voxel_oncesi"].append(int(len(pts)))
        say["ac_gor_atilan"].append(int((~gor).sum()))
        say["ac_tarama"].append(len(gecmis))
        if tara:
            if ornekle:
                tara_say["once"].append(int(len(pts)))
                for v in tara:
                    tara_say[v].append(int(len(voxel_sec(pts, v))))
            return pts
        if a.voxel > 0:
            k_ = voxel_sec(pts, a.voxel)
            pts, hr, it_, kim = pts[k_], hr[k_], it_[k_], kim[k_]
        if a.tekrar_say:
            for kare in np.unique(kim[:, 0]):
                m_ = kim[:, 0] == kare
                if kare not in tekrar:
                    nk = int((r % 4 == 0).sum()) if kare == i else len(gecmis[[x[0] for x in gecmis].index(kare)][4])
                    tekrar[kare] = (np.zeros(nk, np.int16), np.zeros(nk, np.int16))
                tekrar[kare][0][kim[m_, 1]] += 1
                sec3 = m_ & (np.arange(len(kim)) % 3 == 0)
                tekrar[kare][1][kim[sec3, 1]] += 1
        bag_ac.yaz("/points_raw", o.bulut_msg(tk + BAZ, "velodyne", pts.astype(np.float32), it_, hr.astype(np.uint16),
                                              np.zeros(len(pts), np.float32), i), int(round((D.t_son[i] + BAZ) * 1e9)))
        say["ac_nokta"].append(int(len(pts)))
        return pts

    t0 = time.time()
    for i in range(n):
        p4 = np.fromfile(f"{D.kok}/velodyne_points/data/{D.bas + i:010d}.bin", np.float32).reshape(-1, 4)
        p = p4[:, :3].astype(np.float64)
        r = ko.halkalar(p)
        assert r is not None, f"halka denetimi: kare {i}"
        tn = ko.nokta_zamani(p, D.t_bas[i], D.t_son[i])
        tk = D.t_tetik[i]
        m16 = r % 4 == 0
        i16 = np.flatnonzero(m16)
        if yap_pg or ornek:
            dw = ko.dunyaya(p, tn, ekf)
            L = ko.sensore(dw, ekf, tk)                            # tetik zamanındaki velo çerçevesi
        if yap_pg:
            xyz, Xs = pg_kare(i, p, p4, r, tn, tk, L, m16, i16)
        if yap_ac:
            pts = ac_kare(i, p, p4, r, tn, tk, i16, ornekle=bool(tara) and i % a.adim == 0)
        if i in ornek:
            np.savez_compressed(f"{cik}/ornek_{i}.npz", gercek64=L.astype(np.float32), r64=r.astype(np.int16),
                                gercek16=L[m16].astype(np.float32), pg_gercek16=L[i16].astype(np.float32),
                                pg_sanal=Xs.astype(np.float32), z16x10=pts.astype(np.float32), Rc=Rc, tc=tc, K=K, H=H, W=W,
                                goruntu=D.goruntu_yolu(i, "02"))
        if i % 200 == 0:
            print(f"  {i}/{n} {time.time() - t0:.0f} s: pg64 {len(xyz) if yap_pg else '-'} (sanal {len(Xs) if yap_pg else '-'}), "
                  f"z16x10 {len(pts) if yap_ac else '-'}", flush=True)


    if bag_pg:
        bag_pg.kapat()
    if bag_ac:
        bag_ac.kapat()
    if tara:
        out = {"adim": a.adim, "kare": len(tara_say["once"]), "poz": a.poz or "ekf",
               "voxel_oncesi_medyan": int(np.median(tara_say["once"])),
               "medyan": {str(v): int(np.median(tara_say[v])) for v in tara}}
        json.dump(out, open(f"{cik}/voxel_tara_{var}.json", "w"), indent=1)
        print("bitti " + json.dumps(out), flush=True)
        return
    kayit = dict(dizi=dz, kare=n, sure_s=round(time.time() - t0, 1))
    if yap_pg:
        gk, gd = np.sum(say["gizli_kamera"]), np.sum(say["gizli_dolu"])
        kayit["pg64"] = dict(nokta_medyan=int(np.median(say["pg_nokta"])), sanal_medyan=int(np.median(say["pg_sanal"])),
                             gizli_kamera_toplam=int(gk), dolu_toplam=int(gd), doldurma_orani=float(gd / max(gk, 1)),
                             pg_yok_orani=float(np.sum(say["gizli_pg_yok"]) / max(gk, 1)),
                             s_negatif_orani=float(np.sum(say["gizli_s_negatif"]) / max(gk, 1)),
                             pg_damga_fark_ms_enbuyuk=float(np.max(np.abs(say["pg_damga_fark_ms"]))))
        if a.sanal_enfazla > 0:
            kayit["pg64"].update(sanal_enfazla_m=a.sanal_enfazla, sanal_ortalama=float(np.mean(say["pg_sanal"])),
                                 sanal_en_az=int(np.min(say["pg_sanal"])), sanal_en_cok=int(np.max(say["pg_sanal"])),
                                 uzak_atilan_medyan=int(np.median(say["pg_sanal_uzak_atilan"])),
                                 uzak_atilan_toplam=int(np.sum(say["pg_sanal_uzak_atilan"])))
    if yap_ac:
        kayit["z16x10"] = dict(nokta_medyan=int(np.median(say["ac_nokta"])),
                               nokta_en_az=int(np.min(say["ac_nokta"])), nokta_en_cok=int(np.max(say["ac_nokta"])),
                               voxel_oncesi_medyan=int(np.median(say["ac_voxel_oncesi"])),
                               gor_atilan_orani=float(np.sum(say["ac_gor_atilan"]) / max(np.sum(say["ac_voxel_oncesi"]) + np.sum(say["ac_gor_atilan"]), 1)),
                               yeni_tarama_atilan_toplam=int(np.sum(say["ac_yeni_atilan"])),
                               tam_10_tarama_ilk_kare=int(next((k for k, x in enumerate(say["ac_tarama"]) if x == N_BIRIKIM), -1)),
                               poz=a.poz or "ekf", poz_cerceve=a.poz_cerceve if a.poz else "imu (EKF)", voxel_m=a.voxel)
    if a.tekrar_say and tekrar:
        tam = [k for k in tekrar if N_BIRIKIM - 1 <= k <= n - N_BIRIKIM]
        h0 = np.bincount(np.concatenate([tekrar[k][0] for k in tam]), minlength=N_BIRIKIM + 1)
        h1 = np.bincount(np.concatenate([tekrar[k][1] for k in tam]), minlength=N_BIRIKIM + 1)
        kayit["tekrar"] = dict(tarama=len(tam), bulut_hist=h0.tolist(), seyreltme3_hist=h1.tolist(),
                               bulut_ortalama=float((np.arange(len(h0)) * h0).sum() / h0.sum()),
                               seyreltme3_ortalama=float((np.arange(len(h1)) * h1).sum() / h1.sum()))
    if var and yap_pg:
        kayit["dogrulama"] = dog.ozet()
        if say["pg_kenar_atilan"]:
            kayit["pg64"]["kenar_atilan_toplam"] = int(np.sum(say["pg_kenar_atilan"]))
        for k_ in ("pg_lidar_px_atilan", "pg_stereo_atilan", "pg_duzlem_atilan", "pg_halka_arasi_atilan", "pg_halka_atilan",
                   "pg_seyrelt_atilan", "pg_zamansal_atilan", "pg_komsu_yok", "pg_dogrulama_eslesmeyen", "pg_sanal_uzak_atilan"):
            if say[k_]:
                kayit["pg64"][k_[3:] + "_toplam"] = int(np.sum(say[k_]))
        kayit["pg64"]["sanal_ortalama"] = float(np.mean(say["pg_sanal"]))
        if say["pg_denetim_fark"]:
            kayit["pg64"]["pg_denetim"] = dict(en_buyuk_fark_m=float(np.max(say["pg_denetim_fark"])),
                                              gecerlilik_farkli_piksel_toplam=int(np.sum(say["pg_denetim_gecerli_fark"])))
        kayit["secenekler"] = {k: v for k, v in vars(a).items() if k not in ("dizi", "varyant", "tur", "kare_sayisi", "ornek")}
    if var:
        kayit["varyant"] = var
        np.savez_compressed(f"{cik}/sayim_{var}.npz", **{k: np.array(v) for k, v in say.items() if v})
        json.dump(kayit, open(f"{cik}/kayit_{var}.json", "w"), indent=1, ensure_ascii=False)
        print("bitti " + json.dumps(kayit, ensure_ascii=False), flush=True)
        return
    kayit["dogrulama"] = dog.ozet()
    np.savez_compressed(f"{cik}/dogrulama.npz", kenar=KENAR, kutu=np.array([k[0] for k in KUTU]),
                        deger=np.array([dog.v[k[0]] for k in KUTU]), **{k: np.array(v) for k, v in say.items()})
    json.dump(kayit, open(f"{cik}/kayit.json", "w"), indent=1, ensure_ascii=False)
    print("bitti " + json.dumps(kayit, ensure_ascii=False), flush=True)


def halka_komsu(L16, r16, az, rr, en_fazla=0.5):
    """Her sanal nokta (halka rr, 0 = en üst; azimut az, °) için üstteki (rr − rr % 4) ve alttaki (+4) gerçek halkada
    azimutça kuşatan iki nokta (sol/sağ) ve en yakını (L16 indisleri). gec: iki halkada da kuşatan noktalar ≤ en_fazla°."""
    n = len(az)
    out = {k: np.zeros(n, np.int64) for k in ("us", "ua", "as", "aa", "uy", "ay")}
    gec = {"u": np.zeros(n, bool), "a": np.zeros(n, bool)}
    az16 = ko.azimut(L16)
    ust = rr - rr % 4
    for R in range(0, 64, 4):
        idx = np.flatnonzero(r16 == R)
        if len(idx) < 2:
            continue
        o_ = np.argsort(az16[idx], kind="stable")
        ids, azs = idx[o_], az16[idx][o_]
        for rol, hedef in (("u", ust == R), ("a", ust + 4 == R)):
            q = np.flatnonzero(hedef)
            if not len(q):
                continue
            j = np.clip(np.searchsorted(azs, az[q]), 1, len(azs) - 1)
            dsol, dsag = az[q] - azs[j - 1], azs[j] - az[q]
            out[rol + "s"][q], out[rol + "a"][q] = ids[j - 1], ids[j]
            out[rol + "y"][q] = np.where(np.abs(dsol) <= np.abs(dsag), ids[j - 1], ids[j])
            gec[rol][q] = (np.abs(dsol) <= en_fazla) & (np.abs(dsag) <= en_fazla)
    out["gec"] = gec["u"] & gec["a"]
    return out


SABIT_ADIM = 0.18                          # HDL-64E azimut adımı (°)


def sabit_desen(PG, L, r, Rc, tc, K, H, W, dongu=4):
    """Gizli 48 halkanın ışınları: lazer k için köken (0, 0, h_k), h_k = c_k·π/180 m, yükselme θ_k (k_ortak.KACIK_THETA /
    KACIK_C: yükselme ≈ θ_k + c_k / uzaklık), azimut −70..70° 0.18° adımla. Işın boyunca t: piksel PG'den, t = (Z − t_z −
    (R o)_z) / (R u)_z, piksel yeni noktadan (dongu kez). Doğrulama: aynı halkanın deskew'li gerçek noktalarından azimutça
    0.09° içindeki en yakını (g = onun uzaklığı)."""
    kl = np.array([k for k in range(64) if k % 4 != 0])
    azg = np.arange(-70.0, 70.0 + 1e-9, SABIT_ADIM)
    rr = np.repeat(kl, len(azg))
    az = np.tile(azg, len(kl))
    th = np.radians(ko.KACIK_THETA[rr])
    ar = np.radians(az)
    d = np.stack([np.cos(th) * np.cos(ar), np.cos(th) * np.sin(ar), np.sin(th)], 1)
    o_ = np.zeros_like(d)
    o_[:, 2] = np.radians(ko.KACIK_C[rr])
    t = np.full(len(d), 20.0)
    iyi = np.ones(len(d), bool)
    u = v = np.zeros(len(d), int)
    for _ in range(dongu):
        X = o_ + d * t[:, None]
        Pc = X @ Rc.T + tc
        with np.errstate(divide="ignore", invalid="ignore"):
            uf = np.round(Pc[:, 0] * K[0, 0] / Pc[:, 2] + K[0, 2])
            vf = np.round(Pc[:, 1] * K[1, 1] / Pc[:, 2] + K[1, 2])
        ic = iyi & (Pc[:, 2] > 0) & (uf >= 0) & (uf < W) & (vf >= 0) & (vf < H)
        u = np.where(ic, uf, 0).astype(int)
        v = np.where(ic, vf, 0).astype(int)
        Z = np.where(ic, PG[v, u], np.nan).astype(np.float64)
        with np.errstate(divide="ignore", invalid="ignore"):
            t_ = (Z - tc[2] - (o_ @ Rc[2])) / (d @ Rc[2])
        if _ == 0:
            aday = int(ic.sum())
            pg_yok = int((ic & ~(np.isfinite(Z) & (Z > 0))).sum())
        iyi = ic & np.isfinite(t_) & (t_ > 0)
        t = np.where(iyi, t_, 20.0)
    keep = np.flatnonzero(iyi)
    rr, az, d, o_, u, v, t = rr[keep], az[keep], d[keep], o_[keep], u[keep], v[keep], t[keep]
    g = np.full(len(keep), np.nan)
    azL = ko.azimut(L)
    for k in kl:
        q = np.flatnonzero(rr == k)
        idx = np.flatnonzero(r == k)
        if not len(q) or len(idx) < 2:
            continue
        o2 = np.argsort(azL[idx], kind="stable")
        ids, azs = idx[o2], azL[idx][o2]
        j = np.clip(np.searchsorted(azs, az[q]), 1, len(azs) - 1)
        jj = np.where(np.abs(az[q] - azs[j - 1]) <= np.abs(azs[j] - az[q]), j - 1, j)
        ok = np.abs(azs[jj] - az[q]) <= SABIT_ADIM / 2
        g[q[ok]] = np.linalg.norm(L[ids[jj[ok]]], axis=1)
    return dict(rr=rr, az=az, o=o_, d=d, u=u, v=v, s=t, iyi=np.ones(len(keep), bool), g=g, aday=aday, pg_yok=pg_yok)


def voxel_sec(pts, v):
    """Her v m'lik küp voxel'de dizideki ilk noktanın indisi (artan sırada)."""
    k = np.floor(pts / v).astype(np.int64) + (1 << 20)
    anahtar = (k[:, 0] << 42) | (k[:, 1] << 21) | k[:, 2]
    _, ilk = np.unique(anahtar, return_index=True)
    return np.sort(ilk)


if __name__ == "__main__":
    main()

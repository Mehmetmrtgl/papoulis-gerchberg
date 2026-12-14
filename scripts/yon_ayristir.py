#!/usr/bin/env python3
"""Yön hatası ayrıştırması: dönüş yönüne (sol/sağ) ve düzlere göre; birikim; ZED jiroskobunun z sapması.

Aşama 2 kolları için (varsayılan pg_son, zed, pg). Bölümler ve tanımlar bolum_degerlendir.py'ninkiler (2 m GPS
parçası, dönüş eşiği 5 °/s, pay 1); bu betik yalnız onların parça düzeyindeki değerlerini yeniden hesaplar ve
bolum_listesi.csv ile denetler (aynı değilse durur).

Kullanım (container'da; --bag ve --bilgi rosbag2_py ister):
  python3 -I /app/scripts/yon_ayristir.py [--kollar pg_son zed pg] [--bag /citrus/01_13B_Jackal] [--bilgi]
                                          [--json çıktı] <koşu klasörü> [...]
  --bilgi: kare başına inlier ve matches (odom_info_lite, <koşu>/odom) sol U, sağ U ve düz bölümlerde.

Tanımlar:
  dphi: bölüm boyunca biriken yön hatası (°, + saat yönü tersi), Γ: GPS'in aynı bölümdeki yön değişimi.
  U dönüşü: |Γ| >= 90°; sol: Γ > 0, sağ: Γ < 0. Küçük dönüş: dönüş bölümü, |Γ| < 90°. Düz: dönüş olmayan bölüm.
  Dönüş modeli (her kol ve koşu, bütün dönüş bölümleri): dphi = s·Γ + b, en küçük kareler. s: dönüş ölçek hatası
  (dönüş oranı − 1; yöne göre işaret değiştirir), b: dönüş başına yönden bağımsız sapma (° / dönüş).
  Birikim Φ_k = Σ_{j<=k} δ_j (parça parça biriken yön hatası). Hizalama sabit bir dönmeyi soğurduğu için Φ'nin yol
  ağırlıklı standart sapması verilir (σΦ); son değer Φ_son = bütün dphi'lerin toplamı.
  Bileşenler (dönüş bölümlerinde parça başına): ölçek s·Δψ_parça, sapma b / bölümün parça sayısı, kalan = δ − ikisi.
  Karşı-olgusal yalnız-yön APE: bolum_degerlendir.yapay_ape ile, GPS parçalarına yalnız seçilen yön hataları
  uygulanır (uzunluk hatası yok), yeniden hizalanır, çapalardaki yatay APE.
  Jiroskop z sapması (ZED IMU'sunun açısal hızı base_link'te, zed_imu_govde=true dönüşümüyle), üç kestirim:
  (1) robot dururken (tekerlek odometrisi |v| < 0.02 m/s, |ω| < 0.02 rad/s, en az 1 s, iki uçtan 0.2 s pay; imu_kontrol.py
  ile aynı) ortalama; (2) düz bölümlerde (en az 3 parça) jiroskobun tümlevi − GPS'in parça yönü değişimi, süreye bölünüp
  süreyle ağırlıklı ortalanır (düzde dönüş küçük, ölçek hatası etkisiz); (3) aynısı bütün kayıtta. Ayrıca ZED SDK'nın
  yayınladığı yönelimin (RTAB-Map'in dönme tahmini için kullandığı) dururken yaw kayması.
  Dönüş yerleri: U dönüşü orta noktalarının sıra eksenindeki konumu (sıra ekseni: 10 m'den uzun düzlerin yönü, 180°
  katlanarak ortalanır); işaret hangi tarla ucunda olduğunu gösterir.
"""
import argparse
import csv
import importlib.util
import itertools
import json
import os
import sys

if sys.flags.isolated:  # -I ile çalışınca ROS paketleri yalnız PYTHONPATH'te
    sys.path[:0] = [p for p in os.environ.get("PYTHONPATH", "").split(":") if p]
BURASI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, BURASI)

import numpy as np  # noqa: E402

import bolum_degerlendir as bd  # noqa: E402
from faz2_ozet import isaret_p, permutasyon_p  # noqa: E402

A = argparse.Namespace(esik=5.0, parca=2.0, pay=1, tmax=0.05, bosluk=0.5, dizin="degerlendirme")


def parcalar(d, kol, gps, B, a=A):
    """bolum_degerlendir.kol_degerlendir'in parça adımları, aynı tanımlarla; parça düzeyindeki diziler."""
    tg, PG3 = gps[:, 0], gps[:, 1:4]
    e = bd.tum_oku(os.path.join(d, f"rtabmap_{kol}_odom.tum"))
    e = e[~np.all(e[:, 1:4] == 0.0, axis=1)]
    te, PE3 = e[:, 0], e[:, 1:4]
    i, j = bd.eslestir(tg, te, a.tmax)
    R, t = bd.umeyama(PE3[j], PG3[i])
    PEh = (R @ PE3.T).T + t
    tk, GA, g, lg, psi, dpsi, don = (B[k] for k in ("tk", "GA", "g", "lg", "psi", "dpsi", "don"))
    m = np.clip(np.searchsorted(te, tk), 1, len(te) - 1)
    capa_ok = (tk >= te[0]) & (tk <= te[-1]) & (te[m] - te[m - 1] <= a.bosluk)
    EA = np.stack([np.interp(tk, te, PEh[:, 0]), np.interp(tk, te, PEh[:, 1])], axis=1)
    p_ok = capa_ok[:-1] & capa_ok[1:]
    bas, son = int(np.argmax(p_ok)), int(len(p_ok) - np.argmax(p_ok[::-1]))
    sl = slice(bas, son)
    g_, lg_, don_, ok_ = g[sl], lg[sl], don[sl], p_ok[sl]
    o = np.diff(EA, axis=0)[sl]
    lo = np.hypot(o[:, 0], o[:, 1])
    phi = bd.sar(np.arctan2(o[:, 1], o[:, 0]) - psi[sl])
    phi = np.where(ok_, phi, np.nan)
    for n in range(len(phi)):
        if np.isnan(phi[n]):
            phi[n] = phi[n - 1] if n > 0 else 0.0
    r = np.where(ok_, lo / np.maximum(lg_, 1e-9), 1.0)
    delta = np.r_[0.0, bd.sar(np.diff(phi))]
    dpsi_ = np.r_[0.0, dpsi[sl][1:]]
    return dict(GA=GA[bas:son + 1], g=g_, r=r, delta=delta, phi0=phi[0], don=don_, dpsi=dpsi_,
                t=tk[bas:son + 1] - tg[0], lg=lg_, ok=ok_)


def bolumler(P):
    """Bölümler: (b0, b1, tür, Γ°, dphi°, süre s, yol m); tür: sol, sag, kucuk, duz."""
    L = []
    for b0, b1 in bd.kosular(P["don"]):
        G = float(np.degrees(P["dpsi"][b0:b1].sum()))
        dp = float(np.degrees(P["delta"][b0:b1].sum()))
        if P["don"][b0]:
            tur = ("sol" if G > 0 else "sag") if abs(G) >= 90.0 else "kucuk"
        else:
            tur = "duz"
        L.append((b0, b1, tur, G, dp, float(P["t"][b1] - P["t"][b0]), float(P["lg"][b0:b1][P["ok"][b0:b1]].sum())))
    return L


def denetle(ad, kol, L, d):
    """Yeniden hesaplanan bölümler bolum_listesi.csv ile aynı mı (Γ ve dphi, 0.01° yuvarlamayla)?"""
    satir = [r for r in csv.DictReader(open(os.path.join(d, "bolum_listesi.csv"))) if r["kol"] == kol]
    if len(satir) != len(L):
        sys.exit(f"{ad} {kol}: bölüm sayısı farklı ({len(L)} / {len(satir)})")
    for (b0, b1, tur, G, dp, *_), r in zip(L, satir):
        if abs(G - float(r["gps_aci_derece"])) > 0.011 or abs(dp - float(r["dphi_derece"])) > 0.011:
            sys.exit(f"{ad} {kol} bölüm {r['no']}: Γ {G:.2f}/{r['gps_aci_derece']}, dphi {dp:.2f}/{r['dphi_derece']}")


def model(L, se=False):
    """Dönüş bölümlerinde dphi = s·Γ + b (en küçük kareler); se=True ile dönüşler arası saçılmadan standart hatalar."""
    D = np.array([(G, dp) for _b0, _b1, tur, G, dp, *_ in L if tur != "duz"])
    X = np.stack([D[:, 0], np.ones(len(D))], axis=1)
    (s, b), *_ = np.linalg.lstsq(X, D[:, 1], rcond=None)
    if not se:
        return float(s), float(b)
    e = D[:, 1] - X @ np.array([s, b])
    C = np.linalg.inv(X.T @ X) * (e @ e) / (len(D) - 2)
    return float(s), float(b), float(np.sqrt(C[0, 0])), float(np.sqrt(C[1, 1]))


def bilesenler(P, L, s, b):
    """Parça başına yön hatası bileşenleri: ölçek, sapma, dönüş kalanı, düz."""
    n = len(P["delta"])
    olc, sap, kal, duz = (np.zeros(n) for _ in range(4))
    for b0, b1, tur, *_ in L:
        sl = slice(b0, b1)
        if tur == "duz":
            duz[sl] = P["delta"][sl]
        else:
            olc[sl] = s * P["dpsi"][sl]                             # s boyutsuz, Δψ radyan
            sap[sl] = np.radians(b) / (b1 - b0)
            kal[sl] = P["delta"][sl] - olc[sl] - sap[sl]
    return dict(olcek=olc, sapma=sap, kalan=kal, duz=duz)


def sigma_phi(delta, w):
    """Φ'nin yol ağırlıklı standart sapması (°)."""
    F = np.degrees(np.cumsum(delta))
    mu = np.sum(w * F) / np.sum(w)
    return float(np.sqrt(np.sum(w * (F - mu) ** 2) / np.sum(w)))


def yalniz_yon_ape(P, delta):
    n = len(delta)
    return float(bd.yapay_ape(P["GA"], P["g"], P["r"], delta, P["phi0"], np.ones(n, bool), np.zeros(n, bool)))


def kol_isle(klasor, kol, gps, B):
    d = os.path.join(klasor, A.dizin)
    ad = os.path.basename(os.path.normpath(klasor))
    P = parcalar(d, kol, gps, B)
    L = bolumler(P)
    denetle(ad, kol, L, d)
    s, b, s_se, b_se = model(L, se=True)
    C = bilesenler(P, L, s, b)
    w = np.where(P["ok"], P["lg"], 0.0)
    GA = P["GA"]
    out = dict(kosu=ad, kol=kol, s=s, b=b, s_se=s_se, b_se=b_se,
               bolumler=[dict(tur=x[2], G=x[3], dphi=x[4], sure=x[5], yol=x[6], t=float(P["t"][x[0]]),
                              x=float(GA[x[0]:x[1] + 1, 0].mean()), y=float(GA[x[0]:x[1] + 1, 1].mean()),
                              dx=float(GA[x[1], 0] - GA[x[0], 0]), dy=float(GA[x[1], 1] - GA[x[0], 1])) for x in L])
    for tur in ("sol", "sag", "kucuk", "duz"):
        v = np.array([x[4] for x in L if x[2] == tur])
        out[f"n_{tur}"] = int(len(v))
        out[f"ort_{tur}"] = float(v.mean()) if len(v) else float("nan")
        out[f"top_{tur}"] = float(v.sum()) if len(v) else 0.0
    yol_duz = sum(x[6] for x in L if x[2] == "duz")
    out["duz_net_100m"] = out["top_duz"] / yol_duz * 100
    out["duz_mutlak_100m"] = float(np.sum([abs(x[4]) for x in L if x[2] == "duz"]) / yol_duz * 100)
    U = [x for x in L if x[2] in ("sol", "sag")]
    out["u_eksik"] = float(np.mean([x[4] * np.sign(x[3]) for x in U]))     # < 0: dönüşler eksik ölçülüyor
    out["phi_son"] = float(np.degrees(P["delta"].sum()))
    out["sigma_phi"] = sigma_phi(P["delta"], w)
    for k, v in C.items():
        out[f"sigma_{k}"] = sigma_phi(v, w)
    tam = yalniz_yon_ape(P, P["delta"])
    out["ape_yon"] = tam
    out["ape_yon_sapmasiz"] = yalniz_yon_ape(P, P["delta"] - C["sapma"])
    out["ape_yon_olceksiz"] = yalniz_yon_ape(P, P["delta"] - C["olcek"])
    out["ape_yon_yalniz_sapma"] = yalniz_yon_ape(P, C["sapma"])
    out["ape_yon_yalniz_olcek"] = yalniz_yon_ape(P, C["olcek"])
    out["ape_yon_yalniz_duz"] = yalniz_yon_ape(P, C["duz"])
    out["ape_yon_yalniz_kalan"] = yalniz_yon_ape(P, C["kalan"])
    # Rastlantı ölçüsü: kalanlar (model dışı dönüş + düz bölüm dphi'leri) rastgele işaretli olsaydı Φ_son'un dağılımı
    res = np.array([x[4] - (s * x[3] + b) if x[2] != "duz" else x[4] for x in L])
    out["kalan_sd"] = float(res.std(ddof=1))
    out["kalan_toplam"] = float(res.sum())
    out["kalan_rw_sd"] = float(np.sqrt(np.sum(res ** 2)))        # işaretler rastgele olsaydı Σ'nın standart sapması
    out["kalan_r1"] = float(np.corrcoef(res[:-1], res[1:])[0, 1])  # ardışık bölümlerin kalanları arasında korelasyon
    out["sol_arti"] = int(sum(x[4] > 0 for x in L if x[2] == "sol"))
    out["sag_arti"] = int(sum(x[4] > 0 for x in L if x[2] == "sag"))
    # ölçek bileşeninin Φ'si: ardışık dönüşler ters yönlü olunca sınırlı kalır
    Fo = np.degrees(np.cumsum(C["olcek"]))
    Fs = np.degrees(np.cumsum(C["sapma"]))
    out["olcek_phi_aralik"] = [float(Fo.min()), float(Fo.max())]
    out["sapma_phi_aralik"] = [float(Fs.min()), float(Fs.max())]
    return out


def inlier_turlere_gore(klasor, kollar, sonuc, t0):
    """odom_info_lite: sol U, sağ U ve düz bölümlerdeki karelerin ortalama inlier ve matches sayısı."""
    from faz2_ozet import odom_bilgi_oku
    ad = os.path.basename(os.path.normpath(klasor))
    O = odom_bilgi_oku(os.path.join(klasor, "odom"))
    for kol in kollar:
        x = next(y for y in sonuc if y["kosu"] == ad and y["kol"] == kol)
        o = O[kol]
        t = o[:, 0] - t0
        for tur in ("sol", "sag", "duz"):
            m = np.zeros(len(t), bool)
            for bb in x["bolumler"]:
                if bb["tur"] == tur:
                    m |= (t >= bb["t"]) & (t < bb["t"] + bb["sure"])
            ok = m & (o[:, 1] == 0)
            x[f"inlier_{tur}"] = float(o[ok, 3].mean())
            x[f"matches_{tur}"] = float(o[ok, 4].mean())


def jiroskop(bag):
    """ZED IMU'sunun dururken z açısal hızı (base_link) ve SDK yöneliminin dururken yaw kayması."""
    import rosbag2_py
    import yaml
    from nav_msgs.msg import Odometry
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Imu
    spec = importlib.util.spec_from_file_location("imu_kontrol", os.path.join(BURASI, "imu_kontrol.py"))
    ik = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(ik)
    spec = importlib.util.spec_from_file_location("citrusfarm_tf", ik.LAUNCH)
    tf = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(tf)
    R = ik.zincir(list(tf.TRANSFORMS) + [tf.ZED_IMU_GOVDE], "zed2i_imu_link")

    depo = yaml.safe_load(open(os.path.join(bag, "metadata.yaml")))["rosbag2_bagfile_information"]["storage_identifier"]
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id=depo), rosbag2_py.ConverterOptions("cdr", "cdr"))
    r.set_filter(rosbag2_py.StorageFilter(topics=[ik.IMU, ik.ODOM, ik.GPS]))
    imu, odo, gp = [], [], []
    while r.has_next():
        t, dat, _ = r.read_next()
        if t == ik.IMU:
            m = deserialize_message(dat, Imu)
            w, q = m.angular_velocity, m.orientation
            imu.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, w.x, w.y, w.z, q.x, q.y, q.z, q.w))
        elif t == ik.ODOM:
            m = deserialize_message(dat, Odometry)
            odo.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.twist.twist.linear.x, m.twist.twist.angular.z))
        else:
            m = deserialize_message(dat, Odometry)
            q = m.pose.pose.position
            gp.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, q.x, q.y, q.z))
    imu, odo, gp = (np.array(x)[np.argsort(np.array(x)[:, 0], kind="stable")] for x in (imu, odo, gp))
    g0 = gp[0, 0]
    wb = imu[:, 1:4] @ R.T
    ara = ik.duragan_araliklar(odo)
    sat = []
    for t0, t1 in ara:
        m = (imu[:, 0] >= t0) & (imu[:, 0] <= t1)
        if m.sum() < 20:
            continue
        # SDK yönelimi: aralığın başı ile sonu arasındaki göreli dönme, base_link z ekseni etrafındaki bileşeni
        q0, q1 = imu[m][0, 4:8], imu[m][-1, 4:8]
        R0, R1 = ik.quat_rot(*q0), ik.quat_rot(*q1)
        Rrel = R0.T @ R1                                          # IMU çerçevesinde
        aci = np.arccos(np.clip((np.trace(Rrel) - 1) / 2, -1, 1))
        if aci > 1e-9:
            eks = np.array([Rrel[2, 1] - Rrel[1, 2], Rrel[0, 2] - Rrel[2, 0], Rrel[1, 0] - Rrel[0, 1]]) / (2 * np.sin(aci))
            rv = R @ (eks * aci)                                  # base_link'te dönme vektörü
        else:
            rv = np.zeros(3)
        sat.append((t0 - g0, t1 - t0, float(wb[m, 2].mean()), float(wb[m, 2].std()), int(m.sum()), float(rv[2]) / (t1 - t0)))
    S = np.array(sat)
    w = S[:, 1]
    ort = float(np.sum(w * S[:, 2]) / np.sum(w))
    # aralıklar arası saçılmadan standart hata (ağırlıklı)
    neff = np.sum(w) ** 2 / np.sum(w ** 2)
    sd_ara = float(np.sqrt(np.sum(w * (S[:, 2] - ort) ** 2) / np.sum(w)))
    yari = S[:, 0] < np.median(S[:, 0])
    sdk = float(np.sum(w * S[:, 5]) / np.sum(w))

    # GPS'e göre: jiroskobun tümlevi − GPS yön değişimi, düz bölümlerde ve bütün kayıtta (ölçek hatası düzde etkisiz)
    B = bd.gps_bolumle(gp[:, 0], gp[:, 1:4], A)
    tm = (B["tk"][:-1] + B["tk"][1:]) / 2
    psi = np.unwrap(B["psi"])

    def tumlev(t0, t1):
        m = (imu[:, 0] >= t0) & (imu[:, 0] <= t1)
        return float(np.sum((wb[m, 2][1:] + wb[m, 2][:-1]) / 2 * np.diff(imu[m, 0])))
    dz = []
    for b0, b1 in bd.kosular(B["don"]):
        if B["don"][b0] or b1 - b0 < 3:
            continue
        dt = tm[b1 - 1] - tm[b0]
        dz.append((tm[b0] - g0, dt, (tumlev(tm[b0], tm[b1 - 1]) - (psi[b1 - 1] - psi[b0])) / dt))
    dz = np.array(dz)
    wd = dz[:, 1]
    dz_ort = float(np.sum(wd * dz[:, 2]) / np.sum(wd))
    dz_sd = float(np.sqrt(np.sum(wd * (dz[:, 2] - dz_ort) ** 2) / np.sum(wd)))
    dz_neff = np.sum(wd) ** 2 / np.sum(wd ** 2)
    yari_d = dz[:, 0] < np.median(dz[:, 0])
    T = tm[-1] - tm[0]
    tum_kayit = (tumlev(tm[0], tm[-1]) - (psi[-1] - psi[0])) / T
    return dict(duz_bolum=len(dz), duz_s=float(wd.sum()), duz_der_s=float(np.degrees(dz_ort)),
                duz_se_der_s=float(np.degrees(dz_sd / np.sqrt(dz_neff))),
                duz_ilk_yari_der_s=float(np.degrees(np.sum(wd[yari_d] * dz[yari_d, 2]) / np.sum(wd[yari_d]))),
                duz_son_yari_der_s=float(np.degrees(np.sum(wd[~yari_d] * dz[~yari_d, 2]) / np.sum(wd[~yari_d]))),
                tum_kayit_der_s=float(np.degrees(tum_kayit)), tum_kayit_s=float(T),
                gps_net_der=float(np.degrees(psi[-1] - psi[0])),
                aralik=len(S), toplam_s=float(w.sum()), ort_rad_s=ort, ort_der_s=float(np.degrees(ort)),
                se_der_s=float(np.degrees(sd_ara / np.sqrt(neff))), sd_ara_der_s=float(np.degrees(sd_ara)),
                ilk_yari_der_s=float(np.degrees(np.sum(w[yari] * S[yari, 2]) / np.sum(w[yari]))),
                son_yari_der_s=float(np.degrees(np.sum(w[~yari] * S[~yari, 2]) / np.sum(w[~yari]))),
                sdk_yaw_kayma_der_s=float(np.degrees(sdk)),
                araliklar=[dict(t=float(x[0]), sure=float(x[1]), wz_der_s=float(np.degrees(x[2])),
                                sdk_der_s=float(np.degrees(x[5]))) for x in S])


def ozet_yaz(sonuc, kollar, jiro):
    K = sonuc
    kos = sorted({x["kosu"] for x in K})

    def deg(kol, alan):
        return np.array([next(x[alan] for x in K if x["kosu"] == k and x["kol"] == kol) for k in kos])

    def f(v, b=2):
        return f"{v.mean():+.{b}f} [{v.min():+.{b}f}, {v.max():+.{b}f}]"

    print(f"{len(kos)} koşu: {', '.join(kos)}. Değerler: ortalama [en az, en çok]; açılar °, + saat yönü tersi.\n")
    x0 = next(x for x in K if x["kol"] == kollar[0])
    sira = "".join({"sol": "L", "sag": "R"}[b["tur"]] for b in x0["bolumler"] if b["tur"] in ("sol", "sag"))
    GL = sum(b["G"] for b in x0["bolumler"] if b["tur"] == "sol")
    GR = sum(b["G"] for b in x0["bolumler"] if b["tur"] == "sag")
    Gk = sum(b["G"] for b in x0["bolumler"] if b["tur"] == "kucuk")
    print(f"Rota ({x0['kosu']}): U dönüşü sırası {sira} ({sira.count('L')} sol, {sira.count('R')} sağ; art arda aynı yön "
          f"{sum(a == b for a, b in zip(sira, sira[1:]))} kez). ΣΓ sol {GL:+.1f}, sağ {GR:+.1f}, küçük {Gk:+.1f}; "
          f"net {GL + GR + Gk:+.1f}°")
    usure = [b["sure"] for b in x0["bolumler"] if b["tur"] in ("sol", "sag")]
    dsure = sum(b["sure"] for b in x0["bolumler"] if b["tur"] == "duz")
    # sıra ekseni: 10 m'den uzun düz bölümlerin yönü, 180° katlanarak (açı ikiye katlanıp) yol ağırlıklı ortalanır
    dz = [bb for bb in x0["bolumler"] if bb["tur"] == "duz" and bb["yol"] > 10]
    a2 = np.array([2 * np.arctan2(bb["dy"], bb["dx"]) for bb in dz])
    w2 = np.array([bb["yol"] for bb in dz])
    sira_aci = np.arctan2(np.sum(w2 * np.sin(a2)), np.sum(w2 * np.cos(a2))) / 2
    eks = np.array([np.cos(sira_aci), np.sin(sira_aci)])
    xy = np.array([(bb["x"], bb["y"]) for bb in x0["bolumler"]])
    U_ = [bb for bb in x0["bolumler"] if bb["tur"] in ("sol", "sag")]
    poz = {tur: [float((np.array([bb["x"], bb["y"]]) - xy.mean(0)) @ eks) for bb in U_ if bb["tur"] == tur] for tur in ("sol", "sag")}
    print(f"Dönüş yerleri, sıra ekseninde (m, bütün bölüm orta noktalarının ortalaması 0): sol U {min(poz['sol']):+.0f} … "
          f"{max(poz['sol']):+.0f}, sağ U {min(poz['sag']):+.0f} … {max(poz['sag']):+.0f}")
    print(f"U dönüşü süresi ortalama {np.mean(usure):.1f} s (en az {min(usure):.1f}, en çok {max(usure):.1f}); "
          f"düzlerin toplam süresi {dsure:.0f} s\n")

    print("1) Bölüm başına yön hatası, dönüş yönüne göre")
    print(f"{'kol':7s} | {'U sol ort dphi':>22s} | {'U sağ ort dphi':>22s} | {'dphi·işaret(Γ) (U)':>22s} | "
          f"{'küçük dönüş ort':>22s} | {'düz ort dphi':>22s} | {'düz net °/100 m':>22s} | {'düz mutlak °/100 m':>22s}")
    for kol in kollar:
        print(f"{kol:7s} | {f(deg(kol, 'ort_sol')):>22s} | {f(deg(kol, 'ort_sag')):>22s} | {f(deg(kol, 'u_eksik')):>22s} | "
              f"{f(deg(kol, 'ort_kucuk')):>22s} | {f(deg(kol, 'ort_duz')):>22s} | {f(deg(kol, 'duz_net_100m')):>22s} | "
              f"{f(deg(kol, 'duz_mutlak_100m')):>22s}")
    print("\n2) Dönüş modeli dphi = s·Γ + b ve toplamlar (koşu başına Σ dphi)")
    print(f"{'kol':7s} | {'s (%)':>22s} | {'b (°/dönüş)':>22s} | {'Σ U sol':>22s} | {'Σ U sağ':>22s} | {'Σ küçük':>22s} | "
          f"{'Σ düz':>22s} | {'Φ_son':>22s}")
    for kol in kollar:
        print(f"{kol:7s} | {f(deg(kol, 's') * 100, 3):>22s} | {f(deg(kol, 'b'), 3):>22s} | {f(deg(kol, 'top_sol'), 1):>22s} | "
              f"{f(deg(kol, 'top_sag'), 1):>22s} | {f(deg(kol, 'top_kucuk'), 1):>22s} | {f(deg(kol, 'top_duz'), 1):>22s} | "
              f"{f(deg(kol, 'phi_son'), 1):>22s}")
    print("\n   Koşu içinde, dönüşler arası saçılmadan (U ve küçük dönüşler; her dönüş ayrı bir yer):")
    for kol in kollar:
        print(f"   {kol:7s}: b {f(deg(kol, 'b'), 3)} °/dönüş, SE {deg(kol, 'b_se').mean():.3f} (b/SE ort {np.mean(deg(kol, 'b') / deg(kol, 'b_se')):+.1f}); "
              f"s {f(deg(kol, 's') * 100, 3)} %, SE {100 * deg(kol, 's_se').mean():.3f}; "
              f"dphi > 0 olan sol U {deg(kol, 'sol_arti').mean():.1f}/{deg(kol, 'n_sol').mean():.0f}, "
              f"sağ U {deg(kol, 'sag_arti').mean():.1f}/{deg(kol, 'n_sag').mean():.0f}")
    print("\n3) Birikim: Φ'nin yol ağırlıklı standart sapması σΦ (°), bileşenlerinkiyle; bileşenlerin Φ aralığı")
    print(f"{'kol':7s} | {'σΦ':>20s} | {'ölçek':>20s} | {'sapma':>20s} | {'dönüş kalanı':>20s} | {'düz':>20s} | "
          f"{'ölçek Φ aralığı':>18s} | {'sapma Φ aralığı':>18s}")
    for kol in kollar:
        oa = np.array([next(x["olcek_phi_aralik"] for x in K if x["kosu"] == k and x["kol"] == kol) for k in kos])
        sa = np.array([next(x["sapma_phi_aralik"] for x in K if x["kosu"] == k and x["kol"] == kol) for k in kos])
        print(f"{kol:7s} | {f(deg(kol, 'sigma_phi')):>20s} | {f(deg(kol, 'sigma_olcek')):>20s} | {f(deg(kol, 'sigma_sapma')):>20s} | "
              f"{f(deg(kol, 'sigma_kalan')):>20s} | {f(deg(kol, 'sigma_duz')):>20s} | "
              f"{oa[:, 0].mean():+6.1f} … {oa[:, 1].mean():+6.1f}    | {sa[:, 0].mean():+6.1f} … {sa[:, 1].mean():+6.1f}")
    print("\n4) Karşı-olgusal yalnız-yön yatay APE (m): yalnız seçilen yön hataları uygulanır")
    print(f"{'kol':7s} | {'hepsi':>20s} | {'sapma çıkarılmış':>20s} | {'ölçek çıkarılmış':>20s} | {'yalnız sapma':>20s} | "
          f"{'yalnız ölçek':>20s} | {'yalnız düz':>20s} | {'yalnız dönüş kalanı':>20s}")
    for kol in kollar:
        print(f"{kol:7s} | {f(deg(kol, 'ape_yon')):>20s} | {f(deg(kol, 'ape_yon_sapmasiz')):>20s} | "
              f"{f(deg(kol, 'ape_yon_olceksiz')):>20s} | {f(deg(kol, 'ape_yon_yalniz_sapma')):>20s} | "
              f"{f(deg(kol, 'ape_yon_yalniz_olcek')):>20s} | {f(deg(kol, 'ape_yon_yalniz_duz')):>20s} | "
              f"{f(deg(kol, 'ape_yon_yalniz_kalan')):>20s}")
    print("\n5) Eşli karşılaştırmalar (koşu başına fark; işaret testi p / kesin permütasyon p)")
    alanlar = (("b", "b (°/dönüş)"), ("s", "s"), ("u_eksik", "dphi·işaret(Γ)"), ("duz_net_100m", "düz net °/100 m"),
               ("phi_son", "Φ_son"), ("sigma_phi", "σΦ"), ("ape_yon", "yalnız-yön APE"))
    for a_, b_ in itertools.combinations(kollar, 2):
        parca = []
        for alan, ad in alanlar:
            fark = deg(a_, alan) - deg(b_, alan)
            n_pos = int((fark > 0).sum())
            parca.append(f"{ad} {fark.mean():+.3f} ({n_pos}/{len(fark)} +; p {isaret_p(list(fark)):.3f}/{permutasyon_p(list(fark)):.3f})")
        print(f"  {a_} − {b_}: " + " | ".join(parca))
    print("\n   Aynı dönüşlerde kol farkı (koşu içinde, dönüşler arası saçılmadan): fark = Δs·Γ + Δb")
    for a_, b_ in itertools.combinations(kollar, 2):
        dbs, ses, dss = [], [], []
        for k in kos:
            xa = next(x for x in K if x["kosu"] == k and x["kol"] == a_)
            xb = next(x for x in K if x["kosu"] == k and x["kol"] == b_)
            ub = {round(bb["t"], 1): bb["dphi"] for bb in xb["bolumler"] if bb["tur"] != "duz"}
            D = np.array([(bb["G"], bb["dphi"] - ub[round(bb["t"], 1)]) for bb in xa["bolumler"]
                          if bb["tur"] != "duz" and round(bb["t"], 1) in ub])
            X = np.stack([D[:, 0], np.ones(len(D))], axis=1)
            co, *_ = np.linalg.lstsq(X, D[:, 1], rcond=None)
            e = D[:, 1] - X @ co
            C = np.linalg.inv(X.T @ X) * (e @ e) / (len(D) - 2)
            dss.append(co[0]); dbs.append(co[1]); ses.append(np.sqrt(C[1, 1]))
        dbs, ses = np.array(dbs), np.array(ses)
        print(f"   {a_} − {b_}: Δb {dbs.mean():+.3f} °/dönüş [{dbs.min():+.3f}, {dbs.max():+.3f}], SE ort {ses.mean():.3f} "
              f"(Δb/SE ort {np.mean(dbs / ses):+.1f}); Δs {100 * np.mean(dss):+.3f} %")
    if "inlier_sol" in K[0]:
        print("\n   Kare başına inlier (matches), bölüm türüne göre:")
        for kol in kollar:
            print(f"   {kol:7s}: sol U {deg(kol, 'inlier_sol').mean():6.1f} ({deg(kol, 'matches_sol').mean():6.1f}) | "
                  f"sağ U {deg(kol, 'inlier_sag').mean():6.1f} ({deg(kol, 'matches_sag').mean():6.1f}) | "
                  f"düz {deg(kol, 'inlier_duz').mean():6.1f} ({deg(kol, 'matches_duz').mean():6.1f}); "
                  f"sol − sağ {f(deg(kol, 'inlier_sol') - deg(kol, 'inlier_sag'), 1)}")
    print("\n6) Aynı dönüşte kollar ve koşular arası ilişki (U dönüşleri, dphi)")
    for a_, b_ in itertools.combinations(kollar, 2):
        rr, fark = [], []
        for k in kos:
            xa = next(x for x in K if x["kosu"] == k and x["kol"] == a_)
            xb = next(x for x in K if x["kosu"] == k and x["kol"] == b_)
            ua = [(round(bb["t"], 1), bb["dphi"]) for bb in xa["bolumler"] if bb["tur"] in ("sol", "sag")]
            ub = dict((round(bb["t"], 1), bb["dphi"]) for bb in xb["bolumler"] if bb["tur"] in ("sol", "sag"))
            ortak = [(da, ub[t]) for t, da in ua if t in ub]
            v = np.array(ortak)
            rr.append(np.corrcoef(v[:, 0], v[:, 1])[0, 1])
            fark += list(v[:, 0] - v[:, 1])
        fark = np.array(fark)
        print(f"  {a_} ile {b_}: dönüş başına dphi korelasyonu r ort {np.mean(rr):+.2f} [{min(rr):+.2f}, {max(rr):+.2f}]; "
              f"fark ort {fark.mean():+.3f}° ({int((fark > 0).sum())}/{len(fark)} +)")
    for kol in kollar:
        V = []
        for k in kos:
            x = next(y for y in K if y["kosu"] == k and y["kol"] == kol)
            V.append([bb["dphi"] for bb in x["bolumler"] if bb["tur"] in ("sol", "sag")])
        n = min(len(v) for v in V)
        V = np.array([v[:n] for v in V])
        r_ = [np.corrcoef(V[i], V[j])[0, 1] for i, j in itertools.combinations(range(len(V)), 2)]
        print(f"  {kol}: aynı dönüşün koşular arası korelasyonu r ort {np.mean(r_):+.2f} [{min(r_):+.2f}, {max(r_):+.2f}]; "
              f"dönüş başına koşular arası sd medyan {np.median(V.std(axis=0, ddof=1)):.3f}°")
    print("\n7) Rastlantı ölçüsü: model dışı kalanlar (dönüş kalanı + düz dphi) rastgele işaretli olsaydı")
    for kol in kollar:
        print(f"  {kol:7s}: kalan sd {f(deg(kol, 'kalan_sd'), 3)}°, Σ kalan {f(deg(kol, 'kalan_toplam'), 2)}°, "
              f"rastgele işaretle Σ'nın sd'si {f(deg(kol, 'kalan_rw_sd'), 2)}°; ardışık bölüm kalanları korelasyonu "
              f"{f(deg(kol, 'kalan_r1'))}")
    if jiro:
        J = jiro
        print(f"\n8) ZED jiroskobu, dururken (base_link z): {J['aralik']} aralık, toplam {J['toplam_s']:.0f} s")
        print(f"  sapma {J['ort_der_s']:+.4f} °/s (SE {J['se_der_s']:.4f}; aralıklar arası sd {J['sd_ara_der_s']:.4f}); "
              f"ilk yarı {J['ilk_yari_der_s']:+.4f}, son yarı {J['son_yari_der_s']:+.4f} °/s")
        print(f"  ZED SDK yöneliminin dururken yaw kayması {J['sdk_yaw_kayma_der_s']:+.4f} °/s")
        print(f"  GPS'e göre, düz bölümlerde ({J['duz_bolum']} bölüm, {J['duz_s']:.0f} s): {J['duz_der_s']:+.4f} °/s "
              f"(SE {J['duz_se_der_s']:.4f}; ilk yarı {J['duz_ilk_yari_der_s']:+.4f}, son yarı {J['duz_son_yari_der_s']:+.4f})")
        print(f"  GPS'e göre, bütün kayıtta ({J['tum_kayit_s']:.0f} s, GPS net dönüşü {J['gps_net_der']:+.1f}°): "
              f"{J['tum_kayit_der_s']:+.4f} °/s")
        bg = J["duz_der_s"]   # tümlev tahminleri için GPS'e göre düz bölüm kestirimi (daha uzun süre)
        print(f"  Düz bölüm kestirimi tümlevlenseydi: U dönüşü başına {bg * np.mean(usure):+.3f}°, düzlerde toplam "
              f"{bg * dsure:+.2f}°, kayıt boyunca {bg * x0['bolumler'][-1]['t']:+.1f}°")
        for kol in kollar:
            # dönüş kalanının (dphi − sΓ) dönüş süresiyle ilişkisi (sapma tümlevi süreyle orantılı olurdu)
            kal, sur = [], []
            for k in kos:
                x = next(y for y in K if y["kosu"] == k and y["kol"] == kol)
                for bb in x["bolumler"]:
                    if bb["tur"] in ("sol", "sag"):
                        kal.append(bb["dphi"] - x["s"] * bb["G"])
                        sur.append(bb["sure"])
            kal, sur = np.array(kal), np.array(sur)
            eg = np.polyfit(sur, kal, 1)[0]
            print(f"  {kol:7s}: b {deg(kol, 'b').mean():+.3f}°/dönüş; dönüş kalanının süreyle korelasyonu "
                  f"{np.corrcoef(sur, kal)[0, 1]:+.2f}, eğim {eg:+.4f} °/s")


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("klasor", nargs="+")
    p.add_argument("--kollar", nargs="+", default=["pg_son", "zed", "pg"])
    p.add_argument("--bag", help="jiroskop sapması için giriş kaydı (ör. /citrus/01_13B_Jackal); verilmezse atlanır")
    p.add_argument("--json", help="bütün sonuçlar bu dosyaya")
    p.add_argument("--bilgi", action="store_true", help="odom_info_lite'tan inlier'ları bölüm türüne göre (<koşu>/odom)")
    a = p.parse_args()
    sonuc = []
    for klasor in a.klasor:
        d = os.path.join(klasor, A.dizin)
        gps = bd.tum_oku(os.path.join(d, "gps_fix_odometry.tum"))
        B = bd.gps_bolumle(gps[:, 0], gps[:, 1:4], A)
        for kol in a.kollar:
            sonuc.append(kol_isle(klasor, kol, gps, B))
        if a.bilgi:
            inlier_turlere_gore(klasor, a.kollar, sonuc, gps[0, 0])
    jiro = jiroskop(a.bag) if a.bag else None
    ozet_yaz(sonuc, a.kollar, jiro)
    if a.json:
        json.dump(dict(kollar=sonuc, jiroskop=jiro), open(a.json, "w"), ensure_ascii=False, indent=1)
    return 0


if __name__ == "__main__":
    sys.exit(main())

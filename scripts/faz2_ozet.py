#!/usr/bin/env python3
"""Aşama 2 özeti: aynı RTAB-Map görsel odometrisi, yalnız derinlik kaynağı farklı.

Kollar: seyrek1 (yalnız LiDAR pikselleri, LU = 1), seyrek10 (yalnız LiDAR pikselleri, LU = 10 sınırsız), pg_son (Aşama 1'in
son PG değişkeni), pg_ekf (pg_son ayarı, LU = 10, taramalar EKF ile taşınır),
pg_teker (pg_ekf'nin eşi, tekerlekle taşıma), pg_teker_olcek (pg_teker + ZED ölçek düzeltmesi), zed (ham ZED; son başvuru), pg (bugünkü
varsayılan PG, LU = 10). Container'da koşar (rosbag2_py,
rtabmap_msgs); önce scripts/citrusfarm_degerlendir.sh (degerlendirme/: TUM dosyaları, bolumler.csv) gerekir.

Kullanım:
  faz2_ozet.py <koşu klasörü> [...]          her koşu için <koşu>/degerlendirme/faz2.json ve faz2.txt
  faz2_ozet.py --ozet <koşu klasörü> [...]   koşular arası: eşli işaret testi ve kesin permütasyon testi

Tanımlar (koşulardan önce yazıldı; results/faz2/plan.md):
  İz kaybı: odom_info_lite'ta lost = true olan kare (RTAB-Map o karede (0,0,0) yayınlar). Çöküş: en az CÖKUS_S s süren ya da
  koşunun sonuna kadar süren ilk kayıp dizisinin başı. Çöküş zamanı kolun ilk karesinden sayılır; çöküşe kadarki yol, GPS'in
  aynı aralıktaki yatay yolu.
  Tam koşu ölçütleri (yalnız çökmeyen kollar): bolumler.csv'nin 'hepsi' satırı (bolum_degerlendir.py): ape_yatay (yatay APE),
  yol_orani (yatay yol oranı), ape_yalniz_yon (yön hatasının payı: yalnız yön hataları uygulanmış yapay yörüngenin yatay APE'si).
  Ortak bölüm (her çöken kol için): GPS ve bütün kollar [kolların ortak başlangıcı, çöküş] aralığına kırpılır; o aralıkta çökmemiş
  her kol aynı tanımlarla (bolum_degerlendir.kol_degerlendir) değerlendirilir. Aralığın GPS yolu 20 m'den kısaysa APE ve yol
  oranı verilmez (robot neredeyse duruyor; GPS gürültüsü baskın); yalnız çöküş zamanı, yolu ve kare başına sayılar.
  Kare başına (odom_info_lite): features = derinliği geçerli ORB noktası (Vis/DepthAsMask varsayılan açık: nokta yalnız
  derinliği geçerli pikselde aranır), inliers, matches, time_estimation. Ortalamalar çöküşten önceki karelerde.
  Kare düşmesi: her kolun dakika başına işlediği kare (odom_info_lite) ve her PG düğümünün dakika başına satırı.
  Testler (--ozet): koşu başına fark; eşli işaret testi (iki yönlü, tam binom) ve kesin permütasyon testi (iki yönlü, 2^n
  işaret çevirme, istatistik farkların ortalaması). Yol oranında |oran − 1| karşılaştırılır.
"""
import argparse
import csv
import glob
import itertools
import json
import math
import os
import sys
import tempfile

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import bolum_degerlendir as bd  # noqa: E402

KOLLAR = ("seyrek1", "seyrek10", "pg_son", "pg_ekf", "pg_teker", "pg_teker_olcek", "zed", "pg")
CÖKUS_S = 2.0
KISA_M = 20.0     # ortak bölümün GPS yolu bundan kısaysa APE ve yol oranı verilmez (bolum_degerlendir 10 parça ister)
A = argparse.Namespace(esik=5.0, parca=2.0, pay=1, tmax=0.05, bosluk=0.5, dizin="degerlendirme")
CIFTLER = (("pg_son", "seyrek1"), ("pg_son", "seyrek10"), ("seyrek10", "seyrek1"), ("pg_son", "pg"), ("pg_son", "zed"),
           ("pg", "zed"), ("pg_ekf", "pg_son"), ("pg_ekf", "zed"), ("pg_ekf", "pg_teker"),
           ("pg_teker", "pg_son"))


def odom_bilgi_oku(bag):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rtabmap_msgs.msg import OdomInfo
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id="mcap"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    konu = {f"/rtabmap/{k}/odom_info_lite": k for k in KOLLAR}
    var = {t.name for t in r.get_all_topics_and_types()}
    r.set_filter(rosbag2_py.StorageFilter(topics=[t for t in konu if t in var]))
    d = {k: [] for k in KOLLAR}
    while r.has_next():
        tp, data, _ = r.read_next()
        m = deserialize_message(data, OdomInfo)
        d[konu[tp]].append((m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec, float(m.lost), m.features, m.inliers,
                            m.matches, m.time_estimation))
    return {k: np.array(sorted(v)) for k, v in d.items() if v}


def cokus(t, lost):
    """En az CÖKUS_S s süren ya da sona kadar süren ilk kayıp dizisinin başının indeksi; yoksa None."""
    n, i = len(t), 0
    while i < n:
        if lost[i]:
            j = i
            while j + 1 < n and lost[j + 1]:
                j += 1
            if j == n - 1 or t[j + 1] - t[i] >= CÖKUS_S:
                return i
            i = j + 1
        else:
            i += 1
    return None


def gps_yol(gps, t0, t1):
    m = (gps[:, 0] >= t0) & (gps[:, 0] <= t1)
    p = gps[m, 1:3]
    return float(np.sum(np.hypot(*np.diff(p, axis=0).T))) if m.sum() > 1 else 0.0


def bolum_olcut(ad, d, kollar, gps, t0, t1):
    """GPS ve kolları [t0, t1]'e kırpıp bolum_degerlendir'in tanımlarıyla 'hepsi' ölçütleri."""
    g = gps[(gps[:, 0] >= t0) & (gps[:, 0] <= t1)]
    if gps_yol(gps, t0, t1) < KISA_M:
        return {k: None for k in kollar}
    sonuc = {}
    with tempfile.TemporaryDirectory() as tmp:
        np.savetxt(os.path.join(tmp, "gps_fix_odometry.tum"), g, fmt="%.9f")
        for k in kollar:
            e = bd.tum_oku(os.path.join(d, f"rtabmap_{k}_odom.tum"))
            e = e[(e[:, 0] >= t0) & (e[:, 0] <= t1)]
            np.savetxt(os.path.join(tmp, f"rtabmap_{k}_odom.tum"), e, fmt="%.9f")
            s = None
            if len(g) > 10:
                try:
                    B = bd.gps_bolumle(g[:, 0], g[:, 1:4], A)
                    s, _ = bd.kol_degerlendir(ad, k, tmp, g, B, A)
                except (ValueError, IndexError, np.linalg.LinAlgError):
                    s = None
            if s:
                h = s[0]
                sonuc[k] = dict(ape_yatay=float(h["ape_yatay"]), yol_orani=float(h["yol_orani"]),
                                ape_yalniz_yon=float(h["ape_yalniz_yon"]))
            else:
                sonuc[k] = None
    return sonuc


def dakika(t, t0=None):
    m = np.floor((t - (t[0] if t0 is None else t0)) / 60.0).astype(int)
    c = np.bincount(m)
    return c[:-1].tolist()        # son (eksik) dakika hariç


def kos_isle(klasor):
    ad = os.path.basename(os.path.normpath(klasor))
    d = os.path.join(klasor, A.dizin)
    gps = bd.tum_oku(os.path.join(d, "gps_fix_odometry.tum"))
    bilgi = odom_bilgi_oku(os.path.join(klasor, "odom"))
    tam = {}
    for r in csv.DictReader(open(os.path.join(d, "bolumler.csv"))):
        if r["tur"] == "hepsi":
            tam[r["kol"]] = dict(ape_yatay=float(r["ape_yatay"]), yol_orani=float(r["yol_orani"]),
                                 ape_yalniz_yon=float(r["ape_yalniz_yon"]), ape_evo=float(r["ape_evo"]))
    J = dict(kosu=ad, kollar={}, ortak={}, pg_dakika={})
    kollar = [k for k in KOLLAR if k in bilgi and os.path.isfile(os.path.join(d, f"rtabmap_{k}_odom.tum"))]
    t_bas = max(bilgi[k][0, 0] for k in kollar)
    for k in kollar:
        b = bilgi[k]
        t, lost = b[:, 0], b[:, 1] > 0.5
        c = cokus(t, lost)
        on = slice(0, c if c is not None else len(t))
        K = dict(kare=int(len(t)), kayip_pay=float(lost.mean()), kayip_kare=int(lost.sum()),
                 ilk_kayip_s=float(t[np.argmax(lost)] - t[0]) if lost.any() else None,
                 cokus_s=float(t[c] - t[0]) if c is not None else None,
                 cokus_t=float(t[c]) if c is not None else None,
                 cokus_yol_m=gps_yol(gps, t[0], t[c]) if c is not None else None,
                 ozellik_ort=float(b[on, 2].mean()) if c != 0 else None,
                 ozellik_medyan=float(np.median(b[on, 2])) if c != 0 else None,
                 ozellik_ort_hepsi=float(b[:, 2].mean()),
                 inlier_ort=float(b[on, 3].mean()) if c != 0 else None,
                 inlier_medyan=float(np.median(b[on, 3])) if c != 0 else None,
                 eslesme_ort=float(b[on, 4].mean()) if c != 0 else None,
                 sure_ms_medyan=float(1000 * np.median(b[:, 5])), sure_ms_p99=float(1000 * np.percentile(b[:, 5], 99)),
                 dakika_kare=dakika(t, gps[0, 0]),
                 tam=tam.get(k) if c is None else None)
        J["kollar"][k] = K
    for k in kollar:
        tc = J["kollar"][k]["cokus_t"]
        if tc is None:
            continue
        canli = [x for x in kollar if J["kollar"][x]["cokus_t"] is None or J["kollar"][x]["cokus_t"] >= tc]
        o = bolum_olcut(ad, d, canli, gps, t_bas, tc)
        for x in canli:
            b = bilgi[x]
            m = (b[:, 0] >= t_bas) & (b[:, 0] < tc)
            if o.get(x) is not None:
                o[x]["inlier_ort"] = float(b[m, 3].mean()) if m.any() else None
                o[x]["ozellik_ort"] = float(b[m, 2].mean()) if m.any() else None
        J["ortak"][k] = dict(t_bas=float(t_bas), t_son=float(tc), sure_s=float(tc - t_bas), yol_m=gps_yol(gps, t_bas, tc),
                             kollar=o)
    for z, yol in (("ana", "logs"), ("son", "son/logs"), ("s10", "s10/logs"), ("ekf", "ekf/logs"), ("t10", "t10/logs"),
                    ("t10o", "t10o/logs")):
        f = sorted(glob.glob(os.path.join(klasor, yol, "fusion_performance_*.csv")))
        if f:
            ts = np.array([float(r["Timestamp"]) for r in csv.DictReader(open(f[-1]))])
            if len(ts) > 1:
                J["pg_dakika"][z] = dakika(ts)
    json.dump(J, open(os.path.join(d, "faz2.json"), "w"), indent=1, ensure_ascii=False)
    yaz = [f"{ad}: kolların ortak başlangıcı t = {t_bas - gps[0, 0]:.1f} s (GPS'in ilk pozundan)"]
    for k, K in J["kollar"].items():
        c = (f"çöküş {K['cokus_s']:.1f} s / {K['cokus_yol_m']:.1f} m" if K["cokus_s"] is not None else "çökmedi")
        tm = K["tam"]
        yaz.append(f"  {k:9s} kare {K['kare']:6d} | kayıp %{100 * K['kayip_pay']:.1f} ({K['kayip_kare']}), {c} | "
                   f"derinliği geçerli nokta ort. {K['ozellik_ort'] if K['ozellik_ort'] is None else round(K['ozellik_ort'])}"
                   f" (bütün kareler {K['ozellik_ort_hepsi']:.0f}) | inlier ort. "
                   f"{K['inlier_ort'] if K['inlier_ort'] is None else round(K['inlier_ort'], 1)} | süre medyan "
                   f"{K['sure_ms_medyan']:.1f} ms | dakika başına kare en az {min(K['dakika_kare']) if K['dakika_kare'] else '-'}"
                   + (f" | tam koşu: yatay APE {tm['ape_yatay']:.3f} m, yol oranı {tm['yol_orani']:.4f}, "
                      f"yön payı {tm['ape_yalniz_yon']:.3f} m" if tm else ""))
    for k, O in J["ortak"].items():
        yaz.append(f"  ortak bölüm ({k} çökene kadar): {O['sure_s']:.1f} s, {O['yol_m']:.1f} m"
                   + (" — APE ve yol oranı için kısa (< 20 m)" if O["yol_m"] < KISA_M else ""))
        for x, o in O["kollar"].items():
            if o is None:
                if O["yol_m"] >= KISA_M:
                    yaz.append(f"    {x:9s} ölçülemedi")
            else:
                yaz.append(f"    {x:9s} yatay APE {o['ape_yatay']:.3f} m, yol oranı {o['yol_orani']:.4f}"
                           + f", yön payı {o['ape_yalniz_yon']:.3f} m"
                           + (f", inlier ort. {o['inlier_ort']:.1f}" if o.get("inlier_ort") is not None else ""))
    for z, c in J["pg_dakika"].items():
        yaz.append(f"  PG düğümü {z}: dakika başına satır en az {min(c) if c else '-'}, ilk dakikalar {c[:5]}")
    open(os.path.join(d, "faz2.txt"), "w").write("\n".join(yaz) + "\n")
    print("\n".join(yaz))


def isaret_p(f):
    f = [x for x in f if x != 0]
    n, k = len(f), sum(x > 0 for x in f)
    if n == 0:
        return float("nan")
    q = sum(math.comb(n, i) for i in range(0, min(k, n - k) + 1)) / 2 ** n
    return min(1.0, 2 * q)


def permutasyon_p(f):
    f = np.asarray(f, float)
    if len(f) == 0:
        return float("nan")
    gozlem = abs(f.mean())
    say = sum(abs((f * np.array(s)).mean()) >= gozlem - 1e-12 for s in itertools.product((1, -1), repeat=len(f)))
    return say / 2 ** len(f)


def ozet(klasorler):
    J = [json.load(open(os.path.join(k, A.dizin, "faz2.json"))) for k in klasorler]
    print(f"{len(J)} koşu: {', '.join(j['kosu'] for j in J)}")
    print("\n== Kol başına (koşu ortalaması [en az, en çok]) ==")
    for k in KOLLAR:
        K = [j["kollar"][k] for j in J if k in j["kollar"]]
        if not K:
            continue
        cok = [x for x in K if x["cokus_s"] is not None]

        def ar(v):
            v = [x for x in v if x is not None]
            return f"{np.mean(v):.3f} [{min(v):.3f}, {max(v):.3f}]" if v else "-"
        print(f"  {k:9s} {len(K)} koşu; çöken {len(cok)}"
              + (f" (çöküş {ar([x['cokus_s'] for x in cok])} s, {ar([x['cokus_yol_m'] for x in cok])} m)" if cok else "")
              + f" | derinliği geçerli nokta/kare {ar([x['ozellik_ort'] for x in K])} | inlier/kare {ar([x['inlier_ort'] for x in K])}"
              + f" | kayıp payı {ar([x['kayip_pay'] for x in K])}")
        T = [x["tam"] for x in K if x["tam"]]
        if T:
            print(f"            tam koşu ({len(T)}): yatay APE {ar([t['ape_yatay'] for t in T])} m | yol oranı "
                  f"{ar([t['yol_orani'] for t in T])} | yön payı {ar([t['ape_yalniz_yon'] for t in T])} m")
    print("\n== Eşli karşılaştırmalar (A − B; koşu başına fark) ==")
    olcutler = (("ape_yatay", "yatay APE (m)", lambda t: t["ape_yatay"]),
                ("yol", "|yol oranı − 1|", lambda t: abs(t["yol_orani"] - 1)),
                ("yon", "yön payı (m)", lambda t: t["ape_yalniz_yon"]))
    for a_, b_ in CIFTLER:
        for anah, et, fn in olcutler:
            f = [fn(j["kollar"][a_]["tam"]) - fn(j["kollar"][b_]["tam"]) for j in J
                 if a_ in j["kollar"] and b_ in j["kollar"] and j["kollar"][a_]["tam"] and j["kollar"][b_]["tam"]]
            if f:
                print(f"  tam koşu  {a_:8s} − {b_:8s} {et:16s} n={len(f)} ort. {np.mean(f):+.3f} "
                      f"[{min(f):+.3f}, {max(f):+.3f}], A küçük {sum(x < 0 for x in f)}/{len(f)}, işaret p = {isaret_p(f):.3f}, "
                      f"permütasyon p = {permutasyon_p(f):.3f}")
        for anah, et in (("inlier_ort", "inlier/kare"), ("ozellik_ort", "derinlikli nokta/kare")):
            f = [j["kollar"][a_][anah] - j["kollar"][b_][anah] for j in J if a_ in j["kollar"] and b_ in j["kollar"]
                 and j["kollar"][a_][anah] is not None and j["kollar"][b_][anah] is not None
                 and j["kollar"][a_]["cokus_s"] is None and j["kollar"][b_]["cokus_s"] is None]
            if f:
                print(f"  tam koşu  {a_:8s} − {b_:8s} {et:16s} n={len(f)} ort. {np.mean(f):+.1f} "
                      f"[{min(f):+.1f}, {max(f):+.1f}], işaret p = {isaret_p(f):.3f}, permütasyon p = {permutasyon_p(f):.3f}")
    print("\n== Ortak bölüm (çöken kol çökene kadar; o koşulardaki fark) ==")
    for c in ("seyrek1", "seyrek10", "pg_ekf", "pg_teker", "pg_teker_olcek"):
        for a_ in ("pg_son", "zed", "pg", "seyrek10"):
            if a_ == c:
                continue
            for anah, et, fn in olcutler[:2] + (("inlier_ort", "inlier/kare", lambda t: t["inlier_ort"]),):
                f = []
                for j in J:
                    O = j["ortak"].get(c)
                    if O and O["kollar"].get(a_) and O["kollar"].get(c) and fn(O["kollar"][a_]) is not None \
                            and fn(O["kollar"][c]) is not None:
                        f.append(fn(O["kollar"][a_]) - fn(O["kollar"][c]))
                if f:
                    print(f"  {c} çökene kadar: {a_:8s} − {c:8s} {et:16s} n={len(f)} ort. {np.mean(f):+.3f} "
                          f"[{min(f):+.3f}, {max(f):+.3f}], işaret p = {isaret_p(f):.3f}, permütasyon p = {permutasyon_p(f):.3f}")


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("klasor", nargs="+")
    p.add_argument("--ozet", action="store_true")
    a = p.parse_args()
    if a.ozet:
        ozet(a.klasor)
    else:
        for k in a.klasor:
            kos_isle(k)


if __name__ == "__main__":
    main()

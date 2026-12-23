#!/usr/bin/env python3
"""LVIO koşularının değerlendirmesi, makaledekiyle aynı ölçülerle (ana makinede):
  deg.py <koşu adı> [...]        (results/lvio/runs/<ad>)
Her koşu için results/lvio/deg/<ad>/degerlendirme/: gps_fix_odometry.tum (aynı kaydın GPS-RTK'sı; makale koşusu
son<D>_1'in değerlendirmesinden kopya) ve rtabmap_<alg>_<kol>_odom.tum (kestirim, base_link'e taşınmış: makalede RTAB-Map
odometrisi base_link pozu GPS alıcısıyla doğrudan karşılaştırılıyor, GPS_CERCEVESI=false). Ölçüler makalenin kodundan:
  scripts/bolum_degerlendir.py kos_isle (eşleştirme evo -a gibi, t_max 0.05 s, SE(3) Umeyama ölçeksiz; yatay APE, 3B APE,
  yol oranı) ve scripts/cozunurluk_ozet.py kosu (iz kaybı, RPE 10 m). Sonuç results/lvio/deg/<ad>/olcu.json.
Başarısızlık (koşudan önce yazıldı): düğüm oynatma bitmeden öldüyse, ya da pozlar kaydın %90'ından azını kapsıyorsa, ya da
pozlar arasında 5 s'den uzun boşluk varsa "basarisiz"; yatay APE > 20 m ise "iraksadi". Süre: düğümlerin toplam CPU süresi /
oynatılan LiDAR taraması (ms/tarama); LVI-SAM'de çıktı gecikmesi (kayıt zamanı - damga, en küçüğü çıkarılmış)."""
import json
import os
import shutil
import sys

import numpy as np

KOK = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(KOK, "scripts"))
import bolum_degerlendir as bd  # noqa: E402
import cozunurluk_ozet as co  # noqa: E402
import rpe_ozet as ro  # noqa: E402

ANA = "/home/mehmet/papoulis-gerchberg-version-claude/results"           # makale koşuları (salt okunur)
D = json.load(open(os.path.join(KOK, "results/lvio/disparam.json")))
T_BV = np.eye(4); T_BV[:3, 3] = [0.04, 0.0, 0.3787]          # base_link -> velodyne (citrusfarm_tf)
T_VI = np.eye(4); T_VI[:3, :3], T_VI[:3, 3] = np.array(D["T_velo_imu"]["R"]), np.array(D["T_velo_imu"]["t"])
T_CER_BASE = {"velodyne": np.linalg.inv(T_BV), "imu": np.linalg.inv(T_BV @ T_VI)}   # çerçeve -> base_link
TARAMA = {"04": 7627, "01": 12759}


def qmat(q):
    x, y, z, w = q / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def base_link(e, cer):
    """T_w_base = T_w_cer · T_cer_base; yönelim olduğu gibi bırakılır (ölçüler yalnız konum kullanıyor)."""
    t = T_CER_BASE[cer][:3, 3]
    out = e.copy()
    for k in range(len(e)):
        out[k, 1:4] = e[k, 1:4] + qmat(e[k, 4:8]) @ t
    return out


def degerlendir(ad):
    rd = os.path.join(KOK, os.environ.get("LVIO_RUNS", "results/lvio/runs"), ad)   # arama: LVIO_RUNS=results/lvio/citrus_arama/runs
    alg, kol, dz = open(f"{rd}/kol.txt").read().split()[:3]
    kad = f"{alg}_{kol}"
    kl = os.path.join(KOK, os.environ.get("LVIO_DEG", "results/lvio/deg"), ad)   # arama: LVIO_DEG=results/lvio/citrus_arama/deg
    d = os.path.join(kl, "degerlendirme")
    os.makedirs(d, exist_ok=True)
    shutil.copy(f"{ANA}/son{dz}_1/degerlendirme/gps_fix_odometry.tum", f"{d}/gps_fix_odometry.tum")
    gps = bd.tum_oku(f"{d}/gps_fix_odometry.tum")
    sure = float(gps[-1, 0] - gps[0, 0])
    z = json.load(open(f"{rd}/zaman.json"))
    e = np.loadtxt(f"{rd}/tum.txt", ndmin=2) if os.path.getsize(f"{rd}/tum.txt") else np.zeros((0, 8))
    cer = open(f"{rd}/cerceve.txt").read().strip()
    olcu = dict(ad=ad, alg=alg, kol=kol, dizi=dz, n_poz=len(e), zaman=z)
    if len(e):
        e = base_link(e[np.argsort(e[:, 0])], cer)
        np.savetxt(f"{d}/rtabmap_{kad}_odom.tum", e, fmt="%.9f")
        kapsam = float(min(e[-1, 0], gps[-1, 0]) - max(e[0, 0], gps[0, 0])) / sure
        bosluk = float(np.diff(e[:, 0]).max()) if len(e) > 1 else sure
    else:
        kapsam, bosluk = 0.0, sure
    olcu.update(kapsam=kapsam, en_uzun_bosluk_s=bosluk)
    m = {}
    if len(e) >= 10:
        bd.kos_isle(kl, ro.A)
        m = co.kosu(kl, [kad]).get(kad, {})
        for r in __import__("csv").DictReader(open(f"{d}/bolumler.csv")):
            if r["kol"] == kad and r["tur"] == "hepsi":
                m["ape_3b"] = float(r["ape_evo"])
    olcu["ape_yatay"] = m.get("ape_ham")
    olcu["ape_3b"] = m.get("ape_3b")
    olcu["yol_orani"] = m.get("yol")
    olcu["rpe"] = m.get("rpe")
    basarisiz = (not z.get("dugumler_oynatma_sonunda_canli", 0)) or kapsam < 0.9 or bosluk > 5.0
    olcu["basarisiz"] = bool(basarisiz)
    olcu["iraksadi"] = bool(olcu["ape_yatay"] is not None and olcu["ape_yatay"] > 20.0)
    cpu = 0.0
    if os.path.exists(f"{rd}/cpu.txt"):
        for l in open(f"{rd}/cpu.txt"):
            cpu += float(l.split()[1])
    olcu["cpu_ms_tarama"] = 1000 * cpu / TARAMA.get(dz, 1) if dz in TARAMA else None
    olcu["cpu_s"] = cpu
    if os.path.exists(f"{rd}/gecikme.json"):
        olcu["gecikme"] = json.load(open(f"{rd}/gecikme.json"))
    json.dump(olcu, open(f"{kl}/olcu.json", "w"), indent=1, default=float)
    return olcu


if __name__ == "__main__":
    for ad in sys.argv[1:]:
        o = degerlendir(ad)
        print(f"{ad}: yatay APE {o['ape_yatay']}, 3B {o['ape_3b']}, yol oranı {o['yol_orani']}, kapsam {o['kapsam']:.2f}, "
              f"başarısız {o['basarisiz']}, ıraksadı {o['iraksadi']}, CPU {o['cpu_s']:.0f} s")

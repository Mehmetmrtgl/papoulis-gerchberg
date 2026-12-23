#!/usr/bin/env python3
"""KITTI kanal deneyi değerlendirmesi (ana makinede): keval.py <koşu adı ...> | keval.py --hepsi
Her koşu için results/lvio/kitti_kanal/runs/<ad>/olcu.json.
  - Kestirim LiDAR (velo) çerçevesine taşınır (LVI-SAM: velodyne pozu; FAST-LIVO2: IMU pozu · T_imu_velo) ve GT kare
    zamanlarına (LiDAR tetiği, timestamps.txt) ara değerlenir: konum doğrusal, yönelim slerp; yalnız iki komşu kestirim
    arası ≤ 0.25 s ise (LVI-SAM her ~2. taramada poz verir: mappingProcessInterval 0.15 s). Kalan kare = kayıp (null poz).
  - Ölçüler KITTI kanal deneyinin kodundan (scripts/kitti/k_odom_degerlendir.kol_degerlendir, salt okunur içe aktarma):
    yatay ve 3B APE (tek SE(3) Umeyama, ölçeksiz), devkit t_err (%) ve r_err (°/m) (cam0 çerçevesi, 100..800 m),
    yatay yol oranı, iz kaybı (bölüm, süre, pay), RPE 10 m.
  - Başarısız (koşudan önce yazıldı, CitrusFarm ile aynı): düğüm oynatma bitmeden öldü, kestirim karelerin %90'ından azını
    kapsıyor ya da 5 s'den uzun kayıp var. Iraksama: yatay APE > 20 m ya da t_err > %10.
  - Süre: düğümlerin toplam CPU süresi / tarama (ms); LVI-SAM'de çıktı gecikmesi."""
import glob
import json
import os
import sys

import numpy as np

KOK = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(KOK, "scripts"))
sys.path.insert(0, "/home/mehmet/papoulis-gerchberg-version-claude/scripts/kitti")
import k_ortak as ko  # noqa: E402
import k_odom_degerlendir as kd  # noqa: E402

BAZ = 1317340800.0
RUNS = f"{KOK}/results/lvio/kitti_kanal/runs"
BOSLUK = 0.25


def slerp(q0, q1, a):
    d = np.sum(q0 * q1, axis=1)
    q1 = np.where(d[:, None] < 0, -q1, q1)
    d = np.abs(d)
    out = np.empty_like(q0)
    k = d > 0.9995
    out[k] = q0[k] + a[k, None] * (q1[k] - q0[k])
    th = np.arccos(np.clip(d[~k], -1, 1))
    s = np.sin(th)
    out[~k] = (np.sin((1 - a[~k]) * th) / s)[:, None] * q0[~k] + (np.sin(a[~k] * th) / s)[:, None] * q1[~k]
    return out / np.linalg.norm(out, axis=1, keepdims=True)


def velo_cercevesi(e, cer, T_velo_imu):
    if cer.strip() != "imu":
        return e
    T = kd.matris(e)
    T = T @ np.linalg.inv(T_velo_imu)
    out = e.copy()
    out[:, 1:4] = T[:, :3, 3]
    out[:, 4:8] = ko.matris_quat(T[:, :3, :3])
    return out


def ara_deger(e, t):
    """e (TUM, sıralı) -> t anlarında; geçersiz satırlar sıfır (null poz)."""
    out = np.zeros((len(t), 8))
    out[:, 0] = t
    if len(e) < 2:
        return out
    j = np.searchsorted(e[:, 0], t)
    ok = (j > 0) & (j < len(e))
    jj = np.clip(j, 1, len(e) - 1)
    t0, t1 = e[jj - 1, 0], e[jj, 0]
    ok &= (t1 - t0) <= BOSLUK
    tam = np.zeros(len(t), bool)                     # damga tam eşit
    jt = np.clip(np.searchsorted(e[:, 0], t, side="left"), 0, len(e) - 1)
    tam = np.abs(e[jt, 0] - t) < 1e-6
    a = np.clip((t - t0) / np.maximum(t1 - t0, 1e-9), 0, 1)
    p = e[jj - 1, 1:4] + a[:, None] * (e[jj, 1:4] - e[jj - 1, 1:4])
    q = slerp(e[jj - 1, 4:8], e[jj, 4:8], a)
    ok |= tam
    out[ok, 1:4] = np.where(tam[ok, None], e[jt[ok], 1:4], p[ok])
    out[ok, 4:8] = np.where(tam[ok, None], e[jt[ok], 4:8], q[ok])
    return out


def degerlendir(ad):
    rd = f"{RUNS}/{ad}"
    alg, kol, dz = open(f"{rd}/kol.txt").read().split()[:3]
    D = ko.Dizi(dz)
    G = D.gt()
    t = D.t_tetik
    gt_tum = np.c_[t, G[:, :3, 3]]
    Tr = D.kal["T_cam0_velo"]
    out = dict(ad=ad, alg=alg, kanal=int(kol[1:].rstrip("bc")), dizi=dz)
    if not kol[1:].isdigit():
        out["maske"] = kol[1:]          # kaydırılmış maske (24b / 24c)
    z = json.load(open(f"{rd}/zaman.json")) if os.path.exists(f"{rd}/zaman.json") else {}
    out["zaman"] = z
    e = np.loadtxt(f"{rd}/tum.txt").reshape(-1, 8) if os.path.exists(f"{rd}/tum.txt") and os.path.getsize(f"{rd}/tum.txt") else np.zeros((0, 8))
    out["n_poz"] = int(len(e))
    if len(e):
        e[:, 0] -= BAZ
        e = e[np.argsort(e[:, 0])]
        e = velo_cercevesi(e, open(f"{rd}/cerceve.txt").read(), D.kal["T_velo_imu"])
        ok = np.all(np.isfinite(e[:, 1:8]), axis=1) & (np.linalg.norm(e[:, 4:8], axis=1) > 0)
        out["sayisal_olmayan_poz"] = int((~ok).sum())
        e = e[ok]
    E = ara_deger(e, t)
    m = kd.kol_degerlendir(E, G, t, Tr, gt_tum)
    out.update(m)
    out["kapsam"] = out.get("gecerli_pay", 0.0)
    gec = ~kd.bos(E)
    # en uzun kayıp (s): ardışık geçersiz kareler
    en_uzun, bas = 0.0, None
    for i in range(len(t)):
        if not gec[i] and bas is None:
            bas = t[i - 1] if i > 0 else t[0]
        if gec[i] and bas is not None:
            en_uzun = max(en_uzun, t[i] - bas)
            bas = None
    if bas is not None:
        en_uzun = max(en_uzun, t[-1] - bas)
    out["en_uzun_kayip_s"] = float(en_uzun)
    out["basarisiz"] = bool(z.get("dugumler_oynatma_sonunda_canli", 0) == 0 or z.get("play_cikis", 1) != 0
                            or out["kapsam"] < 0.9 or en_uzun > 5.0)
    out["iraksadi"] = bool((out.get("ape_yatay") is not None and out["ape_yatay"] > 20.0)
                           or (out.get("kitti_t_yuzde") is not None and out["kitti_t_yuzde"] > 10.0))
    cpu = 0.0
    if os.path.exists(f"{rd}/cpu.txt"):
        for l in open(f"{rd}/cpu.txt"):
            p = l.split()
            if len(p) >= 2:
                cpu += float(p[-1])
    out["cpu_s"] = cpu
    out["cpu_ms_tarama"] = 1000 * cpu / D.n
    if os.path.exists(f"{rd}/gecikme.json"):
        out["gecikme"] = json.load(open(f"{rd}/gecikme.json"))
    json.dump(out, open(f"{rd}/olcu.json", "w"), indent=1, default=float)
    f = lambda k, s="{:.3f}": "–" if out.get(k) is None else s.format(out[k])  # noqa: E731
    print(f"{ad}: yatay APE {f('ape_yatay')}, 3B {f('ape_3b')}, t_err {f('kitti_t_yuzde', '{:.2f}')} %, "
          f"r_err {f('kitti_r_derece_m', '{:.4f}')} °/m, yol oranı {f('yol_orani', '{:.4f}')}, kapsam {out['kapsam']:.3f}, "
          f"kayıp bölüm {out.get('kayip_bolum')}, başarısız {out['basarisiz']}, ıraksadı {out['iraksadi']}, CPU {out['cpu_ms_tarama']:.0f} ms/tarama")
    return out


def main():
    adlar = sys.argv[1:]
    if adlar == ["--hepsi"]:
        adlar = sorted(os.path.basename(os.path.dirname(p)) for p in glob.glob(f"{RUNS}/*/kol.txt"))
    for ad in adlar:
        degerlendir(ad)


if __name__ == "__main__":
    main()

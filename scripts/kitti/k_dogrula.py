#!/usr/bin/env python3
"""KITTI odometri dizisi -> ham sürüş eşlemesinin denetimi (adım 1). Kullanım: k_dogrula.py [--json çıktı]
Eşleme devkit readme.txt'deki tablodan (dizi, sürüş, başlangıç, bitiş karesi). Her dizi için:
  1. kare sayıları: bitiş − başlangıç + 1 = poses satırı = times.txt satırı = odometri image_2 sayısı (zip dizininden,
     scripts/kitti/zip_aralik.py'nin yazdığı sayim.json); ham image_02 / image_03 / velodyne / oxts kare sayısı ≥ bitiş + 1;
  2. piksel eşliği: odometri image_2 karesi (ilk, orta, son; HTTP aralık isteğiyle çekilmiş) = ham image_02/data/<başlangıç+i>;
  3. zaman: times.txt ile ham image_02 zaman damgalarının başlangıca göre farkı;
  4. kalibrasyon: odometri calib.txt P2 = ham P_rect_02; Tr = R_rect_00 · [R|T]_velo_to_cam.
Bir denetimden kalan dizi kullanılmaz (GECTI = False)."""
import argparse
import datetime as dt
import json
import os

import numpy as np
from PIL import Image

HAM = "/dataset/kitti/raw"
OD = "/home/mehmet/veri/kitti/odometry"
ORNEK = "/home/mehmet/veri/kitti/odometry_ornek"


def eslemeler():
    satirlar = open(f"{OD}/devkit/readme.txt").read().splitlines()
    i = next(k for k, s in enumerate(satirlar) if s.startswith("Nr.     Sequence name"))
    out = {}
    for s in satirlar[i + 2:i + 13]:
        p = s.split()
        out[p[0].rstrip(":")] = (p[1], int(p[2]), int(p[3]))
    return out


def damgalar(yol):
    out = []
    for s in open(yol):
        s = s.strip()
        if not s:
            continue
        gun, saat = s.split(" ")
        h, m, sn = saat.split(":")
        t = dt.datetime.strptime(gun, "%Y-%m-%d").replace(hour=int(h), minute=int(m)).timestamp() + float(sn)
        out.append(t)
    return np.array(out)


def calib_oku(yol):
    d = {}
    for s in open(yol):
        if ":" in s:
            k, v = s.split(":", 1)
            try:
                d[k] = np.array([float(x) for x in v.split()])
            except ValueError:
                pass
    return d


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--json", default="/home/mehmet/veri/kitti/dogrulama.json")
    a = ap.parse_args()
    sayim = json.load(open(f"{ORNEK}/sayim.json"))
    sonuc = {}
    for dizi, (surus, bas, bit) in sorted(eslemeler().items()):
        tarih = surus[:10]
        kok = f"{HAM}/{tarih}/{surus}_sync"
        r = dict(surus=surus, bas=bas, bit=bit)
        if not os.path.isdir(kok):
            r["GECTI"] = False; r["neden"] = "ham sürüş yok"; sonuc[dizi] = r; print(dizi, surus, "ham sürüş yok"); continue
        n = bit - bas + 1
        say = {k: len(os.listdir(f"{kok}/{k}/data")) for k in ("image_02", "image_03", "velodyne_points", "oxts")}
        r["ham_sayi"] = say
        r["poses"] = sum(1 for _ in open(f"{OD}/dataset/poses/{dizi}.txt"))
        r["times"] = sum(1 for _ in open(f"{OD}/dataset/sequences/{dizi}/times.txt"))
        r["od_image_2"] = sayim.get(dizi)
        say_ok = r["poses"] == r["times"] == r["od_image_2"] == n and min(say.values()) >= bit + 1
        # piksel eşliği
        pik = []
        for i in (0, n // 2, n - 1):
            o = np.asarray(Image.open(f"{ORNEK}/{dizi}/{i:06d}.png"))
            h = np.asarray(Image.open(f"{kok}/image_02/data/{bas + i:010d}.png"))
            pik.append(dict(kare=i, ham=bas + i, ayni=bool(o.shape == h.shape and np.array_equal(o, h)),
                            boyut=list(o.shape)))
        pik_ok = all(p["ayni"] for p in pik)
        # zaman
        t_od = np.loadtxt(f"{OD}/dataset/sequences/{dizi}/times.txt")
        t02 = damgalar(f"{kok}/image_02/timestamps.txt")[bas:bit + 1]
        t00 = damgalar(f"{kok}/../{surus}_sync/image_00/timestamps.txt")[bas:bit + 1] if os.path.exists(f"{kok}/image_00/timestamps.txt") else None
        r["zaman_fark_max_ms_image02"] = float(np.max(np.abs((t02 - t02[0]) - t_od)) * 1e3)
        if t00 is not None:
            r["zaman_fark_max_ms_image00"] = float(np.max(np.abs((t00 - t00[0]) - t_od)) * 1e3)
        zaman_ok = min(r["zaman_fark_max_ms_image02"], r.get("zaman_fark_max_ms_image00", 1e9)) < 1.0
        # kalibrasyon
        co = calib_oku(f"{OD}/dataset/sequences/{dizi}/calib.txt")
        cc = calib_oku(f"{HAM}/{tarih}/calib_cam_to_cam.txt")
        vc = calib_oku(f"{HAM}/{tarih}/calib_velo_to_cam.txt")
        R0 = np.eye(4); R0[:3, :3] = cc["R_rect_00"].reshape(3, 3)
        Tvc = np.eye(4); Tvc[:3, :3] = vc["R"].reshape(3, 3); Tvc[:3, 3] = vc["T"]
        Tr = (R0 @ Tvc)[:3]
        r["P2_fark_max"] = float(np.max(np.abs(co["P2"] - cc["P_rect_02"])))
        r["Tr_fark_max"] = float(np.max(np.abs(co["Tr"].reshape(3, 4) - Tr)))
        kal_ok = r["P2_fark_max"] < 1e-3 and r["Tr_fark_max"] < 1e-3
        r.update(piksel=pik, sayi_ok=bool(say_ok), piksel_ok=bool(pik_ok), zaman_ok=bool(zaman_ok), kalibrasyon_ok=bool(kal_ok))
        r["GECTI"] = bool(say_ok and pik_ok and zaman_ok and kal_ok)
        sonuc[dizi] = r
        print(f"{dizi} {surus} {bas}-{bit} n={n} poses={r['poses']} times={r['times']} od_img2={r['od_image_2']} "
              f"ham={say} piksel={[p['ayni'] for p in pik]} zaman02={r['zaman_fark_max_ms_image02']:.3f}ms "
              f"zaman00={r.get('zaman_fark_max_ms_image00', float('nan')):.3f}ms P2={r['P2_fark_max']:.1e} "
              f"Tr={r['Tr_fark_max']:.1e} -> {'GEÇTİ' if r['GECTI'] else 'KALDI'}")
    json.dump(sonuc, open(a.json, "w"), indent=1)


if __name__ == "__main__":
    main()

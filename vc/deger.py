#!/usr/bin/env python3
"""Koşu değerlendirmesi: lvio/kitti/keval.py'nin ölçüleri ve kuralları (yatay APE, KITTI t_err / r_err, kapsam, ıraksama).
  deger.py <fl/ad | lv/ad ...>   -> sonuc/<...>/olcu.json"""
import json
import os
import sys

import numpy as np

KOK = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, f"{KOK}/lvio/kitti")
import keval as kv  # noqa: E402
from keval import kd, ko  # noqa: E402


def degerlendir(ad):
    rd = f"{KOK}/sonuc/{ad}"
    alg, kan, dz, bag = open(f"{rd}/kol.txt").read().split()[:4]
    D = ko.Dizi(dz)
    G, t = D.gt(), D.t_tetik
    z = json.load(open(f"{rd}/zaman.json")) if os.path.exists(f"{rd}/zaman.json") else {}
    if alg == "fastlivo2":
        y, cer = f"{rd}/fastlivo2_poz.txt", "imu"
    else:
        y, cer = f"{rd}/tum.txt", "velodyne"
    e = np.loadtxt(y).reshape(-1, 8) if os.path.exists(y) and os.path.getsize(y) else np.zeros((0, 8))
    out = dict(ad=ad, alg=alg, kanal=kan, dizi=dz, bag=bag, ek=open(f"{rd}/kol.txt").read().split()[4:], zaman=z, n_poz=len(e))
    if len(e):
        baz = 86400.0 * np.floor(e[0, 0] / 86400.0)
        e[:, 0] -= baz
        e = e[np.argsort(e[:, 0])]
        ok = np.all(np.isfinite(e[:, 1:8]), axis=1) & (np.linalg.norm(e[:, 4:8], axis=1) > 0)
        e = kv.velo_cercevesi(e[ok], cer, D.kal["T_velo_imu"])
    E = kv.ara_deger(e, t)
    out.update(kd.kol_degerlendir(E, G, t, D.kal["T_cam0_velo"], np.c_[t, G[:, :3, 3]]))
    out["kapsam"] = out.get("gecerli_pay", 0.0)
    gec = ~kd.bos(E)
    k = np.flatnonzero(gec)
    out["en_uzun_kayip_s"] = float(max(np.max(np.diff(t[k]), initial=0), t[k[0]] - t[0], t[-1] - t[k[-1]])) if len(k) else float(t[-1] - t[0])
    bitti = z.get("bitti", True) if alg == "fastlivo2" else (z.get("dugumler_oynatma_sonunda_canli", 0) == 1 and z.get("play_cikis", 1) == 0)
    out["basarisiz"] = bool(not bitti or out["kapsam"] < 0.9 or out["en_uzun_kayip_s"] > 5.0)
    out["iraksadi"] = bool((out.get("ape_yatay") or 0) > 20.0 or (out.get("kitti_t_yuzde") or 0) > 10.0)
    json.dump(out, open(f"{rd}/olcu.json", "w"), indent=1, default=float)
    f = lambda k, s: "–" if out.get(k) is None else s.format(out[k])  # noqa: E731
    print(f"{ad}: yatay {f('ape_yatay', '{:.3f}')} 3B {f('ape_3b', '{:.3f}')} t_err {f('kitti_t_yuzde', '{:.3f}')} r_err {f('kitti_r_derece_m', '{:.5f}')} "
          f"kapsam {out['kapsam']:.3f}{' BAŞARISIZ' if out['basarisiz'] else ''}{' IRAKSADI' if out['iraksadi'] else ''} süre {z.get('sure_s', 0):.0f} s")


if __name__ == "__main__":
    for a in sys.argv[1:]:
        degerlendir(a)

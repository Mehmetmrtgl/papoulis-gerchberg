#!/usr/bin/env python3
"""LU/EKF hat koşularının özeti (ana makinede; önce kos.sh, citrusfarm_degerlendir.sh ve faz2_ozet.py koşmuş olmalı).

Koşu başına yatay APE, yatay yol oranı ve yön payı (bolum_degerlendir tanımları; faz2.json'dan): zed, pg (ana hat, LU = 10
tekerlek), pg_son (LU = 1), pg_ekf (LU = 10, EKF ile taşıma), pg_teker (pg_ekf'nin eşi, tekerlekle taşıma). EKF'nin kendi yörüngesi (/ekf/odom) aynı tanımlarla ayrıca
değerlendirilir (<koşu>/ekf_degerlendirme/). Eşli farklar koşu başına; işaret testi ve kesin permütasyon testi (faz2_ozet).
Bağlam: Aşama 2'nin 6 koşusundaki aynı kollar (zed, pg, pg_son).
Kullanım: python3 hat_ozet.py results/lu_ekf_1 results/lu_ekf_2 ... [--baglam results/faz2_1 ...] [--json çıktı.json]
"""
import argparse
import csv
import json
import os
import shutil
import sys

import numpy as np

BURASI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(BURASI))
import bolum_degerlendir as bd  # noqa: E402
from faz2_ozet import isaret_p, permutasyon_p  # noqa: E402

A = argparse.Namespace(esik=5.0, parca=2.0, pay=1, tmax=0.05, bosluk=0.5, dizin="degerlendirme")
KOLLAR = ("zed", "pg", "pg_son", "pg_ekf", "pg_teker")
OLCU = (("ape_yatay", "yatay APE (m)"), ("yol_orani", "yol oranı"), ("ape_yalniz_yon", "yön payı (m)"))


def ekf_degerlendir(kosu):
    d = os.path.join(kosu, "ekf_degerlendirme")
    dd = os.path.join(d, A.dizin)
    os.makedirs(dd, exist_ok=True)
    shutil.copy(os.path.join(kosu, A.dizin, "gps_fix_odometry.tum"), os.path.join(dd, "gps_fix_odometry.tum"))
    shutil.copy(os.path.join(kosu, A.dizin, "ekf_odom.tum"), os.path.join(dd, "rtabmap_ekf_odom.tum"))
    bd.kos_isle(d, A)
    for r in csv.DictReader(open(os.path.join(dd, "bolumler.csv"))):
        if r["tur"] == "hepsi" and r["kol"] == "ekf":
            return {k: float(r[k]) for k, _ in OLCU}
    return None


def kosu_oku(kosu, ekf=True):
    J = json.load(open(os.path.join(kosu, A.dizin, "faz2.json")))
    out = {}
    for k in KOLLAR:
        K = J["kollar"].get(k)
        if K is None:
            continue
        out[k] = dict(K["tam"]) if K["tam"] else None
        if out[k] is not None:
            out[k]["kayip_pay"] = K["kayip_pay"]
            out[k]["inlier_ort"] = K["inlier_ort"]
    if ekf and os.path.isfile(os.path.join(kosu, A.dizin, "ekf_odom.tum")):
        out["ekf"] = ekf_degerlendir(kosu)
    return out


def main():
    p = argparse.ArgumentParser()
    p.add_argument("kosu", nargs="+")
    p.add_argument("--baglam", nargs="*", default=[])
    p.add_argument("--json")
    a = p.parse_args()
    R = {os.path.basename(os.path.normpath(k)): kosu_oku(k) for k in a.kosu}
    B = {os.path.basename(os.path.normpath(k)): kosu_oku(k, ekf=False) for k in a.baglam}
    kollar = [k for k in KOLLAR + ("ekf",) if any(r.get(k) for r in R.values())]
    print("== Koşu başına (tam koşu) ==")
    for anah, et in OLCU:
        print(f"  {et}")
        for ad, r in R.items():
            print(f"    {ad:12s} " + " | ".join(f"{k} {r[k][anah]:.3f}" if r.get(k) else f"{k} -" for k in kollar))
        for k in kollar:
            v = [r[k][anah] for r in R.values() if r.get(k)]
            if v:
                print(f"    ortalama {k:7s} {np.mean(v):.3f} [{min(v):.3f}, {max(v):.3f}] (n = {len(v)})")
    print("\n== Eşli farklar (A − B, koşu başına) ==")
    ciftler = (("pg_ekf", "zed"), ("pg_ekf", "pg_son"), ("pg_ekf", "pg_teker"), ("pg_teker", "pg_son"), ("pg_ekf", "pg"),
               ("pg_son", "zed"))
    ozet = {}
    for x, y in ciftler:
        for anah, et in OLCU:
            fn = (lambda t: abs(t - 1)) if anah == "yol_orani" else (lambda t: t)
            f = [fn(r[x][anah]) - fn(r[y][anah]) for r in R.values() if r.get(x) and r.get(y)]
            if f:
                et2 = "|yol oranı − 1|" if anah == "yol_orani" else et
                print(f"  {x:7s} − {y:7s} {et2:16s} n = {len(f)}: {', '.join(f'{v:+.3f}' for v in f)} | ort. {np.mean(f):+.3f}, "
                      f"A küçük {sum(v < 0 for v in f)}/{len(f)}, işaret p = {isaret_p(f):.3f}, permütasyon p = {permutasyon_p(f):.3f}")
                ozet[f"{x}-{y}:{anah}"] = f
    if B:
        print("\n== Bağlam: Aşama 2 koşuları (aynı ayar; pg_ekf yok) ==")
        for k in ("zed", "pg", "pg_son"):
            v = [r[k]["ape_yatay"] for r in B.values() if r.get(k)]
            if v:
                print(f"  {k:7s} yatay APE ort. {np.mean(v):.3f} [{min(v):.3f}, {max(v):.3f}] (n = {len(v)})")
    if a.json:
        json.dump(dict(kosular=R, baglam=B, farklar=ozet), open(a.json, "w"), indent=1, ensure_ascii=False)


if __name__ == "__main__":
    main()

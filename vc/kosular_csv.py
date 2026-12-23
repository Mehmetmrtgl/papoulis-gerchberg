#!/usr/bin/env python3
"""Bütün koşuların özeti tek CSV'de (docs/duzeltme_kosular.csv): sonuc/{fl,flc,lv,lv_yuk}/*/olcu.json + kol.txt; RTAB-Map için veri/rtab/oz_ozet.json.
fl: çevrimdışı FAST-LIVO2, flc: canlı FAST-LIVO2, lv: canlı LVI-SAM, lv_yuk: zamanlaması bozulduğu için sayılmayan LVI-SAM koşusu."""
import csv, glob, json, os
V = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
al = lambda o, k, b: "" if o.get(k) is None else f"{o[k]:.{b}f}"
with open(f"{V}/docs/duzeltme_kosular.csv", "w", newline="") as f:
    w = csv.writer(f); n = 0
    w.writerow(["tur", "kosu", "dizi", "bulut", "ayar", "yatay_ape_m", "ape_3b_m", "t_err_yuzde", "r_err_derece_m", "kapsam", "iraksadi", "basarisiz", "sure_s", "bellek_gb"])
    for tur in ("fl", "flc", "lv", "lv_yuk"):
        for y in sorted(glob.glob(f"{V}/sonuc/{tur}/*/olcu.json")):
            o = json.load(open(y)); d = os.path.dirname(y); k = open(f"{d}/kol.txt").read().split()
            z = json.load(open(f"{d}/zaman.json")) if os.path.exists(f"{d}/zaman.json") else {}
            w.writerow([tur, os.path.basename(d), k[2], k[3], " ".join(k[4:]), al(o, "ape_yatay", 3), al(o, "ape_3b", 3), al(o, "kitti_t_yuzde", 3), al(o, "kitti_r_derece_m", 5),
                        al(o, "kapsam", 3), int(o["iraksadi"]), int(o["basarisiz"]), z.get("sure_s", ""), z.get("bellek_gb", "")]); n += 1
    y = f"{V}/veri/rtab/oz_ozet.json"
    if os.path.exists(y):
        for ad, kol in json.load(open(y)).items():
            for k, o in kol.items():
                w.writerow(["rtabmap", ad, "09", k, "kendi pozuyla birikim", al(o, "ape_yatay", 3), al(o, "ape_3b", 3), al(o, "kitti_t_yuzde", 3), al(o, "kitti_r_derece_m", 5), al(o, "gecerli_pay", 3), 0, 0, "", ""]); n += 1
print(n, "koşu")

#!/usr/bin/env python3
"""FAST-LIVO2 koşularında ani tökezlemeler: tokezleme.py <dizi> ...   (sonuc/fl/<kol>_<dizi>_f<faz>/lio.txt)
Bir karede gerçek noktaların ortalama artığı önceki 10 karenin ortancasının 1.25 katını aşıyor VE güncellemede kullanılan
gerçek nokta %8'den çok düşüyorsa sayılır; 2 s içindekiler tek olay."""
import json
import os
import sys

import numpy as np

V = os.path.dirname(os.path.dirname(os.path.abspath(__file__))) + "/sonuc/fl/"
KOL = ("k16", "pb5", "p1", "pbf5", "pf", "pb50", "boz_m2", "bpb", "bp")


def lio(a):
    R = [x.split() for x in open(V + a + "/lio.txt")]
    n = max(map(len, R))
    return np.array([x for x in R if len(x) == n], float)


def olay(a):
    L = lio(a)
    t, u, r, o = L[:, 0] - L[0, 0], L[:, 2], L[:, 4], []
    for i in range(30, len(L)):
        ro, uo = np.median(r[i - 10:i]), np.median(u[i - 10:i])
        if r[i] > 1.25 * ro and u[i] < 0.92 * uo and (not o or t[i] - o[-1][0] > 2):
            o.append((t[i], r[i] / ro))
    return o, len(L)


for dz in sys.argv[1:]:
    print("== dizi", dz)
    for k in KOL:
        for f in range(3):
            a = f"{k}_{dz}_f{f}"
            if all(os.path.exists(f"{V}{a}/{y}") for y in ("lio.txt", "olcu.json")):
                o, n = olay(a)
                print("%-14s APE %5.2f  kare %d  olay %2d : %s" % (a, json.load(open(f"{V}{a}/olcu.json"))["ape_yatay"], n, len(o),
                                                                 " ".join("%.0f s (×%.2f)" % x for x in o[:14])))

#!/usr/bin/env python3
"""Koşu tablosu: tablo.py [fl|lv] [süzgeç]   kol × dizi, faz başına yatay APE (ortalama)"""
import glob, json, os, re, sys
import numpy as np
V = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
alt, suz = (sys.argv + ["fl", ""])[1:3] if len(sys.argv) > 2 else ((sys.argv + ["fl"])[1], "")
t = {}
for p in glob.glob(f"{V}/sonuc/{alt}/*/olcu.json"):
    o = json.load(open(p))
    m = re.match(r"(.+)_(\d\d)_f(\d+)$", os.path.basename(os.path.dirname(p)))
    if not m or (suz and not re.search(suz, m[1])):
        continue
    t.setdefault(m[1], {}).setdefault(m[2], {})[int(m[3])] = (None if o["basarisiz"] else o["ape_yatay"], o.get("kitti_t_yuzde"), o.get("basarisiz"))
dz = sorted({d for k in t.values() for d in k})
print(f"{'kol':16s}" + "".join(f"{d:>34s}" for d in dz))
for k in sorted(t):
    s = f"{k:16s}"
    for d in dz:
        q = t[k].get(d, {})
        v = [q[f][0] for f in sorted(q)]
        g = [x for x in v if x is not None]
        te = [q[f][1] for f in sorted(q) if q[f][0] is not None]
        s += f"{(('%.2f' % np.mean(g)) if g else '-') + ' [' + ' '.join('X' if x is None else '%.2f' % x for x in v) + ']' + ((' t%.2f' % np.mean(te)) if te else ''):>34s}" if q else " " * 34
    print(s)

#!/usr/bin/env python3
"""KITTI'nin eşzamanlı OXTS dosyalarında ara değerle doldurulmuş kareler (oxts_bosluk.py <dizi ...>). Eksik OXTS verisi doğrusal ara değerle doldurulmuş, durum alanları (posmode, velmode, orimode) -1.
Boşlukta wz'nin toplamı ile OXTS yöneliminin değişimi karşılaştırılır: farkı, jiroskopu toplayan EKF kaçırır. GT de aynı çözümden geldiği için boşluğun içinde ara değerdir."""
import os, sys
import numpy as np
KOK = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path[:0] = [f"{KOK}/lvio/kitti", f"{KOK}/scripts/kitti"]
from keval import ko  # noqa: E402
for d in sys.argv[1:]:
    D = ko.Dizi(d); o = D.oxts(); t = np.asarray(D.t_oxts); s = o[:, 27] < 0; b = np.flatnonzero(np.diff(np.r_[0, s, 0])); y = np.degrees(np.unwrap(o[:, 5]))
    print(f"{d}: {int(s.sum())} / {len(s)} kare ara değer" + "".join(f" | {t[i] - t[0]:.1f}–{t[j - 1] - t[0]:.1f} s: yönelim {y[min(j, len(y) - 1)] - y[i - 1]:+.2f}°, wz toplamı {np.degrees(np.trapz(o[i - 1:j + 1, 19], t[i - 1:j + 1])):+.2f}°" for i, j in zip(b[::2], b[1::2])))

#!/usr/bin/env python3
"""EKF'nin jiroskop sapması doğru mu? ekf_sapma.py <dizi ...>. EKF, OXTS açısal hızından duruşlarda ölçülen sapmayı (oxts_sapma.json) çıkarıyor. (O duruşlarda aracın gerçekten dönüp dönmediği: vc/ekf_durus.py.) Burada EKF'nin gövde çerçevesindeki
küçük dönüşlerine bu sapma geri ekleniyor (aynı filtre, sapma = 0) ve iki hâlin dönme hızı hatası karşılaştırılıyor: düz 16 FAST-LIVO2'ye göre (GT'siz) ve GT'ye göre (denetim)."""
import json, os, sys
import numpy as np
KOK = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path[:0] = [f"{KOK}/lvio/kitti", f"{KOK}/scripts/kitti", f"{KOK}/vc"]
from keval import ko  # noqa: E402
from ekf_duzelt import don  # noqa: E402


def log(R):
    a = np.arccos(np.clip((np.trace(R, axis1=1, axis2=2) - 1) / 2, -1, 1)); v = np.stack([R[:, 2, 1] - R[:, 1, 2], R[:, 0, 2] - R[:, 2, 0], R[:, 1, 0] - R[:, 0, 1]], -1); s = np.where(a > 1e-7, a / (2 * np.sin(np.maximum(a, 1e-7))), 0.5); return v * s[:, None]


if __name__ == "__main__":
    B = json.load(open(f"{ko.CIKTI}/oxts_sapma.json"))
    for d in sys.argv[1:]:
        D = ko.Dizi(d); Ti = D.kal["T_velo_imu"]; Tiv = np.linalg.inv(Ti); b = np.degrees(B[d]["sapma"]); e = np.loadtxt(f"{KOK}/sonuc/fl/k16_{d}_f0/fastlivo2_poz.txt").reshape(-1, 8); e[:, 0] -= 86400 * np.floor(e[0, 0] / 86400); e = e[np.argsort(e[:, 0])]
        ek = ko.PozTablosu.tum(f"{ko.CIKTI}/ekf/{d}.tum"); lv = ko.PozTablosu(e[:, 0], e[:, 1:4], e[:, 4:8]); gt = ko.PozTablosu.matrislerden(D.t_tetik, D.gt() @ Ti); t = np.arange(e[0, 0] + 3, e[-1, 0] - 1.2, 0.1); dt = 0.9
        w = lambda P, s=0.0: np.degrees(log(np.einsum("nji,njk->nik", P.poz(t + s)[0], P.poz(t + dt + s)[0]))) / dt  # noqa: E731
        E, L, G = w(ek, 0.075), w(lv), w(gt); f = lambda x: " ".join(f"{v:+.4f}" for v in x)  # noqa: E731
        print(f"{d} çıkarılan sapma (x y z, °/s) {f(b)} [{B[d]['kaynak'][:22]}] | EKF − FAST-LIVO2 {f((E - L).mean(0))} | EKF − GT {f((E - G).mean(0))} | sapma çıkarılmasaydı − GT {f((E - G).mean(0) + b)} | FAST-LIVO2 − GT {f((L - G).mean(0))}")

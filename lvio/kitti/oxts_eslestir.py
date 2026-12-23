#!/usr/bin/env python3
"""Extract OXTS (100 Hz) ile sync OXTS'yi (10 Hz, kare başına) eşleştirir ve zaman kaymasını ölçer (ana makinede, python3 -I).
  oxts_eslestir.py 05 07 09  -> results/lvio/kitti_kanal/oxts_eslestirme.json
Her sync karesinin OXTS satırı, extract'ta aynı satırı (30 alanın hepsi) arar; bulunan satırın extract damgası − sync damgası.
Ayrıca extract örnek aralıkları (medyan, en büyük, sıfır/negatif) ve sync damgalarının LiDAR tetiğine göre farkı."""
import json
import os
import sys

import numpy as np

KOK = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, "/home/mehmet/papoulis-gerchberg-version-claude/scripts/kitti")
import k_ortak as ko  # noqa: E402


def ext_kok(dizi):
    s = ko.ESLEME[dizi][0]
    return f"{ko.HAM}/{s[:10]}/{s}_extract/oxts"


def ext_oku(dizi):
    E = ext_kok(dizi)
    t = ko.damga_oku(f"{E}/timestamps.txt")
    X = np.array([np.loadtxt(f"{E}/data/{i:010d}.txt") for i in range(len(t))])
    return t, X


def main():
    out = {}
    for dz in sys.argv[1:]:
        d = ko.Dizi(dz)
        S = d.oxts()
        te, X = ext_oku(dz)
        dt = np.diff(te)
        # eşleme: lat, lon, alt, roll, pitch, yaw tam eşit
        anahtar = {tuple(np.round(x[:6], 9)): i for i, x in enumerate(X)}
        idx = np.array([anahtar.get(tuple(np.round(s[:6], 9)), -1) for s in S])
        ok = idx >= 0
        tam = np.array([np.allclose(S[k], X[idx[k]], atol=1e-9) for k in np.flatnonzero(ok)])
        kay = te[idx[ok]] - d.t_oxts[ok]
        out[dz] = dict(
            surus=ko.ESLEME[dz][0], extract_ornek=int(len(te)), extract_sure_s=float(te[-1] - te[0]),
            extract_aralik_ms=dict(medyan=float(1e3 * np.median(dt)), en_kucuk=float(1e3 * dt.min()), en_buyuk=float(1e3 * dt.max()),
                                   p99=float(1e3 * np.percentile(dt, 99)), sifir_negatif=int((dt <= 0).sum()), buyuk_20ms=int((dt > 0.02).sum())),
            extract_kapsar=bool(te[0] <= d.t_bas[0] and te[-1] >= d.t_son[-1]),
            extract_bas_eksi_tarama_bas_s=float(te[0] - d.t_bas[0]), extract_son_eksi_tarama_son_s=float(te[-1] - d.t_son[-1]),
            sync_kare=int(len(S)), eslesen=int(ok.sum()), tam_satir_esit=int(tam.sum()),
            kayma_ms=dict(medyan=float(1e3 * np.median(kay)), ort=float(1e3 * kay.mean()), en_kucuk=float(1e3 * kay.min()),
                          en_buyuk=float(1e3 * kay.max()), mutlak_p95=float(1e3 * np.percentile(np.abs(kay), 95))),
            sync_oxts_eksi_lidar_tetik_ms=dict(medyan=float(1e3 * np.median(d.t_oxts - d.t_tetik)),
                                               mutlak_en_buyuk=float(1e3 * np.abs(d.t_oxts - d.t_tetik).max())),
            ivme_ilk_1s_ort_flu=[float(v) for v in X[(te >= d.t_bas[0]) & (te < d.t_bas[0] + 1), 14:17].mean(0)],
            ivme_ilk_1s_ort_xyz=[float(v) for v in X[(te >= d.t_bas[0]) & (te < d.t_bas[0] + 1), 11:14].mean(0)])
        print(dz, json.dumps(out[dz], ensure_ascii=False))
    os.makedirs(f"{KOK}/results/lvio/kitti_kanal", exist_ok=True)
    json.dump(out, open(f"{KOK}/results/lvio/kitti_kanal/oxts_eslestirme.json", "w"), indent=1, ensure_ascii=False)


if __name__ == "__main__":
    main()

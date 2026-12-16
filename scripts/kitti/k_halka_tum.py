#!/usr/bin/env python3
"""Halka denetimi, dizinin BÜTÜN taramalarında (k_halka.py her 100. taramaya bakar): parça sayısı, düzeltmesiz ve
kaçıklıkla düzeltilmiş (k_ortak.KACIK_C) ortanca yükselme sırası, kaçıklık modeliyle atamanın tarama sırasıyla uyuşması.
Ana makinede: python3 -I k_halka_tum.py 05 07 09  -> /home/mehmet/veri/kitti/halka_tum_tarama.json"""
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import k_ortak as ko  # noqa: E402


def main():
    os.nice(15)
    out = {}
    for d in sys.argv[1:]:
        D = ko.Dizi(d)
        n_ham = n_duz = 0
        uy, kotu = [], []
        for i in range(D.n):
            p = D.velo(i)
            x, y = p[:, 0], p[:, 1]
            s = np.where(((x > 0) & (y < 0))[:-1] & ((x > 0) & (y >= 0))[1:])[0] + 1
            r = np.zeros(len(p), int)
            r[s] = 1
            r = np.cumsum(r)
            if r[-1] != 63:
                kotu.append([i, f"{r[-1] + 1} parça"])
                continue
            el = ko.yukselme(p)
            rr = np.maximum(np.linalg.norm(p[:, :3], axis=1), 0.5)
            n_ham += bool(np.all(np.diff([np.median(el[r == k]) for k in range(64)]) < 0))
            ok = bool(np.all(np.diff([np.median((el - ko.KACIK_C[r] / rr)[r == k]) for k in range(64)]) < 0))
            n_duz += ok
            if not ok:
                kotu.append([i, "sıra"])
            tah = np.argmin(np.abs(el[:, None] - (ko.KACIK_THETA[None, :] + ko.KACIK_C[None, :] / rr[:, None])), axis=1)
            uy.append(float((tah == r).mean()))
        out[d] = dict(tarama=D.n, ham_gecen=int(n_ham), duzeltilmis_gecen=int(n_duz), model_uyusma_en_az=min(uy),
                      model_uyusma_ortanca=float(np.median(uy)), kotu=kotu)
        print(d, json.dumps({k: v for k, v in out[d].items() if k != "kotu"}), "kötü", kotu[:10], flush=True)
    json.dump(out, open(f"{ko.CIKTI}/halka_tum_tarama.json", "w"), indent=1)


if __name__ == "__main__":
    main()

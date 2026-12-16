#!/usr/bin/env python3
"""KITTI halka türetimi ve nokta zamanı denetimi (adım 2). Ana makinede (scipy). Kullanım:
  k_halka.py [--diziler 00,01,...] [--adim 50] [--json /home/mehmet/veri/kitti/halka_denetim.json]
1. Tarama sırasından halkalar (k_ortak.halkalar): kaç taramada 64 parça + kesin azalan yükselme sırası; halka başına
   nokta sayısı; halka yükselme açıları (ortanca).
2. Yalnız yükselme açısıyla atama (her nokta en yakın halka merkezine; merkezler = dizinin halka ortancaları) ile
   tarama sırasının uyuşması, uzaklık kutularında; ayrıca lazer başına dikey kaçıklık modeliyle (el = θ_k + c_k/mesafe,
   örneklerin ilk yarısında uydurulup ikinci yarısında sınanır).
3. Azimut adımı: halka içinde ardışık noktaların azimut farkının ortancası (görünürlük ızgarasının açı adımı için).
4. Dönüş yönü: ardışık iki tarama GT pozlarıyla dünyaya taşınır (her nokta kendi zamanında); taramalar arası en yakın
   komşu artığı (3–40 m noktalar) üç varsayımla: A saat yönü (k_ortak.nokta_zamani), B saat yönü tersi (arkadan
   başlayıp azimut artarak), Y düzeltmesiz (hepsi tetik zamanı). Doğru varsayımın artığı en küçük olmalı; dönüşlerde
   fark büyür.
"""
import argparse
import json
import os
import sys

import numpy as np
from scipy.spatial import cKDTree

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import k_ortak as ko  # noqa: E402

os.nice(10)


def zaman(var, p, tb, ts, tt):
    if var == "A":
        return ko.nokta_zamani(p, tb, ts)
    if var == "B":
        return tb + np.mod(ko.azimut(p) + 180.0, 360.0) / 360.0 * (ts - tb)
    return np.full(len(p), tt)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--diziler", default=",".join(ko.ESLEME))
    ap.add_argument("--adim", type=int, default=50)
    ap.add_argument("--yon_diziler", default="05,07,09")
    ap.add_argument("--json", default=f"{ko.CIKTI}/halka_denetim.json")
    a = ap.parse_args()
    out = {}
    for d in a.diziler.split(","):
        D = ko.Dizi(d)
        gec, say, el_m, az_adim, n_tar = 0, [], [], [], 0
        ornek = []
        for i in range(0, D.n, a.adim):
            p = D.velo(i)
            n_tar += 1
            r = ko.halkalar(p)
            if r is None:
                continue
            gec += 1
            el = ko.yukselme(p)
            say.append(np.bincount(r, minlength=64))
            el_m.append([np.median(el[r == k]) for k in range(64)])
            az = ko.azimut(p)
            for k in (0, 20, 40, 63):
                dz = np.diff(az[r == k])
                dz = dz[(dz > 0) & (dz < 1.0)]
                if len(dz):
                    az_adim.append(np.median(dz))
            ornek.append((p, r))
        say, el_m = np.array(say), np.array(el_m)
        merkez = np.median(el_m, axis=0)
        # yükselme açısıyla atama
        kutular = [(0, 10), (10, 20), (20, 40), (40, 200)]
        uy = {f"{lo}-{hi}": [0, 0] for lo, hi in kutular}
        # kaçıklık modeli: her lazerin yükselme açısı uzaklıkla el = θ_k + c_k / mesafe (dikey kaçıklık); ilk yarıdaki
        # taramalardan tarama sırası etiketleriyle uydurulur, ikinci yarıda en yakın modele atanır
        yarim = max(1, len(ornek) // 2)
        A_ = {k: [] for k in range(64)}
        for p, r in ornek[:yarim]:
            el, m_ = ko.yukselme(p), np.linalg.norm(p, axis=1)
            for k in range(64):
                s_ = (r == k) & (m_ > 2)
                A_[k].append(np.c_[el[s_], 1.0 / m_[s_]])
        model = np.array([np.polyfit(np.concatenate(A_[k])[:, 1], np.concatenate(A_[k])[:, 0], 1) for k in range(64)])
        uy_m = {f"{lo}-{hi}": [0, 0] for lo, hi in kutular}
        for p, r in ornek[yarim:]:
            el, m_ = ko.yukselme(p), np.linalg.norm(p, axis=1)
            tah = model[None, :, 0] / np.maximum(m_[:, None], 0.5) + model[None, :, 1]
            rr = np.argmin(np.abs(el[:, None] - tah), axis=1)
            for lo, hi in kutular:
                m = (m_ >= lo) & (m_ < hi)
                uy_m[f"{lo}-{hi}"][0] += int((rr[m] == r[m]).sum())
                uy_m[f"{lo}-{hi}"][1] += int(m.sum())
        for p, r in ornek:
            el = ko.yukselme(p)
            rr = np.argmin(np.abs(el[:, None] - merkez[None, :]), axis=1)
            mesafe = np.linalg.norm(p, axis=1)
            for lo, hi in kutular:
                m = (mesafe >= lo) & (mesafe < hi)
                uy[f"{lo}-{hi}"][0] += int((rr[m] == r[m]).sum())
                uy[f"{lo}-{hi}"][1] += int(m.sum())
        oran = np.median((D.t_tetik - D.t_bas) / (D.t_son - D.t_bas))
        o = dict(tarama=n_tar, gecen=gec, halka_nokta_min=int(say.min()), halka_nokta_ortanca=float(np.median(say)),
                 halka_nokta_max=int(say.max()), halka_basina_ortanca=np.median(say, axis=0).round(0).tolist(),
                 yukselme_merkez=merkez.round(3).tolist(), yukselme_ust_alt=[float(merkez[0]), float(merkez[-1])],
                 yukselme_ile_uyusma={k: (v[0] / max(v[1], 1)) for k, v in uy.items()},
                 kacik_model_ile_uyusma={k: (v[0] / max(v[1], 1)) for k, v in uy_m.items()},
                 kacik_model_theta=model[:, 1].round(3).tolist(), kacik_model_c=model[:, 0].round(3).tolist(),
                 azimut_adim_derece=float(np.median(az_adim)), tetik_orani=float(oran),
                 tarama_suresi_ms=float(np.median(D.t_son - D.t_bas) * 1e3))
        print(d, f"halka denetimi {gec}/{n_tar}; nokta/halka min {o['halka_nokta_min']} ortanca "
              f"{o['halka_nokta_ortanca']:.0f} max {o['halka_nokta_max']}; yükselme {merkez[0]:.2f}…{merkez[-1]:.2f}°; "
              f"yükselmeyle uyuşma " + ", ".join(f"{k} m {v:.3f}" for k, v in o["yukselme_ile_uyusma"].items()) +
              "; kaçıklık modeliyle " + ", ".join(f"{k} m {v:.3f}" for k, v in o["kacik_model_ile_uyusma"].items()) +
              f"; azimut adımı {o['azimut_adim_derece']:.4f}°; tetik oranı {oran:.4f}; süre {o['tarama_suresi_ms']:.1f} ms",
              flush=True)
        if d in a.yon_diziler.split(","):
            G = D.gt()
            poz = ko.PozTablosu.matrislerden(D.t_tetik, G)
            yaw = np.degrees(np.unwrap(np.arctan2(G[:, 1, 0], G[:, 0, 0])))
            hiz = np.r_[0, np.linalg.norm(np.diff(G[:, :3, 3], axis=0), axis=1) / np.diff(D.t_tetik)]
            yr = np.abs(np.gradient(yaw, D.t_tetik))
            secim = {"donus": [i for i in np.argsort(-yr) if 2 <= i < D.n - 2][:200:20],
                     "duz_hizli": [i for i in np.argsort(yr) if 2 <= i < D.n - 2 and hiz[i] > 8][:200:20]}
            yon = {}
            for ad, kareler in secim.items():
                art = {v: [] for v in "ABY"}
                for i in kareler:
                    P = {}
                    for j in (i, i + 1):
                        p = D.velo(j)
                        for v in "ABY":
                            P[(j, v)] = ko.dunyaya(p, zaman(v, p, D.t_bas[j], D.t_son[j], D.t_tetik[j]), poz)
                        P[(j, "m")] = np.linalg.norm(p, axis=1)
                    for v in "ABY":
                        agac = cKDTree(P[(i, v)])
                        m = (P[(i + 1, "m")] > 3) & (P[(i + 1, "m")] < 40)
                        dist, _ = agac.query(P[(i + 1, v)][m][::4])
                        art[v].append(float(np.median(dist)))
                yon[ad] = {v: float(np.median(x)) for v, x in art.items()}
                yon[ad]["kareler"] = [int(x) for x in kareler]
                yon[ad]["yaw_hizi_ortanca_dps"] = float(np.median(yr[kareler]))
                yon[ad]["hiz_ortanca"] = float(np.median(hiz[kareler]))
                print(f"   yön {ad}: artık ortancası A {yon[ad]['A']:.4f} m, B {yon[ad]['B']:.4f} m, düzeltmesiz "
                      f"{yon[ad]['Y']:.4f} m (yaw hızı {yon[ad]['yaw_hizi_ortanca_dps']:.1f}°/s, hız "
                      f"{yon[ad]['hiz_ortanca']:.1f} m/s, {len(kareler)} çift)", flush=True)
            o["yon"] = yon
        out[d] = o
    json.dump(out, open(a.json, "w"), indent=1)


if __name__ == "__main__":
    main()

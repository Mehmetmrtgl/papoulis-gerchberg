#!/usr/bin/env python3
"""KITTI zengin deneyi: LVI-SAM 16x10_oz (GPS'siz pozlarla 16 + 10 tarama) 05 koşularının ıraksama incelemesi (ana makinede).
  - Kare başına yatay hata (keval ile aynı hizalama: bütün yörünge, tek SE(3) Umeyama) ve başlangıç hizalaması (ilk 30 s'deki
    kareler) ile hata; karşılaştırma Aşama 1 z16x10 (OXTS EKF pozlarıyla birikim) koşuları.
  - Ayrışma zamanı: başlangıç hizalamalı hatada oz koşusunun Aşama 1 koşularının ortalamasından farkının ilk kez E m'yi aştığı
    kare (E = 1, 2, 5).
  - VINS / IMU olayları: koşunun rosout.log'undaki WARN/ERROR satırları (duvar saati); veri zamanına çevirme cikti.bag'deki
    /lvi_sam/lidar/mapping/odometry mesajlarının kayıt (duvar) zamanı -> başlık damgası doğrusal ara değeriyle.
  - Birikimde kullanılan K3 pozlarının (kk_lv_16_05_1) hatası: 9 kare (birikimin en eski taramasından en yenisine) göreli hareketin
    GT'ye göre öteleme (m) ve dönme (°) hatası, kare başına; başvuru olarak OXTS EKF'ninki.
Çıktı: results/lvio/kitti_zengin/irak05.json, sekil/irak05.png.  Kullanım: zirak05.py"""
import json
import os
import re
import subprocess
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import keval  # noqa: E402
import zsizinti as zs  # noqa: E402

ko, kd = keval.ko, keval.kd
Z = zs.Z
DZ = "05"
ESIK = (1.0, 2.0, 5.0)
BAS_S = 30.0


def hizali_hata(T, gec, G, t, bas_s=None):
    i = np.flatnonzero(gec)
    j = i if bas_s is None else i[t[i] - t[0] <= bas_s]
    R, tt = kd.bd.umeyama(T[j, :3, 3], G[j, :3, 3])
    f = T[i, :3, 3] @ R.T + tt - G[i, :3, 3]
    h = np.full(len(G), np.nan)
    h[i] = np.linalg.norm(f[:, :2], axis=1)
    return h


def olaylar(rd):
    """rosout.log WARN/ERROR -> [(duvar s, düğüm, ileti)]"""
    out = []
    for yol in sorted(__import__("glob").glob(f"{rd}/log/*/rosout.log")):
        for l in open(yol):
            m = re.match(r"(\d+\.\d+) (WARN|ERROR) (\S+) \[[^\]]*\] \[[^\]]*\] (.*)", l.strip())
            if m:
                out.append((float(m.group(1)), m.group(3), m.group(4)))
    return out


def duvar_veri(rd):
    """cikti.bag: kayıt zamanı (duvar) ve başlık damgası (veri, BAZ çıkarılmış) çiftleri; lvio_claude içinde okunur."""
    kod = ("import rosbag,sys\n"
           "for _,m,t in rosbag.Bag(sys.argv[1]).read_messages(['/lvi_sam/lidar/mapping/odometry']):\n"
           "    print(t.to_sec(), m.header.stamp.to_sec())\n")
    yol = "/lvio" + rd[len(keval.KOK):] + "/cikti.bag"
    r = subprocess.run(["docker", "exec", "lvio_claude", "bash", "-lc",
                        f"source /opt/ros/noetic/setup.bash; python3 -c \"{kod}\" {yol}"], capture_output=True, text=True)
    a = np.array([list(map(float, l.split())) for l in r.stdout.strip().splitlines()])
    a[:, 1] -= keval.BAZ
    return a


def goreli_hata(T, G, k=9):
    A = np.linalg.inv(T[:-k]) @ T[k:]
    B = np.linalg.inv(G[:-k]) @ G[k:]
    d = np.linalg.inv(B) @ A
    tr = np.linalg.norm(d[:, :3, 3], axis=1)
    ac = np.degrees(np.arccos(np.clip((np.trace(d[:, :3, :3], axis1=1, axis2=2) - 1) / 2, -1, 1)))
    return np.r_[np.full(k, np.nan), tr], np.r_[np.full(k, np.nan), ac]   # kare i: (i−k, i] birikimi


def main():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    D = ko.Dizi(DZ)
    G = D.gt()
    t = D.t_tetik
    tt = t - t[0]
    out = {"esik_m": ESIK, "baslangic_hizalama_s": BAS_S}
    # Aşama 1 başvurusu
    ref = []
    for k in (1, 2, 3):
        T, g = zs.kestirim(f"{Z}/runs/kz_lv_z16x10_{DZ}_{k}", D)
        ref.append(hizali_hata(T, g, G, t, BAS_S))
    ref_ort = np.nanmean(ref, axis=0)
    # K3 pozlarının ve EKF'nin 9 karelik göreli hareket hatası
    T3, g3 = zs.kestirim(f"{zs.K3}/kk_lv_16_{DZ}_1", D)
    TE = zs.ekf_matris(DZ, D)
    k3_tr, k3_ac = goreli_hata(T3, G)
    e_tr, e_ac = goreli_hata(TE, G)
    h3 = hizali_hata(T3, g3, G, t)
    out["k3_poz"] = dict(kosu=f"kk_lv_16_{DZ}_1", goreli9_oteleme_m_ortanca=float(np.nanmedian(k3_tr)),
                         goreli9_donme_der_ortanca=float(np.nanmedian(k3_ac)),
                         ekf_goreli9_oteleme_m_ortanca=float(np.nanmedian(e_tr)), ekf_goreli9_donme_der_ortanca=float(np.nanmedian(e_ac)))
    fig, ax = plt.subplots(3, 1, figsize=(11, 9), sharex=True, constrained_layout=True)
    for r in ref:
        ax[0].plot(tt, r, color="#9c9c9c", lw=1, label="16+10 (OXTS EKF pozları, Aşama 1)" if r is ref[0] else None)
    renk = ["#257de0", "#00b894", "#f47230"]
    for k in (1, 2, 3):
        rd = f"{Z}/runs/kz_lv_z16x10oz_{DZ}_{k}"
        T, g = zs.kestirim(rd, D)
        hb = hizali_hata(T, g, G, t, BAS_S)
        hz = hizali_hata(T, g, G, t)
        fark = hb - ref_ort
        o = {"ape_yatay_tum_hizalama": float(np.sqrt(np.nanmean(hz ** 2)))}
        for e in ESIK:
            i = np.flatnonzero(fark > e)
            o[f"ayrisma_{e:g}m"] = None if not len(i) else dict(kare=int(i[0]), zaman_s=float(tt[i[0]]),
                                                                k3_poz_yatay_hata_m=float(h3[i[0]]),
                                                                k3_goreli9_oteleme_m=float(k3_tr[i[0]]),
                                                                k3_goreli9_donme_der=float(k3_ac[i[0]]))
        # olaylar
        dv = duvar_veri(rd)
        ol = []
        for w, dugum, ileti in olaylar(rd):
            v = float(np.interp(w, dv[:, 0], dv[:, 1]))
            j = int(np.clip(np.searchsorted(t, v), 0, len(t) - 1))
            ol.append(dict(veri_s=round(v - t[0], 2), kare=j, dugum=dugum, ileti=ileti[:80],
                           k3_goreli9_oteleme_m=float(k3_tr[j]) if np.isfinite(k3_tr[j]) else None))
        o["olaylar"] = ol
        o["vins_yeniden_baslatma"] = sum("reboot" in x["ileti"] for x in ol)
        out[f"kosu_{k}"] = o
        ax[0].plot(tt, hb, color=renk[k - 1], lw=1.4, label=f"16x10_oz koşu {k}")
        for x in ol:
            if "reboot" in x["ileti"]:
                ax[0].axvline(x["veri_s"], color=renk[k - 1], lw=0.8, ls=":")
    ax[0].set_ylabel(f"yatay hata (m)\n(ilk {BAS_S:.0f} s ile hizalı)")
    ax[0].legend(frameon=False, fontsize=8, loc="upper left")
    ax[1].plot(tt, k3_tr, color="#257de0", lw=1, label="K3 kk_lv_16_05_1")
    ax[1].plot(tt, e_tr, color="#f47230", lw=1, label="OXTS EKF")
    ax[1].set_ylabel("9 karelik göreli\nöteleme hatası (m)")
    ax[1].legend(frameon=False, fontsize=8, loc="upper left")
    ax[2].plot(tt, k3_ac, color="#257de0", lw=1)
    ax[2].plot(tt, e_ac, color="#f47230", lw=1)
    ax[2].set_ylabel("9 karelik göreli\ndönme hatası (°)")
    ax[2].set_xlabel("zaman (s), dizi 05")
    for a in ax:
        a.grid(color="#e6e6e6", lw=0.6)
        for s in ("top", "right"):
            a.spines[s].set_visible(False)
    fig.savefig(f"{Z}/sekil/irak05.png", dpi=130)
    json.dump(out, open(f"{Z}/irak05.json", "w"), indent=1, ensure_ascii=False)
    print(json.dumps(out, indent=1, ensure_ascii=False))


if __name__ == "__main__":
    main()

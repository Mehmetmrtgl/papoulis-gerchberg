#!/usr/bin/env python3
"""Aynı koşular evo (https://github.com/MichaelGrupp/evo) ile: hoca_evo.py [olc] [ciz]
  olc  Codex'in bütün KITTI koşuları + düz 16 / gerçek 64 tekrarları (+ varsa sonuc/fl/h*): evo_ape (3B ve xy düzlemi) ile bizim olcu.json karşılaştırması -> docs/hoca/evo/karsilastirma.csv
  ciz  dizi başına evo_traj ve evo_ape çizimleri -> docs/hoca/evo/*.png
  --tam: PG'nin 64 satırın tamamını doldurduğu koşular (sonuc/fl/tam_*, düz 16, gerçek 64 ve denetimleri) -> docs/hoca/tam64/evo
evo'ya programın HAM çıktısı verilir (IMU pozu, kendi zamanları); referans aynı gövde çerçevesine taşınmış KITTI gerçeği. Eşleme, hizalama ve ölçü tamamen evo'nun: -a, --sync_method interpolation."""
import csv
import glob
import json
import os
import subprocess
import sys
import zipfile

import numpy as np

V = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path[:0] = [f"{V}/vc", f"{V}/lvio/kitti", f"{V}/scripts/kitti"]
TAM = "--tam" in sys.argv; import hoca_yorunge as hy  # noqa: E402

ko, BAZ = hy.ko, 1317340800.0; T = "veri/evo/tum"; C = "docs/hoca/tam64/evo" if TAM else "docs/hoca/evo"; ORTAK = "-a --sync_method interpolation --no_warnings --silent"


def referans(dz):
    y = f"{V}/{C}/{dz}/referans.tum"; os.makedirs(os.path.dirname(y), exist_ok=True); D = ko.Dizi(dz); G = D.gt() @ D.kal["T_velo_imu"]
    np.savetxt(y, np.c_[D.t_tetik + BAZ, G[:, :3, 3], ko.matris_quat(G[:, :3, :3])], fmt=["%.6f"] + ["%.6f"] * 3 + ["%.9f"] * 4); return f"{C}/{dz}/referans.tum"


def evo(satirlar, es=10):
    """evo komutlarını tek konteynerde eş zamanlı koşar."""
    os.makedirs(f"{V}/veri/evo/is", exist_ok=True); f = f"veri/evo/is/komut_{os.getpid()}.txt"; open(f"{V}/{f}", "w").write("\n".join(satirlar) + "\n")
    r = subprocess.run(["bash", f"{V}/vc/evo.sh", "bash", "-c", f"export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1; xargs -a {f} -d '\\n' -P {es} -I{{}} sh -c '{{}} || echo HATA: {{}}'"], capture_output=True, text=True); h = [s for s in (r.stdout + r.stderr).splitlines() if "HATA" in s or "rror" in s]
    assert r.returncode == 0 and not h, "\n".join(h[:5]) or r.stderr[-800:]


def kosular():
    L = []
    for d in [d for k in ("k16", "k64", "k64a", "tam", "hp") for d in sorted(glob.glob(f"{V}/sonuc/fl/{k}_0[579]_f*/"))] if TAM else sorted(glob.glob(f"{hy.SG}/*/results/sigma*/")) + sorted(glob.glob(f"{hy.KN}/kk_fl_16_0[579]_*/")) + sorted(glob.glob(f"{hy.KN}/kk_fl_64_0[579]_*/")) + sorted(glob.glob(f"{V}/sonuc/fl/h[tpiegkoq]_0[579]_f*/")):
        p = f"{d}fastlivo2_poz.txt"; p = p if os.path.exists(p) else f"{d}tum.txt"
        if os.path.exists(f"{d}olcu.json") and os.path.exists(p): o = json.load(open(f"{d}olcu.json")); L.append((os.path.basename(d[:-1]), o["dizi"], p, o["ape_yatay"], o["ape_3b"], o.get("kitti_t_yuzde")))
    return L


def olc():
    L = kosular(); R = {d: referans(d) for d in sorted({x[1] for x in L})}; os.makedirs(f"{V}/{T}", exist_ok=True); os.makedirs(f"{V}/veri/evo/sonuc", exist_ok=True); K = []
    for ad, d, p, *_ in L:
        e = np.loadtxt(p).reshape(-1, 8); np.savetxt(f"{V}/{T}/{ad}.tum", e, fmt=["%.6f"] + ["%.9f"] * 7)
        for son, ek in (("3b", ""), ("xy", "--project_to_plane xy")):
            z = f"veri/evo/sonuc/{ad}_{son}.zip"; os.path.exists(f"{V}/{z}") and os.remove(f"{V}/{z}"); K.append(f"evo_ape tum {R[d]} {T}/{ad}.tum {ORTAK} {ek} --save_results {z}")
        z = f"veri/evo/sonuc/{ad}_rpe.zip"; os.path.exists(f"{V}/{z}") and os.remove(f"{V}/{z}"); K.append(f"evo_rpe tum {R[d]} {T}/{ad}.tum --sync_method interpolation --no_warnings --silent -r trans_part --delta 100 --delta_unit m --all_pairs --save_results {z}")
    evo(K); st = lambda ad, s: json.loads(zipfile.ZipFile(f"{V}/veri/evo/sonuc/{ad}_{s}.zip").read("stats.json")); B = []
    for ad, d, p, y, b, t in L: a, c, r = st(ad, "xy"), st(ad, "3b"), st(ad, "rpe"); B.append([ad, d, y, a["rmse"], b, c["rmse"], t, r["mean"], a["max"]])
    with open(f"{V}/{C}/karsilastirma.csv", "w") as f: w = csv.writer(f); w.writerow("kosu,dizi,bizim_yatay_m,evo_yatay_m,bizim_3b_m,evo_3b_m,bizim_kitti_yuzde,evo_rpe100m_yuzde,evo_en_buyuk_yatay_m".split(",")); w.writerows([[x if isinstance(x, str) else f"{x:.6f}" for x in s] for s in B])
    X = np.array([s[2:6] for s in B]); f = np.abs(X[:, [0, 2]] - X[:, [1, 3]]); print(len(B), "koşu | en büyük fark: yatay %.4f m, 3B %.4f m | ortanca fark %.5f / %.5f m" % (*f.max(0), *np.median(f, 0)))
    for s in sorted(B, key=lambda s: -max(abs(s[2] - s[3]), abs(s[4] - s[5])))[:3]: print("  en farklı:", s[0], "yatay", round(s[2], 4), round(s[3], 4), "3B", round(s[4], 4), round(s[5], 4))
    return B


def ayni():
    """Uygulama denetimi: evo'ya bizim ölçümün kullandığı pozlar (LiDAR çerçevesi, referans anlarına ara değerli) verilince fark sıfır olmalı."""
    L, K = kosular(), []; os.makedirs(f"{V}/{T}_velo", exist_ok=True); yaz = lambda y, X: np.savetxt(y, X, fmt=["%.6f"] + ["%.9f"] * 7); DD = {}
    for d in sorted({x[1] for x in L}): D = DD[d] = ko.Dizi(d); G = D.gt(); yaz(f"{V}/{T}_velo/referans_{d}.tum", np.c_[D.t_tetik + BAZ, G[:, :3, 3], ko.matris_quat(G[:, :3, :3])])
    for ad, d, p, *_ in L:
        P, ok = hy.yukle(os.path.dirname(p), DD[d]); X = P[ok].copy(); X[:, 0] += BAZ; yaz(f"{V}/{T}_velo/{ad}.tum", X)
        for son, ek in (("3b", ""), ("xy", "--project_to_plane xy")): z = f"veri/evo/sonuc/{ad}_v{son}.zip"; os.path.exists(f"{V}/{z}") and os.remove(f"{V}/{z}"); K.append(f"evo_ape tum {T}_velo/referans_{d}.tum {T}_velo/{ad}.tum -a --t_max_diff 0.0005 --no_warnings --silent {ek} --save_results {z}")
    evo(K); st = lambda ad, s: json.loads(zipfile.ZipFile(f"{V}/veri/evo/sonuc/{ad}_{s}.zip").read("stats.json"))["rmse"]; f = np.array([[abs(st(x[0], "vxy") - x[3]), abs(st(x[0], "v3b") - x[4])] for x in L]); print(f"aynı pozlarla {len(L)} koşu | evo ile en büyük fark: yatay {f[:, 0].max():.6f} m, 3B {f[:, 1].max():.6f} m")


AYAR = ('plot_seaborn_style whitegrid plot_fontscale 1.15 plot_reference_linestyle - plot_reference_color "#191919" plot_reference_alpha 1.0 plot_linewidth 2.0 plot_trajectory_alpha 1.0 plot_start_end_markers true '
        'plot_statistics rmse median max plot_trajectory_cmap viridis_r plot_seaborn_palette ' + " ".join(f'"{hy.RENK[k]}"' for k in hy.KOLLAR) + ' plot_figsize 11 8.5 plot_split false table_export_format csv')
AD = dict(k16="16_kanal", k64="gercek_64_kanal", pg="PG_64_kanal", esk="esas_yapi") if TAM else dict(k16="16_kanal", k64="gercek_64_kanal", pg="algoritma_16_10tarama_PG")


def ciz():
    K, H = [], []
    for dz in hy.KOSU:
        r = referans(dz); m = max(float(np.nanmax(hy.coz(dz)[3][k]["h"])) for k in hy.KOLLAR if k != "k16")
        for k, ad in AD.items(): p = hy.KOSU[dz][k]; e = np.loadtxt(f"{p}/fastlivo2_poz.txt" if os.path.exists(f"{p}/fastlivo2_poz.txt") else f"{p}/tum.txt"); np.savetxt(f"{V}/{C}/{dz}/{ad}.tum", e, fmt=["%.6f"] + ["%.6f"] * 3 + ["%.9f"] * 4)
        q = " ".join(f"{C}/{dz}/{AD[k]}.tum" for k in hy.KOLLAR); [os.remove(f) for f in glob.glob(f"{V}/{C}/{dz}/evo_*.png")]
        K.append(f"evo_traj tum {q} --ref {r} -a --sync --sync_method interpolation --plot_mode xy --no_warnings --silent --save_plot {C}/{dz}/evo_yorunge.png")
        for k in [k for k in hy.KOLLAR if k != "k16"]: K.append(f"evo_ape tum {r} {C}/{dz}/{AD[k]}.tum {ORTAK} --project_to_plane xy --plot_mode xy --plot_colormap_min 0 --plot_colormap_max {m:.2f} --save_plot {C}/{dz}/evo_ape_{AD[k]}.png")
    subprocess.run(["bash", f"{V}/vc/evo.sh", "bash", "-c", f"evo_config reset -y > /dev/null; evo_config set {AYAR} > /dev/null"], check=True); evo(K, 9); print("\n".join(K)); print(sorted(os.path.relpath(f, f"{V}/{C}") for f in glob.glob(f"{V}/{C}/*/*.png")))


if __name__ == "__main__":
    n = [a for a in sys.argv[1:] if a != "--tam"] or ["olc", "ayni", "ciz"]
    if "olc" in n: olc()
    if "ayni" in n: ayni()
    if "ciz" in n: ciz()

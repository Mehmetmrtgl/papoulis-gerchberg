#!/usr/bin/env python3
"""KITTI zengin deneyi, Aşama 1 kontrollerinin özeti (ana makinede): zozet_k.py [--md çıktı.md] [--json çıktı.json]
Satırlar (algoritma; gerçek 64 / 32 / 16 = K3; Aşama 1 kolları; kontrol kolları), sütunlar diziler. Hücre: yatay APE
ortalama [en az, en çok] (m) / t_err ortalaması (%), ıraksayan, başarısız (koşu sayısı), tarama başına CPU (ms, düğümlerin
toplam CPU süresi / tarama, ortalama; düğümü koşu sonunda ölü olan koşularda cpu.txt boş, 0 olanlar ortalamaya girmez). Ortalama kuralı zozet.py ile aynı. Testler zozet.eslesmemis_p (aynı algoritma
içinde): her kontrol kolu K3 gerçek 64 / 32 / 16'ya ve Aşama 1'deki karşılık gelen kola karşı; FAST-LIVO2 z16x10ozvox
ayrıca z16x10vox'a karşı. Bellek: bellek_<günlük>.log'dan koşu başına en yüksek RSS toplamı."""
import argparse
import json
import os
import re
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import zozet as zo  # noqa: E402

KOK, DIZI = zo.KOK, zo.DIZI
Z = f"{KOK}/results/lvio/kitti_zengin"
SATIR = {
    "lvisam": [("64", "gerçek 64"), ("32", "gerçek 32"), ("16", "gerçek 16"), ("pg64", "pg64 (Aşama 1)"),
               ("z16x10", "16 + 10 tarama (Aşama 1)"), ("z16x10oz", "16x10_oz: 16 + 10 tarama, K3 gerçek 16 pozları")],
    "fastlivo2": [("64", "gerçek 64"), ("32", "gerçek 32"), ("16", "gerçek 16"), ("pg64", "pg64 (Aşama 1)"),
                  ("z16x10", "16 + 10 tarama (Aşama 1)"), ("pg64m20", "pg64_20: pg64, sanal ≤ 20 m"),
                  ("z16x10vox", "16x10_vox: 16 + 10 tarama, voxel 0.065 m"),
                  ("z16x10ozvox", "16x10_oz: 16 + 10 tarama, K3 gerçek 16 pozları, voxel 0.065 m")],
}
YENI = {"lvisam": ["z16x10oz"], "fastlivo2": ["pg64m20", "z16x10vox", "z16x10ozvox"]}
KARSI = {"z16x10oz": ["z16x10"], "pg64m20": ["pg64"], "z16x10vox": ["z16x10"], "z16x10ozvox": ["z16x10", "z16x10vox"]}
VARYANT_BAG = ["pg64m20", "z16x10vox", "z16x10oz", "z16x10ozvox"]


def bellek(gunluk):
    """bellek günlüğü -> {koşu: en yüksek rss_mb}; sınır aşımı satırları."""
    tepe, asim = {}, []
    if not os.path.exists(gunluk):
        return tepe, asim
    for l in open(gunluk):
        m = re.match(r"\S+ \S+ (\S+) rss_mb=(\d+)", l)
        if m and m.group(1) != "-":
            tepe[m.group(1)] = max(tepe.get(m.group(1), 0), int(m.group(2)))
        elif "bellek sınırı" in l:
            asim.append(l.strip())
    return tepe, asim


def hucre(R):
    if not R:
        return "–"
    a, t, c = zo.degerler(R, "ape_yatay"), zo.degerler(R, "kitti_t_yuzde"), [x for x in zo.degerler(R, "cpu_ms_tarama") if x > 0]
    ir = sum(bool(o.get("iraksadi")) for o in R.values())
    bs = sum(bool(o.get("basarisiz")) for o in R.values())
    bb = sum(o.get("basarisiz_neden") == "bellek" for o in R.values())
    s = "–" if not a else f"{np.mean(a):.2f} [{min(a):.2f}, {max(a):.2f}]"
    s += " / " + ("–" if not t else f"{np.mean(t):.2f}")
    s += f", ıraksayan {ir}, başarısız {bs}" + (f" (bellek {bb})" if bb else "") + f" ({len(R)})"
    s += ", CPU " + ("–" if not c else f"{np.mean(c):.0f} ms")
    return s


def bag_md():
    L = ["## Kontrol bag'leri (kayit_<varyant>.json)", "",
         "| dizi | varyant | poz | voxel (m) | nokta medyanı [en az, en çok] | voxel öncesi medyan | görünürlükle atılan | "
         "sanal nokta: medyan, ortalama [en az, en çok] | 20 m'den uzak atılan sanal (medyan / toplam) |",
         "|---|---|---|---|---|---|---|---|---|"]
    for d in DIZI:
        for v in VARYANT_BAG:
            f = f"{Z}/bag/{d}/kayit_{v}.json"
            if not os.path.exists(f):
                continue
            k = json.load(open(f))
            if "pg64" in k:
                p = k["pg64"]
                L.append(f"| {d} | {v} | EKF | – | {p['nokta_medyan']} | – | – | {p['sanal_medyan']}, {p['sanal_ortalama']:.0f} "
                         f"[{p['sanal_en_az']}, {p['sanal_en_cok']}] | {p['uzak_atilan_medyan']} / {p['uzak_atilan_toplam']} |")
            else:
                a = k["z16x10"]
                poz = "EKF" if a["poz"] == "ekf" else os.path.basename(os.path.dirname(a["poz"]))
                L.append(f"| {d} | {v} | {poz} | {a['voxel_m'] or '–'} | {a['nokta_medyan']} [{a['nokta_en_az']}, {a['nokta_en_cok']}] | "
                         f"{a['voxel_oncesi_medyan']} | {100 * a['gor_atilan_orani']:.1f} % | – | – |")
    return L + [""]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--md")
    ap.add_argument("--json")
    ap.add_argument("--bellek", default=f"{Z}/bellek_k1.log")
    a = ap.parse_args()
    O = zo.yukle()
    tepe, asim = bellek(a.bellek)
    L = ["## Tek tablo: yatay APE ortalama [en az, en çok] (m) / t_err ortalaması (%), ıraksayan, başarısız (koşu sayısı), "
         "tarama başına CPU", "", "| algoritma | girdi | " + " | ".join(DIZI) + " |", "|---|---|" + "---|" * len(DIZI)]
    for alg, sat in SATIR.items():
        for k, kn in sat:
            L.append(f"| {zo.ALG[alg]} | {kn} | " + " | ".join(hucre(O.get((alg, k, d), {})) for d in DIZI) + " |")
    for m, mn, fmt in zo.EK:
        L += ["", f"## {mn}: ortalama [en az, en çok]", "", "| algoritma | girdi | " + " | ".join(DIZI) + " |",
              "|---|---|" + "---|" * len(DIZI)]
        for alg, sat in SATIR.items():
            for k, kn in sat:
                L.append(f"| {zo.ALG[alg]} | {kn} | " + " | ".join(zo.hucre(O.get((alg, k, d), {}), m, fmt) for d in DIZI) + " |")
    J = {"test": []}
    ad = {k: kn for s in SATIR.values() for k, kn in s}
    for m, mn, fmt in zo.TEST:
        L += ["", f"## Eşsiz kesin permütasyon testi, {mn}: fark (kol − başvuru), p (n kol / n başvuru)", "",
              "| algoritma | kol | başvuru | " + " | ".join(DIZI) + " |", "|---|---|---|" + "---|" * len(DIZI)]
        for alg, yeni in YENI.items():
            for k in yeni:
                for b in ["64", "32", "16"] + KARSI[k]:
                    h = []
                    for d in DIZI:
                        x, y = zo.degerler(O.get((alg, k, d), {}), m), zo.degerler(O.get((alg, b, d), {}), m)
                        if not x or not y:
                            h.append("–")
                            continue
                        p = zo.eslesmemis_p(x, y)
                        f = float(np.mean(x) - np.mean(y))
                        J["test"].append(dict(alg=alg, kol=k, basvuru=b, dizi=d, olcu=m, fark=f, p=p, n_kol=len(x), n_basvuru=len(y)))
                        h.append(f"{fmt.format(f)}, p {p:.3f} ({len(x)}/{len(y)})")
                    L.append(f"| {zo.ALG[alg]} | {k} | {ad[b]} | " + " | ".join(h) + " |")
    L += ["", "## Koşu başına (kontrol kolları)", "",
          "| koşu | yatay APE (m) | 3B APE (m) | t_err (%) | r_err (°/m) | yol oranı | kapsam | CPU (ms/tarama) | "
          "oynatma sonrası bekleme (s) | en yüksek RSS (MiB) | başarısız | ıraksadı |", "|---|---|---|---|---|---|---|---|---|---|---|---|"]
    g = lambda o, k, f: "–" if o.get(k) is None else f.format(o[k])  # noqa: E731
    for (alg, k, d), R in sorted(O.items()):
        if k not in YENI.get(alg, []):
            continue
        for n in sorted(R, key=lambda s: int(s.rsplit("_", 1)[1])):
            o = R[n]
            bs = o.get("basarisiz")
            if o.get("basarisiz_neden"):
                bs = f"{bs}: {o['basarisiz_neden']}"
            bek = o.get("zaman", {}).get("bitis_bekleme_s")
            L.append(f"| {n} | {g(o, 'ape_yatay', '{:.2f}')} | {g(o, 'ape_3b', '{:.2f}')} | {g(o, 'kitti_t_yuzde', '{:.2f}')} | "
                     f"{g(o, 'kitti_r_derece_m', '{:.4f}')} | {g(o, 'yol_orani', '{:.3f}')} | {g(o, 'kapsam', '{:.3f}')} | "
                     f"{g(o, 'cpu_ms_tarama', '{:.0f}')} | {'–' if bek is None else f'{bek:.0f}'} | {tepe.get(n, '–')} | {bs} | {o.get('iraksadi')} |")
    if asim:
        L += ["", "Bellek sınırı aşımları:", ""] + [f"- {x}" for x in asim]
    md = "\n".join(bag_md() + L) + "\n"
    print(md)
    if a.md:
        open(a.md, "w").write(md)
    if a.json:
        J["kosular"] = {"|".join(k): {n: {m: o.get(m) for m in ("ape_yatay", "ape_3b", "kitti_t_yuzde", "kitti_r_derece_m",
                                                                    "yol_orani", "cpu_ms_tarama", "basarisiz", "basarisiz_neden",
                                                                    "iraksadi")} for n, o in R.items()}
                        for k, R in O.items()}
        J["bellek_tepe_mib"] = tepe
        json.dump(J, open(a.json, "w"), indent=1, default=float)


if __name__ == "__main__":
    main()

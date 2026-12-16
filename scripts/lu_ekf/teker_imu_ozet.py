#!/usr/bin/env python3
"""teker_imu_h8.sh çıktısının özeti (ana makinede): LU aktarımlarıyla (tekerlek, tekerlek + Microstrain IMU, başvuru;
5 ve/veya 10 tarama) maskeli PG'nin (M_a25_i5, pg_son ayarı) H8 derinlik hatası, gökyüzü payı, kare başına LiDAR pikseli
ve (faz1 --gorunurluk ile koşmuşsa) görünürlük denetiminin attığı nokta payı.
- Hata: PG yayınının saklanan halka noktasındaki derinliği − saklanan noktanın derinliği (z_ref).
- Eşli küme: bütün girdilerde PG'nin geçerli olduğu noktalar. Fark güven aralığı: kare blokları üstünden bootstrap (2000).
- Izgara (H5 ve H10 birlikteyse): tarama sayısının etkisi (10 − 5, her poz kaynağında) ve poz kaynağının etkisi
  (aynı tarama sayısında kaynak farkları) ayrı; ana etkiler iki düzeyin ortalaması.
- Uzaklık kutuları: noktanın, o girdinin görünür (saklanmamış) LiDAR pikseline uzaklığı (px): 0–1, 1–2, 2–3, 3–5, 5–10,
  10–20, > 20. Her girdi kendi uzaklığıyla.
Kullanım: python3 scripts/lu_ekf/teker_imu_ozet.py results/microstrain/h8_04 [--json çıktı]
"""
import argparse
import glob
import json
import os
import re

import numpy as np

VA = "M_a25_i5"
KUTU = [(0, 1), (1, 2), (2, 3), (3, 5), (5, 10), (10, 20), (20, 1e9)]
KAYNAK = {"s": "tekerlek", "@ti": "tekerlek + IMU", "@ref": "başvuru"}


def etiket(gi):
    m = re.fullmatch(r"H(\d+)(s|@ti|@ref)", gi)
    return f"{KAYNAK[m.group(2)]}, {m.group(1)} tarama" if m else gi


def main():
    p = argparse.ArgumentParser()
    p.add_argument("dizin")
    p.add_argument("--json")
    a = p.parse_args()
    D, K = {}, {}
    for i, f in enumerate(sorted(glob.glob(os.path.join(a.dizin, "p[0-9].npz")))):
        z = np.load(f)
        for k in z.files:
            D.setdefault(k, []).append(z[k] if k != "kare" else z[k].astype(np.int64) + 100000 * i)
        zk = np.load(f.replace(".npz", "_kare.npz"))
        for k in zk.files:
            K.setdefault(k, []).append(zk[k])
    D = {k: np.concatenate(v) for k, v in D.items()}
    K = {k: np.concatenate(v) for k, v in K.items()}
    GIRDI = [k[:-len(VA) - 1] for k in D if k.endswith("_" + VA)]
    sira = {"s": 0, "@ti": 1, "@ref": 2}
    GIRDI.sort(key=lambda g: (int(re.match(r"H(\d+)", g).group(1)), sira.get(re.sub(r"H\d+", "", g), 9)))
    z = D["z_ref"].astype(np.float64)
    gec = np.ones(len(z), bool)
    for gi in GIRDI:
        v = D[f"{gi}_{VA}"]
        gec &= np.isfinite(v) & (v > 0)
    gor = any(f"{gi}_gor_atilan" in K for gi in GIRDI)
    S = dict(nokta=int(len(z)), esli=int(gec.sum()), kare=int(len(np.unique(D["kare"]))), gorunurluk=gor, girdi={})
    print(f"{a.dizin}: {S['kare']} kare, {len(z)} saklanan nokta, bütün girdilerde PG geçerli {gec.sum()}"
          f"{'; görünürlük denetimi açık' if gor else ''}")
    print(f"\n| Girdi | LiDAR pikseli/kare | Gökyüzüne düşen LiDAR % |{' Görünürlüğün attığı % |' if gor else ''} Kapsam % | "
          f"Ort. \\|e\\| (m) | Medyan göreli % | Yanlılık (m) | iç sonuç ort. \\|e\\| (m) |")
    print("|---|---:|---:|" + ("---:|" if gor else "") + "---:|---:|---:|---:|---:|")
    E = {}
    for gi in GIRDI:
        v = D[f"{gi}_{VA}"].astype(np.float64)
        ic = D[f"{gi}_{VA}_ic"].astype(np.float64)
        ok = np.isfinite(v) & (v > 0)
        e = v - z
        E[gi] = e
        oki = gec & np.isfinite(ic)
        r = dict(lidar_px=float(np.nanmean(K[f"{gi}_lidar_px"])), gok_payi=float(100 * np.nanmean(K[f"{gi}_gok_payi"])),
                 kapsam=float(100 * ok.mean()), mae=float(np.abs(e[gec]).mean()),
                 medyan_goreli=float(100 * np.median(np.abs(e[gec]) / z[gec])), yanlilik=float(e[gec].mean()),
                 ic_mae=float(np.abs(ic[oki] - z[oki]).mean()))
        if gor:
            r["gor_atilan"] = float(100 * np.nanmean(K[f"{gi}_gor_atilan"]))
        S["girdi"][gi] = r
        print(f"| {etiket(gi)} | {r['lidar_px']:.0f} | {r['gok_payi']:.2f} |" + (f" {r['gor_atilan']:.1f} |" if gor else "") +
              f" {r['kapsam']:.1f} | {r['mae']:.4f} | {r['medyan_goreli']:.2f} | {r['yanlilik']:+.4f} | {r['ic_mae']:.4f} |")
    # eşli farklar, kare blok bootstrap
    kare = D["kare"][gec]
    uk, inv = np.unique(kare, return_inverse=True)
    n = np.bincount(inv)
    rng = np.random.default_rng(0)
    B = rng.integers(0, len(uk), (2000, len(uk)))

    def fark(d):
        top = np.bincount(inv, weights=d)
        bs = top[B].sum(axis=1) / n[B].sum(axis=1)
        lo, hi = np.percentile(bs, [2.5, 97.5])
        return dict(ort=float(d.mean()), ga=[float(lo), float(hi)])

    A = {gi: np.abs(E[gi][gec]) for gi in GIRDI}
    ciftler = []
    Ns = sorted({int(re.match(r"H(\d+)", g).group(1)) for g in GIRDI})
    kaynaklar = [k for k in ("s", "@ti", "@ref") if all(f"H{N}{k}" in A for N in Ns)]
    for N in Ns:
        for k1, k0 in (("@ti", "s"), ("@ti", "@ref"), ("s", "@ref")):
            if f"H{N}{k1}" in A and f"H{N}{k0}" in A:
                ciftler.append((f"poz, {N} tarama: {KAYNAK[k1]} − {KAYNAK[k0]}", A[f"H{N}{k1}"] - A[f"H{N}{k0}"]))
    if len(Ns) == 2:
        N0, N1 = Ns
        for k in kaynaklar:
            ciftler.append((f"tarama sayısı, {KAYNAK[k]}: {N1} − {N0}", A[f"H{N1}{k}"] - A[f"H{N0}{k}"]))
        if kaynaklar:
            ciftler.append((f"tarama sayısı ana etkisi ({N1} − {N0}, kaynakların ortalaması)",
                            np.mean([A[f"H{N1}{k}"] - A[f"H{N0}{k}"] for k in kaynaklar], axis=0)))
        for k1, k0 in (("@ti", "s"), ("@ref", "s"), ("@ti", "@ref")):
            if k1 in kaynaklar and k0 in kaynaklar:
                ciftler.append((f"poz ana etkisi: {KAYNAK[k1]} − {KAYNAK[k0]} (tarama sayılarının ortalaması)",
                                np.mean([A[f"H{N}{k1}"] - A[f"H{N}{k0}"] for N in Ns], axis=0)))
        if "s" in kaynaklar and "@ref" in kaynaklar:
            ciftler.append((f"etkileşim: (başvuru − tekerlek) {N1} taramada − {N0} taramada",
                            (A[f"H{N1}@ref"] - A[f"H{N1}s"]) - (A[f"H{N0}@ref"] - A[f"H{N0}s"])))
        if f"H{N1}@ti" in A and f"H{N0}@ref" in A:
            ciftler.append((f"tekerlek + IMU {N1} tarama − başvuru {N0} tarama (I16 kolu)",
                            A[f"H{N1}@ti"] - A[f"H{N0}@ref"]))
    print("\n| Fark (eşli noktalar, ort. \\|e\\|) | m | %95 GA (kare bootstrap) |")
    print("|---|---:|---|")
    S["fark"] = {}
    for ad, d in ciftler:
        f = fark(d)
        S["fark"][ad] = f
        print(f"| {ad} | {f['ort']:+.4f} | [{f['ga'][0]:+.4f}, {f['ga'][1]:+.4f}] |")
    print("\n| LiDAR'a uzaklık (px) | " + " | ".join(f"{etiket(gi)}: n, ort. \\|e\\|, medyan göreli %" for gi in GIRDI) + " |")
    print("|---|" + "---|" * len(GIRDI))
    S["uzaklik"] = {}
    for lo, hi in KUTU:
        hucre = []
        for gi in GIRDI:
            dl = D[f"{gi}_d_lid"]
            v = D[f"{gi}_{VA}"].astype(np.float64)
            m = (dl > lo) & (dl <= hi) & np.isfinite(v) & (v > 0) if lo > 0 else (dl <= hi) & np.isfinite(v) & (v > 0)
            if m.sum() == 0:
                hucre.append("–")
                continue
            e = np.abs(v[m] - z[m])
            S["uzaklik"].setdefault(f"{lo}-{hi:g}", {})[gi] = dict(n=int(m.sum()), mae=float(e.mean()),
                                                                   medyan_goreli=float(100 * np.median(e / z[m])))
            hucre.append(f"{m.sum()}, {e.mean():.3f}, {100 * np.median(e / z[m]):.2f}")
        print(f"| {lo}–{hi if hi < 1e8 else '∞'} | " + " | ".join(hucre) + " |")
    if a.json:
        json.dump(S, open(a.json, "w"), indent=1)


if __name__ == "__main__":
    main()

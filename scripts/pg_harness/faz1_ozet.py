#!/usr/bin/env python3
"""Aşama 1 özeti (faz1.py kayıtları): PG (kamerayla doldurulmuş) ile tek başına LiDAR (en yakın LiDAR pikseli), saklanan
halkaların noktalarında. Kaynak saklanan LiDAR'ın kendisi (GT değil). Doğrusal ara değer ve ZED yalnız başvuru satırı.
- Bölüm: --bolum gelistirme (t < 643.45 s, kaydın ilk yarısı) | sinama (ikinci yarı) | hepsi. Seçim yalnız geliştirmede.
- Ana tablo düz bölümler; dönüşler ayrı. Ana düzen (her 4. halka) ve ikincil (tek halka).
- Ölçüler: medyan |göreli hata|, ortalama |hata| (m), işaretli sapma (ortalama, m; medyan göreli), kapsama; 10 karelik
  bloklarla bootstrap %95. Eşleştirilmiş: PG − en yakın LiDAR (aynı noktalar) ortalama |hata| farkı ve PG'nin daha iyi
  olduğu pay. Ayrımlar: hepsi, ZED-geçerli, boşluğa yakın (≤ 3 px), ZED-geçersiz (PG'nin iç değeri), ORB'ye ≤ 2 px,
  görünür LiDAR'a uzaklık. Sıralı tablo: geliştirme, düz, ana düzen, medyan |göreli hata| (küçükten büyüğe).
- ORB payları ve süreler <kayıt>_kare.npz'den.
Kullanım: faz1_ozet.py <kayıt.npz ...> --bolum gelistirme --cikti DİZİN [--ad ETİKET] [--tekrar 1000]
"""
import argparse
import glob
import json
import os

import numpy as np

from h8_ozet import METRIK, Olcu, bolum_turu

YARI = 1286.9055 / 2
AYRIM_BIN = [("LiDAR'a ≤3 px", 0, 3), ("LiDAR'a 3–5 px", 3, 5), ("LiDAR'a 5–10 px", 5, 10), ("LiDAR'a 10–20 px", 10, 20),
             ("LiDAR'a >20 px", 20, 1e9)]


def bicim(x, k):
    a, lo, hi = x[k]
    if k in ("kapsama", "medyan_goreli", "ic5", "ic10"):
        return f"{100 * a:5.1f}% [{100 * lo:.1f}, {100 * hi:.1f}]"
    if k == "isaretli_goreli":
        return f"{100 * a:+5.1f}% [{100 * lo:+.1f}, {100 * hi:+.1f}]"
    return f"{a:+.3f} [{lo:+.3f}, {hi:+.3f}]" if k == "sapma" else f"{a:.3f} [{lo:.3f}, {hi:.3f}]"


def main():
    p = argparse.ArgumentParser()
    p.add_argument("kayit", nargs="+")
    p.add_argument("--bolum", default="gelistirme", choices=["gelistirme", "sinama", "hepsi"])
    p.add_argument("--cikti", required=True)
    p.add_argument("--ad", default="faz1")
    p.add_argument("--tekrar", type=int, default=1000)
    p.add_argument("--blok", type=int, default=10)
    a = p.parse_args()
    dos = sorted(f for g in a.kayit for f in glob.glob(g) if not f.endswith("_kare.npz"))
    par = [dict(np.load(f)) for f in dos]
    d = {k: np.concatenate([x[k] for x in par]) for k in par[0]}
    kare = [dict(np.load(f.replace(".npz", "_kare.npz"))) for f in dos]
    K = {k: np.concatenate([x[k] for x in kare]) for k in kare[0]}
    bm = (d["t"] < YARI) if a.bolum == "gelistirme" else ((d["t"] >= YARI) if a.bolum == "sinama" else np.ones(len(d["t"]), bool))
    d = {k: v[bm] for k, v in d.items()}
    km = (K["t"] < YARI) if a.bolum == "gelistirme" else ((K["t"] >= YARI) if a.bolum == "sinama" else np.ones(len(K["t"]), bool))
    K = {k: v[km] for k, v in K.items()}
    tk = np.unique(d["t"])
    d["kare"] = np.searchsorted(tk, d["t"]).astype(np.int32)
    nk = len(tk)
    tur_k = bolum_turu(tk)
    gruplar = {"duz": tur_k == "duz", "donus": tur_k == "donus"}
    ol = Olcu(d["kare"], nk, a.blok, np.random.default_rng(0), a.tekrar)
    girdiler = sorted({c.split("_")[0] for c in d if c.endswith("_nn")})
    varyantlar = sorted({c.split("_", 1)[1] for c in d if c.split("_")[0] in girdiler and not c.endswith(("_ic", "_nn", "_ara", "_d_lid"))})
    z, zg, db = d["z_ref"], d["zed_gecerli"], d["d_bos"]
    duzen = {"ana": d["duzen"] < 4, "ikincil": d["duzen"] == 4}
    os.makedirs(a.cikti, exist_ok=True)
    out = open(os.path.join(a.cikti, f"{a.ad}_{a.bolum}.txt"), "w")

    def yaz(s=""):
        print(s)
        out.write(s + "\n")

    yaz(f"Aşama 1 — bölüm {a.bolum}: {nk} kare (düz {int(gruplar['duz'].sum())}, dönüş {int(gruplar['donus'].sum())}), "
        f"{len(z)} kaynak; girdiler {girdiler}; değişkenler {varyantlar}. Kaynak saklanan LiDAR (GT değil); [bootstrap %95].")
    M, E, sira = {}, {}, []
    for dz, dm in duzen.items():
        for gi in girdiler:
            dl = d[f"{gi}_d_lid"]
            ayrim = {"hepsi": np.ones(len(z), bool), "ZED-geçerli": zg, "boşluğa yakın (≤3 px)": zg & (db <= 3),
                     "ZED-geçersiz": ~zg, "ORB'ye ≤2 px": d["kp_yakin"]}
            for ad, lo, hi in AYRIM_BIN:
                ayrim[ad] = (dl > lo) & (dl <= hi) if lo > 0 else (dl <= hi)
            satirlar = [("tek başına LiDAR (en yakın)", f"{gi}_nn"), ("doğrusal ara (başvuru)", f"{gi}_ara"), ("ZED (başvuru)", "zed")] + \
                [(f"PG {va}", f"{gi}_{va}") for va in varyantlar]
            for aad, am in ayrim.items():
                if dz == "ikincil" and aad not in ("hepsi", "ZED-geçerli", "ZED-geçersiz"):
                    continue
                sec = dm & am
                if sec.sum() < 50:
                    continue
                for sad, sut in satirlar:
                    if aad == "ZED-geçersiz" and sut.startswith(f"{gi}_") and sut not in (f"{gi}_nn", f"{gi}_ara"):
                        sut = sut + "_ic"   # PG'nin yayını ZED-geçersizde boş: iç değeri
                    S = ol.topla(sec, d[sut], z)
                    for g, gm in gruplar.items():
                        M.setdefault(a.bolum, {}).setdefault(dz, {}).setdefault(g, {}).setdefault(gi, {}).setdefault(aad, {})[sad] = ol.grup(S, gm)
                # eşleştirilmiş: her PG değişkeni − en yakın LiDAR
                for va in varyantlar:
                    A = f"{gi}_{va}" + ("_ic" if aad == "ZED-geçersiz" else "")
                    s2 = sec & np.isfinite(d[A]) & np.isfinite(d[f"{gi}_nn"])
                    if s2.sum() < 50:
                        continue
                    fa = np.abs(d[A][s2] - z[s2]) - np.abs(d[f"{gi}_nn"][s2] - z[s2])
                    ki = d["kare"][s2]
                    s1 = np.bincount(ki, weights=fa, minlength=nk)
                    sb = np.bincount(ki, weights=(fa < 0).astype(float), minlength=nk)
                    c = np.bincount(ki, minlength=nk).astype(float)
                    for g, gm in gruplar.items():
                        w = gm.astype(float)
                        b1, b2, bc = ol.blok(s1, w), ol.blok(sb, w), ol.blok(c, w)
                        if bc.sum() < 50:
                            continue
                        bo, bp = (ol.W @ b1) / (ol.W @ bc), (ol.W @ b2) / (ol.W @ bc)
                        E.setdefault(a.bolum, {}).setdefault(dz, {}).setdefault(g, {}).setdefault(gi, {}).setdefault(aad, {})[va] = [
                            float(b1.sum() / bc.sum()), float(np.percentile(bo, 2.5)), float(np.percentile(bo, 97.5)),
                            float(b2.sum() / bc.sum()), float(np.percentile(bp, 2.5)), float(np.percentile(bp, 97.5)), int(bc.sum())]
    # yazdır
    for dz in duzen:
        for g in gruplar:
            yaz(f"\n==================== düzen {dz}, {'DÜZ BÖLÜMLER (ana)' if g == 'duz' else 'DÖNÜŞLER'} ====================")
            for gi in girdiler:
                for aad, rows in M[a.bolum][dz][g][gi].items():
                    yaz(f"-- girdi {gi}, {aad}")
                    yaz(f"   {'satır':32s} {'n':>8s}  {'kapsama':21s}{'medyan |göreli|':22s}{'ort. |hata| (m)':22s}{'sapma ort. (m)':23s}"
                        f"{'işaretli medyan':22s}")
                    for sad, x in rows.items():
                        yaz(f"   {sad:32s} {x['n']:8d}  " + "".join(f"{bicim(x, k):22s}" for k in ("kapsama", "medyan_goreli", "mae", "sapma", "isaretli_goreli")))
                    for va, e in E.get(a.bolum, {}).get(dz, {}).get(g, {}).get(gi, {}).get(aad, {}).items():
                        yaz(f"   eşleştirilmiş PG {va} − tek başına LiDAR: n={e[6]} ort. |hata| farkı {e[0]:+.3f} m [{e[1]:+.3f}, {e[2]:+.3f}];"
                            f" PG daha iyi %{100 * e[3]:.1f} [{100 * e[4]:.1f}, {100 * e[5]:.1f}]")
    # ORB payları ve süreler
    yaz("\n==================== ORB (maskesiz; gerçek girdi) — kare başına ortalama ====================")
    yaz(f"   ZED: derinliği geçerli pay %{100 * np.nanmean(K['orb_zed']):.1f}; maskeli nokta sayısı {np.mean(K['orb_mask_zed']):.0f}")
    for gi in girdiler:
        yaz(f"   {gi} seyrek LiDAR: pay %{100 * np.nanmean(K[f'{gi}_orb_lidar']):.1f}; maskeli nokta {np.mean(K[f'{gi}_orb_mask_lidar']):.0f}")
        yaz(f"   {gi} PG (yayın maskesi bütün değişkenlerde aynı): pay %{100 * np.nanmean(K[f'{gi}_orb_pg']):.1f}; maskeli nokta "
            f"{np.mean(K[f'{gi}_orb_mask_pg']):.0f}")
    for va in varyantlar:
        yaz(f"   süre PG {va}: {np.mean(K[f'sure_{va}_ms']):.1f} ms / çağrı")
    # sıralı tablo: geliştirme/sınama, düz, ana düzen, hepsi
    yaz("\n==================== Sıralı tablo (düz, ana düzen, bütün kaynaklar; medyan |göreli| küçükten) ====================")
    for gi in girdiler:
        rows = M[a.bolum]["ana"]["duz"][gi]["hepsi"]
        for sad, x in rows.items():
            va = sad[3:] if sad.startswith("PG ") else None
            e = E.get(a.bolum, {}).get("ana", {}).get("duz", {}).get(gi, {}).get("hepsi", {}).get(va) if va else None
            sira.append(dict(girdi=gi, satir=sad, medyan=x["medyan_goreli"], mae=x["mae"], sapma=x["sapma"],
                             kapsama=x["kapsama"], nn_fark=e, sure=float(np.mean(K[f"sure_{va}_ms"])) if va else None))
    sira.sort(key=lambda r: r["medyan"][0])
    for r in sira:
        ek = (f" | PG − LiDAR {r['nn_fark'][0]:+.3f} m [{r['nn_fark'][1]:+.3f}, {r['nn_fark'][2]:+.3f}], PG iyi %{100 * r['nn_fark'][3]:.0f}"
              if r["nn_fark"] else "")
        yaz(f"   {r['girdi']:5s} {r['satir']:32s} medyan %{100 * r['medyan'][0]:.2f} [{100 * r['medyan'][1]:.2f}, {100 * r['medyan'][2]:.2f}]"
            f" | ort. |hata| {r['mae'][0]:.3f} | sapma {r['sapma'][0]:+.3f} | kapsama %{100 * r['kapsama'][0]:.0f}"
            + ek + (f" | {r['sure']:.1f} ms" if r["sure"] else ""))
    out.close()
    json.dump({"metrik": M, "eslestirilmis": E, "sira": sira, "kare": nk,
               "orb": {k: float(np.nanmean(v)) for k, v in K.items() if k not in ("kare", "t")}},
              open(os.path.join(a.cikti, f"{a.ad}_{a.bolum}.json"), "w"), ensure_ascii=False)


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""H8 özeti: h8_dogruluk.py kayıtlarından yöntem başına saklanan LiDAR'a uzaklık (derinlik GT'si değil), ayrımlar,
eşleştirilmiş karşılaştırmalar, ardışık kare bloklarıyla bootstrap %95 güven aralıkları.
Kaynak = saklanan halkaların LiDAR noktası, kamera zamanına taşınmış (z_ref). Hata = tahmin − z_ref (m); göreli = hata / z_ref.
Ana karşılaştırma düz bölümlerde (LiDAR'dan türeyen yöntemler kaynakla aynı zamanlamayı ve kalibrasyonu paylaşıyor, dönüşler
ZED'in aleyhine); dönüşler ayrı. Çıktılar (--cikti dizini): h8_duz.txt, h8_donus.txt, h8_hepsi.txt, h8_metrik.json;
--csv ile h8_noktalar.csv.gz (kaynak başına bir satır, yöntem başına hata sütunu).
Kullanım: h8_ozet.py <kayıt.npz ...> [--cikti DİZİN] [--blok 10] [--tekrar 1000] [--csv]
"""
import argparse
import csv
import glob
import gzip
import json
import os

import numpy as np

KOK = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))), "results")
ZED_Y = ["zed", "zed_pre"]
PG_Y = ["pg_tez", "pg_tez_ic", "pg_L", "pg_L_ic", "pg_T", "pg_T_ic", "pg_M", "pg_M_ic", "pg_Z", "pg_Z_ic", "pg_bosluk", "nn", "ara"]
GIRDI = ["H1", "H1s", "H10", "H10s"]
GIRDI_AD = {"H1": "LU = 1 (canlı nokta sınırı)", "H1s": "LU = 1 (sınırsız)", "H10": "LU = 10 (canlı)", "H10s": "LU = 10 (sınırsız)"}
AD = {"zed": "ZED ham", "zed_pre": "ZED zed_preproc", "pg_tez": "PG tez (yayın)", "pg_tez_ic": "PG tez (iç)",
      "pg_L": "PG varsayılan (yayın)", "pg_L_ic": "PG varsayılan (iç)", "pg_T": "PG varsayılan, tez başl. (yayın)",
      "pg_T_ic": "PG varsayılan, tez başl. (iç)", "pg_M": "PG (a) maskeli süzgeç (yayın)", "pg_M_ic": "PG (a) maskeli süzgeç (iç)",
      "pg_Z": "PG (b) ZED başlangıcı (yayın)", "pg_Z_ic": "PG (b) ZED başlangıcı (iç)",
      "pg_bosluk": "PG varsayılan + BOSLUK_GECERSIZ", "nn": "en yakın LiDAR",
      "ara": "halkalar arası doğrusal"}
KUT_A = np.concatenate([[0], np.geomspace(1e-4, 10, 300), [np.inf]])
KUT_S = np.concatenate([[-np.inf], np.linspace(-1, 1, 801), [np.inf]])
KUT_M = np.concatenate([[0], np.geomspace(1e-3, 100, 300), [np.inf]])
METRIK = ("kapsama", "sapma", "mae", "rmse", "medyan_mutlak", "medyan_goreli", "isaretli_goreli", "ic5", "ic10")


def bolum_turu_gps(t_bag, gps_tum, bag_bas):
    """Başka bir dizi için düz / dönüş bölümleri, o dizinin GPS'inden (bolum_degerlendir.gps_bolumle; 2 m, 5 °/s, pay 1).
    gps_tum: TUM dosyası; bag_bas: kaydın başlangıç zamanı (s, metadata.yaml starting_time); t_bag: kayıttaki t (s)."""
    import sys
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    import bolum_degerlendir as bd
    gps = bd.tum_oku(gps_tum)
    B = bd.gps_bolumle(gps[:, 0], gps[:, 1:4], argparse.Namespace(esik=5.0, parca=2.0, pay=1))
    tk, don = B["tk"], B["don"]
    tur = np.full(len(t_bag), "yok", dtype="<U5")
    x = bag_bas + np.asarray(t_bag)
    for b0, b1 in bd.kosular(don):
        tur[(x >= tk[b0]) & (x < tk[b1])] = "donus" if don[b0] else "duz"
    return tur


def bolum_turu(t_bag):
    """T6 bölümleri (GPS'e göre düz / dönüş): imu_govde_1 değerlendirmesinin bolum_listesi.csv'si.
    Varsayılan kapalı seçenek: PG_BOLUM_GPS (GPS TUM) ve PG_BAG_BAS (kaydın başlangıcı, s) verilirse bölümler o dizinin
    GPS'inden (bolum_turu_gps)."""
    if os.environ.get("PG_BOLUM_GPS"):
        return bolum_turu_gps(t_bag, os.environ["PG_BOLUM_GPS"], float(os.environ["PG_BAG_BAS"]))
    d = os.path.join(KOK, "imu_govde_1", "degerlendirme")
    tg0 = float(open(os.path.join(d, "gps_fix_odometry.tum")).readline().split()[0])
    rows = [r for r in csv.DictReader(open(os.path.join(d, "bolum_listesi.csv"))) if r["kol"] == "zed"]
    tur = np.full(len(t_bag), "yok", dtype="<U5")
    x = 1689715609.0234258 + t_bag - tg0   # bag başı (metadata) + kayıttaki t -> GPS'in ilk damgasına göre
    for r in rows:
        tur[(x >= float(r["t_bas"])) & (x < float(r["t_son"]))] = r["tur"]
    return tur


def medyan_hist(h, kut):
    c = np.cumsum(h, axis=-1)
    n = c[..., -1:]
    i = np.argmax(c >= 0.5 * n, axis=-1)
    lo, hi = kut[np.clip(i, 0, len(kut) - 2)], kut[np.clip(i + 1, 0, len(kut) - 1)]
    lo = np.where(np.isfinite(lo), lo, hi)
    hi = np.where(np.isfinite(hi), hi, lo)
    onceki = np.take_along_axis(c, np.clip(i - 1, 0, None)[..., None], axis=-1)[..., 0] * (i > 0)
    bu = np.take_along_axis(h, i[..., None], axis=-1)[..., 0]
    f = np.where(bu > 0, (0.5 * n[..., 0] - onceki) / np.maximum(bu, 1), 0.5)
    return np.where(n[..., 0] > 0, lo + f * (hi - lo), np.nan)


class Olcu:
    """Kare başına toplamlar (bir kez); grup maskesiyle blok toplamları; blok bootstrap (bloklar bütün olarak yeniden
    örneklendiği için blok düzeyinde toplamak kare düzeyindekiyle aynı sonucu verir)."""

    def __init__(self, kare, nk, blok, rng, tekrar):
        self.ki, self.nk = kare, nk
        self.bas = np.arange(0, nk, blok)
        nb = len(self.bas)
        self.W = np.zeros((tekrar, nb), np.float32)
        for i in range(tekrar):
            np.add.at(self.W[i], rng.integers(0, nb, nb), 1)

    def topla(self, sec, pred, ref):
        nk, ki = self.nk, self.ki[sec]
        p, z = pred[sec].astype(np.float64), ref[sec].astype(np.float64)
        ok = np.isfinite(p)
        e = p - z
        r = e / z
        S = {"n": np.bincount(ki, minlength=nk).astype(np.float64), "v": np.bincount(ki[ok], minlength=nk).astype(np.float64)}
        for ad, x in (("e", e), ("a", np.abs(e)), ("q", e * e), ("w5", np.abs(r) < 0.05), ("w10", np.abs(r) < 0.10)):
            S[ad] = np.bincount(ki[ok], weights=x[ok].astype(float), minlength=nk)
        for ad, x, kut in (("ha", np.abs(e[ok]), KUT_M), ("hr", np.abs(r[ok]), KUT_A), ("hs", r[ok], KUT_S)):
            b = np.clip(np.searchsorted(kut, x, side="right") - 1, 0, len(kut) - 2)
            S[ad] = np.bincount(ki[ok] * (len(kut) - 1) + b, minlength=nk * (len(kut) - 1)).reshape(nk, len(kut) - 1).astype(np.float64)
        return S

    @staticmethod
    def metrik(S, w):
        def t(a):
            return np.tensordot(w, S[a], axes=([-1], [0]))
        n, v = t("n"), t("v")
        with np.errstate(all="ignore"):
            return dict(kapsama=v / n, sapma=t("e") / v, mae=t("a") / v, rmse=np.sqrt(t("q") / v),
                        medyan_mutlak=medyan_hist(t("ha"), KUT_M), medyan_goreli=medyan_hist(t("hr"), KUT_A),
                        isaretli_goreli=medyan_hist(t("hs"), KUT_S), ic5=t("w5") / v, ic10=t("w10") / v, n=v)

    def grup(self, S, maske):
        """maske: (kare,) bool; nokta değeri ve bootstrap %95 aralığı."""
        Sb = {a: np.add.reduceat(x * (maske[:, None] if x.ndim == 2 else maske), self.bas, axis=0).astype(np.float32)
              for a, x in S.items()}
        m = Olcu.metrik(Sb, np.ones(len(self.bas), np.float32))
        B = Olcu.metrik(Sb, self.W)
        return {k: [float(m[k]), float(np.nanpercentile(B[k], 2.5)), float(np.nanpercentile(B[k], 97.5))] for k in METRIK} | {"n": int(m["n"])}

    def blok(self, x, maske):
        """kare başına bir dizinin grup maskeli blok toplamları."""
        return np.add.reduceat(x * maske, self.bas)


def bicim(x, k):
    a, lo, hi = x[k]
    if k in ("kapsama", "ic5", "ic10", "medyan_goreli"):
        return f"{100 * a:5.1f}% [{100 * lo:.1f}, {100 * hi:.1f}]"
    if k == "isaretli_goreli":
        return f"{100 * a:+5.1f}% [{100 * lo:+.1f}, {100 * hi:+.1f}]"
    return f"{a:+.3f} [{lo:+.3f}, {hi:+.3f}]" if k == "sapma" else f"{a:.3f} [{lo:.3f}, {hi:.3f}]"


def main():
    p = argparse.ArgumentParser()
    p.add_argument("kayit", nargs="+")
    p.add_argument("--cikti", default=os.path.join(KOK, "h8"))
    p.add_argument("--blok", type=int, default=10)
    p.add_argument("--tekrar", type=int, default=1000)
    p.add_argument("--csv", action="store_true")
    a = p.parse_args()
    dosyalar = sorted(f for g in a.kayit for f in glob.glob(g) if not f.endswith("_ornek.npz"))
    parcalar = [dict(np.load(f)) for f in dosyalar]
    d = {k: np.concatenate([x[k] for x in parcalar]) for k in parcalar[0]}
    tk = np.unique(d["t"])
    d["kare"] = np.searchsorted(tk, d["t"]).astype(np.int32)
    d["tur"] = bolum_turu(d["t"])
    nk = len(tk)
    tur_k = bolum_turu(tk)
    gruplar = {"duz": (tur_k == "duz"), "donus": (tur_k == "donus"), "hepsi": np.ones(nk, bool)}
    ol = Olcu(d["kare"], nk, a.blok, np.random.default_rng(0), a.tekrar)
    z = d["z_ref"]
    zg, db = d["zed_gecerli"], d["d_bos"]
    ayrim = {"hepsi": np.ones(len(z), bool), "ZED-geçerli": zg, "ZED-geçersiz": ~zg,
             "boşluğa yakın (ZED-geçerli, ≤3 px)": zg & (db <= 3), "boşluktan uzak (ZED-geçerli, >3 px)": zg & (db > 3),
             "düz yüzey": d["kenar"] == 0, "kenar": d["kenar"] == 1, "tek yanlı": d["kenar"] == 2,
             "0–5 m": z < 5, "5–10 m": (z >= 5) & (z < 10), "10–20 m": (z >= 10) & (z < 20), "20+ m": z >= 20,
             "pg ORB ≤2 px": d["kp_pg"], "zed ORB ≤2 px": d["kp_zed"], "atılan dilim (canlı LU)": d["kesik"]}
    duzenler = {"ana": d["duzen"] < 4, "ikincil": d["duzen"] == 4}
    os.makedirs(a.cikti, exist_ok=True)
    M = {}
    dosya = {g: open(os.path.join(a.cikti, f"h8_{g}.txt"), "w") for g in gruplar}
    for g, f in dosya.items():
        f.write(f"H8 — {'DÜZ BÖLÜMLER (ana karşılaştırma)' if g == 'duz' else ('DÖNÜŞLER' if g == 'donus' else 'BÜTÜN KARELER')}: "
                f"{int(gruplar[g].sum())} kare / {nk}; {len(dosyalar)} dosya, {len(z)} kaynak; blok {a.blok} kare, {a.tekrar} tekrar.\n"
                "Kaynak: saklanan LiDAR halkaları (derinlik GT'si değil). Değerler: nokta [bootstrap %95].\n")
    for dz, dm in duzenler.items():
        for gi in GIRDI:
            yontemler = ZED_Y + [f"{gi}_{y}" for y in PG_Y]
            for g in gruplar:
                dosya[g].write(f"\n=== düzen {dz}, girdi {GIRDI_AD[gi]} ===\n")
            dl = d[f"{gi}_d_lid"] if f"{gi}_d_lid" in d else None
            ek = {} if dl is None else {"görünür LiDAR'a ≤3 px": dl <= 3, "görünür LiDAR'a 3–5 px": (dl > 3) & (dl <= 5),
                                        "görünür LiDAR'a 5–10 px": (dl > 5) & (dl <= 10),
                                        "görünür LiDAR'a 10–20 px": (dl > 10) & (dl <= 20), "görünür LiDAR'a >20 px": dl > 20,
                                        "boşluğa yakın ve LiDAR'a >5 px": zg & (db <= 3) & (dl > 5),
                                        "boşluğa yakın ve LiDAR'a ≤5 px": zg & (db <= 3) & (dl <= 5)}
            for aad, am in list(ayrim.items()) + list(ek.items()):
                sec = dm & am
                if dz == "ikincil" and aad not in ("hepsi", "ZED-geçerli", "ZED-geçersiz", "boşluğa yakın (ZED-geçerli, ≤3 px)",
                                                   "görünür LiDAR'a ≤3 px", "görünür LiDAR'a >20 px"):
                    continue
                if sec.sum() < 50:
                    continue
                satir = {g: [] for g in gruplar}
                for y in yontemler:
                    yk = y.split("_", 1)[1] if y.startswith("H") else y
                    S = ol.topla(sec, d[y], z)
                    for g, gm in gruplar.items():
                        x = ol.grup(S, gm)
                        M.setdefault(dz, {}).setdefault(gi, {}).setdefault(g, {}).setdefault(aad, {})[yk] = x
                        satir[g].append(f"   {AD[yk]:34s} n={x['n']:8d} " + " ".join(f"{bicim(x, k):21s}" for k in METRIK))
                for g in gruplar:
                    dosya[g].write(f"-- {aad}\n   {'yöntem':34s} {'n':10s} {'kapsama':22s}{'sapma (m)':22s}{'MAE (m)':22s}"
                                   f"{'RMSE (m)':22s}{'medyan |hata| (m)':22s}{'medyan |göreli|':22s}{'işaretli göreli':22s}"
                                   f"{'%5 içinde':22s}{'%10 içinde':22s}\n" + "\n".join(satir[g]) + "\n")
    # eşleştirilmiş karşılaştırmalar (aynı noktalar): ortalama (|hata_A| − |hata_B|) ve A'nın daha iyi olduğu nokta payı
    E = {}
    for g, gm in gruplar.items():
        f = dosya[g]
        f.write("\n=== Eşleştirilmiş (ana düzen, aynı noktalar): ort. |hata_A| − |hata_B| (m) ve A'nın daha iyi olduğu pay ===\n")
        for gi in GIRDI:
            ciftler = [(f"{gi}_pg_L", "zed"), (f"{gi}_pg_tez", "zed"), (f"{gi}_pg_T", "zed"), (f"{gi}_ara", "zed"),
                       (f"{gi}_nn", "zed"), (f"{gi}_pg_L", f"{gi}_ara"), (f"{gi}_pg_L", f"{gi}_nn"),
                       (f"{gi}_pg_L", f"{gi}_pg_T"), (f"{gi}_pg_L_ic", f"{gi}_pg_T_ic"), (f"{gi}_pg_L_ic", f"{gi}_nn"),
                       (f"{gi}_pg_M", f"{gi}_pg_L"), (f"{gi}_pg_Z", f"{gi}_pg_L"), (f"{gi}_pg_M", "zed"), (f"{gi}_pg_Z", "zed"),
                       (f"{gi}_pg_M", f"{gi}_pg_Z"), (f"{gi}_pg_M_ic", f"{gi}_pg_L_ic"), (f"{gi}_pg_Z_ic", f"{gi}_pg_L_ic")]
            for A, Bm in ciftler:
                for aad in ("hepsi", "ZED-geçerli", "ZED-geçersiz", "boşluğa yakın (ZED-geçerli, ≤3 px)", "kenar", "düz yüzey",
                            "pg ORB ≤2 px"):
                    sec = duzenler["ana"] & ayrim[aad] & np.isfinite(d[A]) & np.isfinite(d[Bm])
                    if sec.sum() < 50:
                        continue
                    fa = np.abs(d[A][sec] - z[sec]) - np.abs(d[Bm][sec] - z[sec])
                    ki = d["kare"][sec]
                    s1 = np.bincount(ki, weights=fa, minlength=nk)
                    s2 = np.bincount(ki, weights=(fa < 0).astype(float), minlength=nk)
                    c = np.bincount(ki, minlength=nk).astype(float)
                    w = gm.astype(float)
                    if (c * w).sum() < 50:
                        continue
                    b1, b2, bc = ol.blok(s1, w), ol.blok(s2, w), ol.blok(c, w)
                    ort, pay = b1.sum() / bc.sum(), b2.sum() / bc.sum()
                    bo, bp = (ol.W @ b1) / (ol.W @ bc), (ol.W @ b2) / (ol.W @ bc)
                    sonuc = [float(ort), float(np.percentile(bo, 2.5)), float(np.percentile(bo, 97.5)),
                             float(pay), float(np.percentile(bp, 2.5)), float(np.percentile(bp, 97.5)), int((c * w).sum())]
                    E.setdefault(g, {}).setdefault(f"{A} − {Bm}", {})[aad] = sonuc
                    f.write(f"   {A:15s} − {Bm:15s} {aad:36s} n={sonuc[6]:8d}  ort {ort:+.3f} m [{sonuc[1]:+.3f}, {sonuc[2]:+.3f}]"
                            f"  A daha iyi %{100 * pay:.1f} [{100 * sonuc[4]:.1f}, {100 * sonuc[5]:.1f}]\n")
    # kenarda karışık piksel: tahmin ön ve arka plan arasında, ikisinden de %10'dan uzak (ana düzen, kenar noktaları)
    K = {}
    fg, bg = np.minimum(d["fg"], d["bg"]), np.maximum(d["fg"], d["bg"])
    ken = duzenler["ana"] & (d["kenar"] == 1)
    for g, gm in gruplar.items():
        f = dosya[g]
        f.write("\n=== Kenarda karışık piksel payı (ana düzen; tahmin ön ve arka plan arasında ve ikisinden de %10'dan uzak) ===\n")
        for y in ZED_Y + [f"{gi}_{y}" for gi in GIRDI for y in PG_Y if y != "pg_bosluk"]:
            pr = d[y]
            sec = ken & np.isfinite(pr)
            kar = sec & (pr > fg) & (pr < bg) & (np.abs(pr - fg) > 0.1 * fg) & (np.abs(pr - bg) > 0.1 * bg)
            s1 = np.bincount(d["kare"][kar], minlength=nk).astype(float)
            c = np.bincount(d["kare"][sec], minlength=nk).astype(float)
            w = gm.astype(float)
            if (c * w).sum() < 50:
                continue
            b1, bc = ol.blok(s1, w), ol.blok(c, w)
            bo = (ol.W @ b1) / (ol.W @ bc)
            K.setdefault(g, {})[y] = [float(b1.sum() / bc.sum()), float(np.percentile(bo, 2.5)),
                                      float(np.percentile(bo, 97.5)), int((c * w).sum())]
            f.write(f"   {y:16s} n={int((c * w).sum()):8d} karışık %{100 * K[g][y][0]:.1f} [{100 * K[g][y][1]:.1f}, {100 * K[g][y][2]:.1f}]\n")
    # zaman düzeltmesinin etkisi: düz ve dönüşte, taşınmamış kaynakla (z_ham) aynı ölçüler (ZED ve PG varsayılan, H1)
    for g, gm in gruplar.items():
        f = dosya[g]
        f.write("\n=== Duyarlılık: kaynak kamera zamanına taşınmadan (z_ham), ana düzen, hepsi ===\n")
        for y in ("zed", "H1_pg_L", "H1_ara"):
            x = ol.grup(ol.topla(duzenler["ana"], d[y], d["z_ham"]), gm)
            f.write(f"   {AD[y.split('_', 1)[1] if y.startswith('H') else y]:34s} " + " ".join(f"{bicim(x, k):21s}" for k in METRIK) + "\n")
    for f in dosya.values():
        f.close()
    json.dump({"metrik": M, "eslestirilmis": E, "karisik": K, "kare": nk,
               "kare_tur": {g: int(m.sum()) for g, m in gruplar.items()}, "kaynak": int(len(z))},
              open(os.path.join(a.cikti, "h8_metrik.json"), "w"), ensure_ascii=False)
    print(f"{nk} kare (düz {int(gruplar['duz'].sum())}, dönüş {int(gruplar['donus'].sum())}), {len(z)} kaynak -> {a.cikti}")
    if a.csv:
        alan = ["kare", "t", "tur", "duzen", "halka", "u", "v", "z_ref", "z_ham", "zed_gecerli", "d_bos", "kenar", "fg", "bg",
                "kp_pg", "kp_zed", "kesik"] + [f"{gi}_d_lid" for gi in GIRDI if f"{gi}_d_lid" in d]
        hata = ZED_Y + [f"{gi}_{y}" for gi in GIRDI for y in PG_Y]
        yol = os.path.join(a.cikti, "h8_noktalar.csv.gz")
        with gzip.open(yol, "wt", newline="") as f:
            w = csv.writer(f)
            w.writerow(alan + [f"hata_{y}" for y in hata])
            n = len(z)
            for i0 in range(0, n, 200000):
                sl = slice(i0, min(n, i0 + 200000))
                cols = [np.round(d[k][sl].astype(np.float64), 4) if d[k].dtype.kind == "f" else d[k][sl] for k in alan] + \
                    [np.round(d[y][sl].astype(np.float64) - z[sl].astype(np.float64), 4) for y in hata]
                w.writerows(zip(*[c.tolist() for c in cols]))
        print("CSV:", yol)


if __name__ == "__main__":
    main()

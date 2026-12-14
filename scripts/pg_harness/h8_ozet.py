#!/usr/bin/env python3
"""H8 özeti: h8_dogruluk.py kayıtlarından yöntem başına doğruluk, ayrımlar, eşleştirilmiş karşılaştırmalar, blok
bootstrap güven aralıkları (%95; ardışık kare blokları, yakın kareler ilişkili). Kaynak = saklanan halkaların LiDAR
noktası (kamera zamanına taşınmış, z_ref). Hata = tahmin − z_ref (m); göreli = hata / z_ref.
Kullanım: h8_ozet.py <kayıt.npz ...> [--cikti DİZİN] [--blok 10] [--tekrar 1000] [--csv]
"""
import argparse
import csv
import glob
import gzip
import os

import numpy as np

KOK = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))), "results")
ZED_Y = ["zed", "zed_pre"]
PG_Y = ["pg_tez", "pg_tez_ic", "pg_L", "pg_L_ic", "pg_T", "pg_T_ic", "pg_bosluk", "nn", "ara"]
GIRDI = ["H1", "H1s", "H10"]
AD = {"zed": "ZED ham", "zed_pre": "ZED zed_preproc", "pg_tez": "PG tez (yayın)", "pg_tez_ic": "PG tez (iç)",
      "pg_L": "PG varsayılan (yayın)", "pg_L_ic": "PG varsayılan (iç)", "pg_T": "PG varsayılan, tez başl. (yayın)",
      "pg_T_ic": "PG varsayılan, tez başl. (iç)", "pg_bosluk": "PG varsayılan + BOSLUK_GECERSIZ", "nn": "en yakın LiDAR",
      "ara": "halkalar arası doğrusal"}
# göreli |hata| ve işaretli göreli hata için histogram kutuları (medyanlar bootstrap'ta histogramdan)
KUT_A = np.concatenate([[0], np.geomspace(1e-4, 10, 300), [np.inf]])
KUT_S = np.concatenate([[-np.inf], np.linspace(-1, 1, 801), [np.inf]])
KUT_M = np.concatenate([[0], np.geomspace(1e-3, 100, 300), [np.inf]])


def bolum_turu(t_bag):
    """T6 bölümleri (GPS'e göre düz / dönüş): imu_govde_1 değerlendirmesinin bolum_listesi.csv'si."""
    d = os.path.join(KOK, "imu_govde_1", "degerlendirme")
    tg0 = float(open(os.path.join(d, "gps_fix_odometry.tum")).readline().split()[0])
    rows = [r for r in csv.DictReader(open(os.path.join(d, "bolum_listesi.csv"))) if r["kol"] == "zed"]
    tur = np.full(len(t_bag), "yok", dtype="<U5")
    x = 1689715609.0234258 + t_bag - tg0   # bag başı (metadata) + kayıttaki t -> GPS'in ilk damgasına göre
    for r in rows:
        m = (x >= float(r["t_bas"])) & (x < float(r["t_son"]))
        tur[m] = r["tur"]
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
    """Kare başına toplamlar; blok bootstrap ile güven aralıkları."""

    def __init__(self, kare, bloklar):
        self.kare_list = np.unique(kare)
        self.ki = np.searchsorted(self.kare_list, kare)
        self.nk = len(self.kare_list)
        self.bloklar = bloklar

    def topla(self, sec, pred, ref):
        nk, ki = self.nk, self.ki[sec]
        p, z = pred[sec].astype(np.float64), ref[sec].astype(np.float64)
        ok = np.isfinite(p)
        e = p - z
        r = e / z
        S = {"n": np.bincount(ki, minlength=nk).astype(float), "v": np.bincount(ki[ok], minlength=nk).astype(float)}
        for ad, x in (("e", e), ("a", np.abs(e)), ("q", e * e), ("r", r), ("w5", np.abs(r) < 0.05), ("w10", np.abs(r) < 0.10)):
            S[ad] = np.bincount(ki[ok], weights=x[ok].astype(float), minlength=nk)
        S["ha"] = self._hist(ki[ok], np.abs(e[ok]), KUT_M)
        S["hr"] = self._hist(ki[ok], np.abs(r[ok]), KUT_A)
        S["hs"] = self._hist(ki[ok], r[ok], KUT_S)
        return S

    def _hist(self, ki, x, kut):
        b = np.clip(np.searchsorted(kut, x, side="right") - 1, 0, len(kut) - 2)
        return np.bincount(ki * (len(kut) - 1) + b, minlength=self.nk * (len(kut) - 1)).reshape(self.nk, len(kut) - 1).astype(np.float32)

    @staticmethod
    def metrik(S, w):
        """w: kare ağırlıkları (bootstrap'ta kaç kez seçildiği); (..., kare) ya da (kare,)."""
        def t(a):
            return np.tensordot(w, S[a], axes=([-1], [0]))
        n, v = t("n"), t("v")
        with np.errstate(all="ignore"):
            return dict(kapsama=v / n, sapma=t("e") / v, mae=t("a") / v, rmse=np.sqrt(t("q") / v),
                        medyan_mutlak=medyan_hist(t("ha"), KUT_M), medyan_goreli=medyan_hist(t("hr"), KUT_A),
                        isaretli_goreli=medyan_hist(t("hs"), KUT_S), ic5=t("w5") / v, ic10=t("w10") / v, n=v)

    def ornekle(self, rng, tekrar):
        """Blok bootstrap: ardışık kare blokları yerine koyarak seçilir; dönüş: (tekrar, kare) ağırlıkları."""
        nb = len(self.bloklar)
        W = np.zeros((tekrar, self.nk), np.float32)
        for i in range(tekrar):
            for b in rng.integers(0, nb, nb):
                W[i, self.bloklar[b]] += 1
        return W


def bicim(m, ga, k):
    a, lo, hi = m[k], ga[k][0], ga[k][1]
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
    dosyalar = sorted(f for g in a.kayit for f in glob.glob(g))
    parcalar = [dict(np.load(f)) for f in dosyalar]
    d = {k: np.concatenate([x[k] for x in parcalar]) for k in parcalar[0]}
    # kare numaraları parça parça başlıyor: zamana göre yeniden numarala
    tk = np.unique(d["t"])
    d["kare"] = np.searchsorted(tk, d["t"]).astype(np.int32)
    d["tur"] = bolum_turu(d["t"])
    nk = len(tk)
    bloklar = [np.arange(i, min(i + a.blok, nk)) for i in range(0, nk, a.blok)]
    ol = Olcu(d["kare"], bloklar)
    rng = np.random.default_rng(0)
    W = ol.ornekle(rng, a.tekrar)
    z = d["z_ref"]
    ana = d["duzen"] < 4
    print(f"{len(dosyalar)} dosya, {nk} kare, {len(z)} kaynak (ana {ana.sum()}, ikincil {(~ana).sum()}); blok {a.blok} kare, "
          f"{a.tekrar} tekrar; düz {np.mean(d['tur'] == 'duz'):.2f}, dönüş {np.mean(d['tur'] == 'donus'):.2f}")
    ayrim = {"hepsi": np.ones(len(z), bool), "ZED-geçerli": d["zed_gecerli"], "ZED-geçersiz": ~d["zed_gecerli"],
             "düz yüzey": d["kenar"] == 0, "kenar": d["kenar"] == 1, "tek yanlı": d["kenar"] == 2,
             "0–5 m": z < 5, "5–10 m": (z >= 5) & (z < 10), "10–20 m": (z >= 10) & (z < 20), "20+ m": z >= 20,
             "düz bölüm": d["tur"] == "duz", "dönüş": d["tur"] == "donus",
             "pg ORB ≤2 px": d["kp_pg"], "zed ORB ≤2 px": d["kp_zed"], "atılan dilim (canlı LU)": d["kesik"]}
    os.makedirs(a.cikti, exist_ok=True)
    tablo = open(os.path.join(a.cikti, "h8_ozet.txt"), "w")

    def yaz(s=""):
        print(s)
        tablo.write(s + "\n")

    for duzen_ad, dm in (("ana (her 4. halka)", ana), ("ikincil (tek halka)", ~ana)):
        for g in GIRDI:
            yontemler = ZED_Y + [f"{g}_{y}" for y in PG_Y]
            yaz(f"\n=== {duzen_ad}, girdi {g} ===")
            for ad, am in ayrim.items():
                sec = dm & am
                if sec.sum() < 50:
                    continue
                yaz(f"-- {ad}: {sec.sum()} kaynak")
                yaz(f"   {'yöntem':34s} {'kapsama':22s} {'sapma (m)':24s} {'MAE (m)':21s} {'RMSE (m)':21s} "
                    f"{'medyan |hata| (m)':21s} {'medyan |göreli|':22s} {'işaretli göreli':22s} {'%5 içinde':22s} {'%10 içinde':22s}")
                for y in yontemler:
                    yk = y.split("_", 1)[1] if y.startswith("H") else y
                    S = ol.topla(sec, d[y], z)
                    m = Olcu.metrik(S, np.ones(nk))
                    B = Olcu.metrik(S, W)
                    ga = {k: np.nanpercentile(B[k], [2.5, 97.5]) for k in B}
                    yaz(f"   {AD[yk]:34s} " + " ".join(f"{bicim(m, ga, k):21s}" for k in
                                                       ("kapsama", "sapma", "mae", "rmse", "medyan_mutlak", "medyan_goreli",
                                                        "isaretli_goreli", "ic5", "ic10")))
    # eşleştirilmiş karşılaştırmalar (aynı noktalar): |hata_A| − |hata_B|
    yaz("\n=== Eşleştirilmiş: ortalama (|hata_A| − |hata_B|) m ve A'nın daha iyi olduğu nokta payı; ana düzen ===")
    for g in GIRDI:
        ciftler = [(f"{g}_pg_L", "zed"), (f"{g}_pg_tez", "zed"), (f"{g}_pg_L", f"{g}_ara"), (f"{g}_pg_L", f"{g}_nn"),
                   (f"{g}_ara", "zed"), (f"{g}_pg_L_ic", f"{g}_pg_T_ic"), (f"{g}_pg_L", f"{g}_pg_T")]
        for A, Bm in ciftler:
            for ad in ("hepsi", "ZED-geçerli", "ZED-geçersiz", "kenar", "pg ORB ≤2 px"):
                sec = ana & ayrim[ad] & np.isfinite(d[A]) & np.isfinite(d[Bm])
                if sec.sum() < 50:
                    continue
                fa = np.abs(d[A][sec] - z[sec]) - np.abs(d[Bm][sec] - z[sec])
                ki = ol.ki[sec]
                s1 = np.bincount(ki, weights=fa, minlength=nk)
                s2 = np.bincount(ki, weights=(fa < 0).astype(float), minlength=nk)
                c = np.bincount(ki, minlength=nk).astype(float)
                ort, pay = s1.sum() / c.sum(), s2.sum() / c.sum()
                bo, bp = (W @ s1) / (W @ c), (W @ s2) / (W @ c)
                yaz(f"   {A:16s} − {Bm:16s} {ad:14s} n={sec.sum():8d}  ort {ort:+.3f} m "
                    f"[{np.percentile(bo, 2.5):+.3f}, {np.percentile(bo, 97.5):+.3f}]  A daha iyi %{100 * pay:.1f} "
                    f"[{100 * np.percentile(bp, 2.5):.1f}, {100 * np.percentile(bp, 97.5):.1f}]")
    # kenarda karışık piksel: tahmin ön ve arka plan arasında, ikisinden de %10'dan uzak
    yaz("\n=== Kenarda karışık piksel payı (ana düzen, kenar noktaları, tahmini geçerli olanlar) ===")
    ken = ana & (d["kenar"] == 1)
    fg, bg = np.minimum(d["fg"], d["bg"]), np.maximum(d["fg"], d["bg"])
    for g in GIRDI:
        for y in ZED_Y + [f"{g}_{y}" for y in PG_Y]:
            if not y.startswith(g) and g != "H1":
                continue
            pr = d[y]
            sec = ken & np.isfinite(pr)
            kar = sec & (pr > fg) & (pr < bg) & (np.abs(pr - fg) > 0.1 * fg) & (np.abs(pr - bg) > 0.1 * bg)
            ki = ol.ki
            s1 = np.bincount(ki[kar], minlength=nk).astype(float)
            c = np.bincount(ki[sec], minlength=nk).astype(float)
            bo = (W @ s1) / (W @ c)
            yaz(f"   {y:16s} n={sec.sum():8d} karışık %{100 * s1.sum() / max(c.sum(), 1):.1f} "
                f"[{100 * np.percentile(bo, 2.5):.1f}, {100 * np.percentile(bo, 97.5):.1f}]")
    tablo.close()
    if a.csv:
        alan = ["kare", "t", "tur", "duzen", "halka", "u", "v", "z_ref", "z_ham", "zed_gecerli", "kenar", "fg", "bg", "kp_pg",
                "kp_zed", "kesik"]
        hata = ZED_Y + [f"{g}_{y}" for g in GIRDI for y in PG_Y]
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

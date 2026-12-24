#!/usr/bin/env python3
"""Esas yapının (PG yalnız kameranın gördüğü yerde) rapor tabloları, Markdown, ondalık virgül: hoca_tablo.py [dogruluk uzaklik kapsam yontem ape kontrol yonsuz neden cakisma kural evo] | --yaz: docs/hoca/README.md'deki tabloları yeniler"""
import csv
import json
import os
import re
import sys

import numpy as np

V = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); H = f"{V}/docs/hoca"; DZ = ("05", "07", "09")
oku = lambda y: json.load(open(y))
O, OZ, Y = oku(f"{H}/olcum.json"), oku(f"{H}/olcum_oz.json"), oku(f"{H}/yorunge.json")
vg = lambda v, b: "–" if v is None else f"{v:.{b}f}".replace(".", ",")


def tablo(bas, satir): return "| " + " | ".join(bas) + " |\n|" + " --- |" * len(bas) + "\n" + "\n".join("| " + " | ".join(s) + " |" for s in satir)


def uc(fn, b): return [vg(fn(d), b) for d in DZ]


K3 = [f"KITTI {d}" for d in DZ]; PG = "PG (son sürüm)"


def dogruluk():
    p = lambda k, c=1: (lambda d: O[d]["kaynak"][PG][k] * c)
    return tablo(["PG'nin ürettiği noktalar, gerçek 64 kanala göre", *K3], [
        ["Karşılaştırılan nokta (milyon)", *uc(p("n", 1e-6), 1)], ["Ortanca hata (cm)", *uc(p("ortanca", 100), 1)], ["Ortalama hata (cm)", *uc(p("ortalama", 100), 0)],
        ["RMSE (m)", *uc(p("rmse"), 2)], *([f"Hatası {t} altında (%)", *uc(p(f"alti_{c}cm"), 0)] for t, c in (("10 cm", 10), ("20 cm", 20), ("50 cm", 50), ("1 m", 100))), ["Ortanca bağıl hata (uzaklığın %'si)", *uc(p("bagil_yuzde"), 1)]])


def yontem():
    return tablo(["Aynı hücreler neyle doldurulursa (ortanca / RMSE)", *K3], [[ad, *(f"{vg(100 * O[d]['kaynak'][k]['ortanca'], 1)} cm / {vg(O[d]['kaynak'][k]['rmse'], 2)} m" for d in DZ)] for ad, k in (("PG (algoritma)", PG), ("Yalnız LiDAR: üst ve alt ölçüm arasında ara değer", "yalnız LiDAR ara değeri"), ("Yalnız kamera derinliği", "yalnız kamera başlangıcı"))])


def uzaklik():
    return tablo(["Uzaklık", *(f"{k}: ortanca hata (cm)" for k in K3), "Noktaların payı (%)"], [[f"{a.replace('-', '–')} m", *uc(lambda d: O[d]["uzaklik"][a]["pg"]["ortanca"] * 100, 0), " / ".join(uc(lambda d: O[d]["uzaklik"][a]["pay"], 0))] for a in ("1-10", "10-20", "20-40", "40-80")])


def kapsam():
    s = lambda f: (lambda d: f(O[d]["say"]))
    return tablo(["Dolan yer", *K3], [["Boş hücrelerden kameranın gördüğü (%)", *uc(s(lambda x: 100 * x["hucre_kamera"] / x["hucre"]), 0)], ["Kameranın gördüğü boş hücrelerden PG ile dolan (%)", *uc(s(lambda x: 100 * x["dolu"] / x["hucre_kamera"]), 0)], ["Bütün boş hücrelerden PG ile dolan (%)", *uc(s(lambda x: 100 * x["dolu"] / x["hucre"]), 0)]])


def ape():
    return tablo(["Yatay / 3B APE (m)", *K3], [[a, *(f"{vg(Y[d]['ape_yatay'][k], 2)} / {vg(Y[d]['ape_3b'][k], 2)}" for d in DZ)] for a, k in (("16 kanal", "k16"), ("Gerçek 64 kanal", "k64"), ("Algoritma: 16 kanal + önceki 9 tarama + PG", "pg"))])


def hucre(v): return "–" if not v else vg(float(np.median(v)), 2) + (f" ({vg(min(v), 2)}–{vg(max(v), 2)})" if len(v) > 1 else "")


def degerler(kol, d, k="ape_yatay"): return [o[k] for f in range(3) if (o := kos(f"{kol}_{d}_f{f}"))]


def kontrol():
    KOL = (("k16", "16 kanal, tek tarama"), ("tam", "PG yalnız 16 kanaldan, tek tarama, kamera yok (ayrı yapı)"), ("k64", "Gerçek 64 kanal, tek tarama"), ("hk", "Gerçek 64 kanal + önceki 9 tarama"), ("ht", "16 kanal + 9 tarama, öndeki boş hücreler boş"), ("hi", "… yalnız LiDAR ara değeriyle dolu"), ("hg", "… gerçek 64 kanalın ölçümüyle dolu"), ("hc", "… yalnız kamera derinliğiyle dolu (PG yok)"), ("hp", "… PG + kamera başlangıcıyla dolu (algoritma)"), ("hq", "Algoritma, eski taramalar GPS'siz pozla"))
    return tablo(["Yatay APE (m)", *K3], [[a, *(hucre(degerler(k, d)) for d in DZ)] for k, a in KOL])


def neden():
    N = oku(f"{H}/neden.json"); return tablo(["Yatay APE (m): açı hatası dururken → düzeltilince", *K3], [[ad, *(f"{hucre(N[d][a]['ape'])} → {hucre(N[d][b]['ape'])}" for d in DZ)] for ad, a, b in (("Gerçek 64 kanal", "k64", "nk64kalyat"), ("16 kanal", "k16", "nk16kal"), ("16 kanal + önceki 9 tarama, PG yok", "ht", "ndt"), ("Algoritma (PG ile)", "hp", "ndp"))])


def yonsuz():
    N = oku(f"{H}/neden.json"); return tablo(["Yatay APE (m)", *K3], [[ad, *(vg(float(np.median(N[d][k][q])), 2) for d in DZ)] for ad, k, q in (("Gerçek 64 kanal, olduğu gibi", "k64", "ape"), ("Algoritma, olduğu gibi", "hp", "ape"), ("Gerçek 64 kanal, yön hatası çıkarılınca", "k64", "yonsuz"), ("Algoritma, yön hatası çıkarılınca", "hp", "yonsuz"))])


def cakisma():
    C = oku(f"{H}/cakisma.json"); s = lambda f, b=0: uc(lambda d: f(C[d]["say"]), b)
    return tablo(["Kare başına", *K3], [["Önceki 9 taramadaki nokta", *(f"{round(C[d]['say']['eski_ham'] / C[d]['say']['kare'] / 1000)} bin" for d in DZ)], ["… arkada kaldığı için atılan (%)", *s(lambda x: 100 * x["arkada_atilan"] / x["eski_ham"])], ["… küpünde şimdiki tarama olduğu için alınmayan (%)", *s(lambda x: 100 * x["kup_simdiki_var"] / x["eski_ham"])],
        ["… matrise giren (%)", *s(lambda x: 100 * x["alinan"] / x["eski_ham"], 1)], ["Dolu hücrelerden şimdiki ölçümle eski noktanın çakıştığı (%)", *s(lambda x: 100 * x["karisik"] / x["dolu_hucre"], 1)], ["Bu çakışmalarda eski noktanın yazıldığı (%)", *s(lambda x: 100 * x["karisik_eski_kazanan"] / x["karisik"])]])


def kural():
    C = oku(f"{H}/cakisma.json"); return tablo(["PG'nin hatası: ortanca / RMSE", *K3], [[ad, *(f"{vg(100 * C[d]['pg'][k]['ortanca'], 1)} cm / {vg(C[d]['pg'][k]['rmse'], 2)} m" for d in DZ)] for ad, k in (("En yakın nokta (algoritma)", "yakin"), ("Önce şimdiki tarama, sonra en yeni", "yeni"), ("Aynısı + önde kalmış eski noktalar da atılır", "onsuz"))])


def kos(ad):
    y = f"{V}/sonuc/fl/{ad}/olcu.json"; return oku(y) if os.path.exists(y) else None


def evo():
    L = {r["kosu"]: r for r in csv.DictReader(open(f"{H}/evo/karsilastirma.csv"))}; s = []
    for d in DZ:
        for x, a in (("k16", "16 kanal"), ("k64", "Gerçek 64 kanal"), ("pg", "Algoritma")):
            r = L.get(Y[d]["kosular"].get(x, ""))
            if r: s.append([f"KITTI {d}", a, *(vg(float(r[k]), 3) for k in ("bizim_yatay_m", "evo_yatay_m", "bizim_3b_m", "evo_3b_m")), vg(float(r["evo_rpe100m_yuzde"]), 2)])
    f = np.array([(abs(float(r["bizim_yatay_m"]) - float(r["evo_yatay_m"])), abs(float(r["bizim_3b_m"]) - float(r["evo_3b_m"]))) for r in L.values()]) * 100
    return tablo(["Dizi", "Koşu", "Bizim yatay APE (m)", "evo yatay APE (m)", "Bizim 3B APE (m)", "evo 3B APE (m)", "evo RPE, 100 m'de (%)"], s) + f"\n\nKarşılaştırılan {len(f)} koşuda en büyük fark: yatay {vg(f[:, 0].max(), 1)} cm, 3B {vg(f[:, 1].max(), 1)} cm."


HEPSI = ("dogruluk", "uzaklik", "kapsam", "yontem", "ape", "kontrol", "yonsuz", "neden", "cakisma", "kural", "evo")


def yaz(y, T):
    """Belgede <!-- tablo:AD --> ile <!-- /tablo --> arasını yeniden yazar."""
    s = open(y).read(); s = re.sub(r"(<!-- tablo:(\w+) -->\n).*?(<!-- /tablo -->)", lambda m: m[1] + T[m[2]]() + "\n" + m[3], s, flags=re.S); open(y, "w").write(s); print("yazıldı:", y, re.findall(r"tablo:(\w+)", s))


if __name__ == "__main__":
    if "--yaz" in sys.argv: yaz(f"{H}/README.md", globals())
    else: [print(f"## {ad}\n{globals()[ad]()}\n") for ad in sys.argv[1:] or HEPSI]

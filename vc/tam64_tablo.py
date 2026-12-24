#!/usr/bin/env python3
"""Ayrı yapının (PG 48 boş satırı 360° doldurur) tabloları, Markdown, ondalık virgül: tam64_tablo.py [dogruluk uzaklik yontem bolge ape evo] | --yaz: docs/hoca/tam64/README.md'deki tabloları yeniler"""
import csv
import json
import os
import sys

import numpy as np

V = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); H = f"{V}/docs/hoca"; DZ = ("05", "07", "09"); oku = lambda y: json.load(open(y)); vg = lambda v, b: "–" if v is None else f"{v:.{b}f}".replace(".", ",")
T = oku(f"{H}/tam64/olcum.json"); E = oku(f"{H}/olcum.json"); K3 = [f"KITTI {d}" for d in DZ]


def tablo(bas, satir): return "| " + " | ".join(bas) + " |\n|" + " --- |" * len(bas) + "\n" + "\n".join("| " + " | ".join(s) + " |" for s in satir)


def uc(f, b): return [vg(f(d), b) for d in DZ]


def dogruluk():
    p = lambda k, c=1: (lambda d: T[d]["pg"][k] * c)
    return tablo(["PG ile dolan 48 kanal, gerçek 64 kanala göre", *K3], [["Karşılaştırılan nokta (milyon)", *uc(p("n", 1e-6), 1)], ["Ortanca hata (cm)", *uc(p("ortanca", 100), 1)], ["Ortalama hata (cm)", *uc(p("ort", 100), 0)], ["RMSE (m)", *uc(p("rmse"), 2)],
                 *([f"Hatası {t} altında (%)", *uc(p(k), 0)] for t, k in (("10 cm", "a10"), ("20 cm", "a20"), ("50 cm", "a50"), ("1 m", "a100"))), ["Ortanca bağıl hata (uzaklığın %'si)", *uc(lambda d: T[d]["bagil"], 1)],
                 ["Gerçek noktalardan karşılığı üretilen (%)", *uc(lambda d: T[d]["dolan"], 0)], ["Gerçek ölçümü olmayan yere yazılan (%)", *uc(lambda d: T[d]["karsiliksiz"], 0)]])


def uzaklik(): return tablo(["Uzaklık", *(f"{k}: ortanca hata (cm)" for k in K3), "Noktaların payı (%)"], [[f"{u.replace('-', '–')} m", *uc(lambda d: 100 * T[d]["uzaklik"][u]["pg"]["ortanca"], 0), " / ".join(uc(lambda d: T[d]["uzaklik"][u]["pay"], 0))] for u in ("1-10", "10-20", "20-40", "40-80")])


def yontem():
    s = [[ad, *(f"{vg(100 * T[d][k]['ortanca'], 1)} cm / {vg(T[d][k]['rmse'], 2)} m" for d in DZ)] for ad, k in (("PG", "pg"), ("İki kanal arasında doğrusal ara değer", "dogrusal"), ("En yakın kanalı kopyalama", "yakin"))]; return tablo(["48 kanal nasıl dolduruldu (ortanca / RMSE)", *K3], s)


def bolge():
    s = []
    for ad, e, y in (("Ortanca hata (cm)", lambda d: 100 * E[d]["kaynak"]["PG (son sürüm)"]["ortanca"], lambda d: 100 * T[d]["kamera"]["ortanca"]), ("RMSE (m)", lambda d: E[d]["kaynak"]["PG (son sürüm)"]["rmse"], lambda d: T[d]["kamera"]["rmse"]), ("Hatası 20 cm altında (%)", lambda d: E[d]["kaynak"]["PG (son sürüm)"]["alti_20cm"], lambda d: T[d]["kamera"]["a20"])):
        b = 2 if "RMSE" in ad else 0 if "%" in ad else 1; s += [[f"{ad}, esas yapı", *uc(e, b)], [f"{ad}, bu sürüm", *uc(y, b)]]
    s += [["Bütün boş hücrelerden dolan (%), esas yapı", *uc(lambda d: 100 * E[d]["say"]["dolu"] / E[d]["say"]["hucre"], 0)], ["Bütün boş hücrelerden dolan (%), bu sürüm", *uc(lambda d: T[d]["dolan"], 0)]]; return tablo(["Yalnız kameranın gördüğü bölgede", *K3], s)


def deger(kol, d, k): return [oku(y)[k] for f in range(3) if os.path.exists(y := f"{V}/sonuc/fl/{kol}_{d}_f{f}/olcu.json")]


def hucre(v, b=2): return "–" if not v else vg(float(np.median(v)), b) + (f" ({vg(min(v), b)}–{vg(max(v), b)})" if len(v) > 1 else "")


APE = (("k16", "16 kanal"), ("tam", "PG ile dolu 64 kanal (bu sürüm)"), ("k64", "Gerçek 64 kanal"), ("hp", "Esas yapı (PG yalnız önde + 9 eski tarama)"))


def ape(): return "\n\n".join(tablo([f"{ad} APE (m)", *K3], [[a, *(hucre(deger(kol, d, k)) for d in DZ)] for kol, a in APE]) for ad, k in (("Yatay", "ape_yatay"), ("3B", "ape_3b")))


def evo():
    L = {r["kosu"]: r for r in csv.DictReader(open(f"{H}/tam64/evo/karsilastirma.csv"))}; Y = oku(f"{H}/tam64/yorunge.json"); s = []
    for d in DZ:
        for k, a in (("k16", "16 kanal"), ("pg", "PG ile dolu 64 kanal"), ("k64", "Gerçek 64 kanal"), ("esk", "Esas yapı")):
            r = L.get(Y.get(d, {}).get("kosular", {}).get(k, ""))
            if r: s.append([f"KITTI {d}", a, *(vg(float(r[x]), 3) for x in ("bizim_yatay_m", "evo_yatay_m", "bizim_3b_m", "evo_3b_m")), vg(float(r["evo_rpe100m_yuzde"]), 2)])
    f = np.array([(abs(float(r["bizim_yatay_m"]) - float(r["evo_yatay_m"])), abs(float(r["bizim_3b_m"]) - float(r["evo_3b_m"]))) for r in L.values()]) * 100
    return tablo(["Dizi", "Koşu", "Bizim yatay APE", "evo yatay APE", "Bizim 3B APE", "evo 3B APE", "evo RPE, 100 m (%)"], s) + f"\n\n{len(f)} koşunun hepsinde en büyük fark: yatay {vg(f[:, 0].max(), 1)} cm, 3B {vg(f[:, 1].max(), 1)} cm."


if __name__ == "__main__":
    if "--yaz" in sys.argv: sys.path.insert(0, f"{V}/vc"); import hoca_tablo; hoca_tablo.yaz(f"{H}/tam64/README.md", globals())
    else: [print(f"## {x}\n" + globals()[x]() + "\n") for x in sys.argv[1:] or ("dogruluk", "uzaklik", "yontem", "bolge", "ape", "evo")]

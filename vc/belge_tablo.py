#!/usr/bin/env python3
"""Belge tabloları koşu çıktılarından: belge_tablo.py [--yaz docs/duzeltme_10tarama_pg.md] [--eski <eski canlı koşuların klasörü>]
--yaz: belgede <!-- tablo:AD --> ile <!-- /tablo --> arasını yeniden üretir; seçenek yoksa ekrana basar.
Hücre: ortanca [en küçük–en büyük] (koşu sayısı), ayrıca ıraksayan ya da başarısız koşu sayısı. Yörüngesi bit bit aynı koşular bir kez sayılır.
Eski canlı koşular yalnız okunur."""
import argparse, glob, hashlib, json, os, re
import numpy as np
V = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ap = argparse.ArgumentParser(); ap.add_argument("--yaz"); ap.add_argument("--eski", default="/home/mehmet/papoulis-gerchberg-lvio/results/lvio")
a = ap.parse_args()
vir = lambda x: f"{x:.2f}".replace(".", ",")


def hucre(yollar, olcu="ape_yatay", kisa=False, kapsamsiz=False):
    s, irak, yarim, gor = [], 0, 0, set()
    for y in yollar:
        d = os.path.dirname(y)
        iz = next((p for p in (f"{d}/fastlivo2_poz.txt", f"{d}/tum.txt") if os.path.exists(p)), None)
        if iz:
            h = hashlib.sha1(open(iz, "rb").read()).hexdigest()
            if h in gor: continue
            gor.add(h)
        o = json.load(open(y))
        if o.get("iraksadi"): irak += 1
        elif (o.get("basarisiz") and not kapsamsiz) or o.get(olcu) is None: yarim += 1   # kapsamsiz: bilerek kısa koşu
        else: s.append(o[olcu])
    kotu = ", ".join([f"{irak} ıraksadı"] * (irak > 0) + [f"{yarim} yarıda kaldı"] * (yarim > 0))
    if not s and not kotu: return "–"
    if kisa: return vir(np.median(s)) if s else kotu
    t = "" if not s else vir(np.median(s)) + (f" [{vir(min(s))}–{vir(max(s))}]" if len(s) > 1 else "") + f" ({len(s)})"
    return ", ".join(x for x in (t, kotu) if x)


def tablo(baslik, dz, satir, **k):
    return "\n".join([f"| {baslik} | " + " | ".join(dz) + " |", "|---|" + "---|" * len(dz)] + [f"| {ad} | " + " | ".join(hucre(f(d[:2]), **k) for d in dz) + " |" for ad, f in satir])


def yeni(tur, k): return lambda d: sorted(glob.glob(f"{V}/sonuc/{tur}/{k}_{d}_f[0-9]/olcu.json"))
def eski(alg, k): return lambda d: sorted(p for q in ("kk", "kz") for r in ("kitti_kanal", "kitti_zengin") for p in glob.glob(f"{a.eski}/{r}/runs/{q}_{alg}_{k}_{d}_[0-9]*/olcu.json"))
def iki(*f): return lambda d: [y for g in f for y in g(d)]
fl, lv = (lambda k: yeni("fl", k)), (lambda k: yeni("lv", k))
HEP, DORT = ["05", "07", "09", "10 (doğrulama)", "08 (doğrulama)"], ["05", "07", "09", "10"]
T = {}
T["fl_ana"] = tablo("FAST-LIVO2", HEP, [
    ("düz 16 (eski, canlı)", eski("fl", "16")), ("düz 16", fl("k16")),
    ("PG, eski (canlı)", eski("fl", "pg64")), ("PG, eski ayar, yeni düzen", fl("pg_eski")), ("**PG, yeni**", fl("mo16")),
    ("16 + 10 tarama, eski (canlı)", eski("fl", "z16x10")), ("**16 + 10 tarama, yeni**", fl("boz_m2")), ("**16 + 10 tarama + PG, yeni**", fl("bmo16")),
    ("gerçek 64 (eski, canlı)", eski("fl", "64")), ("gerçek 64", fl("k64"))])
T["lv_ana"] = tablo("LVI-SAM", HEP, [
    ("düz 16, eski", iki(eski("lv", "16"), lv("k16o"))), ("**düz 16, yeni**", lv("k16d")),
    ("PG, eski", iki(eski("lv", "pg64"), lv("pgo"))), ("**PG, yeni**", lv("pma")),
    ("16 + 10 tarama, eski", eski("lv", "z16x10")), ("16 + 10 tarama, yeni", lv("z10d")),
    ("gerçek 64, eski", eski("lv", "64")), ("gerçek 64, yeni", lv("k64d"))])
OZ = [("FAST-LIVO2 düz 16", fl("k16")), ("FAST-LIVO2 PG, yeni", fl("mo16")), ("FAST-LIVO2 16 + 10 tarama, yeni", fl("boz_m2")), ("FAST-LIVO2 16 + 10 tarama + PG, yeni", fl("bmo16")),
      ("LVI-SAM düz 16, yeni", lv("k16d")), ("LVI-SAM PG, yeni", lv("pma"))]
T["olculer"] = "3B APE, m (ortanca):\n\n" + tablo("", HEP, OZ, olcu="ape_3b", kisa=True) + "\n\nKITTI göreli öteleme hatası, % (ortanca):\n\n" + tablo("", HEP, OZ, olcu="kitti_t_yuzde", kisa=True)
T["baslangic"] = tablo("FAST-LIVO2", HEP, [
    ("(düz 16)", fl("k16")), ("her yinelemede 0,25; 5 yineleme", fl("p1")), ("**yalnız başlangıçta; 5 yineleme**", fl("pb5")), ("yalnız başlangıçta; 20 yineleme", fl("pb20")), ("yalnız başlangıçta; 50 yineleme", fl("pb50")),
    ("sabit desen: her yinelemede 0,25; 5", fl("pf")), ("**sabit desen: yalnız başlangıçta; 5**", fl("pbf5")), ("sabit desen: yalnız başlangıçta; 20", fl("pbf20")), ("sabit desen: yalnız başlangıçta; 50", fl("pbf50")),
    ("16 + 10 tarama + PG: her yinelemede 0,25; 5", fl("bp")), ("**16 + 10 tarama + PG: yalnız başlangıçta; 5**", fl("bpb")),
    ("16 + 10 tarama + PG, sabit desen: her yinelemede 0,25; 5", fl("bpf")), ("16 + 3 tarama + PG: her yinelemede 0,25; 5", fl("b3p"))]) + "\n\n" + tablo("LVI-SAM", HEP, [
    ("(düz 16, yeni)", lv("k16d")), ("her yinelemede 0,25; 5 yineleme", lv("pgf")), ("**yalnız başlangıçta; 5 yineleme**", lv("pgb")), ("yalnız başlangıçta; 50 yineleme", lv("pgc")),
    ("sabit desen: her yinelemede 0,25; 5", lv("isf")), ("**sabit desen: yalnız başlangıçta; 5**", lv("pgbf"))])
T["menzil"] = tablo("FAST-LIVO2 (PG girdisi, düşey σ)", HEP, [
    ("(düz 16)", fl("k16")), ("**PG: 16 + 10 tarama, 0,16**", fl("mo16")), ("PG: 16 + 10 tarama, 0,48", fl("mo48")), ("PG: tek tarama, 0,16", fl("mt16")), ("PG: tek tarama, 0,48", fl("mt48")),
    ("(16 + 10 tarama haritada, PG yok)", fl("boz_m2")), ("**16 + 10 haritada + PG: 16 + 10 tarama, 0,16**", fl("bmo16")), ("16 + 10 haritada + PG: 16 + 10 tarama, 0,48", fl("bmo48")),
    ("16 + 10 haritada + PG: tek tarama, 0,16", fl("bmt16")), ("16 + 10 haritada + PG: tek tarama, 0,48", fl("bmt48"))]) + "\n\n" + tablo("LVI-SAM (PG girdisi, düşey σ)", HEP, [
    ("(düz 16, yeni)", lv("k16d")), ("**PG: 16 + 10 tarama, 0,16**", lv("pma")), ("PG: 16 + 10 tarama, 0,48", lv("pmb"))])
T["menzil_gorsel"] = tablo("FAST-LIVO2 (PG: 16 + 10 tarama, 0,48)", ["07", "09"], [
    ("PG görsel takibe verilmez", fl("mo48")), ("PG görsel takibe de verilir", fl("mo48v")),
    ("16 + 10 haritada, PG görsel takibe verilmez", fl("bmo48")), ("16 + 10 haritada, PG görsel takibe de verilir", fl("bmo48v"))])
T["ters"] = tablo("FAST-LIVO2 (PG: 16 + 10 tarama)", HEP, [
    ("(düz 16)", fl("k16")), ("uzaklık, 0,16 (kullanılan)", fl("mo16")), ("**1/uzaklık, 0,16**", fl("no16")), ("uzaklık, 0,48", fl("mo48")), ("1/uzaklık, 0,48", fl("no48")),
    ("(16 + 10 haritada, PG yok)", fl("boz_m2")), ("16 + 10 haritada, uzaklık, 0,16 (kullanılan)", fl("bmo16")), ("**16 + 10 haritada, 1/uzaklık, 0,16**", fl("bno16"))]) + "\n\n" + tablo("LVI-SAM (PG: 16 + 10 tarama)", HEP, [
    ("(düz 16, yeni)", lv("k16d")), ("uzaklık, 0,16 (kullanılan)", lv("pma")), ("**1/uzaklık, 0,16**", lv("pna"))])
T["ekf"] = tablo("FAST-LIVO2 (eski taramaların pozu)", HEP, [
    ("(düz 16)", fl("k16")), ("(16 + 10 haritada, PG yok) kendi pozu", fl("boz_m2")), ("(16 + 10 haritada, PG yok) EKF", fl("eboz")), ("(16 + 10 haritada, PG yok) düzeltilmiş EKF", fl("ehboz")),
    ("**16 + 10 haritada + PG**, kendi pozu", fl("bmo16")), ("**16 + 10 haritada + PG**, EKF", fl("beo16")), ("**16 + 10 haritada + PG**, düzeltilmiş EKF", fl("beho16")), ("(gerçek 64)", fl("k64"))]) + "\n\n" + \
    tablo("LVI-SAM (eski taramaların pozu)", HEP, [("(düz 16, yeni)", lv("k16d")), ("PG: 16 + 10 tarama, kendi pozu", lv("pma")), ("PG: 16 + 10 tarama, EKF", lv("pea")), ("PG: 16 + 10 tarama, düzeltilmiş EKF (yana hareketsiz)", lv("pef")), ("(gerçek 64)", lv("k64d"))])
AZN = [("kendi pozu", "mggv"), ("EKF", "azekf"), ("EKF, eğim + gecikme düzeltilmiş", "azed"), ("aynısı, hız %2 bozuk (denetim)", "azes"), ("EKF, eğim + gecikme + sapma düzeltilmiş", "azef"), ("aynısı, hız %2 bozuk (denetim)", "azeg"), ("EKF, dördü de düzeltilmiş", "azeh")]
YOG = ["bmo16", "beo16", "bedo16", "beso16", "befo16", "bego16", "beho16"]
T["ekf_adim"] = "\n".join(["| 09, eski taramaların pozu | az nokta, harita + güncelleme | bütün noktalar, yalnız harita |", "|---|---|---|"] + [f"| {ad} | {hucre(fl(k)('09'))} | {hucre(fl(b)('09'))} |" for (ad, k), b in zip(AZN, YOG)])
T["fl_yer"] = tablo("10 taramanın kullanıldığı yer, poz", HEP, [
    ("(düz 16)", fl("k16")), ("harita + güncelleme, EKF", fl("bekf_m0")), ("harita + güncelleme, GT (teşhis)", fl("bgt_m0")), ("harita + güncelleme, kendi pozu", fl("boz_m0")),
    ("yalnız güncelleme, EKF", fl("bekf_m1")), ("yalnız güncelleme, kendi pozu", fl("boz_m1")),
    ("yalnız harita, EKF", fl("bekf_m2")), ("**yalnız harita, kendi pozu**", fl("boz_m2")), ("yalnız harita, kendi pozu, son 3 tarama", fl("b3_m2"))])
T["kaynak"] = tablo("FAST-LIVO2, aynı noktalar", DORT, [("önceki PG (0,25)", fl("kpg_p2")), ("aynı süzgeç, LiDAR'sız", fl("suz_p2")), ("ham stereo", fl("st_p2")), ("(düz 16)", fl("k16"))]) + "\n\n" + \
    tablo("LVI-SAM, aynı yönler", DORT, [("önceki PG (0,25)", lv("pgf")), ("ham stereo", lv("istf")), ("(düz 16)", lv("k16d"))])
T["oteki"] = tablo("FAST-LIVO2", DORT, [
    ("önceki PG (0,25)", fl("p1")), ("önceki PG, görsel haritaya da verilir", fl("p2")), ("PG'nin girdisi 16 + 10 tarama", fl("p1t")),
    ("fark PG'si (LiDAR ile stereonun farkı yayılır)", fl("far")), ("halkalar arası ara değer, stereo onaylı", fl("arad")),
    ("PG, ayrı seyreltme olmadan", fl("pg_m1")), ("bir üsttekinin aynısı, derinlik gizli halkaların gerçeği (denetim)", fl("ger_m1")), ("PG yalnız haritada", fl("pg_m2")),
    ("(düz 16)", fl("k16")), ("düz 16, 3 kat sık nokta", fl("k16y")), ("düz 16, dikey açı düzeltilmiş", fl("k16a"))])
T["lv_ayri"] = tablo("LVI-SAM", ["09, düz 16, bütün dizi", "05, PG, ilk 60 s"], [
    ("ikisi de kapalı (özgün)", lambda d: eski("lv", "16")(d) if d == "09" else sorted(glob.glob(f"{V}/sonuc/lv/deneme_pg_kapali_*/olcu.json"))),
    ("yalnız görsel tahmin denetimi", lambda d: lv("k16g")(d) if d == "09" else [f"{V}/sonuc/lv/deneme_pg_denetim_1/olcu.json"]),
    ("yalnız öteleme düzeltmesi", lambda d: lv("k16t")(d) if d == "09" else [f"{V}/sonuc/lv/deneme_pg_oteleme_1/olcu.json"]),
    ("ikisi de açık", lambda d: lv("k16d")(d) if d == "09" else sorted(glob.glob(f"{V}/sonuc/lv/deneme_pg_acik_*/olcu.json")))], kapsamsiz=True)
T["lv_secenek"] = tablo("LVI-SAM, önceki PG (0,25)", ["07"], [("bütün düzeltmeler açık", lv("pgf")), ("PG haritaya da yazılır", lv("pgf_haritali")), ("15 cm sınırı yok", lv("pgf_kapisiz")), ("PG'den köşe seçilebilir", lv("pgf_koseli")), ("ayrı seyreltme yok", lv("pgf_birlikte"))])


def sure():
    s = ["| girdi (09) | kare başına ortanca, ms | %95 |", "|---|---|---|"]
    for ad, y in (("düz 16", "fl/k16_09_f0"), ("PG", "flc/p1_09_f0"), ("16 + 3 tarama + PG", "flc/b3p_09_f0"), ("16 + 10 tarama", "flc/boz_m2_09_f0"), ("16 + 10 tarama + PG", "fl/bp_09_f0")):
        p = f"{V}/sonuc/{y}/lio.txt"
        if os.path.exists(p):
            R = [x.split() for x in open(p)]; n = max(map(len, R)); L = np.array([x for x in R if len(x) == n], float)
            s.append(f"| {ad} | {1e3 * np.median(L[:, -1]):.0f} | {1e3 * np.percentile(L[:, -1], 95):.0f} |")
    return "\n".join(s)


T["sure"] = sure()
if a.yaz:
    s = open(a.yaz).read(); var = re.findall(r"<!-- tablo:(\w+) -->", s)
    assert set(var) <= set(T), set(var) - set(T)
    for ad in var:
        s, n = re.subn(rf"(<!-- tablo:{ad} -->\n).*?(<!-- /tablo -->)", lambda m: m[1] + T[ad] + "\n" + m[2], s, flags=re.S); assert n == 1, (ad, n)
    open(a.yaz, "w").write(s); print("yazıldı:", " ".join(var), "| belgede yok:", " ".join(set(T) - set(var)))
else:
    for ad, t in T.items(): print(f"\n### {ad}\n\n{t}")

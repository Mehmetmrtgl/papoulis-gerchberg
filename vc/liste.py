#!/usr/bin/env python3
"""Kol tanımları -> iş satırları. liste.py <ikili sürüm> <dizi,dizi> <faz,faz> <kol,kol,...>"""
import sys
T = "preprocess/ayri_seyreltme=true vc/ayri_voksel=true"
M1 = "lvio/isaret_mod=1"
VIO = "vc/isaret_vio=1"
KOL = {
    "k16": ("lidar_16", 16, ""), "k64": ("lidar_64", 64, ""),
    "pg_eski": ("s", 64, "preprocess/kaynak_maske=1"), "pg_m1": ("s", 64, f"preprocess/kaynak_maske=1 {M1}"),
    "pg_m2": ("s", 64, "preprocess/kaynak_maske=1 lvio/isaret_mod=2"),
    "ger_eski": ("s", 64, "preprocess/kaynak_maske=2"), "ger_m1": ("s", 64, f"preprocess/kaynak_maske=2 {M1}"),
    "p1": ("s", 64, f"preprocess/kaynak_maske=1 {M1} {VIO} {T}"), "p2": ("s", 64, f"preprocess/kaynak_maske=1 {M1} {T}"),
    "ara": ("s", 64, f"preprocess/kaynak_maske=16 {M1} {VIO} {T}"),
    "arad": ("s", 64, f"preprocess/kaynak_maske=16 preprocess/bayrak=1 {M1} {VIO} {T}"),
    "far": ("s", 64, f"preprocess/kaynak_maske=8 {M1} {VIO} {T}"),
    "fard": ("s", 64, f"preprocess/kaynak_maske=8 preprocess/bayrak=32 {M1} {VIO} {T}"),
    "pf": ("s", 64, f"preprocess/kaynak_maske=4 {M1} {VIO} {T}"),            # sabit desen, son PG (görüntü anı)
    "k16y": ("lidar_16", 16, "preprocess/point_filter_num=1"),              # denetim: aynı 16 kanal, 3 kat sık nokta
    "ara360": ("s", 64, f"preprocess/kaynak_maske=48 {M1} {VIO} {T}"),
    # kaynak denetimi: aynı noktalar, uzaklık ham stereodan / LiDAR'sız PG'den (bilesen.py --kontrol)
    "kpg_p2": ("k", 64, f"preprocess/kaynak_maske=1 {M1} {T}"), "st_p2": ("k", 64, f"preprocess/kaynak_maske=2 {M1} {T}"),
    "suz_p2": ("k", 64, f"preprocess/kaynak_maske=4 {M1} {T}"),
    "k16a": ("aci_16", 16, ""),                                             # denetim: düz 16, KITTI dikey açı düzeltmesi (0.205°)
    # PG'nin LiDAR girdisi 16 + 10 tarama (kendi pozlarıyla), gerisi p1 (bilesen.py --pg_tarama 10)
    "p1t": ("t", 64, f"preprocess/kaynak_maske=1 {M1} {VIO} {T}"),
    # 10 tarama
    "z_eski": ("z", 16, "preprocess/zero_time_given=true"),
    "z_zaman": ("z", 16, "preprocess/zero_time_given=true time_offset/lidar_time_offset=-0.004"),
}
# ikisi birlikte (fl_2+): eski taramalar (kaynak 1-9) yalnız haritaya, PG (kaynak 0) yalnız güncellemeye (birlestir.py)
KOL["bp"] = ("bp", 64, f"preprocess/kaynak_maske=1023 preprocess/bayrak=1 preprocess/harita_maske=1022 {M1} {VIO} vc/ayri_voksel=true preprocess/ayri_seyreltme=true preprocess/isaretli_filter_num=1")
KOL["bpf"] = ("bpf", *KOL["bp"][1:])                                         # bp'nin sabit desenli PG'lisi (birlestir.py 3:2)
# kamera yalnız başlangıçta (bilesen.py --pg_ayar 0:5,0:20,0:50 --ek b): pb<yineleme> gerçek dönüş yönleri, pbf<yineleme> sabit desen; gerisi p1 / pf
for j, n in enumerate((5, 20, 50)):
    KOL[f"pb{n}"] = ("b", 64, f"preprocess/kaynak_maske={1 << 2 * j} {M1} {VIO} {T}")
    KOL[f"pbf{n}"] = ("b", 64, f"preprocess/kaynak_maske={2 << 2 * j} {M1} {VIO} {T}")
KOL["bpb"], KOL["bpbf"] = ("bpb", *KOL["bp"][1:]), ("bpbf", *KOL["bp"][1:])  # bp'nin bu PG'lisi (birlestir.py, kaynak 0 ve 1)
# LiDAR uzaklık görüntüsünde PG (menzil.py, bag m; kamera yalnız başlangıçta, 5 yineleme): m<ölçüm girdisi: t tek tarama, o 16 + 10><düşey σ>; gerisi pb / pf gibi.
# bm...: ayrıca eski taramalar (kaynak 1-9) yalnız haritaya (bp gibi)
for ad, kay in (("mt16", 0), ("mo16", 10), ("mo48", 11), ("mt48", 12)):
    KOL[ad] = ("m", 64, f"preprocess/kaynak_maske={1 << kay} {M1} {VIO} {T}")
    KOL["b" + ad] = ("m", 64, f"preprocess/kaynak_maske={1022 | 1 << kay} " + KOL["bp"][2].split(" ", 1)[1])
    KOL[ad + "v"], KOL["b" + ad + "v"] = (("m", 64, KOL[x][2].replace(VIO + " ", "")) for x in (ad, "b" + ad))   # PG görsel takibe de aday (Codex'in düzenindeki gibi)
for ad in ("mo16", "mo48", "bmo16", "bmo48"):                                 # aynısı, süzgeç 1/uzaklık üzerinde (menzil.py --ters, bag n)
    KOL[ad.replace("m", "n")] = ("n", *KOL[ad][1:])
for ad in ("mo16", "mo48", "bmo16", "bmo48"):                                 # aynısı, hareket düzeltmesi ve birikim EKF pozuyla (menzil.py --poz ekf, bag e)
    KOL[ad.replace("m", "e")] = ("e", *KOL[ad][1:])
E16 = "preprocess/ayri_seyreltme=true preprocess/isaretli_filter_num=1"
for ad, bag in (("bekf", "bekf"), ("bgt", "bgt"), ("boz", "boz")):
    KOL[f"{ad}_m0"] = (bag, 16, f"preprocess/kaynak_maske=1022 preprocess/bayrak=1 {E16}")
    KOL[f"{ad}_m1"] = (bag, 16, f"preprocess/kaynak_maske=1022 preprocess/bayrak=1 {E16} {M1} vc/ayri_voksel=true {VIO}")
    KOL[f"{ad}_m2"] = (bag, 16, f"preprocess/kaynak_maske=1022 preprocess/bayrak=1 {E16} lvio/isaret_mod=2 vc/ayri_voksel=true {VIO}")
# yalnız son 3 eski tarama (yaş 1-3): her taramanın her noktası haritaya bir kez girer (üç seyreltme fazı), 10 taramanın üçte biri kadar nokta
KOL["b3_m2"] = ("boz", 16, f"preprocess/kaynak_maske=14 preprocess/bayrak=1 {E16} lvio/isaret_mod=2 vc/ayri_voksel=true {VIO}")
KOL["mboz"] = ("m", *KOL["boz_m2"][1:])                                      # denetim: m bag'indeki eski taramalar boz ile aynı mı (boz_m2 ile aynı sonuç)
for x in ("ed", "es", "ef", "eg", "eh"):                                                       # ed: eğimi düzeltilmiş EKF (vc/ekf_duzelt.py 0,69°); es: aynısı, hız %2 bozuk (denetim); ef: eğim + gecikme + sapma düzeltilmiş; eg: ef, hız %2 bozuk; eh: ef + yana hareket (vc/ekf_yanal.py)
    KOL[f"{x}o16"], KOL[f"b{x}o16"], KOL[f"{x}boz"] = (x, *KOL["mo16"][1:]), (x, *KOL["bmo16"][1:]), (x, *KOL["boz_m2"][1:])
# Codex'in düzenine benzer az noktalı bulutlar (vc/az_nokta.py, yalnız 09; faz bulutun içinde): mgg / mgh faz 0 / 1; ...v: PG görsel takipte değil; az<x>: EKF türü <x>
AZ = "preprocess/point_filter_num=1 lvio/isaret_mod=1 vc/ayri_voksel=true"
for ad, bag in (("mgg", "mga"), ("mgh", "mgb"), ("cdxa", "cdx")):
    KOL[ad], KOL[ad[:3] + "v"] = (bag, 64, AZ), (bag, 64, f"{AZ} {VIO}")
for x in ("ekf", "ed", "es", "ef", "eg", "eh"):
    KOL["az" + x] = ("aze" if x == "ekf" else "az" + x, 64, f"{AZ} {VIO}")
KOL["cdhma"] = ("cdh", 64, f"{AZ} preprocess/kaynak_maske=1026 preprocess/bayrak=1 preprocess/ayri_seyreltme=true preprocess/isaretli_filter_num=1 preprocess/harita_maske=2")
KOL["bmo16s"] = ("ms", *KOL["bmo16"][1:])
KOL["eboz"] = ("e", *KOL["boz_m2"][1:])                                      # mboz'un EKF pozlusu (e bag'indeki eski taramalar, PG yok)
KOL["ehb_m0"] = ("eh", *KOL["boz_m0"][1:])                                    # 10 taramanın ilk kullanımı (harita + güncelleme, PG yok), düzeltilmiş EKF ile (bekf_m0'ın eşi)
KOL["b3p"] = ("bp", 64, f"preprocess/kaynak_maske=15 preprocess/bayrak=1 preprocess/harita_maske=14 {M1} {VIO} vc/ayri_voksel=true preprocess/ayri_seyreltme=true preprocess/isaretli_filter_num=1")   # bp'nin 3 taramalı hali
if __name__ == "__main__":
    s, dz, fz, kl = sys.argv[1:5]
    for f in fz.split(","):
        for d in dz.split(","):
            for k in kl.split(","):
                b, n, ek = KOL[k]
                print(f"kos_fl5.sh {k}_{d}_f{f} {d} {b} {n} {s} {ek} preprocess/seyreltme_faz={f}")

#!/usr/bin/env python3
"""İş listesini bellek payına göre eş zamanlı koşar: seri.py <en çok iş> <iş dosyası> [bellek bütçesi GB]
Satır: <betik> <ad> <dizi> <bag> ...   İş başına ayrılan bellek dizi ve girdiden tahmin edilir (ölçülen tepe değerlerin üstünde).
Başlatma koşulu: ayrılan toplam ≤ bütçe, ana makinede boş bellek ≥ 18 GB (başka işlere pay), disk ≥ 90 GB. Çalışan işe dokunmaz.
İş dosyası her turda yeniden okunur: sona satır eklenebilir; <iş dosyası>.dur varsa yeni iş başlatmaz ve biter."""
import glob
import json
import os
import re
import subprocess
import sys
import time

V = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ES, DOSYA = int(sys.argv[1]), sys.argv[2]
BUTCE = float(sys.argv[3]) if len(sys.argv) > 3 else 20.0
KIMLIK = subprocess.run(["docker", "inspect", "-f", "{{.Id}}", "lvio_claude"], capture_output=True, text=True).stdout.strip()
KAP = f"/sys/fs/cgroup/system.slice/docker-{KIMLIK}.scope/memory.stat"
KARE = {"00": 4541, "01": 1101, "02": 4661, "04": 271, "05": 2761, "06": 1101, "07": 1101, "08": 4071, "09": 1591, "10": 1201}


YOL = {"00": 3724, "02": 5067, "05": 2206, "07": 695, "08": 3223, "09": 1705, "10": 920}   # GT yolu, m: harita belleği yolla büyür
BIRIKIM = ("z", "bekf", "bgt", "boz")


def olculen(p):
    """Ölçülmüş tepe bellek (GB): önce aynı kol + dizi (başka faz), yoksa aynı dizi + aynı bag'deki en büyük değer; yoksa None."""
    m = re.match(r"(.+)_(\d\d)_f\d+$", p[1])
    if not m:
        return None
    ayni, benzer = [], []
    for y in glob.glob(f"{V}/sonuc/fl/*_{m[2]}_f*/zaman.json"):
        d = os.path.dirname(y)
        try:
            o, k = json.load(open(y)), open(f"{d}/kol.txt").read().split()
        except (OSError, ValueError):
            continue
        if not o.get("bitti") or "bellek_gb" not in o:
            continue
        if re.sub(r"_\d\d_f\d+$", "", os.path.basename(d)) == m[1]:
            ayni.append(o["bellek_gb"])
        elif k[3] == p[3] or (k[3].startswith("h") and p[3].startswith("h") and "hka" not in (k[3], p[3])):      # h* girdileri aynı büyüklükte (16 kanal + 10 tarama + ek noktalar)
            benzer.append((1.0 if k[3] != p[3] else 1.15) * o["bellek_gb"])
    if ayni or benzer:
        return max(ayni) if ayni else max(benzer)
    oran = []                                                # aynı kol, başka dizi: metre başına bellek
    for y in glob.glob(f"{V}/sonuc/fl/{m[1]}_[0-9][0-9]_f*/zaman.json"):
        q = re.match(r".+_(\d\d)_f\d+$", os.path.basename(os.path.dirname(y)))
        o = json.load(open(y))
        if q and q[1] in YOL and o.get("bitti") and "bellek_gb" in o:
            oran.append(o["bellek_gb"] / YOL[q[1]])
    return max(oran) * YOL.get(m[2], 3000) if oran else None


def pay(p):
    """Tahmini tepe bellek (GB). Ölçüm varsa onun %15 üstü; yoksa kaba üst sınır."""
    o = olculen(p)
    if o:
        return 1.1 * o + 0.2
    k = KARE.get(p[2], 2000) / 1000.0
    bag = p[3].split("-")[-1]
    kat = 3.0 if "lidar_64" in bag else 1.8 if bag == "lidar_16" else 8.0 if bag == "z" else 3.2 if bag.startswith(BIRIKIM) else 2.5
    return 0.5 + kat * k * (1.4 if p[2] in ("09", "10", "01", "02") else 1.0)


def kap_bellek():
    """Kendi container'ımın gerçek (anon) kullanımı, GB."""
    try:
        return next(int(s.split()[1]) for s in open(KAP) if s.startswith("anon ")) / 1e9
    except OSError:
        return 0.0


def bos_bellek():
    return next(int(s.split()[1]) for s in open("/proc/meminfo") if s.startswith("MemAvailable")) / 1048576


def isler():
    return [s.split() for s in open(DOSYA) if s.strip() and not s.startswith("#")]


calisan, baslayan = [], set()
while True:
    for x in list(calisan):
        if x[0].poll() is not None:
            calisan.remove(x)
    sira = [p for p in isler() if p[1] not in baslayan]
    if not sira and not calisan:
        break
    if os.path.exists(DOSYA + ".dur"):
        if not calisan:
            break
        time.sleep(2)
        continue
    d = os.statvfs(V)
    for p in sira:
        if len(calisan) >= ES or d.f_bavail * d.f_frsize < 90e9:
            break
        g = pay(p)
        if (sum(x[1] for x in calisan) + g > BUTCE and calisan) or kap_bellek() + g > BUTCE + 1:
            break                                       # sıra korunur: büyük iş küçüklerin arkasında beklemesin
        if bos_bellek() - g < 18:
            break
        baslayan.add(p[1])
        calisan.append((subprocess.Popen(["bash", f"{V}/vc/{p[0]}"] + p[1:]), g))
        time.sleep(1.5)
    time.sleep(1.5)
print("BİTTİ", flush=True)

"""Kullanım: python3 -I zip_aralik.py <hedef klasör> <istek dosyası: satır başına "dizi kare">
data_odometry_color.zip içinden seçili PNG'leri HTTP aralık istekleriyle çeker (bütün zip indirilmez)."""
import io, sys, urllib.request, zipfile, os
URL = "https://s3.eu-central-1.amazonaws.com/avg-kitti/data_odometry_color.zip"
class Aralik(io.RawIOBase):
    def __init__(self, url):
        self.url = url; self.pos = 0
        r = urllib.request.urlopen(urllib.request.Request(url, method="HEAD")); self.n = int(r.headers["Content-Length"])
        self.okunan = 0
    def seekable(self): return True
    def readable(self): return True
    def tell(self): return self.pos
    def seek(self, o, w=0):
        self.pos = o if w == 0 else (self.pos + o if w == 1 else self.n + o); return self.pos
    def read(self, k=-1):
        if k < 0: k = self.n - self.pos
        if k == 0 or self.pos >= self.n: return b""
        son = min(self.pos + k, self.n) - 1
        req = urllib.request.Request(self.url, headers={"Range": f"bytes={self.pos}-{son}"})
        b = urllib.request.urlopen(req).read(); self.pos += len(b); self.okunan += len(b); return b
    def readinto(self, b):
        d = self.read(len(b)); b[:len(d)] = d; return len(d)
f = io.BufferedReader(Aralik(URL), buffer_size=1 << 20)
z = zipfile.ZipFile(f)
adlar = z.namelist()
hedef = sys.argv[1]
istek = [l.split() for l in open(sys.argv[2])]   # dizi kare
sayim = {}
for a in adlar:
    p = a.split("/")
    if len(p) >= 5 and p[3] == "image_2" and p[4].endswith(".png"):
        sayim[p[2]] = sayim.get(p[2], 0) + 1
print("image_2 kare sayıları:", dict(sorted(sayim.items())))
import json
os.makedirs(hedef, exist_ok=True)
json.dump(dict(sorted(sayim.items())), open(f"{hedef}/sayim.json", "w"))
for d, k in istek:
    ad = f"dataset/sequences/{d}/image_2/{int(k):06d}.png"
    os.makedirs(f"{hedef}/{d}", exist_ok=True)
    open(f"{hedef}/{d}/{int(k):06d}.png", "wb").write(z.read(ad))
print("indirilen bayt:", f.raw.okunan)

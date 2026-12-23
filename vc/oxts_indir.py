"""KITTI ham sürüşlerinin _extract zip'inden yalnız oxts/ klasörü (100 Hz IMU), HTTP aralık istekleriyle (zip'in tamamı inmez).
  python3 -I oxts_indir.py <hedef kök> <sürüş> [<sürüş> ...]   -> <hedef>/<sürüş>_extract/oxts/{timestamps.txt, data/*.txt}"""
import io
import os
import sys
import time
import urllib.request
import zipfile

KOK = "https://s3.eu-central-1.amazonaws.com/avg-kitti/raw_data/{d}/{d}_extract.zip"
BA = {"User-Agent": "python-urllib"}


class Aralik(io.RawIOBase):
    def __init__(self, url):
        self.url, self.pos, self.okunan = url, 0, 0
        with urllib.request.urlopen(urllib.request.Request(url, method="HEAD", headers=BA), timeout=60) as r:
            self.n = int(r.headers["Content-Length"])

    def seekable(self):
        return True

    def readable(self):
        return True

    def tell(self):
        return self.pos

    def seek(self, o, w=0):
        self.pos = o if w == 0 else (self.pos + o if w == 1 else self.n + o)
        return self.pos

    def readinto(self, b):
        k = min(len(b), self.n - self.pos)
        if k <= 0:
            return 0
        for dene in range(6):
            try:
                q = urllib.request.Request(self.url, headers={**BA, "Range": f"bytes={self.pos}-{self.pos + k - 1}"})
                with urllib.request.urlopen(q, timeout=120) as r:
                    d = r.read()
                break
            except Exception:
                if dene == 5:
                    raise
                time.sleep(2 * (dene + 1))
        b[:len(d)] = d
        self.pos += len(d)
        self.okunan += len(d)
        return len(d)


def main():
    hedef = sys.argv[1]
    for d in sys.argv[2:]:
        cik = f"{hedef}/{d}_extract/oxts"
        if os.path.exists(f"{cik}/TAMAM"):
            print(d, "var")
            continue
        t0 = time.time()
        f = Aralik(KOK.format(d=d))
        z = zipfile.ZipFile(io.BufferedReader(f, buffer_size=4 << 20))
        secim = sorted((i for i in z.infolist() if "/oxts/" in i.filename and i.filename.endswith(".txt")), key=lambda i: i.header_offset)
        os.makedirs(f"{cik}/data", exist_ok=True)
        n = 0
        for i in secim:
            ad = i.filename.split("/oxts/", 1)[1]
            assert ".." not in ad and not ad.startswith("/") and ad.count("/") <= 1, ad
            b = z.read(i)
            with open(f"{cik}/{ad}", "wb") as g:
                g.write(b)
            n += len(b)
        open(f"{cik}/TAMAM", "w").write(f"{len(secim)} dosya\n")
        print(f"{d}: {len(secim)} dosya, {n / 1e6:.1f} MB, indirilen {f.okunan / 1e6:.1f} MB, {time.time() - t0:.0f} s", flush=True)


if __name__ == "__main__":
    main()

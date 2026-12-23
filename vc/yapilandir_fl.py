#!/usr/bin/env python3
"""FAST-LIVO2 yapılandırması: lvio/kitti/kyapilandir.py çıktısı (K3 ile aynı) + yaml üstüne yazmalar.
  yapilandir_fl.py <N_SCAN> <dizi> <çıktı klasörü> <koşu adı> [bölüm/ad=değer ...]   (ör. vc/ayri_voksel=true lio/max_points_num=100)
KITTI 05 / 07 / 09 dışındaki diziler için kalibrasyon veri/bag/<D>/kal.json'dan."""
import os
import subprocess
import sys

import yaml

KOK = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def main():
    n, dz, cik, ad = sys.argv[1:5]
    r = subprocess.run([sys.executable, f"{KOK}/lvio/kitti/kyapilandir.py", "fastlivo2", n, dz, cik, "--ad", ad], capture_output=True, text=True)
    if r.returncode:
        sys.exit(r.stderr)
    yol = f"{cik}/fastlivo2.yaml"
    d = yaml.safe_load(open(yol))
    for x in sys.argv[5:]:
        k, v = x.split("=", 1)
        b, a = k.split("/", 1)
        d.setdefault(b, {})[a] = yaml.safe_load(v)
    open(yol, "w").write(yaml.safe_dump(d, sort_keys=False, default_flow_style=None))


if __name__ == "__main__":
    main()

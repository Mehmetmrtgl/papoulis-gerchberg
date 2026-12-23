#!/usr/bin/env python3
"""Bellekten öldürülen (çıkış 137) FAST-LIVO2 koşularını siler: yeniden koşulsunlar, sonuç tablosuna girmesinler.
Iraksayan, çöken (başka çıkış kodu) ya da kendi kendine biten koşulara dokunmaz. --sil yoksa yalnız listeler."""
import glob, json, os, shutil, sys
V = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for y in sorted(glob.glob(f"{V}/sonuc/fl/*/zaman.json")):
    o = json.load(open(y)); d = os.path.dirname(y)
    if o.get("cikis") == 137:
        print(os.path.basename(d), o, "silindi" if "--sil" in sys.argv else "")
        if "--sil" in sys.argv:
            shutil.rmtree(d)

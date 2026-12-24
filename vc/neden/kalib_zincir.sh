#!/usr/bin/env bash
# Sınanan dizi dışındaki iki diziden kalibrasyon, 4 tur: kalib_zincir.sh <sınanan> <dizi> <dizi>
cd /home/mehmet/papoulis-gerchberg-version-claude; export OPENBLAS_NUM_THREADS=1; s=$1; a=$2; b=$3; P=/home/mehmet/micromamba/envs/adaptive/bin/python; on=""
for t in 1 2 3 4; do nice -n 15 $P -B vc/neden/kalib.py 1 240 veri/neden/kaldis${s}_$t.npz $a $b $on | head -1; on="--on veri/neden/kaldis${s}_$t.npz"; done > veri/neden/kaldis$s.txt 2>&1; echo BİTTİ >> veri/neden/kaldis$s.txt

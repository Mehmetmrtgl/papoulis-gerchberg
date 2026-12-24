#!/usr/bin/env bash
# LiDAR açısı düzeltilmiş ham taramalardan algoritmanın girdileri (t: PG yok, p: PG, g: aynı hücrelerde gerçek uzaklık): duz_uret.sh <dizi> <parça> <süreç>
cd /home/mehmet/papoulis-gerchberg-version-claude; export OPENBLAS_NUM_THREADS=1
seq 0 $(($2 - 1)) | xargs -P $3 -I{} nice -n 15 /home/mehmet/micromamba/envs/adaptive/bin/python -B vc/hoca_girdi.py $1 {} $2 --faz 1 --kol tpg --duzelt > veri/neden/duz_$1.txt 2>&1; echo BİTTİ >> veri/neden/duz_$1.txt

#!/usr/bin/env bash
# Final yöntemin saklı halka derinlik testi (faz1.py): 10 tarama, tekerlek + Microstrain IMU EKF pozları, ideal_lidar gibi
# deskew ve LiDAR ofseti (--deskew), görünürlük denetimi tau 0.2, maskeli PG (M_a25_i5 = pg_son: maskeli, a = 0.25, 5 yineleme).
# Aynı girdiden: seyrek LiDAR 10 tarama (girdi LiDAR pikseli), ZED. Bütün kayıt, saniyede bir kare, 4 GPU süreci (ana makinede).
# Kullanım: final_h8.sh <01|04>
set -u
KOK=/home/mehmet/papoulis-gerchberg-version-claude
D=$1
case $D in 01) BAG=/citrus/01_13B_Jackal; SURE=1287;; 04) BAG=/citrus/04_13D_Jackal; SURE=770;; *) echo "dizi?"; exit 1;; esac
O=results/cf_final_derinlik/$D
mkdir -p "$KOK/$O"
echo "$(date '+%F %T') başladı: $O"
for k in 0 1 2 3; do
  b=$(python3 -c "print($k * $SURE / 4)"); s=$(python3 -c "print(($k + 1) * $SURE / 4)")
  docker exec -e HARNESS_GPU=1 -e OMP_NUM_THREADS=1 -e PG_BAG=$BAG pg_claude bash -lc \
    "cd /app/scripts/pg_harness && nice -n 10 python3 faz1.py /app/$O/p$k.npz --varyant M_a25_i5 --girdi H10@ti \
     --poz ti=/app/results/microstrain/ekf/$D.tum --deskew ti --gorunurluk 0.2 --bas $b --son $s" > "$KOK/$O/p$k.log" 2>&1 &
done
wait
echo "$(date '+%F %T') bitti: $O"
for k in 0 1 2 3; do grep -h "^bitti\|Traceback\|Error" "$KOK/$O/p$k.log" | tail -2; done

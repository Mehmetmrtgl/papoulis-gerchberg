#!/usr/bin/env bash
# LU aktarımı H8 derinlik testi (faz1.py, PG harness): LU = 10, maskeli PG (pg_son ayarı M_a25_i5), üç aktarım:
#   H10s     tekerlek odometrisi (şimdiki pg_teker; nokta sınırı yok)
#   H10@ti   tekerlek + Microstrain IMU EKF'si (teker_imu_kos.sh çıktısı)
#   H10@ref  başvuru poz yumuşatıcısı (scripts/ref_poz/yumusat.py ref_C; GPS + Microstrain + tekerlek, çevrimdışı)
# --kare_ek: kare başına LiDAR pikseli ve gökyüzü pikseline düşen LiDAR payı. Bütün kayıt, her saniyede bir kare,
# 4 GPU sürecine bölünmüş (ana makinede çalıştırılır).
# Kullanım: teker_imu_h8.sh <01|04> [çıktı adı] [girdiler] [faz1'e ek seçenekler]
#   ör. teker_imu_h8.sh 04 h8g_04 H5s,H5@ti,H5@ref,H10s,H10@ti,H10@ref --gorunurluk 0.2   (ızgara, görünürlük denetimli)
set -u
KOK=/home/mehmet/papoulis-gerchberg-version-claude
D=$1
case $D in 01) BAG=/citrus/01_13B_Jackal; SURE=1287;; 04) BAG=/citrus/04_13D_Jackal; SURE=770;; *) echo "dizi?"; exit 1;; esac
O=results/microstrain/${2:-h8_$D}
GI=${3:-H10s,H10@ti,H10@ref}
EK="${*:4}"
mkdir -p "$KOK/$O"
echo "$(date '+%F %T') başladı: $O"
for k in 0 1 2 3; do
  b=$(python3 -c "print($k * $SURE / 4)"); s=$(python3 -c "print(($k + 1) * $SURE / 4)")
  docker exec -e HARNESS_GPU=1 -e OMP_NUM_THREADS=1 -e PG_BAG=$BAG pg_claude bash -lc \
    "cd /app/scripts/pg_harness && nice -n 10 python3 faz1.py /app/$O/p$k.npz --varyant M_a25_i5 \
     --girdi $GI $EK --poz ti=/app/results/microstrain/ekf/$D.tum --poz ref=/app/results/ref_poz/$D/ref_C.tum \
     --kare_ek --bas $b --son $s" > "$KOK/$O/p$k.log" 2>&1 &
done
wait
echo "$(date '+%F %T') bitti: $O"
for k in 0 1 2 3; do grep -h "^bitti\|Traceback\|Error" "$KOK/$O/p$k.log" | tail -2; done

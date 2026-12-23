#!/usr/bin/env bash
# LU aktarım denemesi: faz1.py (PG harness) geçişi, 4 GPU sürecine bölünmüş (ana makinede çalıştırılır).
# Kullanım: aktarim_kos.sh <çıktı klasörü (results altında)> <girdiler> <baş s> <son s> [faz1.py ek argümanları...]
set -u
KOK=/home/mehmet/papoulis-gerchberg-version-claude
CIKTI=$1; GIRDI=$2; BAS=$3; SON=$4; shift 4
EK="$*"
mkdir -p "$KOK/results/$CIKTI"
ADIM=$(python3 -c "print(($SON - $BAS) / 4)")
echo "$(date '+%F %T') başladı: $CIKTI ($GIRDI)"
for k in 0 1 2 3; do
  b=$(python3 -c "print($BAS + $k * $ADIM)"); s=$(python3 -c "print($BAS + ($k + 1) * $ADIM)")
  sudo docker exec -e HARNESS_GPU=1 -e OMP_NUM_THREADS=1 pg_claude bash -lc \
    "cd /app/scripts/pg_harness && nice -n 10 python3 faz1.py /app/results/$CIKTI/p$k.npz --varyant M_a25_i5 --girdi $GIRDI --bas $b --son $s $EK" \
    > "$KOK/results/$CIKTI/p$k.log" 2>&1 &
done
wait
echo "$(date '+%F %T') bitti: $CIKTI"
for k in 0 1 2 3; do grep -h "^bitti\|Traceback\|Error" "$KOK/results/$CIKTI/p$k.log" | tail -2; done

#!/usr/bin/env bash
# KITTI zengin deneyi, Aşama 1 kontrolleri (ana makinede). Kullanım: zasama_k.sh <günlük adı> <koşu sayısı> [başlangıç sırası]
# Kollar: LVI-SAM z16x10oz; FAST-LIVO2 z16x10vox, z16x10ozvox, pg64m20. Sıra: koşu > dizi > (algoritma, kol).
# Koşu adı kz_<lv|fl>_<kol>_<dizi>_<k>; var olan koşu atlanır. Her koşudan sonra zeval.py.
# Bellek: bellek_bekci.sh seri boyunca çalışır (5 s'de bir; düğümlerin RSS toplamı > 50 GiB ise düğüm durdurulur).
# Duraklatma: results/lvio/kitti_zengin/DURDUR varken yeni koşu başlamaz, seri çıkar.
set -u
KOK=/home/mehmet/papoulis-gerchberg-version-claude
Z=$KOK/results/lvio/kitti_zengin
N=$2; BAS=${3:-1}
"$KOK/lvio/kitti/bellek_bekci.sh" "$Z/bellek_$1.log" &
BK=$!
trap 'kill $BK 2>/dev/null; rm -f "$Z/su_an.txt"' EXIT
for k in $(seq $BAS $N); do
  for D in 05 07 09; do
    for AK in "lvisam z16x10oz" "fastlivo2 z16x10vox" "fastlivo2 z16x10ozvox" "fastlivo2 pg64m20"; do
      set -- $AK; ALG=$1; KOL=$2
      s=lv; [ $ALG = fastlivo2 ] && s=fl
      [ -e "$Z/DURDUR" ] && { echo "$(date '+%F %T') DURDUR var, seri durdu"; exit 0; }
      AD=kz_${s}_${KOL}_${D}_$k
      echo "$AD" > "$Z/su_an.txt"
      "$KOK/lvio/kitti/zkos.sh" $ALG $KOL $D $AD || { echo "$(date '+%F %T') $AD başlatılamadı, seri durdu"; exit 1; }
      echo "" > "$Z/su_an.txt"
      python3 "$KOK/lvio/kitti/zeval.py" $AD 2>&1 | tail -1
      sleep 5
    done
  done
done
echo "$(date '+%F %T') seri bitti"

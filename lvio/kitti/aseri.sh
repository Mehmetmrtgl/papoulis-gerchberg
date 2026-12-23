#!/usr/bin/env bash
# KITTI arama serisi. Kullanım: aseri.sh <günlük adı> <liste dosyası>. Liste satırları:
#   <ad> <alg> <dizi> <bag> <N> [ek]  -> akos.sh (koşu)
#   BAG <dizi> <kol> [zbag argümanları] -> abag.sh (bag yoksa üretir)
#   SIL <dizi> <kol>                   -> o kolun arama bag'ini siler (kayit/sayim kalır; bag yeniden üretilebilir)
# Bellek: bellek_bekci.sh (50 GiB). DURDUR dosyası varken yeni koşu başlamaz. Disk kullanımı (df Use%) > 90 ise ya da 3 koşu
# üst üste başlatılamazsa seri durur (DUR_NEDEN). Her koşudan sonra aeval.py.
set -u
KOK=/home/mehmet/papoulis-gerchberg-version-claude
Z=$KOK/results/lvio/kitti_arama
Z=$Z "$KOK/lvio/kitti/bellek_bekci.sh" "$Z/bellek_$1.log" &
BK=$!
trap 'kill $BK 2>/dev/null; rm -f "$Z/su_an.txt"' EXIT
ARD=0
while read -r AD REST; do
  [ -z "$AD" ] && continue
  case $AD in \#*) continue;; esac
  [ -e "$Z/DURDUR" ] && { echo "$(date '+%F %T') DURDUR var, seri durdu"; exit 0; }
  DK=$(df --output=pcent / | tail -1 | tr -dc 0-9)
  [ "$DK" -gt 90 ] && { echo "$(date '+%F %T') disk %$DK" | tee "$Z/DUR_NEDEN"; exit 2; }
  if [ "$AD" = BAG ]; then
    set -- $REST; [ -e "$Z/bag/$1/$2.bag" ] || "$KOK/lvio/kitti/abag.sh" "$@"; continue
  fi
  if [ "$AD" = SIL ]; then
    set -- $REST; rm -f "$Z/bag/$1/$2.bag"; echo "$(date '+%F %T') silindi: bag/$1/$2.bag"; continue
  fi
  echo "$AD" > "$Z/su_an.txt"
  if "$KOK/lvio/kitti/akos.sh" $AD $REST < /dev/null; then ARD=0; else
    ARD=$((ARD + 1)); echo "$(date '+%F %T') $AD başlatılamadı ($ARD)"
    [ $ARD -ge 3 ] && { echo "$(date '+%F %T') 3 koşu üst üste başlatılamadı" | tee "$Z/DUR_NEDEN"; exit 3; }
    continue
  fi
  echo "" > "$Z/su_an.txt"
  python3 "$KOK/lvio/kitti/aeval.py" $AD 2>&1 | tail -1
  sleep 5
done < "$2"
echo "$(date '+%F %T') seri bitti"

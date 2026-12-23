#!/usr/bin/env bash
# FAST-LIVO2 teşhis serisi. Kullanım: tseri.sh <günlük adı> <liste dosyası>; liste satırı: tkos.sh argümanları.
# Bellek: bellek_bekci.sh (50 GiB sınırı). DURDUR dosyası varken yeni koşu başlamaz. Her koşudan sonra zeval.py.
set -u
KOK=/home/mehmet/papoulis-gerchberg-version-claude
Z=$KOK/results/lvio/kitti_zengin
"$KOK/lvio/kitti/bellek_bekci.sh" "$Z/bellek_$1.log" &
BK=$!
trap 'kill $BK 2>/dev/null; rm -f "$Z/su_an.txt"' EXIT
while read -r AD REST; do
  [ -z "$AD" ] && continue
  [ -e "$Z/DURDUR" ] && { echo "$(date '+%F %T') DURDUR var, seri durdu"; exit 0; }
  echo "$AD" > "$Z/su_an.txt"
  "$KOK/lvio/kitti/tkos.sh" $AD $REST < /dev/null || { echo "$(date '+%F %T') $AD başlatılamadı, seri durdu"; exit 1; }
  echo "" > "$Z/su_an.txt"
  python3 "$KOK/lvio/kitti/zeval.py" $AD 2>&1 | tail -1
  sleep 5
done < "$2"
echo "$(date '+%F %T') seri bitti"

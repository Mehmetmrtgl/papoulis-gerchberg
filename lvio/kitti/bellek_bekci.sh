#!/usr/bin/env bash
# Bellek kaydı ve sınırı (zasama_k.sh başlatır). 5 s'de bir: o anki koşu (su_an.txt), lvio_claude'teki fastlivo_mapping /
# lvi_sam_* düğümlerinin RSS toplamı (MiB), sistemin kullanılabilir belleği (MiB). Toplam > SINIR_MB (50 GiB) ise:
# koşu klasörüne bellek_asimi.json yazılır, düğümler SIGKILL ile durdurulur (required="true": roslaunch çıkar, ic_kos.sh
# düğümü ölü bulur). Kullanım: bellek_bekci.sh <günlük>
set -u
Z=${Z:-/home/mehmet/papoulis-gerchberg-version-claude/results/lvio/kitti_zengin}
L=$1; SINIR_MB=${SINIR_MB:-51200}
while true; do
  K=$(cat "$Z/su_an.txt" 2>/dev/null)
  R=$(ps -eo rss,comm | awk '/fastlivo_mappin|lvi_sam/ {s+=$1} END {print int(s/1024)}')
  echo "$(date '+%F %T') ${K:--} rss_mb=$R bos_mb=$(free -m | awk '/Mem/ {print $7}')" >> "$L"
  if [ -n "$K" ] && [ "$R" -gt "$SINIR_MB" ] && [ ! -e "$Z/runs/$K/bellek_asimi.json" ]; then
    echo "{\"rss_mb\": $R, \"sinir_mb\": $SINIR_MB, \"zaman\": \"$(date '+%F %T')\"}" > "$Z/runs/$K/bellek_asimi.json"
    docker exec lvio_claude pkill -9 fastlivo_mappin
    docker exec lvio_claude pkill -9 '^lvi_sam_'
    echo "$(date '+%F %T') $K bellek sınırı aşıldı ($R MiB), düğümler durduruldu" >> "$L"
  fi
  sleep 5
done

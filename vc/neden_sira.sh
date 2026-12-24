#!/usr/bin/env bash
# Neden deneyleri: iş dosyasındaki satırları en çok <n> koşu yan yana yürütür; işlemci 78 °C üstündeyse ya da boş bellek 20 GB altındaysa bekler: neden_sira.sh <iş dosyası> <n>
# Satır: <IMU kaydı> <ad> <dizi> <bag> <N_SCAN> <ikili> [bölüm/ad=değer ...]   Dosya her turda yeniden okunur; sona satır eklenebilir. <iş dosyası>.dur varsa yeni iş başlatmaz.
cd "$(dirname "$0")/.."; L=$1; N=$2; k=0
while :; do
  [ -e $L.dur ] && break
  s=$(sed -n "$((k + 1))p" $L); [ -n "$s" ] || { [ "$(jobs -rp | wc -l)" = 0 ] && break; sleep 2; continue; }
  while [ "$(jobs -rp | wc -l)" -ge $N ] || [ "$(sensors 2>/dev/null | awk '/Package/{gsub(/[^0-9.]/,"",$4); print int($4)}')" -gt 78 ] || [ "$(awk '/MemAvailable/{print int($2/1048576)}' /proc/meminfo)" -lt 20 ]; do sleep 3; done
  set -- $s; k=$((k + 1)); i=$1; shift; (IMU=$i vc/kos_fl6.sh "$@" 2>&1 | tail -1 >> $L.log; echo "$(date +%T) $(sensors | awk '/Package/{print $4}') $1" >> $L.sicaklik) & sleep 4
done; wait; echo "SIRA BİTTİ $(date +%T)" >> $L.log

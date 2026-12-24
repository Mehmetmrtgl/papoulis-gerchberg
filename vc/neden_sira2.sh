#!/usr/bin/env bash
# neden_sira.sh'nin serin çalışan hali: bütün kuyrukların toplam koşusu en çok <n> olur; son 10 s'nin ortalama sıcaklığı 72 °C üstündeyken yeni koşu başlamaz: neden_sira2.sh <iş dosyası> <n>
cd "$(dirname "$0")/.."; L=$1; N=$2; k=0
isi() { for _ in 1 2 3 4 5; do sensors 2>/dev/null | awk '/Package/{gsub(/[^0-9.]/,"",$4); print int($4)}'; sleep 2; done | awk '{s+=$1} END{print int(s/NR)}'; }
while :; do
  [ -e $L.dur ] && break
  s=$(sed -n "$((k + 1))p" $L); [ -n "$s" ] || { [ "$(jobs -rp | wc -l)" = 0 ] && break; sleep 2; continue; }
  while [ "$(pgrep -fc 'ikili/fl_[0-9]*/fastlivo_cevrimdisi')" -ge $N ] || [ "$(isi)" -gt 72 ] || [ "$(awk '/MemAvailable/{print int($2/1048576)}' /proc/meminfo)" -lt 20 ]; do sleep 3; done
  set -- $s; k=$((k + 1)); i=$1; shift; (IMU=$i vc/kos_fl6.sh "$@" 2>&1 | tail -1 >> $L.log; echo "$(date +%T) $(sensors | awk '/Package/{print $4}') $1" >> $L.sicaklik) & sleep 6
done; wait; echo "SIRA BİTTİ $(date +%T)" >> $L.log

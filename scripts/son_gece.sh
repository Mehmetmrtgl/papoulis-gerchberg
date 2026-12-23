#!/usr/bin/env bash
# Makalenin final odometri serisi: 04 ve 01 sıra sıra, her biri N koşu (son04_1, son01_1, son04_2, ...), scripts/son_kos.sh
# ile. Kullanım: nohup scripts/son_gece.sh [N=10] > results/son_gece.log 2>&1 &
# Seri bitince results/son_gece_sonrasi.sh varsa onu çalıştırır (KITTI hazırlığı ve odometrisi; gitignored).
set -u
cd /home/mehmet/papoulis-gerchberg-version-claude
N=${1:-10}
echo "$(date '+%F %T') gece serisi başladı: $N x (04, 01)"
for i in $(seq 1 "$N"); do
  ./scripts/son_kos.sh 04 son04_$i
  ./scripts/son_kos.sh 01 son01_$i
done
echo "$(date '+%F %T') gece serisi bitti"
if [ -x results/son_gece_sonrasi.sh ]; then
  echo "$(date '+%F %T') sonraki iş başlıyor: results/son_gece_sonrasi.sh"
  ./results/son_gece_sonrasi.sh
fi

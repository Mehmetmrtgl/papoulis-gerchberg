#!/usr/bin/env bash
# Tek canlı FAST-LIVO2 koşusu (ana makinede, rosbag play 1x): kos_flc.sh <ad> <dizi> <bag adı> <N_SCAN> <ikili sürüm> [bölüm/ad=değer ...]
# Çıktı sonuc/flc/<ad>/. LVI-SAM ve RTAB-Map ile aynı kilit: aynı anda tek canlı koşu. bag adı kos_fl5.sh'teki gibi.
set -u
KOK=$(cd "$(dirname "$0")/.." && pwd)
AD=$1; D=$2; BAG=$3; N=$4; S=$5; shift 5
RD=$KOK/sonuc/flc/$AD
[ -e $RD/olcu.json ] && { echo "$AD var, atlandı"; exit 0; }
exec 9> $KOK/veri/lv.kilit; flock 9
BL=$(cd $KOK/veri/bag/$D && for b in ${BAG//-/ }; do ls $b.bag ${b}[0-9].bag ${b}[0-9][0-9].bag 2>/dev/null; done | sed "s#^#/lvio/veri/bag/$D/#" | tr '\n' ' ')
[ -n "$BL" ] || { echo "$AD: bag yok ($D/$BAG)"; exit 1; }
rm -rf $RD; mkdir -p $RD/cfg
python3 $KOK/vc/yapilandir_fl.py $N $D $RD/cfg flc_$AD vc/gunluk=false vc/istatistik=true vc/deterministik=true "$@" || exit 1
echo "fastlivo2 K$N $D $BAG canlı fl_$S $*" > $RD/kol.txt
B=/lvio/veri/bag/$D
docker exec -u 1002:1002 -e HOME=/tmp lvio_claude bash /lvio/vc/ic_flc.sh flc_$AD /lvio/sonuc/flc/$AD $((12000 + RANDOM % 6000)) $S $BL $B/imu.bag $B/kamera.bag
python3 $KOK/vc/deger.py flc/$AD

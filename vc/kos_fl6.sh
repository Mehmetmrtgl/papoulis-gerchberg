#!/usr/bin/env bash
# kos_fl5.sh ile aynı; IMU kaydı seçilebilir (IMU=imu_g60: dönüş hızı 60 ms geri alınmış). Kullanım: IMU=<ad> kos_fl6.sh <ad> <dizi> <bag> <N_SCAN> <ikili> [bölüm/ad=değer ...]
# bag adı: veri/bag/<dizi>/<ad>.bag ya da parçaları <ad>0.bag, <ad>1.bag ...; "-" ile birden çok kök verilebilir (a-b).
set -u
KOK=$(cd "$(dirname "$0")/.." && pwd)
AD=$1; D=$2; BAG=$3; N=$4; S=$5; shift 5
RD=$KOK/sonuc/fl/$AD
[ -e $RD/olcu.json ] && { echo "$AD var, atlandı"; exit 0; }
BL=$(cd $KOK/veri/bag/$D && for b in ${BAG//-/ }; do ls $b.bag ${b}[0-9].bag ${b}[0-9][0-9].bag 2>/dev/null; done | sed "s#^#/lvio/veri/bag/$D/#" | tr '\n' ' ')
[ -n "$BL" ] || { echo "$AD: bag yok ($D/$BAG)"; exit 1; }
rm -rf $RD; mkdir -p $RD/cfg
python3 $KOK/vc/yapilandir_fl.py $N $D $RD/cfg $AD vc/gunluk=false vc/istatistik=true vc/deterministik=true "$@" || exit 1
echo "fastlivo2 K$N $D $BAG fl_$S $*" > $RD/kol.txt; echo "${IMU:-imu}" > $RD/imu.txt
B=/lvio/veri/bag/$D
docker exec -u 1002:1002 -e HOME=/tmp lvio_claude bash /lvio/vc/ic_fl5.sh $AD /lvio/sonuc/fl/$AD $((20000 + RANDOM % 20000)) $S $BL $B/${IMU:-imu}.bag $B/kamera.bag
python3 $KOK/vc/deger.py fl/$AD

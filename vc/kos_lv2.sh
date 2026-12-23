#!/usr/bin/env bash
# Tek canlı LVI-SAM koşusu (ana makinede): kos_lv2.sh <ad> <dizi> <bag adı> <N_SCAN> <süre s, 0 = hepsi> <ikili sürüm> [lvio parametresi ad=değer ...]
# Aynı anda tek LVI-SAM koşusu (kilit dosyası). bag adı: veri/bag/<dizi>/<ad>.bag ya da parçaları <ad>0.bag, <ad>1.bag ...
set -u
KOK=$(cd "$(dirname "$0")/.." && pwd)
AD=$1; D=$2; BAG=$3; N=$4; SURE=$5; S=$6; shift 6
RD=$KOK/sonuc/lv/$AD
[ -e $RD/olcu.json ] && { echo "$AD var, atlandı"; exit 0; }
exec 9> $KOK/veri/lv.kilit; flock 9
BL=$(cd $KOK/veri/bag/$D && ls $BAG.bag ${BAG}[0-9].bag 2>/dev/null | sed "s#^#/lvio/veri/bag/$D/#" | tr '\n' ' ')
[ -n "$BL" ] || { echo "$AD: bag yok ($D/$BAG)"; exit 1; }
rm -rf $RD; mkdir -p $RD/cfg
P=(); for x in "$@"; do P+=(--lvio_param "$x"); done
python3 $KOK/lvio/kitti/kyapilandir.py lvisam $N $D $RD/cfg --ad $AD ${P[@]+"${P[@]}"} || exit 1
echo "lvisam K$N $D $BAG sure=$SURE lv_$S $*" > $RD/kol.txt
B=/lvio/veri/bag/$D
docker exec -u 1002:1002 -e HOME=/tmp lvio_claude bash /lvio/vc/ic_lv2.sh $AD /lvio/sonuc/lv/$AD $((12000 + RANDOM % 6000)) $SURE $S $BL $B/imu.bag $B/kamera.bag > $RD/kos.log 2>&1
python3 $KOK/vc/deger.py lv/$AD

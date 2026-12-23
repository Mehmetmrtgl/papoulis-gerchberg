#!/usr/bin/env bash
# Konteyner içi, tek canlı FAST-LIVO2 koşusu (rosbag play 1x): ic_flc.sh <ad> <koşu klasörü> <port> <ikili sürüm> <bag> [<bag> ...]
# lvio/kos/ic_kos.sh ile aynı akış ve bekleme kuralı (çıktı 10 s büyümeyince biter); port, sürüm ve bag listesi argüman.
set -u
AD=$1; RD=$2; PORT=$3; S=$4; shift 4
source /opt/ros/noetic/setup.bash; source /lvio/lvio_ws/devel/setup.bash
export ROS_MASTER_URI=http://localhost:$PORT ROS_LOG_DIR=/tmp/flc_$AD ROS_HOME=/tmp/flc_$AD OMP_NUM_THREADS=4 OMP_WAIT_POLICY=PASSIVE GOMP_SPINCOUNT=0 MALLOC_MMAP_THRESHOLD_=1000000 MALLOC_TRIM_THRESHOLD_=50000000 MALLOC_ARENA_MAX=2
export LD_LIBRARY_PATH=/lvio/lvio_ws/ikili/fl_$S:$LD_LIBRARY_PATH
mkdir -p /tmp/flc_$AD
R=/lvio/lvio_ws/src/FAST-LIVO2/Log/result
rm -f $R/$AD.txt $R/${AD}_lio.txt $R/${AD}_harita.txt
rosmaster --core -p $PORT > /tmp/flc_$AD/master.log 2>&1 & M=$!
for k in $(seq 50); do rosparam list > /dev/null 2>&1 && break; sleep 0.2; done
rosparam load $RD/cfg/fastlivo2.yaml; rosparam load $RD/cfg/camera.yaml laserMapping
/lvio/lvio_ws/ikili/fl_$S/fastlivo_mapping __name:=laserMapping > /tmp/flc_$AD/cikti.log 2>&1 & P=$!
sleep 4
T0=$(date +%s.%N)
rosbag play -q -d 1 "$@" --topics /imu_raw /camera/image_raw /points_raw > $RD/play.log 2>&1; PLAY=$?
T1=$(date +%s.%N)
onceki=-1; sabit=0
for i in $(seq 900); do
  s=$(stat -c %s $R/$AD.txt 2>/dev/null || echo 0); if [ "$s" = "$onceki" ]; then sabit=$((sabit + 1)); else sabit=0; fi
  onceki=$s; [ $sabit -ge 10 ] && break
  kill -0 $P 2>/dev/null || break; sleep 1
done
T2=$(date +%s.%N); CANLI=1; kill -0 $P 2>/dev/null || CANLI=0
H=$(awk '/VmHWM/{print $2}' /proc/$P/status 2>/dev/null || echo 0)
kill -INT $P 2>/dev/null; for i in $(seq 40); do kill -0 $P 2>/dev/null || break; sleep 0.5; done; kill -9 $P 2>/dev/null
kill $M 2>/dev/null
mv $R/$AD.txt $RD/fastlivo2_poz.txt 2>/dev/null; mv $R/${AD}_lio.txt $RD/lio.txt 2>/dev/null; mv $R/${AD}_harita.txt $RD/harita.txt 2>/dev/null
tail -c 3000 /tmp/flc_$AD/cikti.log > $RD/son.log
awk "BEGIN{printf \"{\\\"oynatma_s\\\": %.1f, \\\"bitis_bekleme_s\\\": %.1f, \\\"play_cikis\\\": $PLAY, \\\"dugumler_oynatma_sonunda_canli\\\": $CANLI, \\\"sure_s\\\": %.1f, \\\"bitti\\\": true, \\\"bellek_gb\\\": %.2f, \\\"ikili\\\": \\\"fl_$S\\\", \\\"canli\\\": 1}\n\", $T1-$T0, $T2-$T1, $T2-$T0, ${H:-0}/1048576}" > $RD/zaman.json
rm -rf /tmp/flc_$AD

#!/usr/bin/env bash
# Konteyner içi, tek çevrimdışı FAST-LIVO2 koşusu: ic_fl2.sh <ad> <koşu klasörü> <port> <ikili sürüm> <bag> [<bag> ...]
set -u
echo 1000 > /proc/self/oom_score_adj 2>/dev/null; renice -n 10 $$ > /dev/null 2>&1
AD=$1; RD=$2; PORT=$3; S=$4; shift 4
source /opt/ros/noetic/setup.bash; source /lvio/lvio_ws/devel/setup.bash
export ROS_MASTER_URI=http://localhost:$PORT ROS_LOG_DIR=/tmp/vc_$AD ROS_HOME=/tmp/vc_$AD OMP_NUM_THREADS=4 OMP_WAIT_POLICY=PASSIVE GOMP_SPINCOUNT=0 MALLOC_MMAP_THRESHOLD_=1000000 MALLOC_TRIM_THRESHOLD_=50000000 MALLOC_ARENA_MAX=2
export LD_LIBRARY_PATH=/lvio/lvio_ws/ikili/fl_$S:$LD_LIBRARY_PATH
mkdir -p /tmp/vc_$AD
R=/lvio/lvio_ws/src/FAST-LIVO2/Log/result
rm -f $R/$AD.txt $R/${AD}_lio.txt $R/${AD}_harita.txt
rosmaster --core -p $PORT > /tmp/vc_$AD/master.log 2>&1 & M=$!
for k in $(seq 50); do rosparam list > /dev/null 2>&1 && break; sleep 0.2; done
rosparam load $RD/cfg/fastlivo2.yaml; rosparam load $RD/cfg/camera.yaml laserMapping
T0=$(date +%s.%N)
/lvio/lvio_ws/ikili/fl_$S/fastlivo_cevrimdisi "$@" __name:=laserMapping > /tmp/vc_$AD/cikti.log 2>&1 & P=$!
H=0; while kill -0 $P 2>/dev/null; do h=$(awk '/VmHWM/{print $2}' /proc/$P/status 2>/dev/null); [ -n "$h" ] && H=$h; sleep 1; done
wait $P; C=$?
T1=$(date +%s.%N); kill $M 2>/dev/null
mv $R/$AD.txt $RD/fastlivo2_poz.txt 2>/dev/null; mv $R/${AD}_lio.txt $RD/lio.txt 2>/dev/null; mv $R/${AD}_harita.txt $RD/harita.txt 2>/dev/null
B=false; grep -q BITTI /tmp/vc_$AD/cikti.log && B=true
[ $B = true ] || tail -c 3000 /tmp/vc_$AD/cikti.log > $RD/hata_son.log
awk "BEGIN{printf \"{\\\"sure_s\\\": %.1f, \\\"bitti\\\": $B, \\\"cikis\\\": $C, \\\"bellek_gb\\\": %.2f, \\\"ikili\\\": \\\"fl_$S\\\", \\\"kos\\\": 4}\n\", $T1 - $T0, $H/1048576}" > $RD/zaman.json
rm -rf /tmp/vc_$AD

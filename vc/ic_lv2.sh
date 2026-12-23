#!/usr/bin/env bash
# Konteyner içi, tek canlı LVI-SAM koşusu (rosbag play 1x): ic_lv2.sh <ad> <koşu klasörü> <port> <süre s, 0 = hepsi> <ikili sürüm> <bag> [<bag> ...]
# lvio/kos/ic_kos.sh ile aynı akış ve bekleme kuralları; port ve bag listesi argüman.
set -u
AD=$1; RD=$2; PORT=$3; SURE=$4; S=$5; shift 5
source /opt/ros/noetic/setup.bash; source /lvio/lvio_ws/devel/setup.bash
export CMAKE_PREFIX_PATH=/lvio/lvio_ws/ikili/lv_$S:$CMAKE_PREFIX_PATH
export ROS_MASTER_URI=http://localhost:$PORT ROS_LOG_DIR=/tmp/lv_$AD/log ROS_HOME=/tmp/lv_$AD/rhome
mkdir -p "$ROS_LOG_DIR" "$ROS_HOME"
roscore -p $PORT > /tmp/lv_$AD/roscore.log 2>&1 & RC=$!
for i in $(seq 50); do rosparam list > /dev/null 2>&1 && break; sleep 0.2; done
roslaunch /lvio/lvio/config/lvi_sam.launch lidar_yaml:=$RD/cfg/params_lidar.yaml camera_yaml:=$RD/cfg/params_camera.yaml > "$RD/launch.log" 2>&1 & RL=$!
sleep 4
rosbag record -q -O "/tmp/lv_$AD/cikti.bag" /lvi_sam/lidar/mapping/odometry > /tmp/lv_$AD/record.log 2>&1 & RR=$!
sleep 1
EK=""; [ "$SURE" != 0 ] && EK="-u $SURE"
T0=$(date +%s.%N)
rosbag play -q -d 1 $EK "$@" --topics /imu_raw /camera/image_raw /points_raw > "$RD/play.log" 2>&1; PLAY=$?
T1=$(date +%s.%N)
izle() { stat -c %s "/tmp/lv_$AD/cikti.bag.active" 2>/dev/null || echo 0; }
onceki=-1; sabit=0
for i in $(seq 900); do
  s=$(izle); if [ "$s" = "$onceki" ]; then sabit=$((sabit + 1)); else sabit=0; fi
  onceki=$s; [ $sabit -ge 10 ] && break
  kill -0 $RL 2>/dev/null || break; sleep 1
done
T2=$(date +%s.%N); CANLI=1; kill -0 $RL 2>/dev/null || CANLI=0
ps -eo pid,comm,times --no-headers | awk 'index($2, "lvi_sam_") == 1 {print $2, $3}' > "$RD/cpu.txt"
kill -INT $RR; wait $RR 2>/dev/null
kill -INT $RL; for i in $(seq 30); do kill -0 $RL 2>/dev/null || break; sleep 0.5; done; kill -9 $RL 2>/dev/null
kill -INT $RC; wait $RC 2>/dev/null
mv /tmp/lv_$AD/cikti.bag $RD/ 2>/dev/null
for f in /tmp/lv_$AD/log/lvi_sam_*stdout.log /tmp/lv_$AD/log/latest/lvi_sam_*stdout.log /tmp/lv_$AD/log/*/lvi_sam_*stdout.log; do [ -f "$f" ] && grep -a "vc:" "$f"; done | sort -u > $RD/vc.log 2>/dev/null
awk "BEGIN{printf \"{\\\"oynatma_s\\\": %.1f, \\\"bitis_bekleme_s\\\": %.1f, \\\"play_cikis\\\": $PLAY, \\\"dugumler_oynatma_sonunda_canli\\\": $CANLI, \\\"sure_s\\\": %.1f}\n\", $T1-$T0, $T2-$T1, $T2-$T0}" > $RD/zaman.json
python3 /lvio/lvio/kos/tum_yaz.py $RD && rm -f $RD/cikti.bag
rm -rf /tmp/lv_$AD

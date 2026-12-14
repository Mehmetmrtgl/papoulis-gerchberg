#!/usr/bin/env bash
# LU max_points_per_scan sınaması (odometri yok, ayrı ROS alanı): bag'in BAS. saniyesinden 13 s oynatılır, yalnız LU çalışır.
# Kullanım (container içinde): lu_secenek_sina.sh <max_points_per_scan> <BAS>
set -u
export ROS_DOMAIN_ID=78
P=$1; BAS=$2
ros2 launch sfitc_cpp lu.launch.py pc_history_size:=10 odom_topic:=/jackal_velocity_controller/odom \
    max_points_per_scan:=$P use_sim_time:=true > /tmp/lu_sina_$P.log 2>&1 &
LU=$!
sleep 3
timeout --foreground --signal=INT 13 ros2 bag play /citrus/01_13B_Jackal --clock --start-offset $BAS \
    --topics /velodyne_points /jackal_velocity_controller/odom > /tmp/lu_play_$P.log 2>&1 || true
sleep 1
kill -INT $LU 2>/dev/null; sleep 2; pkill -f "lu.launch.py pc_history_size:=10 odom_topic:=/jackal_velocity_controller/odom" 2>/dev/null
grep -h "max_points_per_scan\|Buffers initialized\|atılan nokta" /tmp/lu_sina_$P.log

#!/usr/bin/env bash
# LVI-SAM'ı ayrı klasörde derler, ikilileri sürüm klasörüne koyar (çalışan koşular etkilenmez; kendi bellek sınırı olan tek seferlik konteyner): derle_lv.sh <sürüm>
set -eu
V=$(cd "$(dirname "$0")/.." && pwd); S=$1; H=$V/lvio_ws/ikili/lv_$S
[ -e $H ] && { echo "lv_$S var"; exit 1; }
docker run --rm --name vc_derle --user 1002:1002 --cpuset-cpus 16-31 --cpu-shares 256 --memory 8g -v $V:/lvio -e HOME=/tmp --entrypoint bash lvio_noetic:v1 -lc "source /opt/ros/noetic/setup.bash; mkdir -p /lvio/lvio_ws/build_vc_lv && cd /lvio/lvio_ws/build_vc_lv && cmake /lvio/lvio_ws/src/LVI_SAM_fixed -DCMAKE_BUILD_TYPE=Release > cmake.log 2>&1 && make -j2 2>&1 | grep -E ' error |\*\*\*|Built target lvi_sam_(map|image|feat|imu|visual)'"
mkdir -p $H/lib; cp -r $V/lvio_ws/build_vc_lv/devel/lib/lvi_sam $H/lib/
printf '/lvio/lvio_ws/src/LVI_SAM_fixed' > $H/.catkin
( cd $V/lvio_ws/src/LVI_SAM_fixed/src && find . -name '*.cpp' -o -name '*.h' | sort | xargs cat | sha1sum | cut -c1-12 ) > $H/kaynak_sha1.txt
echo "lv_$S hazır: $(cat $H/kaynak_sha1.txt)"; docker exec -u 1002:1002 lvio_claude bash -lc "source /opt/ros/noetic/setup.bash; source /lvio/lvio_ws/devel/setup.bash; export CMAKE_PREFIX_PATH=/lvio/lvio_ws/ikili/lv_$S:\$CMAKE_PREFIX_PATH; catkin_find --first-only --libexec lvi_sam lvi_sam_mapOptmization"

#!/usr/bin/env bash
# FAST-LIVO2'yi ayrı klasörde derler ve ikiliyi sürüm klasörüne koyar (çalışan koşular etkilenmez; kendi bellek sınırı olan tek seferlik konteyner): derle.sh <sürüm>
set -eu
V=$(cd "$(dirname "$0")/.." && pwd); S=$1
[ -e $V/lvio_ws/ikili/fl_$S ] && { echo "fl_$S var"; exit 1; }
docker run --rm --name vc_derle --user 1002:1002 --cpuset-cpus 16-31 --cpu-shares 256 --memory 8g -v $V:/lvio -e HOME=/tmp --entrypoint bash lvio_noetic:v1 -lc "source /opt/ros/noetic/setup.bash; source /lvio/lvio_ws/devel/setup.bash; mkdir -p /lvio/lvio_ws/build_vc && cd /lvio/lvio_ws/build_vc && cmake /lvio/lvio_ws/src/FAST-LIVO2 -DCMAKE_BUILD_TYPE=Release > cmake.log 2>&1 && make -j3 fastlivo_cevrimdisi fastlivo_mapping 2>&1 | grep -E 'error|\*\*\*|Built target fastlivo' "
mkdir -p $V/lvio_ws/ikili/fl_$S
cp $V/lvio_ws/build_vc/devel/lib/*.so $V/lvio_ws/build_vc/devel/lib/fast_livo/fastlivo_* $V/lvio_ws/ikili/fl_$S/
( cd $V/lvio_ws/src/FAST-LIVO2 && cat src/*.cpp include/*.h | sha1sum | cut -c1-12 ) > $V/lvio_ws/ikili/fl_$S/kaynak_sha1.txt
echo "fl_$S hazır: $(cat $V/lvio_ws/ikili/fl_$S/kaynak_sha1.txt)"

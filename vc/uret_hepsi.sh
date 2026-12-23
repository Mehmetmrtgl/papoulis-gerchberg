#!/usr/bin/env bash
# Bileşen bulutları, parçalar aynı anda: uret_hepsi.sh <eş zamanlı> <betik> <D>:<parça sayısı> ... [-- ek argümanlar]
set -u
V=$(cd "$(dirname "$0")/.." && pwd); cd $V
ES=$1; B=$2; shift 2
D=(); while [ $# -gt 0 ] && [ "$1" != "--" ]; do D+=("$1"); shift; done; [ $# -gt 0 ] && shift
for x in "${D[@]}"; do d=${x%%:*}; n=${x##*:}; for ((k=0;k<n;k++)); do echo "$d $k $n"; done; done \
 | xargs -P $ES -L1 bash -c "./vc/gpu.sh ${B%.py}_\$0_\$1_$$ $B \$0 \$1 \$2 $*"

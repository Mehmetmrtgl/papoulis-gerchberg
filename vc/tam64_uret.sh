#!/usr/bin/env bash
# tam64_uret.py'yi dizi:parça listesi için eş zamanlı koşar: tam64_uret.sh <iş sayısı> "<dizi>:<parça sayısı> ..." [tam64_uret.py seçenekleri ...]
set -u; cd "$(dirname "$0")/.."; ES=$1; LI=$2; shift 2; PY=/home/mehmet/micromamba/envs/adaptive/bin/python
for d in $LI; do n=${d#*:}; for p in $(seq 0 $((n - 1))); do echo "${d%:*} $p $n"; done; done | OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 xargs -P $ES -L 1 sh -c 'nice -n 5 '$PY' -B vc/tam64_uret.py $0 $1 $2 '"$*"' || echo "HATA $0 $1 $2"'
echo "TAMAM $(date +%T)"

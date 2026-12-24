#!/usr/bin/env bash
# hoca_girdi.py'yi bütün diziler için parça parça, eş zamanlı koşar: hoca_uret.sh <iş sayısı> [hoca_girdi.py seçenekleri ...]
set -u; cd "$(dirname "$0")/.."; ES=$1; shift
PY=/home/mehmet/micromamba/envs/adaptive/bin/python
for d in 07:16 09:24 05:40; do n=${d#*:}; for p in $(seq 0 $((n - 1))); do echo "${d%:*} $p $n"; done; done | OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 xargs -P $ES -L 1 sh -c 'nice -n 5 '$PY' -B vc/hoca_girdi.py $0 $1 $2 '"$*"' || echo "HATA $0 $1 $2"'
echo "TAMAM $(date +%T)"

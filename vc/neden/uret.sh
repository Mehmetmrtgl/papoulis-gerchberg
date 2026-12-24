#!/usr/bin/env bash
# neden_girdi.py parçaları, en çok 4 işlem: uret.sh "<tür:dizi> ..." [faz]
cd /home/mehmet/papoulis-gerchberg-version-claude
faz=${2:-1}; for x in $1; do t=${x%%:*}; d=${x##*:}; for i in 0 1 2 3; do echo "$t $d $i 4 $faz"; done; done | xargs -P 4 -L 1 nice -n 15 /home/mehmet/micromamba/envs/adaptive/bin/python -B vc/neden_girdi.py

#!/usr/bin/env bash
# https://github.com/MichaelGrupp/evo (veri/evo/kaynak, d50976e) komutları: vc/evo.sh <evo_ape|evo_rpe|evo_traj|evo_res|evo_config> ...   Yollar depo köküne göre; ağ kapalı.
V=$(cd "$(dirname "$0")/.." && pwd)
exec docker run --rm --network none --user "$(id -u):$(id -g)" -v "$V":/v -w /v -e PYTHONPATH=/v/veri/evo/paket -e HOME=/v/veri/evo/ev -e MPLCONFIGDIR=/v/veri/evo/ev/mpl -e MPLBACKEND=Agg evo:latest "$@"

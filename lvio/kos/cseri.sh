#!/usr/bin/env bash
# CitrusFarm arama serisi (docs/lvio_arama.md, Bölüm E). Kullanım: cseri.sh <günlük adı> <liste dosyası>. Liste satırları:
#   <ad> <alg> <dizi> <kol> <bag klasörü: - (results/lvio/bag/<dizi>) ya da arama kol adı> [yapilandir argümanları]
#                                        -> ckos.sh (koşu), sonra deg.py (LVIO_RUNS=citrus_arama/runs)
#   SANAL <dizi> <kol> [csanal.py argümanları]   -> sanal halka bag'i (yoksa üretir; pg_claude)
#   GIZLI <dizi> <j>                             -> saklı halka PG'si (pg_onhesap.py --gizli j, her 5. kare; pg_claude, GPU)
#   DOGRULA <dizi> <ad> [csanal.py argümanları]  -> csanal.py --dogrulama --kol <ad> (bag yazmaz)
#   SIL <dizi> <kol|gizli<j>>                     -> arama bag'ini siler (kayıt kalır; aynı satırla yeniden üretilir)
# Bellek: bellek_bekci.sh (50 GiB). DURDUR varken yeni satır başlamaz. Disk (df Use%) > 90 ya da 3 koşu üst üste
# başlatılamazsa seri durur (DUR_NEDEN).
set -u
KOK=/home/mehmet/papoulis-gerchberg-version-claude
Z=$KOK/results/lvio/citrus_arama
B=$Z/bag
declare -A PGB=([04]=/citrus/04_13D_Jackal [01]=/citrus/01_13B_Jackal)
mkdir -p "$Z/runs" "$B"
Z=$Z "$KOK/lvio/kitti/bellek_bekci.sh" "$Z/bellek_$1.log" &
BK=$!
trap 'kill $BK 2>/dev/null; rm -f "$Z/su_an.txt"' EXIT
pg() { docker exec -e OPENBLAS_NUM_THREADS=1 -e OMP_NUM_THREADS=2 "$@"; docker exec pg_claude chown -R 1002:1002 /app/results/lvio/citrus_arama; }
ARD=0
while read -r AD REST; do
  [ -z "$AD" ] && continue
  case $AD in \#*) continue;; esac
  [ -e "$Z/DURDUR" ] && { echo "$(date '+%F %T') DURDUR var, seri durdu"; exit 0; }
  DK=$(df --output=pcent / | tail -1 | tr -dc 0-9)
  [ "$DK" -gt 90 ] && { echo "$(date '+%F %T') disk %$DK" | tee "$Z/DUR_NEDEN"; exit 2; }
  set -- $REST
  case $AD in
    SANAL)
      D=$1; K=$2; shift 2
      [ -e "$B/$D/$K/hibrit15.bag" ] && continue
      echo "$(date '+%F %T') sanal bag: $D $K $*"
      pg pg_claude bash -lc "cd /tmp && python3 /app/lvio/onhesap/csanal.py $D --kol $K $*" > "$B/csanal_${D}_$K.log" 2>&1
      tail -1 "$B/csanal_${D}_$K.log" | cut -c1-300; continue;;
    GIZLI)
      D=$1; J=$2
      [ -e "$B/$D/onhesap_gizli$J.bag" ] && continue
      echo "$(date '+%F %T') saklı halka PG: $D j=$J"
      pg -e HARNESS_GPU=1 -e PG_BAG=${PGB[$D]} pg_claude bash -lc "source /opt/ros/humble/setup.bash 2>/dev/null; cd /tmp && \
        python3 /app/lvio/onhesap/pg_onhesap.py $D --gizli $J --yalniz_fused --kare_adim 5 \
        --cikti /app/results/lvio/citrus_arama/bag/$D/onhesap_gizli$J.bag" > "$B/gizli_${D}_$J.log" 2>&1
      tail -1 "$B/gizli_${D}_$J.log" | cut -c1-300; continue;;
    DOGRULA)
      D=$1; K=$2; shift 2
      echo "$(date '+%F %T') doğrulama: $D $K $*"
      pg pg_claude bash -lc "cd /tmp && python3 /app/lvio/onhesap/csanal.py $D --dogrulama --kol $K $*" > "$B/dogrulama_${D}_$K.log" 2>&1
      tail -1 "$B/dogrulama_${D}_$K.log" | cut -c1-300; continue;;
    SIL)
      D=$1; K=$2
      case $K in gizli*) rm -f "$B/$D/onhesap_$K.bag";; *) rm -f "$B/$D/$K/hibrit15.bag";; esac
      echo "$(date '+%F %T') silindi: $D $K"; continue;;
  esac
  ALG=$1; D=$2; KOL=$3; BK_=$4; shift 4
  BD=/lvio/results/lvio/bag/$D
  [ "$BK_" != - ] && BD=/lvio/results/lvio/citrus_arama/bag/$D/$BK_
  if [ "$BK_" != - ] && [ ! -e "$B/$D/$BK_/hibrit15.bag" ]; then
    ARD=$((ARD + 1)); echo "$(date '+%F %T') $AD: bag yok ($BK_) ($ARD)"
    [ $ARD -ge 3 ] && { echo "$(date '+%F %T') 3 koşu üst üste başlatılamadı" | tee "$Z/DUR_NEDEN"; exit 3; }
    continue
  fi
  echo "$AD" > "$Z/su_an.txt"
  if "$KOK/lvio/kos/ckos.sh" $ALG $KOL $D $AD $BD "$@" < /dev/null && [ -e "$Z/runs/$AD/zaman.json" ]; then ARD=0; else
    ARD=$((ARD + 1)); echo "$(date '+%F %T') $AD başlatılamadı ($ARD)"
    [ $ARD -ge 3 ] && { echo "$(date '+%F %T') 3 koşu üst üste başlatılamadı" | tee "$Z/DUR_NEDEN"; exit 3; }
    continue
  fi
  echo "" > "$Z/su_an.txt"
  LVIO_RUNS=results/lvio/citrus_arama/runs LVIO_DEG=results/lvio/citrus_arama/deg python3 "$KOK/lvio/degerlendir/deg.py" $AD 2>&1 | tail -1
  sleep 10
done < "$2"
echo "$(date '+%F %T') seri bitti"

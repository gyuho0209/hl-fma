#!/usr/bin/env bash
# 주행 감시: 9910 연결 상태와 새 .bin 기록이 실제로 쌓이는지 지켜본다.
#
#   scripts/watch_run.sh              # 30분, 2초 주기
#   scripts/watch_run.sh 600 1        # 10분, 1초 주기
#   tail -f data/watch_run.log        # 다른 창에서 실시간 보기
#   Ctrl+C 또는 kill $(cat /tmp/watch_run.pid) 로 중단
#
# 왜 필요한가: drive_ego_route 를 --log 없이 돌리면 원시 패킷이 안 남고,
# 주행이 끝난 뒤에는 복구가 안 된다. 주행 중에 "지금 기록이 쌓이고 있나"를
# 눈으로 확인하는 용도다.
set -u
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DATA="$ROOT/data"
OUT="$DATA/watch_run.log"
DUR=${1:-1800}          # 초
IVL=${2:-2}             # 초
echo $$ > /tmp/watch_run.pid

BASE=$(ls -1 "$DATA"/*.bin 2>/dev/null | sort)
echo "[$(date +%H:%M:%S)] 감시 시작 (${DUR}초, ${IVL}초 주기). 기존 .bin $(echo "$BASE" | grep -c .)개" | tee -a "$OUT"

prev=""
end=$(( $(date +%s) + DUR ))
while [ "$(date +%s)" -lt "$end" ]; do
  conn=$(ss -tn 2>/dev/null | grep -c ':9910')
  new=$(ls -1 "$DATA"/*.bin 2>/dev/null | sort | comm -13 <(echo "$BASE") -)
  sizes=""
  for f in $new; do
    sizes="$sizes $(basename "$f"):$(( $(stat -c%s "$f") / 1109 ))프레임"
  done
  line="9910연결=$conn 새bin=${sizes:-없음}"
  if [ "$line" != "$prev" ]; then
    echo "[$(date +%H:%M:%S)] $line" | tee -a "$OUT"
    prev="$line"
  fi
  sleep "$IVL"
done
echo "[$(date +%H:%M:%S)] 감시 종료" | tee -a "$OUT"
rm -f /tmp/watch_run.pid

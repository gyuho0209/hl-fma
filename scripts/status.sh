#!/usr/bin/env bash
# 지금 각 차량이 어디에 있고 얼마나 달렸는지 출력한다.
OUT=$(mktemp)
. "$(dirname "$0")/_env.sh"
timeout 6 "$RDB_SNIFFER" \
  -s "$VTD_HOST" -p "$VTD_RDB_PORT" -c tcp -d -pkg 9 > "$OUT" 2>&1
python3 - "$OUT" <<'PY'
import sys, re, math
t = open(sys.argv[1], errors='replace').read()
msgs = re.split(r"message: version", t)[1:]
if not msgs:
    print("RDB 데이터 없음 - 시뮬레이션이 안 돌고 있거나 RDB 포트가 안 열림"); raise SystemExit
b = msgs[-1]
print("simTime = %s s" % re.search(r"simTime = ([\d.]+)", b).group(1))
for m in re.finditer(r"name\s+= (.+?)\n(.*?)distance = ([\d.-]+)", b, re.S):
    nm, body = m.group(1).strip(), m.group(2)
    pos = re.search(r"position\s+x/y/z = ([-\d.]+) / ([-\d.]+)", body).groups()
    sx, sy = re.search(r"speed\s+x/y/z = ([-\d.]+) / ([-\d.]+)", body).groups()
    sp  = math.hypot(float(sx), float(sy))
    print("  %-14s x=%9.2f y=%9.2f  %6.2f m/s (%5.1f km/h)  누적 %8.1f m"
          % (nm, float(pos[0]), float(pos[1]), sp, sp*3.6, float(m.group(3))))
PY
rm -f "$OUT"

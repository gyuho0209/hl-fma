#!/usr/bin/env python3
"""
Ego 주행 궤적으로 xodr 기하 전개를 검증한다.

RDB pkg 5 (ROAD_POS) 가 주는 (roadId, roadS, roadT) 를 내 xodr 코드에 넣어 나온 월드 좌표와,
RDB pkg 9 (OBJECT_STATE) 가 주는 실제 월드 좌표를 비교한다.
주행 중 지나간 모든 도로의 기하(line/arc/spiral/poly3)가 한꺼번에 검증된다.

사용법: vtd verify_geometry <rdb덤프.txt>
"""
import sys, re, math
from collections import defaultdict
from vtd_tools import xodr_signals as X

DUMP = sys.argv[1]
roads, _ = X.load_roads()

txt = open(DUMP, errors="replace").read()
msgs = re.split(r"message: version", txt)[1:]

by_time = {}
for b in msgs:
    tm = re.search(r"simTime = ([\d.]+)", b)
    if not tm:
        continue
    t = float(tm.group(1))
    rec = by_time.setdefault(t, {})
    m = re.search(r"name\s+= Ego\s+.*?position\s+x/y/z = ([-\d.]+) / ([-\d.]+)", b, re.S)
    if m:
        rec["xy"] = (float(m.group(1)), float(m.group(2)))
    # ROAD_POS 는 표 형식으로 출력된다:
    #   playerId roadId laneId flags  roadS  roadT  laneOffset  hdgRel ...
    #          1     30     -1  0x01 +20.021 -1.578     -0.078  +0.005 ...
    m = re.search(r"playerId\s+roadId\s+laneId\s+flags[^\n]*\n\s*"
                  r"1\s+(\d+)\s+(-?\d+)\s+0x[0-9a-fA-F]+\s+([-+\d.]+)\s+([-+\d.]+)", b)
    if m:
        rec["rp"] = (m.group(1), float(m.group(3)), float(m.group(4)))

errs_by_kind = defaultdict(list)
n = 0
for t, rec in sorted(by_time.items()):
    if "xy" not in rec or "rp" not in rec:
        continue
    rid, s, tt = rec["rp"]
    if rid not in roads:
        continue
    try:
        cx, cy, _ = X.road_point(roads[rid], s, tt)
    except Exception:
        continue
    e = math.hypot(cx - rec["xy"][0], cy - rec["xy"][1])
    errs_by_kind[X.geom_kind_at(roads[rid], s)].append(e)
    n += 1

if not n:
    sys.exit("대조할 프레임이 없습니다 (pkg 5 와 9 를 함께 떠야 합니다)")

print("검증 프레임 %d개\n" % n)
print("%-10s %8s %10s %10s %10s" % ("기하타입", "프레임", "평균오차", "중앙값", "최대오차"))
allv = []
for k in sorted(errs_by_kind, key=lambda k: -len(errs_by_kind[k])):
    v = sorted(errs_by_kind[k]); allv += v
    print("%-10s %8d %9.4fm %9.4fm %9.4fm"
          % (k, len(v), sum(v)/len(v), v[len(v)//2], v[-1]))
allv.sort()
print("%-10s %8d %9.4fm %9.4fm %9.4fm"
      % ("합계", len(allv), sum(allv)/len(allv), allv[len(allv)//2], allv[-1]))

#!/usr/bin/env python3
"""RDB pkg20(TRAFFIC_SIGN)의 실측 신호 좌표와 xodr 계산값(signals_world.csv)을 대조."""
import subprocess, tempfile, re, sys, csv, math, os

from vtd_tools import config, paths

CSV = paths.find(sys.argv[1] if len(sys.argv) > 1 else "signals_world.csv")
SEC = sys.argv[2] if len(sys.argv) > 2 else "10"

calc = {}
for r in csv.DictReader(open(CSV)):
    calc[int(r["signal_id"])] = (float(r["x"]), float(r["y"]), r["road_id"], float(r["s"]))

# RDB 덤프를 직접 뜬다 (셸을 거쳐야 timeout/리다이렉션이 확실히 먹는다)
tmp = tempfile.mktemp(suffix=".txt")
cmd = ("timeout %s %s "
       "-s %s -p %d -c tcp -d -pkg 20 > %s 2>&1") % (SEC, paths.RDB_SNIFFER,
                                                     config.HOST, config.RDB_PORT, tmp)
subprocess.run(["bash", "-c", cmd])
txt = open(tmp, errors="replace").read()
os.unlink(tmp)

seen = {}
for m in re.finditer(r"id\s+= (\d+)\s+playerId\s+= \d+\s+roadDist\s+= ([-\d.]+)(.*?)maxLane", txt, re.S):
    sid = int(m.group(1))
    if sid in seen:
        continue
    p = re.search(r"x/y/z = ([-\d.]+) / ([-\d.]+)", m.group(3))
    if p:
        seen[sid] = (float(p.group(1)), float(p.group(2)), float(m.group(2)))

if not seen:
    sys.exit("RDB에서 신호 데이터를 못 받았습니다 (시뮬레이션이 도는지 확인)")

print("%-6s %-6s %-9s %-21s %-21s %s" % ("id", "road", "s(m)", "xodr 계산", "RDB 실측", "오차(m)"))
errs = []
for sid in sorted(seen):
    rx, ry, rd = seen[sid]
    if sid not in calc:
        print("%-6d  (xodr에 없음)" % sid); continue
    cx, cy, rid, s = calc[sid]
    e = math.hypot(cx - rx, cy - ry)
    errs.append(e)
    print("%-6d %-6s %-9.2f (%8.3f,%8.3f)  (%8.3f,%8.3f)  %8.4f%s"
          % (sid, rid, s, cx, cy, rx, ry, e, "  <-- 큼" if e > 0.5 else ""))
errs.sort()
print("\n대조 %d건 | 최대 %.4f m | 중앙값 %.4f m | 평균 %.4f m"
      % (len(errs), errs[-1], errs[len(errs)//2], sum(errs)/len(errs)))

#!/usr/bin/env python3
"""
xodr 의 <object name="Rm_StopLine_*"> 를 월드 좌표로 계산해 CSV 로 저장한다.
신호등과 같은 (road, s, t) 표기라 xodr_signals 의 기하 전개를 그대로 쓴다.
"""
import re, csv, sys
from vtd_tools import paths
from vtd_tools import xodr_signals as X

XODR = X.DEFAULT_XODR
OUT = paths.out(sys.argv[1] if len(sys.argv) > 1 else "stoplines_world.csv")

src = open(XODR, encoding="utf-8", errors="replace").read()
roads, _ = X.load_roads()

rows = []
for rm in re.finditer(r'<road\b([^>]*)>(.*?)</road>', src, re.S):
    ra, body = X.attrs(rm.group(1)), rm.group(2)
    rid = ra.get("id")
    if rid not in roads:
        continue
    for om in re.finditer(r'<object ([^>]*?)/?>', body):
        oa = X.attrs(om.group(1))
        if "StopLine" not in oa.get("name", ""):
            continue
        s, t = float(oa["s"]), float(oa.get("t", 0.0))
        x, y, h = X.road_point(roads[rid], s, t)
        rows.append({"road_id": rid, "object_id": oa.get("id", ""),
                     "s": "%.4f" % s, "t": "%.4f" % t,
                     "x": "%.4f" % x, "y": "%.4f" % y, "hdg": "%.6f" % h,
                     "hdg_obj": oa.get("hdg", ""), "length": oa.get("length", "")})

with open(OUT, "w", newline="") as f:
    w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
    w.writeheader(); w.writerows(rows)
print("정지선 %d개 계산 -> %s" % (len(rows), OUT))

#!/usr/bin/env python3
"""
주행 경로 위의 정지선 목록을 CSV 로 만든다.
신호등이 함께 있는 정지선(signalized)과 없는 정지선(비신호)을 구분해 표시한다.
사용법: vtd make_route_stops [route.csv] [출력.csv]
"""
import csv, math, sys

from vtd_tools import paths

ROUTE = paths.find(sys.argv[1] if len(sys.argv) > 1 else "path03_raw.csv")
OUT   = paths.out(sys.argv[2] if len(sys.argv) > 2 else "route_stops.csv")
MAXLAT_STOP = 3.0     # 정지선은 차선 안에 그려지므로 좁게
MAXLAT_SIG  = 15.0    # 신호등은 갓길/머리 위에 있으므로 넓게
CLUSTER = 8.0         # 같은 교차로로 묶을 거리
# 경로상 거리가 이 안이면 그 정지선의 신호로 본다.
# 3.0 은 좁아서 신호를 놓쳤다 (2026-09-07 실측: 915.33m 정지선이 신호 929.22m 와
# 13.9m 떨어져 무신호 처리 -> 적색 통과). 두 코스 42곳 실측상 진짜 연관은 최대
# 22.19m, 첫 오연결은 34m 부터라 그 사이인 25 로 잡는다.
SIG_TOL = 25.0

route = [(float(r["x"]), float(r["y"]), float(r["traveled"])) for r in csv.DictReader(open(ROUTE))]

def project(px, py):
    best = (None, 1e18)
    for i in range(len(route) - 1):
        ax, ay, sa = route[i]; bx, by, sb = route[i + 1]
        dx, dy = bx - ax, by - ay
        L2 = dx*dx + dy*dy
        if L2 < 1e-12: continue
        u = max(0.0, min(1.0, ((px-ax)*dx + (py-ay)*dy) / L2))
        d = math.hypot(px - (ax+u*dx), py - (ay+u*dy))
        if d < best[1]: best = (sa + u*(sb-sa), d)
    return best

def stations(path, key, maxlat):
    out = []
    for r in csv.DictReader(open(path)):
        st, lat = project(float(r["x"]), float(r["y"]))
        if lat <= maxlat: out.append((st, r[key]))
    return sorted(out)

def cluster(items):
    groups = []
    for st, ident in items:
        if groups and st - groups[-1][-1][0] <= CLUSTER: groups[-1].append((st, ident))
        else: groups.append([(st, ident)])
    return [(sum(x[0] for x in g)/len(g), [x[1] for x in g]) for g in groups]

stops = cluster(stations(paths.data("stoplines_world.csv"), "object_id", MAXLAT_STOP))
sigs  = cluster(stations(paths.data("signals_world.csv"),  "signal_id", MAXLAT_SIG))

rows = []
for st, objs in stops:
    near = min(sigs, key=lambda g: abs(g[0]-st)) if sigs else None
    signalized = bool(near) and abs(near[0]-st) <= SIG_TOL
    rows.append({"station": "%.2f" % st,
                 "signalized": "1" if signalized else "0",
                 "signal_ids": "|".join(near[1]) if signalized else "",
                 "n_marks": len(objs)})

with open(OUT, "w", newline="") as f:
    w = csv.DictWriter(f, fieldnames=["station","signalized","signal_ids","n_marks"])
    w.writeheader(); w.writerows(rows)

ns = sum(1 for r in rows if r["signalized"] == "1")
print("정지선 %d곳 (신호 있음 %d / 없음 %d) -> %s" % (len(rows), ns, len(rows)-ns, OUT))
for r in rows:
    if r["signalized"] == "1":
        print("   %9s m  신호 id: %s" % (r["station"], r["signal_ids"]))

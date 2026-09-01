#!/usr/bin/env python3
"""
정지선/신호등을 주행 경로 위에 투영해 '경로상 몇 m 지점인지'를 구한다.
사용법: vtd route_stoplines [route.csv] [최대 횡거리 m]
"""
import csv, math, sys

from vtd_tools import paths

ROUTE = paths.find(sys.argv[1] if len(sys.argv) > 1 else "path03_raw.csv")
MAXLAT = float(sys.argv[2]) if len(sys.argv) > 2 else 3.0

route = [(float(r["x"]), float(r["y"]), float(r["traveled"])) for r in csv.DictReader(open(ROUTE))]


def project(px, py):
    """점을 경로 폴리라인에 투영 -> (경로상 거리, 횡거리)"""
    best = (None, 1e18)
    for i in range(len(route) - 1):
        ax, ay, sa = route[i]
        bx, by, sb = route[i + 1]
        dx, dy = bx - ax, by - ay
        L2 = dx * dx + dy * dy
        if L2 < 1e-12:
            continue
        u = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L2))
        qx, qy = ax + u * dx, ay + u * dy
        d = math.hypot(px - qx, py - qy)
        if d < best[1]:
            best = (sa + u * (sb - sa), d)
    return best


def load(path, key):
    out = []
    for r in csv.DictReader(open(path)):
        st, lat = project(float(r["x"]), float(r["y"]))
        if lat <= MAXLAT:
            out.append({"id": r[key], "road": r["road_id"], "station": st,
                        "lat": lat, "x": float(r["x"]), "y": float(r["y"])})
    out.sort(key=lambda d: d["station"])
    return out


stops = load(paths.data("stoplines_world.csv"), "object_id")
sigs = load(paths.data("signals_world.csv"), "signal_id")

print("경로 총 길이 %.1f m  (횡거리 %.1f m 이내만 채택)\n" % (route[-1][2], MAXLAT))
print("=== 경로 위 정지선 %d개 ===" % len(stops))
print("%-9s %-7s %-9s %-7s %s" % ("경로거리", "road", "횡거리", "obj", "가장 가까운 신호"))
for st in stops:
    near = min(sigs, key=lambda s: abs(s["station"] - st["station"])) if sigs else None
    tag = ""
    if near:
        d = near["station"] - st["station"]
        tag = "id=%s (%.1f m %s)" % (near["id"], abs(d), "앞" if d > 0 else "뒤")
    print("%9.1f %-7s %7.2f %-7s %s" % (st["station"], st["road"], st["lat"], st["id"], tag))

print("\n=== 경로 위 신호등 %d개 ===" % len(sigs))
for s in sigs:
    print("%9.1f  road=%-7s 횡거리 %5.2f m  signal id=%s" % (s["station"], s["road"], s["lat"], s["id"]))

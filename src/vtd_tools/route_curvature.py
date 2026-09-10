#!/usr/bin/env python3
"""
주행 경로 각 지점의 '도로 실제 곡률'을 xodr 에서 직접 계산해 CSV 로 만든다.

경로 폴리라인의 곡률은 못 쓴다 - 녹화된 궤적이 도로보다 완만해서 반경을 2.3~2.7배
과대평가한다(실측 확인). 그래서 도로 기준선 기하에서 곡률을 뽑고, 경로가 기준선에서
t 만큼 떨어져 있는 것을 보정한다:  k_lane = k_ref / (1 - t*k_ref)

사용법: vtd route_curvature [route.csv] [출력.csv]
"""
import csv, math, sys
from vtd_tools import paths
from vtd_tools import xodr_signals as X

STEP  = 1.0        # 도로 기준선 샘플 간격 [m]
CELL  = 10.0       # 공간 해시 셀 크기 [m]
# 경로점에서 이 거리 안의 기준선만 후보로 본다.
# 12.0 이었는데 그건 '도로까지의 거리'가 아니라 '도로 기준선까지의 거리'다.
# laneOffset 과 차로 폭이 쌓이면 주행차로 한복판이 기준선에서 12 m 를 넘는다
# (road 429 s=198.29 에서 lane +3 중심 t = +12.59). course 에서 135점(station
# 11.99~146.60)이 그 이유로 빈칸이었다. route_lanes.py 와 같은 이유, 같은 값.
MAXD  = 20.0
CELLR = int(MAXD // CELL) + 1      # 탐색할 셀 반경. MAXD 를 바꾸면 같이 따라온다


def ref_curvature(g, ds):
    """기하 레코드 g 의 ds 지점에서 기준선 곡률 [1/m] (부호 포함)"""
    k = g["kind"]; p = g["params"]
    if k == "line":
        return 0.0
    if k == "arc":
        return p.get("curvature", 0.0)
    if k == "spiral":
        L = g["length"]
        k0, k1 = p.get("curvStart", 0.0), p.get("curvEnd", 0.0)
        return k0 + (k1 - k0) * (ds / L if L > 0 else 0.0)
    if k == "poly3":
        a, b, c, d = (p.get(n, 0.0) for n in "abcd")
        u = X.poly3_u_from_s(b, c, d, ds)
        d1 = b + 2*c*u + 3*d*u*u
        d2 = 2*c + 6*d*u
        return d2 / (1.0 + d1*d1) ** 1.5
    return 0.0


def main():
    # argv 는 스크립트로 직접 실행할 때만 본다. 예전에는 이 두 줄과 아래 계산이
    # 전부 모듈 레벨에 있어서, ref_curvature 하나 쓰려고 import 만 해도 남의 argv 를
    # 집어 경로를 정하고 CSV 를 덮어썼다 (2026-09-10 실측: data/route_curvature.csv).
    # xodr_signals.py 와 같은 가드다.
    ROUTE = paths.find(sys.argv[1] if len(sys.argv) > 1 else "path03_raw.csv")
    OUT   = paths.out(sys.argv[2] if len(sys.argv) > 2 else "route_curvature.csv")

    print("도로 기준선 샘플링 중...")
    roads, _ = X.load_roads()
    samples = []          # (x, y, curvature, road_id, s)
    for rid, geoms in roads.items():
        for g in geoms:
            n = max(1, int(g["length"] / STEP))
            for i in range(n):
                ds = i * g["length"] / n
                try:
                    x, y, h = X.eval_geometry(g, ds)
                except Exception:
                    continue
                samples.append((x, y, ref_curvature(g, ds), rid, g["s"] + ds, h))
    print("  기준선 샘플 %d개" % len(samples))

    grid = {}
    for i, s in enumerate(samples):
        grid.setdefault((int(s[0] // CELL), int(s[1] // CELL)), []).append(i)

    route = [(float(r["x"]), float(r["y"]), float(r["traveled"])) for r in csv.DictReader(open(ROUTE))]
    rows, miss = [], 0
    for px, py, st in route:
        cx, cy = int(px // CELL), int(py // CELL)
        best, bd = None, MAXD * MAXD
        for dx in range(-CELLR, CELLR + 1):
            for dy in range(-CELLR, CELLR + 1):
                for i in grid.get((cx + dx, cy + dy), ()):
                    s = samples[i]
                    d2 = (s[0] - px) ** 2 + (s[1] - py) ** 2
                    if d2 < bd:
                        bd, best = d2, s
        if best is None:
            miss += 1
            rows.append({"station": "%.2f" % st, "radius": "", "road_id": "", "lat": ""})
            continue
        # 기준선에서 경로점까지의 부호 있는 횡거리
        t = -(px - best[0]) * math.sin(best[5]) + (py - best[1]) * math.cos(best[5])
        k_ref = best[2]
        denom = 1.0 - t * k_ref
        k = k_ref / denom if abs(denom) > 1e-6 else k_ref
        R = 1.0 / abs(k) if abs(k) > 1e-9 else 1e6
        rows.append({"station": "%.2f" % st, "radius": "%.2f" % min(R, 1e6),
                     "road_id": best[3], "lat": "%.2f" % t})

    with open(OUT, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=["station", "radius", "road_id", "lat"])
        w.writeheader(); w.writerows(rows)
    print("경로 %d점 중 %d점 매칭 실패 -> %s" % (len(route), miss, OUT))


if __name__ == "__main__":
    main()

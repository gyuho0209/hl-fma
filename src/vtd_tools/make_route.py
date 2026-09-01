#!/usr/bin/env python3
"""
xodr 도로망에서 목적지까지 경로를 탐색하고 차선 중심선을 CSV 로 저장한다.
녹화 없이 경로를 만든다.

사용법: vtd make_route <출발road> <목적지road> <출력.csv> [출발방향(1|-1)]
"""
import sys, csv, math
from vtd_tools import paths
from vtd_tools import xodr_graph

if len(sys.argv) < 4:
    sys.exit(__doc__)
src, dst, out = sys.argv[1], sys.argv[2], paths.out(sys.argv[3])
d0 = int(sys.argv[4]) if len(sys.argv) > 4 else 1

net = xodr_graph.Net()
path, cost = net.route((src, d0), {dst})
if not path:
    sys.exit("road %s -> %s 경로를 찾지 못했습니다" % (src, dst))
print("경로: 도로 %d개, 도로길이 합 %.0f m" % (len(path), cost))
print("  " + " -> ".join(r for r, _ in path))

pts = net.centerline(path, start_lane=-1)
if len(pts) < 10:
    sys.exit("중심선 생성 실패 (%d점)" % len(pts))

with open(out, "w", newline="") as f:
    w = csv.writer(f)
    w.writerow(["simTime", "x", "y", "z", "heading", "speed", "traveled"])
    for x, y, t in pts:
        w.writerow(["0.000", "%.4f" % x, "%.4f" % y, "0.0", "0.0", "0.0", "%.2f" % t])
print("중심선 %d점, 길이 %.0f m -> %s" % (len(pts), pts[-1][2], out))
print("시작 (%.1f, %.1f)  종점 (%.1f, %.1f)" % (pts[0][0], pts[0][1], pts[-1][0], pts[-1][1]))

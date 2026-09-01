#!/usr/bin/env python3
"""
대회 제공 waypoint CSV(seq,x,y)를 seq 순서대로 통과하는 차선 중심선 경로로 만든다.
seq 1=시작, 2·3=교차로1 진입/진출, 4·5=교차로2 ... 마지막=종료로 온다고 가정하고,
연속된 두 점씩 구간별 최단경로를 구해 이어붙인다.

사용법: vtd make_route_seq route_example.csv out.csv
"""
import sys, csv
from vtd_tools import paths
from vtd_tools import xodr_graph

SRC = paths.find(sys.argv[1] if len(sys.argv) > 1 else "route_example.csv")
OUT = paths.out(sys.argv[2] if len(sys.argv) > 2 else "route_seq.csv")

waypoints = [(int(r["seq"]), float(r["x"]), float(r["y"])) for r in csv.DictReader(open(SRC))]
waypoints.sort()
print("waypoint %d개 로드 (seq %d~%d)" % (len(waypoints), waypoints[0][0], waypoints[-1][0]))

net = xodr_graph.Net()
full_path = []
for i in range(len(waypoints) - 1):
    seq1, x1, y1 = waypoints[i]
    seq2, x2, y2 = waypoints[i + 1]
    got = xodr_graph.route_between(net, x1, y1, x2, y2)
    if not got:
        sys.exit("seq %d -> %d 경로를 찾지 못했습니다  (%.1f,%.1f) -> (%.1f,%.1f)"
                  % (seq1, seq2, x1, y1, x2, y2))
    leg_path, cost = got
    print("  seq %d->%d: 도로 %d개, %.0fm" % (seq1, seq2, len(leg_path), cost))
    if full_path and full_path[-1] == leg_path[0]:
        full_path.extend(leg_path[1:])
    else:
        full_path.extend(leg_path)

# 첫/마지막 도로는 웨이포인트의 s 에서 자른다. 안 자르면 도로 끝까지 훑어서
# 출발점 앞이나 종료점 뒤로 더 나간 경로가 나온다 (도로 하나가 최대 740 m 다).
snap_a = net.snap(waypoints[0][1],  waypoints[0][2])
snap_b = net.snap(waypoints[-1][1], waypoints[-1][2])
s_from = snap_a[1] if snap_a and snap_a[0] == full_path[0][0]  else None
s_to   = snap_b[1] if snap_b and snap_b[0] == full_path[-1][0] else None
print("경로 양끝 자르기: 시작 s=%s, 종료 s=%s"
      % ("%.2f" % s_from if s_from is not None else "미적용",
         "%.2f" % s_to   if s_to   is not None else "미적용"))

pts = net.centerline(full_path, s_from=s_from, s_to=s_to)
if len(pts) < 10:
    sys.exit("중심선 생성 실패 (%d점)" % len(pts))

with open(OUT, "w", newline="") as f:
    w = csv.writer(f)
    w.writerow(["simTime", "x", "y", "z", "heading", "speed", "traveled"])
    for x, y, t in pts:
        w.writerow(["0.000", "%.4f" % x, "%.4f" % y, "0.0", "0.0", "0.0", "%.2f" % t])
print("경로 %d점, 길이 %.0fm -> %s" % (len(pts), pts[-1][2], OUT))
print("시작 (%.1f, %.1f)  종점 (%.1f, %.1f)" % (pts[0][0], pts[0][1], pts[-1][0], pts[-1][1]))

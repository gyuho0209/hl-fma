#!/usr/bin/env python3
"""
대회 제공 waypoint CSV(seq,x,y)를 seq 순서대로 통과하는 차선 중심선 경로로 만든다.
seq 1=시작, 2·3=교차로1 진입/진출, 4·5=교차로2 ... 마지막=종료로 온다고 가정하고,
연속된 두 점씩 구간별 최단경로를 구해 이어붙인다.

사용법: vtd make_route_seq route_example.csv out.csv

종료 차로 맞춤 (2026-09-12)
  대회측 확정: 후륜축이 정지선 위 두 라바콘 사이의 종료선을 지나야 완주. 콘 간격은
  '1개 차로 폭보다 조금 넓다' 로 가정한다. 그런데 중심선은 끝 차로를 앞 차로에서 이어지는
  차로로 고르고 마지막 seq 의 횡 위치는 안 본다 - course 는 우리 끝 차로 xodr -4, 마지막
  seq xodr -1, 횡 11.45 m 로 콘 밖을 지난다. 그래서 경로 끝 도로에서 차로를 옮겨
  끝 차로를 마지막 seq 의 차로에 맞춘다 (align_finish_lane). 차로가 이미 같으면 경로는
  한 점도 바뀌지 않는다. 판정 기준은 check_finish 와 같다 (route_lanes.pick_road).
"""
import sys, csv
from vtd_tools import paths
from vtd_tools import xodr_graph
import math
from vtd_tools import route_lanes as RL
from vtd_tools import xodr_signals as X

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


# ---------- 종료 차로 맞춤 ----------
FIN_SLOPES = (0.135, 0.18, 0.24, 0.30)  # m/m, 차로 옮기는 횡 기울기. 첫 값 = 순항 회피(OFF_SLOPE)와 같다.
                                         # 도로가 짧아 제때 못 닿으면 다음 값으로 올린다
FIN_SETTLE = 5.0     # m, 종점 이만큼 앞에서는 이미 목표 차로 중심에 있어야 한다 (뒷축 기준)
FIN_REACH = 0.20     # m, 목표 차로 중심에 이만큼 붙으면 '닿았다'
FIN_WOK = 2.6        # m, 이 폭 이상 열린 차로만 향한다 (새로 열리는 포켓 차로가 덜 열렸을 때 들어가지 않게)
FIN_SMOOTH = 6       # 점(1 m 간격), 램프 모서리를 둥글게 하는 이동평균 반폭
FIN_INSIDE = 0.30    # m, 차로 옮기는 동안 경로점이 같은 방향 주행차로 영역 안으로 이만큼은 들어와 있어야 한다
FIN_SCAN = 25.0      # m, 끝 도로를 찾으려고 경로 끝에서 거꾸로 훑는 거리 (check_finish 와 같다)


def _fin_lanes(rid, s, d):
    """단면 s 의 같은 방향 driving 차로 {lid: (중심 t, 폭)}"""
    s0, lanes = net.section_at(rid, s)
    out = {}
    for lid, info in lanes.items():
        li = int(lid)
        if li == 0 or info["type"] != "driving" or (li < 0) != (d > 0):
            continue
        w = net.lane_width(info, s - s0)
        if w > 0.05:
            out[li] = (net.lane_center_t(rid, lid, s), w)
    return out


def align_finish_lane(pts, wx, wy):
    """경로 끝 도로에서 차로를 옮겨 끝 차로를 마지막 seq (wx, wy) 의 차로에 맞춘다.

    (새 점 목록, 보고 줄들) 을 돌려준다. 맞출 필요가 없거나 맞출 수 없으면 pts 를 그대로 준다 -
    맞출 수 없을 때는 보고 줄에 '!!' 로 이유를 남긴다 (조용히 넘어가지 않는다).

    방법
      1. 끝 도로(교차로가 아닌 도로)와 진행 방향을 check_finish 와 같은 방법으로 잡는다.
      2. 마지막 seq 를 그 도로 끝 단면에 투영해 목표 차로를 정한다. seq 가 같은 방향 주행차로
         밖(반대 차로·중앙선)이면 그에 가장 가까운 같은 방향 차로를 목표로 한다.
      3. 끝 도로 위 각 지점(1 m 간격)에서 '폭이 FIN_WOK 이상 열린 같은 방향 차로 중 목표 t 에
         가장 가까운 차로 중심' 을 향한다. 목표 차로가 나중에 열리는 포켓이면, 열리기 전에는
         그 옆 차로에서 기다렸다가 열린 뒤 들어간다 - 먼저 가면 중앙선 너머로 나간다.
      4. 향하는 값을 기울기 상한으로 따라간다 (도로 진입 직후부터, 되도록 일찍 옮긴다).
         종점 FIN_SETTLE 앞까지 못 닿으면 기울기를 올려 다시 한다.
      5. 모든 점이 같은 방향 주행차로 영역 안인지 검사한다. 한 점이라도 밖이면 적용하지 않는다.
    """
    rep = []
    xodr = X.DEFAULT_XODR
    is_j = RL.load_junction_flag(xodr)
    samples, grid = RL.build_grid(net.roads)

    def plain_road(px, py):
        c = RL.snap_candidates(samples, grid, px, py)
        if not c:
            return None
        best, how, _ = RL.pick_road(net, is_j, c, px, py)
        return best if how == "plain" else None

    L = pts[-1][2]
    pick = None
    for i in range(len(pts) - 1, -1, -1):
        if L - pts[i][2] > FIN_SCAN:
            break
        b = plain_road(pts[i][0], pts[i][1])
        if b is not None:
            pick = (i, b)
            break
    if pick is None:
        return pts, ["!! 종료 차로 맞춤: 경로 끝 %.0f m 안에 교차로가 아닌 도로가 없다 - 안 맞춤" % FIN_SCAN]
    i_pick, (_, _, rid, _, _) = pick
    if i_pick != len(pts) - 1:
        return pts, ["!! 종료 차로 맞춤: 경로 끝이 도로 %s 뒤 교차로 안이다 - 안 맞춤" % rid]
    rsm = [q for q in samples if q[2] == rid]
    rlen = net.length[rid]

    def on_road(px, py):
        q = min(rsm, key=lambda z: (z[0] - px) ** 2 + (z[1] - py) ** 2)
        h = q[4]
        u = (px - q[0]) * math.cos(h) + (py - q[1]) * math.sin(h)
        t = -(px - q[0]) * math.sin(h) + (py - q[1]) * math.cos(h)
        return min(max(q[3] + u, 0.0), rlen), t, h

    # 끝 도로 위에 있는 꼬리 [i_in, 끝]
    i_in = len(pts) - 1
    while i_in > 0:
        b = plain_road(pts[i_in - 1][0], pts[i_in - 1][1])
        if b is None or b[2] != rid:
            break
        i_in -= 1
    s_in, t_in, h_in = on_road(pts[i_in][0], pts[i_in][1])
    s_end, t_end, _ = on_road(pts[-1][0], pts[-1][1])
    # 진행 방향은 경로가 이 도로를 s 증가 쪽으로 훑었나로 정한다. 방향각으로 비교하면 긴
    # 곡선 도로에서 시작점 기준선 방향과 끝 방향이 달라 뒤집힌다 (gen_104, road 2818 에서 실측).
    d = 1 if s_end >= s_in else -1
    if abs(s_end - s_in) < 5.0:
        return pts, ["!! 종료 차로 맞춤: 끝 도로 %s 위 구간이 %.1f m 뿐이다 - 안 맞춤" % (rid, abs(s_end - s_in))]

    s_end_c = min(max(s_end, 1e-3), rlen - 1e-3)
    fin = _fin_lanes(rid, s_end_c, d)
    if not fin:
        return pts, ["!! 종료 차로 맞춤: 끝 단면에 같은 방향 주행차로가 없다 - 안 맞춤"]
    _, t_q, _ = on_road(wx, wy)
    cur = min(fin, key=lambda l: abs(fin[l][0] - t_end))
    inside = [l for l, (c, w) in fin.items() if c - w / 2 - 1e-6 <= t_q <= c + w / 2 + 1e-6]
    tgt = inside[0] if inside else min(fin, key=lambda l: abs(fin[l][0] - t_q))
    note = "" if inside else " (seq 가 같은 방향 주행차로 밖 -> 가장 가까운 차로)"
    if tgt == cur:
        return pts, ["종료 차로 맞춤: 이미 같은 차로 (road %s xodr %+d) - 경로 그대로" % (rid, cur)]
    t_goal = fin[tgt][0]
    wok = min(FIN_WOK, 0.9 * fin[tgt][1])

    # 끝 도로 위 1 m 간격 단면
    n = max(2, int(abs(s_end - s_in)))
    ss = [s_in + (s_end - s_in) * k / n for k in range(n + 1)]
    des, spans = [], []
    for k, s in enumerate(ss):
        lt = _fin_lanes(rid, min(max(s, 1e-3), rlen - 1e-3), d)
        ok = [c for c, w in lt.values() if w >= wok]
        spans.append([(c - w / 2, c + w / 2) for c, w in lt.values()])
        if k <= FIN_SMOOTH:               # 도로 진입 직후 몇 m 는 그대로 둔다 - 램프 시작 모서리를
            des.append(t_in)              # 평활이 둥글게 할 자리를 남긴다 (교차로 출구 곡선과 겹치지 않게)
            continue
        des.append(min(ok, key=lambda c: abs(c - t_goal)) if ok else (des[-1] if des else t_in))
    step = abs(ss[1] - ss[0])

    chosen = None
    for slope in FIN_SLOPES:
        tp = [t_in]
        for k in range(1, len(ss)):
            dv = des[k] - tp[-1]
            tp.append(tp[-1] + max(-slope * step, min(slope * step, dv)))
        # 램프 모서리만 둥글게 - 첫 점(앞 교차로와 이어지는 자리)과 목표 차로 구간은 그대로 둔다
        # 창은 양쪽 대칭으로만 줄인다 - 한쪽만 줄이면 끝점 옆에서 경로가 옆으로 튄다
        sm = tp[:]
        for k in range(1, len(tp) - 1):
            hw = min(FIN_SMOOTH, k, len(tp) - 1 - k)
            sm[k] = sum(tp[k - hw:k + hw + 1]) / (2 * hw + 1)
        reach = next((k for k in range(len(sm))
                      if all(abs(sm[j] - des[j]) <= FIN_REACH for j in range(k, len(sm)))), None)
        if reach is not None and abs(s_end - ss[reach]) >= FIN_SETTLE and abs(sm[-1] - t_goal) <= FIN_REACH:
            chosen = (slope, sm, reach)
            break
    if chosen is None:
        return pts, ["!! 종료 차로 맞춤: 끝 도로 %s 가 짧아 기울기 %.2f 로도 종점 %.0f m 앞까지 xodr %+d 에 못 닿는다 - 안 맞춤"
                     % (rid, FIN_SLOPES[-1], FIN_SETTLE, tgt)]
    slope, sm, reach = chosen
    def _outside(k):
        sp = spans[k]
        if not sp:
            return True
        if not any(lo - 1e-6 <= sm[k] <= hi + 1e-6 for lo, hi in sp):      # 어느 주행차로에도 안 든다
            return True
        return not (min(lo for lo, _ in sp) + FIN_INSIDE <= sm[k]          # 같은 방향 차로 묶음
                    <= max(hi for _, hi in sp) - FIN_INSIDE)               # 가장자리에서 여유
    bad = [ss[k] for k in range(len(ss)) if _outside(k)]
    if bad:
        return pts, ["!! 종료 차로 맞춤: 옮기는 경로가 s %.1f~%.1f 에서 같은 방향 주행차로 밖으로 나간다 - 안 맞춤"
                     % (min(bad), max(bad))]

    geoms = net.roads[rid]
    tail = []
    for s, t in zip(ss, sm):
        x, y, _ = X.road_point(geoms, min(max(s, 0.0), rlen), t)
        tail.append((x, y))
    out = list(pts[:i_in])
    acc = out[-1][2] if out else 0.0
    last = out[-1] if out else None
    for x, y in tail:
        if last is not None:
            dd = math.hypot(x - last[0], y - last[1])
            if dd < 0.2:
                continue
            acc += dd
        out.append((x, y, acc))
        last = out[-1]
    k0 = next((k for k in range(len(sm)) if abs(sm[k] - t_in) > 0.05), 0)
    st0 = pts[i_in][2]
    rep.append("종료 차로 맞춤: road %s xodr %+d -> %+d%s, 횡 %.2f m" % (rid, cur, tgt, note, abs(t_goal - t_end)))
    rep.append("  차로 옮김 station 약 %.0f ~ %.0f (끝 도로 s %.1f ~ %.1f), 기울기 %.3f m/m, 종점 %.0f m 앞에 목표 차로 도착"
               % (st0 + abs(ss[k0] - s_in), st0 + abs(ss[reach] - s_in), ss[k0], ss[reach], slope, abs(s_end - ss[reach])))
    rep.append("  경로 길이 %.1f -> %.1f m" % (pts[-1][2], out[-1][2]))
    return out, rep


pts, _fin_rep = align_finish_lane(pts, waypoints[-1][1], waypoints[-1][2])
for _l in _fin_rep:
    print(_l)

with open(OUT, "w", newline="") as f:
    w = csv.writer(f)
    w.writerow(["simTime", "x", "y", "z", "heading", "speed", "traveled"])
    for x, y, t in pts:
        w.writerow(["0.000", "%.4f" % x, "%.4f" % y, "0.0", "0.0", "0.0", "%.2f" % t])
print("경로 %d점, 길이 %.0fm -> %s" % (len(pts), pts[-1][2], OUT))
print("시작 (%.1f, %.1f)  종점 (%.1f, %.1f)" % (pts[0][0], pts[0][1], pts[-1][0], pts[-1][1]))

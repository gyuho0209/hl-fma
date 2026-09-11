#!/usr/bin/env python3
"""종료선 점검 - 생성 경로의 끝 차로가 대회 CSV 마지막 seq 의 차로와 같은가 (읽기 전용).

  vtd check_finish data/course.csv                       # 경로는 data/course.route.csv
  vtd check_finish data/course.csv 다른경로.route.csv

왜 필요한가
  대회측 확정(2026-09-12): "종료 지점은 정지선 위 라바콘으로 표시. 후륜축이 두 라바콘
  사이의 종료선을 통과한 경우에만 완주 인정." 콘 간격은 보수적으로 '1개 차로 폭보다
  조금 넓다' 로 본다.
  그런데 경로 생성기는 끝 차로를 **앞 차로에서 이어지는 차로**로 고르고, 마지막 seq 의
  횡 위치는 보지 않는다. course 에서는 우리 종점이 마지막 seq 에서 옆으로 11.45 m
  떨어진 차로다. 이건 조용히 실패한다 - 주행은 정상으로 끝나고 '종점 도달' 도 찍히는데
  콘 밖으로 지나가 미완주가 된다. 주행 코드는 운영측 좌표를 모른다.

무엇을 보나
  1. 두 점을 **같은 도로의 같은 단면**에 투영해 차로를 비교한다.
     xodr lane id 는 laneSection 이 바뀌면 통째로 밀린다(route_lanes.py 설명). 그래서
     종료 단면 하나를 정하고 두 점을 거기서 잰다. 판정은 xodr id 가 같은가로 하되,
     '우측 주행차로부터의 순번' 도 같이 찍는다.
  2. 종료 단면은 경로 끝에서 거꾸로 훑어 처음 만나는 **교차로가 아닌 도로**다.
     경로 끝은 대개 교차로 경계(정지선 0.15 m 뒤)라, 교차로 연결도로를 잡으면 차로
     번호가 의미가 없다. 도로 선택은 route_lanes.pick_road 를 그대로 쓴다 - 차로표와
     같은 기준으로 판정해야 둘이 어긋나지 않는다.
  3. seq 가 차로 경계 0.5 m 안이면 '애매하다' 로 경고한다. 단 그 경계 너머가 같은 방향
     주행차로일 때만이다 - 너머가 중앙선(반대 차로)이나 차도 끝이면 콘이 설 다른 차로가 없다.
     (2026-09-12 course: seq 가 중앙선 0.40 m 안이지만 옆에 같은 방향 차로가 없다.)
  4. 진행 방향으로 종료선을 넘는 여유도 같이 본다. 주행은 뒷축이 경로 끝을 2.0 m
     지나야 도달로 보고 제동해, 경로 끝 너머 약 2.9 m 에 선다 (2026-09-12 실측 2.86 /
     2.89 m). 마지막 seq 가 그보다 앞이면 종료선을 못 넘는다.

종료 코드: 0 = 차로 일치, 3 = 불일치 또는 판정 불가(눈으로 볼 것), 1 = 입력 오류.
주행 코드와 경로 파일은 읽기만 한다.
"""
import csv
import math
import os
import sys

from vtd_tools import paths
from vtd_tools import route_lanes as RL
from vtd_tools import xodr_signals as X
from vtd_tools.xodr_graph import Net

REACH = 2.9        # m, 뒷축이 경로 끝 너머 서는 거리 (GOAL_PAST 2.0 + 제동, 2026-09-12 실측)
BACK_SCAN = 25.0   # m, 종료 단면을 찾으려고 경로 끝에서 거꾸로 훑는 거리
EDGE = 0.5         # m, 차로 경계에서 이만큼 안이면 '경계 부근' 으로 따로 알린다
STOP_NEAR = 15.0   # m, 경로 끝 이 안의 정지선을 종료선으로 본다


def load_route(p):
    """drive_ego_route.load_path 와 같은 규칙 - 0.5 m 이내 점은 버린다. 주행이 쓰는 종점과 같아야 한다."""
    pts = [(float(r["x"]), float(r["y"]), float(r["traveled"])) for r in csv.DictReader(open(p))]
    if len(pts) < 2:
        sys.exit("경로 점이 너무 적다: %s" % p)
    out = [pts[0]]
    for q in pts[1:]:
        if math.hypot(q[0] - out[-1][0], q[1] - out[-1][1]) > 0.5:
            out.append(q)
    return out


def lane_table(net, rid, s):
    """단면 s 의 driving 차로 전부: {lid: (중심 t, 폭, 하한, 상한)}"""
    s0, lanes = net.section_at(rid, s)
    out = {}
    for lid, info in lanes.items():
        if int(lid) == 0 or info["type"] != "driving":
            continue
        c = net.lane_center_t(rid, lid, s)
        w = net.lane_width(info, s - s0)
        if w <= 0.05:
            continue
        out[int(lid)] = (c, w, c - w / 2.0, c + w / 2.0)
    return out


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("-")]
    if not args:
        sys.exit(__doc__)
    wp_path = args[0] if os.path.isfile(args[0]) else paths.find(args[0])
    if not os.path.isfile(wp_path):
        sys.exit("대회 CSV 가 없다: %s" % args[0])
    base = os.path.join(os.path.dirname(os.path.abspath(wp_path)),
                        os.path.basename(wp_path)[:-4] if wp_path.endswith(".csv") else os.path.basename(wp_path))
    route_path = paths.find(args[1]) if len(args) > 1 else base + ".route.csv"
    if not os.path.isfile(route_path):
        sys.exit("경로 파일이 없다: %s  (먼저 run_course.sh 로 만들 것)" % route_path)

    wps = sorted((int(r["seq"]), float(r["x"]), float(r["y"])) for r in csv.DictReader(open(wp_path)))
    if not wps:
        sys.exit("waypoint 가 없다: %s" % wp_path)
    seq_n, sx, sy = wps[-1]

    route = load_route(route_path)
    gx, gy, glen = route[-1]
    gh = math.atan2(gy - route[-2][1], gx - route[-2][0])
    along = (sx - gx) * math.cos(gh) + (sy - gy) * math.sin(gh)
    lat = -(sx - gx) * math.sin(gh) + (sy - gy) * math.cos(gh)

    print("종료선 점검 (읽기 전용)")
    print("  대회 CSV  %s   마지막 seq %d (%.2f, %.2f)" % (wp_path, seq_n, sx, sy))
    print("  생성 경로 %s   종점 (%.2f, %.2f), 길이 %.1f m" % (route_path, gx, gy, glen))
    print("  마지막 seq 는 우리 종점 기준  진행방향 %+.2f m / 횡 %+.2f m (+ 가 왼쪽)" % (along, lat))

    # ---- 진행방향: 종료선을 넘는가 ----
    bad = []
    margin = REACH - along
    print()
    print("[진행방향] 뒷축은 우리 종점 너머 약 %.1f m 에 선다 -> 마지막 seq 너머 %+.2f m" % (REACH, margin))
    if margin < 0.5:
        bad.append("뒷축이 마지막 seq 를 %.2f m 밖에 못 넘는다 (종료선을 못 넘을 수 있다)" % margin)
    stops_p = base + ".route.stops.csv" if len(args) < 2 else route_path[:-4] + ".stops.csv"
    if os.path.isfile(stops_p):
        near = [float(r["station"]) for r in csv.DictReader(open(stops_p))
                if abs(float(r["station"]) - glen) <= STOP_NEAR]
        if near:
            st = max(near)
            print("  경로 끝 근처 정지선 station %.2f -> 뒷축 최종 위치는 그 선 너머 약 %+.2f m"
                  % (st, glen - st + REACH))
        else:
            print("  경로 끝 ±%.0f m 안에 정지선이 없다 - 대회측 설명(종료선=정지선)과 다르다. 확인할 것." % STOP_NEAR)
    else:
        print("  (정지선 표 %s 가 없어 정지선 대조는 건너뛴다)" % os.path.basename(stops_p))

    # ---- 횡: 같은 차로인가 ----
    xodr = str(X.DEFAULT_XODR)
    net = Net(xodr)
    is_junction = RL.load_junction_flag(xodr)
    roads, _ = X.load_roads(xodr)
    samples, grid = RL.build_grid(roads)

    pick = None
    for i in range(len(route) - 1, -1, -1):
        px, py, st = route[i]
        if glen - st > BACK_SCAN:
            break
        cands = RL.snap_candidates(samples, grid, px, py)
        if not cands:
            continue
        best, how, _amb = RL.pick_road(net, is_junction, cands, px, py)
        if how == "plain":
            j = max(0, i - RL.HDG_K)
            rh = math.atan2(route[i][1] - route[j][1], route[i][0] - route[j][0]) if i > j else gh
            pick = (best, st, rh)
            break
    print()
    if pick is None:
        print("!! 경로 끝 %.0f m 안에 교차로가 아닌 도로가 없다 - 차로 판정 불가. 눈으로 볼 것." % BACK_SCAN)
        return finish(bad + ["차로 판정 불가"])

    (_, _, rid, _, _), st_pick, rh = pick
    rsm = [sm for sm in samples if sm[2] == rid]
    rlen = net.length.get(rid, 0.0)

    def on_road(px, py):
        """rid 기준선에 투영: (s, t). s 는 도로 범위로 자른다 - 교차로 안 점은 도로 끝 단면에서 잰다."""
        sm = min(rsm, key=lambda q: (q[0] - px) ** 2 + (q[1] - py) ** 2)
        h = sm[4]
        u = (px - sm[0]) * math.cos(h) + (py - sm[1]) * math.sin(h)
        t = -(px - sm[0]) * math.sin(h) + (py - sm[1]) * math.cos(h)
        return min(max(sm[3] + u, 0.0), max(rlen - 1e-3, 0.0)), t, h

    s_g, t_g, h_road = on_road(gx, gy)
    s_q, t_q, _ = on_road(sx, sy)
    d = 1 if math.cos(rh - h_road) >= 0 else -1

    edge_real = [None]

    def which(s, t):
        edge_real[0] = None
        tab = lane_table(net, rid, s)
        same_dir = [l for l in tab if (l < 0) == (d > 0)]
        order = sorted(same_dir, key=lambda l: tab[l][0], reverse=(d < 0))   # 운전석 우측 -> 좌측
        inside = [l for l, v in tab.items() if v[2] - 1e-6 <= t <= v[3] + 1e-6]
        if inside:
            l = inside[0]
            edge = min(t - tab[l][2], tab[l][3] - t)
            # 가까운 경계 너머가 같은 방향 주행차로일 때만 '애매하다' 로 친다. 너머가 중앙선
            # (반대 방향 차로)이거나 차도 끝이면 콘이 설 다른 차로가 없어 애매할 것이 없다.
            near_b = tab[l][2] if (t - tab[l][2]) <= (tab[l][3] - t) else tab[l][3]
            nb = [k for k in same_dir if k != l and
                  (abs(tab[k][3] - near_b) < 0.05 or abs(tab[k][2] - near_b) < 0.05)]
            if not nb:
                edge = max(edge, EDGE)       # 경계 부근 경고 대상에서 뺀다 (거리 표시는 아래에서 따로)
                edge_real[0] = min(t - tab[l][2], tab[l][3] - t)
        else:
            l = min(tab, key=lambda k: min(abs(t - tab[k][2]), abs(t - tab[k][3])))
            edge = -min(abs(t - tab[l][2]), abs(t - tab[l][3]))
        k = (order.index(l) + 1) if l in order else None
        return l, k, len(order), edge, tab[l][1], (l in same_dir), edge_real[0]

    lg = which(s_g, t_g)
    lq = which(s_q, t_q)

    def desc(name, s, t, w):
        l, k, n, edge, width, same, er = w
        pos = ("우측부터 %d번째 / %d차로" % (k, n)) if k else "반대 방향 차로"
        if er is not None:
            where = "중앙선·차도 끝까지 %.2f m (너머에 같은 방향 차로 없음)" % er
        else:
            where = ("경계까지 %.2f m" % edge) if edge >= 0 else ("주행차로 밖 %.2f m" % -edge)
        return "  %-10s road %s s %.1f  t %+.2f  ->  xodr lane %+d (%s, 폭 %.2f, %s)" % (
            name, rid, s, t, l, pos, width, where)

    print("[차로] 종료 단면: road %s (교차로 아님, 경로 station %.1f 에서 잡음, 진행 %s 방향)"
          % (rid, st_pick, "+s" if d > 0 else "-s"))
    print(desc("우리 종점", s_g, t_g, lg))
    print(desc("마지막 seq", s_q, t_q, lq))

    if lq[0] != lg[0]:
        n_off = abs((lq[1] or 0) - (lg[1] or 0)) if (lq[1] and lg[1]) else None
        bad.append("종료선 차로 불일치: 우리 xodr %+d / seq xodr %+d%s, 횡 %.2f m"
                   % (lg[0], lq[0], (" (%d개 차로 차이)" % n_off) if n_off else "", abs(t_q - t_g)))
        if not lq[5]:
            bad.append("마지막 seq 가 우리 진행 방향 차로가 아니다 (반대 방향 또는 중앙선 부근)")
    elif 0 <= lq[3] < EDGE:
        bad.append("같은 차로지만 seq 가 옆 같은 방향 차로와의 경계 %.2f m 안이다 - 콘 위치가 애매하다" % lq[3])
    if lq[3] < 0:
        bad.append("마지막 seq 가 주행차로 밖이다 (%.2f m) - 콘이 어느 차로에 설지 모른다" % -lq[3])
    return finish(bad)


def finish(bad):
    print()
    if not bad:
        print("== OK - 종료선을 넘고, 끝 차로가 마지막 seq 와 같은 차로다.")
        return 0
    bar = "!" * 72
    print(bar)
    print("!! 종료선 경고 - 이대로 달리면 '종점 도달' 은 찍히지만 콘 밖으로 지나 미완주일 수 있다")
    for b in bad:
        print("!!   - %s" % b)
    print("!!   주행 코드는 운영측 종료 좌표를 모른다. 주행 중에는 아무 경고도 안 뜬다.")
    print("!!   -> 운영측에 종료 콘이 어느 차로(정지선 어느 구간)에 서는지 확인할 것.")
    print(bar)
    return 3


if __name__ == "__main__":
    sys.exit(main())

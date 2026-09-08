#!/usr/bin/env python3
"""
연습용 코스(waypoint CSV)를 고정 맵에서 만든다.  ** 대회 당일에는 쓰지 않는다. **

  vtd gen_course --seed 7                                 # data/gen_7.csv (+ .json)
  vtd gen_course --seed 7 --n 5 --min-m 600 --max-m 900   # gen_7..gen_11
  vtd gen_course --seed 7 --start-road 30 --min-junctions 4
  vtd map_block --start 30 --hops 12                      # 프롬프트용 [고정 맵] 블록

출력은 대회가 주는 것과 같은 형식(seq,x,y)이라 그대로 다음 단계에 넣을 수 있다:

  scripts/run_course.sh data/gen_7.csv 7.9

무엇에 쓰나
  대회 CSV 는 당일에 받는다. 그전까지 주행 코드를 시험할 코스가 손으로 만든 몇 개뿐이라
  좌회전·긴 코스·정지선 많은 코스를 골고루 못 본다. 맵은 고정이므로 seed 만 바꿔 뽑는다.

좌표는 계산하지 않는다 - 조회만 한다
  waypoint 좌표는 전부 map_block.nodes() 가 만든 **노드 테이블에서 가져온다.**
  보간·추정을 하지 않고, 표에 적힌 문자열(x_s/y_s)을 그대로 CSV/JSON 에 쓴다.
  그래서 `vtd map_block` 이 낸 표와 여기서 낸 좌표가 문자 단위로 같다.

결정론 - 난수를 쓰지 않는다
  후보를 정렬한 뒤 인덱스를 이 식으로 고른다.

      index = (seed + step_index + backtrack_count) mod 후보수

  backtrack_count 는 되돌아간 뒤 같은 선택을 반복하지 않으려고 더한다(백트래킹이
  없으면 0 이라 `(seed + step_index) mod 후보수` 와 같다). 같은 seed + 같은 맵이면
  파일이 바이트 단위로 같다. 실패도 똑같이 재현된다.

종료 조건
  누적 길이가 [min_m, max_m] 에 **진입하는 즉시** 도로 끝에서 끝낸다.
  도로 중간에서 자르지 않으므로 모든 waypoint 가 노드 테이블의 한 행이다.
  교차로 내부 연결도로에서는 시작하지도 끝내지도 않는다.

waypoint 를 어디에 찍나
  기본은 교차로가 아닌 도로마다 그 한가운데(pos=m). 교차로 내부에는 안 찍는다
  (도로가 겹쳐 있어 snap() 이 어느 도로에 붙일지 정해지지 않는다).
  --sparse 는 대회 CSV 모양대로 교차로 진입(pos=b)/진출(pos=a) 쌍만 찍는데,
  그만큼 사이가 멀어 재현이 어긋나기 쉽다 (실측 seed 100~107: 기본 8/8, --sparse 5/8).

실패 코드
  백트래킹으로 복구를 시도한다 (기본 10회, --max-backtracks 로 조절)
    F1  막다른 도로   후속 도로가 아예 없다
    F2  후보 소진     후속은 있으나 전부 이미 지났거나 이 지점에서 이미 골랐다
    F4  길이 초과     이 도로를 끝까지 타면 max_m 을 넘는데, 여기서 끝낼 수도 없다
  하드 실패 - CSV 를 만들지 않고 JSON 만 낸다
    F3  중복 코스     --n 배치 안에서 앞서 만든 코스와 도로열이 같다
    F5  탐색 소진     백트래킹 한도를 넘었거나, 시작점까지 후퇴했는데 후보가 없다
    F6  입력 결함     생성 전 선검사에서 걸렸다
    F7  맵 결함       맵을 못 읽거나, 지정한 시작 도로가 없거나 주행 차선이 없다
    F8  재현/검증 실패 만든 waypoint 를 run_course.sh 와 같은 방식으로 다시 이어보니
                      조건을 벗어나거나, 자체 검증 체크리스트에서 걸렸다

  F1/F2/F4/F5/F6 은 규약 원문에 있는 코드다. F3/F7/F8 은 원문에 번호만 있고 뜻이
  없어서 이 도구를 만들며 붙였다. 뜻을 바꾸려면 이 표와 아래 코드만 고치면 된다.

왜 재현 검증(F8)을 하나
  이 도구가 만드는 건 waypoint 몇 개뿐이고, 실제 주행 경로는 make_route_seq 가
  waypoint 사이를 최단경로로 이어서 만든다. 워크가 3011 m 를 돌아왔어도 최단경로가
  지름길로 질러가면 재현 경로는 훨씬 짧고, waypoint 가 엉뚱한 도로에 붙으면 훨씬 길다
  (실측 8093 m). 그래서 "만들었다" 로 끝내지 않고 make_route_seq 와 같은 방식으로
  다시 이어서 길이와 waypoint 이탈을 재고, 조건을 벗어나면 CSV 를 아예 쓰지 않는다.
  (아래 reproduce() 는 make_route_seq.py 의 본문을 그대로 옮긴 것이다.
   make_route_seq 는 모듈 최상단에서 실행되는 스크립트라 import 할 수 없다.
   ** 둘 중 하나를 고치면 다른 하나도 같이 고쳐야 한다. **)

출력
  [A] 경로 JSON   <파일>.json  (route_id / road_sequence / waypoints)
  [B] 선택 로그   stderr + 같은 .json 의 "selection_log"
  [C] 검증 결과   stderr + 같은 .json 의 "checks"
  stdout 은 status(OK/PARTIAL/FAILED/INVALID_INPUT) JSON 하나만 낸다.
"""
import csv
import json
import math
import sys

from vtd_tools import map_block
from vtd_tools import paths
from vtd_tools import xodr_graph

MAX_BACKTRACKS = 10     # 회, 규약 기본값
MAX_STEPS      = 400    # 도로, 무한 워크 방지
MIN_START_M    = 20.0   # m, 이보다 짧은 도로는 시작점으로 쓰지 않는다
WP_MIN_GAP_M   = 2.0    # m, 이보다 가까운 연속 waypoint 는 하나로 친다
WP_TOL_M       = 5.0    # m, 재현 경로에서 waypoint 가 이보다 멀면 F8 (run_course.sh 점검과 같은 값)


def rid_key(rid):
    return map_block.rid_key(rid)


def junction_roads(net):
    """교차로 내부 연결도로 집합. 여기서는 코스를 시작하지도 끝내지도 않는다."""
    out = set()
    for conns in net.junction.values():
        for _inc, conn, _cp in conns:
            out.add(conn)
    return out


def nid(node):
    """인접 리스트 표기 (map_block 과 같다): 12+ / 12-"""
    return "%s%s" % (node[0], "+" if node[1] > 0 else "-")


def lane_nodes(net, table, rid, d, pos):
    """
    노드 테이블에서 (도로, 방향, 위치) 의 차선별 노드를 꺼낸다.
    좌표가 **제 도로에 다시 붙는** 것만 남긴다.

    왜 거르나
      차선 중심은 기준선에서 1~2 m 옆인데, snap() 은 기준선만 본다. 교차로처럼
      도로가 겹친 곳에서는 그 점이 옆 도로에 붙어, make_route_seq 가 거기서 출발해
      한 바퀴 돌아온다 (실측: 워크 3011 m 가 재현 8093 m).
    """
    out = []
    for r in table.get((rid, d, pos), []):
        got = net.snap(r["x"], r["y"])
        if got and got[0] == rid:
            out.append(r)
    return out


def start_pool(net, table, junc, only=None):
    """시작점 후보 (road, 방향). 교차로 내부·짧은 도로·막다른 방향·노드 없는 곳은 뺀다."""
    out = []
    for rid in sorted(net.length, key=rid_key):
        if only is not None and rid != only:
            continue
        if rid in junc or net.length[rid] < MIN_START_M:
            continue
        for d in (1, -1):
            if not net.successors((rid, d)):
                continue
            if not lane_nodes(net, table, rid, d, "a"):
                continue
            out.append((rid, d))
    return out


# ---------------------------------------------------------------- 워크

def walk(net, junc, seed, cfg):
    """규약대로 결정론 워크 + 백트래킹. 성공하면 {"ok":True,...}, 아니면 실패 dict."""
    pool = cfg["pool"]
    path = [pool[seed % len(pool)]]
    tried = [set()]                 # tried[i] = path[i] 에서 이미 골라 본 후보
    cum = [0.0]                     # cum[i] = path[i] 에 들어서기까지 누적 길이
    bt = 0
    steps = 0
    log, dead = [], []
    hit = {"F1": 0, "F2": 0, "F4": 0}
    best = [0.0]                    # 탐색 중 실제로 도달한 최대 길이

    log.append("step 0 (시작 road): 후보 %d개 중 index=(seed %d) mod %d = %d -> %s"
               % (len(pool), seed, len(pool), seed % len(pool), nid(path[0])))

    def cands():
        """(전체 후보, 쓸 수 있는 후보, 제외 사유) - 로그에 그대로 적는다."""
        vis = {r for r, _ in path[:-1]}
        raw = sorted({m for m in net.successors(path[-1]) if m[0] in net.length},
                     key=lambda n: (rid_key(n[0]), -n[1]))
        drop = []
        keep = []
        for m in raw:
            if not cfg["revisit"] and m[0] in vis:
                drop.append("%s(재방문)" % nid(m))
            elif m in tried[-1]:
                drop.append("%s(이미 선택)" % nid(m))
            else:
                keep.append(m)
        return raw, keep, drop

    def junctions(p):
        return sum(1 for r, _ in p if r in junc)

    def back():
        """한 단계 후퇴. 남은 후보가 생기면 True, 시작점까지 갔는데 없으면 False."""
        nonlocal bt
        while len(path) > 1:
            if bt >= cfg["max_bt"]:
                log.append("BT 한도 %d 회를 다 썼다 - 중단" % cfg["max_bt"])
                return False
            bt += 1
            path.pop()
            tried.pop()
            cum.pop()
            _raw, keep, _drop = cands()
            log.append("BT#%d: step %d 에서 후퇴, 제외=%s, 남은 후보=%s"
                       % (bt, len(path), sorted(nid(m) for m in tried[-1]) or "없음",
                          [nid(m) for m in keep] or "없음"))
            if keep:
                return True
        return False

    while True:
        if steps >= MAX_STEPS:
            return fail("F5", "step 한도 %d 를 넘었다" % MAX_STEPS,
                        seed, steps, bt, path, dead, log, hit, best[0])
        i = len(path) - 1
        rid, _d = path[i]
        total = cum[i] + net.length[rid]
        best[0] = max(best[0], total)

        if rid not in junc and cfg["min_m"] <= total <= cfg["max_m"]:
            nj = junctions(path)
            if nj >= cfg["min_junctions"]:
                log.append("step %d: 누적 %.0f m 가 [%.0f, %.0f] 에 들었다 (교차로 %d회) - 종료"
                           % (len(path), total, cfg["min_m"], cfg["max_m"], nj))
                return {"ok": True, "path": list(path), "walk_m": total, "cum_last": cum[i],
                        "junctions": nj, "steps": steps, "backtracks": bt,
                        "log": log, "dead": dead}
            log.append("step %d: 길이는 맞지만 교차로가 %d회뿐이다 (요구 %d) - 계속"
                       % (len(path), nj, cfg["min_junctions"]))

        raw, keep, drop = cands()
        why = None
        if not raw:
            why = ("F1", "도로 %s 가 막다른 길이다" % nid(path[i]))
        elif total > cfg["max_m"]:
            why = ("F4", "도로 %s 를 다 타면 %.0f m 로 상한 %.0f m 를 넘는다"
                         % (nid(path[i]), total, cfg["max_m"]))
        elif not keep:
            why = ("F2", "도로 %s 에서 남은 후보가 없다 (제외 %s)"
                         % (nid(path[i]), ", ".join(drop)))
        if why:
            hit[why[0]] += 1
            dead.append("%s(%s)" % (nid(path[i]), why[0]))
            log.append("step %d: %s %s" % (len(path), why[0], why[1]))
            if not back():
                return fail("F5", why[1] + " - 백트래킹으로도 풀리지 않았다",
                            seed, steps, bt, path, dead, log, hit, best[0])
            continue

        k = (seed + len(path) + bt) % len(keep)
        pick = keep[k]
        log.append("step %d: road=%s 후보 %s%s  index=(seed %d + step %d + bt %d) mod %d = %d -> %s"
                   % (len(path), nid(path[i]), [nid(m) for m in raw],
                      (" (제외 %s -> %s)" % (", ".join(drop), [nid(m) for m in keep])) if drop else "",
                      seed, len(path), bt, len(keep), k, nid(pick)))
        tried[i].add(pick)
        cum.append(total)
        path.append(pick)
        tried.append(set())
        steps += 1


def fail(code, reason, seed, steps, bt, path, dead, log, hit, best=0.0):
    return {"ok": False, "code": code, "reason": reason, "seed": seed,
            "steps": steps, "backtracks": bt, "roads": [nid(n) for n in path],
            "dead": dead, "log": log, "hit": hit, "best_m": best}


# ---------------------------------------------------------------- waypoint

def waypoint_groups(net, table, junc, path, sparse):
    """
    waypoint 자리마다 '그 자리에 쓸 수 있는 노드 후보(차선별)' 목록을 만든다.
    차선은 나중에 재현 경로를 보고 고른다 (pick_lanes).

    돌려주는 것: (그룹 목록, 자리를 못 잡은 도로 목록, 종점 위치 pos)
    """
    groups, missed = [], []

    def grab(i, pos):
        rid, d = path[i]
        got = lane_nodes(net, table, rid, d, pos)
        if not got:
            missed.append("%s:%s" % (nid(path[i]), pos))
        return got

    first = grab(0, "a")
    if not first:
        return [], missed, None
    groups.append(first)

    for i in range(1, len(path) - 1):
        prev_j = path[i - 1][0] in junc
        this_j = path[i][0] in junc
        if not sparse:
            if this_j:
                continue
            got = grab(i, "m")
        elif this_j and not prev_j:                  # 교차로 진입 - 직전 도로의 끝
            got = grab(i - 1, "b")
        elif prev_j and not this_j:                  # 교차로 진출 - 이 도로의 앞
            got = grab(i, "a")
        else:
            continue
        if got:
            groups.append(got)

    # 종점은 도로 끝(b)이 제일 좋지만, 교차로 바로 앞이라 제 도로에 안 붙는 경우가 있다.
    # 그럴 때는 m -> a 로 물러난다. 물러난 만큼 길이가 줄므로 walk_m 을 다시 잰다(make_one).
    last, end_pos = None, None
    for pos in ("b", "m", "a"):
        got = grab(len(path) - 1, pos)
        if got:
            last, end_pos = got, pos
            break
    if not last:
        return [], missed, None
    groups.append(last)
    return groups, missed, end_pos


def pick_lanes(net, groups, pts=None):
    """
    자리마다 차선을 하나 고른다.
    pts(재현 경로)가 있으면 **그 경로에 가장 가까운 차선**을 고른다. 차선이 여러 개인
    도로에서 우리가 안쪽 차선을 찍고 make_route_seq 가 바깥 차선을 고르면 waypoint 가
    10 m 넘게 뜬 것으로 잡힌다(실측 12.6 m, 허용 5 m). 경로를 앞에서부터 훑으면서
    직전 자리가 잡은 지점 뒤에서만 찾아, 경로가 자기 자신과 교차해도 앞으로 되돌아가지
    않는다. 고르는 것은 어디까지나 **노드 테이블의 행**이라 좌표를 새로 만들지 않는다.
    """
    inner = lambda g: sorted(g, key=lambda r: (abs(r["lane_id"]), r["lane_id"]))[0]
    if pts is None:
        return [inner(g) for g in groups]

    out, lo = [], 0
    for g in groups:
        best = None
        for r in g:
            bi, bd = None, None
            for i in range(lo, len(pts)):
                d2 = (pts[i][0] - r["x"]) ** 2 + (pts[i][1] - r["y"]) ** 2
                if bd is None or d2 < bd:
                    bd, bi = d2, i
            if bi is None:
                continue
            if best is None or bd < best[0]:
                best = (bd, bi, r)
        if best is None:
            out.append(inner(g))
            continue
        out.append(best[2])
        lo = best[1]
    return out


def thin(rows):
    """너무 붙은 waypoint 를 솎는다. 시작점과 종점은 반드시 남긴다."""
    if len(rows) <= 2:
        return list(rows), 0
    out, dropped = [rows[0]], 0
    for r in rows[1:-1]:
        if math.hypot(r["x"] - out[-1]["x"], r["y"] - out[-1]["y"]) < WP_MIN_GAP_M:
            dropped += 1
            continue
        out.append(r)
    out.append(rows[-1])
    return out, dropped


# ---------------------------------------------------------------- 재현 검증

def reproduce(net, rows):
    """make_route_seq.py 본문과 같은 절차. (경로점, 도로열) 또는 (None, 사유)."""
    full = []
    for i in range(len(rows) - 1):
        a, b = rows[i], rows[i + 1]
        got = xodr_graph.route_between(net, a["x"], a["y"], b["x"], b["y"])
        if not got:
            sa, sb = net.snap(a["x"], a["y"]), net.snap(b["x"], b["y"])
            return None, ("seq %d -> %d 사이에 도로 연결이 없다 (각각 도로 %s, %s 에 붙었다)"
                          % (i + 1, i + 2, sa[0] if sa else "없음", sb[0] if sb else "없음"))
        leg, _cost = got
        if full and full[-1] == leg[0]:
            full.extend(leg[1:])
        else:
            full.extend(leg)
    sa, sb = net.snap(rows[0]["x"], rows[0]["y"]), net.snap(rows[-1]["x"], rows[-1]["y"])
    s_from = sa[1] if sa and sa[0] == full[0][0] else None
    s_to = sb[1] if sb and sb[0] == full[-1][0] else None
    pts = net.centerline(full, s_from=s_from, s_to=s_to)
    if len(pts) < 10:
        return None, "중심선이 %d 점밖에 안 나온다" % len(pts)
    return (pts, full), None


def checklist(net, table, rows, path, pts, cfg, walk_m):
    """[C] 자체 검증. 하나라도 걸리면 출력하지 않는다."""
    out = []

    known = {r["node_id"]: r for r in table["_all"]}
    bad = [r["node_id"] for r in rows if r["node_id"] not in known]
    out.append(("모든 node_id / road_id 가 맵에 있는가",
                not bad and all(r["road_id"] in net.length for r in rows),
                "없는 node_id: %s" % bad if bad else "노드 %d개 전부 확인" % len(rows)))

    same = [r for r in rows
            if known.get(r["node_id"]) is not None
            and (known[r["node_id"]]["x_s"], known[r["node_id"]]["y_s"]) != (r["x_s"], r["y_s"])]
    out.append(("x, y 가 노드 테이블 값과 문자 그대로 같은가", not same,
                "어긋난 노드: %s" % [r["node_id"] for r in same] if same
                else "계산값 혼입 없음"))

    broken = [(nid(path[i]), nid(path[i + 1])) for i in range(len(path) - 1)
              if path[i + 1] not in net.successors(path[i])]
    out.append(("road_sequence 의 인접 쌍이 전부 인접 리스트에 있는가", not broken,
                "끊긴 곳: %s" % broken if broken else "%d 개 쌍 전부 확인" % (len(path) - 1)))

    length = pts[-1][2]
    ok_len = cfg["min_m"] <= length <= cfg["max_m"] and cfg["min_m"] <= walk_m <= cfg["max_m"]
    out.append(("총 길이가 [min_m, max_m] 안인가", ok_len,
                "워크 %.0f m / 재현 %.0f m (범위 %.0f~%.0f)"
                % (walk_m, length, cfg["min_m"], cfg["max_m"])))

    worst = 0.0
    for r in rows:
        worst = max(worst, min(math.hypot(px - r["x"], py - r["y"]) for px, py, _ in pts))
    out.append(("waypoint 가 재현 경로에서 %.0f m 안인가" % WP_TOL_M, worst <= WP_TOL_M,
                "최대 이탈 %.2f m" % worst))

    return out, length, worst


# ---------------------------------------------------------------- 제안

def suggest(res, cfg, seed, extra=()):
    """탐색 로그에 실제로 남은 것만 적는다. 일반론은 쓰지 않는다."""
    out = list(extra)
    hit = res.get("hit") or {}
    best = res.get("best_m") or 0.0
    if best and best < cfg["min_m"]:
        out.append("이 탐색이 실제로 도달한 최대 길이는 %.0f m 다."
                   " --min-m 을 %.0f -> %.0f 이하로 낮추면 이 가지에서 코스가 나온다"
                   % (best, cfg["min_m"], best))
    if hit.get("F4"):
        out.append("상한에 걸린 지점이 %d 곳이다. --max-m 을 %.0f -> %.0f 로 올리거나"
                   " --min-m 을 낮추면 그 가지가 열린다"
                   % (hit["F4"], cfg["max_m"], cfg["max_m"] * 1.5))
    if hit.get("F2") and not cfg["revisit"]:
        out.append("후보 소진이 %d 번 났다. --allow-revisit 로 같은 도로 재방문을 허용하면"
                   " 순환으로 길이를 확보할 수 있다" % hit["F2"])
    if hit.get("F1"):
        out.append("막다른 도로를 %d 번 만났다. --start-road 로 다른 곳에서 출발하면 피할 수 있다"
                   % hit["F1"])
    if cfg["min_junctions"] and res.get("code") == "F5":
        out.append("--min-junctions %d 를 낮추면 길이 조건에 먼저 걸린 가지에서 끝낼 수 있다"
                   % cfg["min_junctions"])
    if res.get("backtracks", 0) >= cfg["max_bt"]:
        out.append("백트래킹 %d 회를 다 썼다. --max-backtracks %d 로 늘리면 더 파본다"
                   % (res["backtracks"], cfg["max_bt"] * 3))
    out.append("다른 seed: --seed %d (지금 seed 는 step %d, 백트래킹 %d 회에서 막혔다)"
               % (seed + 1, res.get("steps", 0), res.get("backtracks", 0)))
    return out


def explored(res, path=None):
    return {"steps_attempted": res.get("steps", 0), "backtracks": res.get("backtracks", 0),
            "roads_visited": [nid(n) for n in path] if path else res.get("roads", []),
            "dead_ends": res.get("dead", [])}


# ---------------------------------------------------------------- 한 코스

def make_one(net, table, junc, seed, index, cfg, seen_paths):
    res = walk(net, junc, seed, cfg)
    for line in res["log"]:
        print("    " + line, file=sys.stderr)
    if not res["ok"]:
        return {"failure_code": res["code"], "seed": seed, "reason": res["reason"],
                "explored": explored(res), "suggestions": suggest(res, cfg, seed)}

    key = tuple(res["path"])
    if key in seen_paths:
        return {"failure_code": "F3", "seed": seed,
                "reason": "seed %d 가 만든 코스와 도로열이 같다" % seen_paths[key],
                "explored": explored(res, res["path"]),
                "suggestions": ["seed 를 %d 이상 띄운다" % (seed + 2),
                                "--start-road 로 출발 도로를 바꾼다"]}

    groups, missed, end_pos = waypoint_groups(net, table, junc, res["path"], cfg["sparse"])
    if missed:
        print("    노드가 없어 건너뛴 자리: %s" % ", ".join(missed), file=sys.stderr)
    if len(groups) < 2:
        return {"failure_code": "F7", "seed": seed,
                "reason": "waypoint 자리가 %d 개뿐이다 (%s 에 쓸 수 있는 노드가 없다)"
                          % (len(groups), ", ".join(missed) or "?"),
                "explored": explored(res, res["path"]),
                "suggestions": ["--start-road 로 다른 도로에서 출발한다"]}

    if end_pos != "b":                               # 종점을 물렸으면 길이를 다시 잰다
        rid, d = res["path"][-1]
        s_end = groups[-1][0]["s"]
        res["walk_m"] = res["cum_last"] + (s_end if d > 0 else net.length[rid] - s_end)
        print("    종점 노드를 %s 위치로 물렸다 (도로 끝에서 제 도로에 안 붙는다)."
              " 길이 %.0f m 로 다시 계산" % (end_pos, res["walk_m"]), file=sys.stderr)

    rows = pick_lanes(net, groups)                   # 1차: 안쪽 차선
    got, why = reproduce(net, rows)
    if got:
        rows = pick_lanes(net, groups, got[0])       # 2차: 재현 경로에 가장 가까운 차선
        got, why = reproduce(net, rows)
    rows, dropped = thin(rows)
    if dropped:
        print("    waypoint %d 개가 %.1f m 안에 붙어 있어 합쳤다" % (dropped, WP_MIN_GAP_M),
              file=sys.stderr)
    if len(rows) < 2:
        return {"failure_code": "F7", "seed": seed, "reason": "waypoint 가 %d 개뿐이다" % len(rows),
                "explored": explored(res, res["path"]), "suggestions": []}
    if got and dropped:
        got, why = reproduce(net, rows)              # 솎은 뒤로 다시 잰다

    if not got:
        extra = []
        if cfg["sparse"]:
            extra.append("--sparse 를 빼면 교차로가 아닌 도로마다 waypoint 를 찍는다."
                         " 실측(seed 100~107)으로 --sparse 는 8개 중 5개, 기본은 8개 전부 통과했다")
        return {"failure_code": "F8", "seed": seed, "reason": "재현 실패: " + why,
                "explored": dict(explored(res, res["path"]), waypoints=len(rows),
                                 walk_m=round(res["walk_m"], 1)),
                "suggestions": suggest(res, cfg, seed, extra)}

    pts, full = got
    checks, length, worst = checklist(net, table, rows, res["path"], pts, cfg, res["walk_m"])
    for name, ok, note in checks:
        print("    [%s] %s - %s" % ("O" if ok else "X", name, note), file=sys.stderr)
    if not all(ok for _n, ok, _t in checks):
        extra = []
        if cfg["sparse"]:
            extra.append("--sparse 를 빼면 교차로가 아닌 도로마다 waypoint 를 찍는다"
                         " (실측 8개 중 --sparse 5개 / 기본 8개 통과)")
        return {"failure_code": "F8", "seed": seed,
                "reason": "; ".join("%s: %s" % (n, t) for n, ok, t in checks if not ok),
                "explored": dict(explored(res, res["path"]), waypoints=len(rows),
                                 walk_m=round(res["walk_m"], 1), reproduced_m=round(length, 1)),
                "checks": [{"item": n, "ok": ok, "note": t} for n, ok, t in checks],
                "suggestions": suggest(res, cfg, seed, extra)}

    seen_paths[key] = seed
    route = {
        "seed": seed,
        "route_id": "%d_%d" % (seed, index),
        "road_sequence": [nid(n) for n in res["path"]],
        "total_length_m": round(res["walk_m"], 2),
        "reproduced_length_m": round(length, 2),
        "junctions": res["junctions"],
        "waypoints": [{"step": k, "node_id": r["node_id"], "road_id": r["road_id"],
                       "lane_id": r["lane_id"], "s": float(r["s_s"]),
                       "x": float(r["x_s"]), "y": float(r["y_s"]),
                       "heading": float(r["heading_s"])}
                      for k, r in enumerate(rows)],
    }
    return {"ok": True, "route": route, "rows": rows, "path": res["path"],
            "selection_log": res["log"],
            "checks": [{"item": n, "ok": ok, "note": t} for n, ok, t in checks],
            "length_m": length, "max_wp_offset_m": worst, "roads": len(full),
            "steps": res["steps"], "backtracks": res["backtracks"]}


# ---------------------------------------------------------------- 입력

FLAGS = {"--allow-revisit": "revisit", "--sparse": "sparse"}
OPTS = {"--seed": ("seed", int), "--min-m": ("min_m", float), "--max-m": ("max_m", float),
        "--n": ("n", int), "--start-road": ("start_road", str),
        "--max-backtracks": ("max_bt", int), "--min-junctions": ("min_junctions", int),
        "--out": ("out", str)}


def parse_args(argv):
    cfg = {"seed": None, "min_m": 800.0, "max_m": 1400.0, "n": 1, "start_road": None,
           "max_bt": MAX_BACKTRACKS, "min_junctions": 0, "revisit": False,
           "sparse": False, "out": None}
    bad = []
    i = 0
    while i < len(argv):
        a = argv[i]
        v = None
        if "=" in a and a.startswith("--"):
            a, v = a.split("=", 1)
        if a in FLAGS:
            cfg[FLAGS[a]] = True
            i += 1
            continue
        if a in OPTS:
            key, cast = OPTS[a]
            if v is None:
                i += 1
                v = argv[i] if i < len(argv) else None
            if v is None:
                bad.append("%s 에 값이 없다" % a)
            else:
                try:
                    cfg[key] = cast(v)
                except ValueError:
                    bad.append("%s 는 %s 여야 한다 (받은 값: %s)"
                               % (a, "정수" if cast is int else "숫자", v))
            i += 1
            continue
        bad.append("모르는 인자: %s" % a)
        i += 1
    return cfg, bad


def precheck(cfg, bad, net):
    """규약의 F6 선검사. 생성 전에 걸러낸다."""
    miss = list(bad)
    if cfg["seed"] is None:
        miss.append("seed 가 없다 (--seed <정수>)")
    if cfg["min_m"] > cfg["max_m"]:
        miss.append("min_m(%.0f) <= max_m(%.0f) 가 아니다" % (cfg["min_m"], cfg["max_m"]))
    if cfg["n"] < 1:
        miss.append("n(%d) >= 1 이 아니다" % cfg["n"])
    if cfg["max_bt"] < 0:
        miss.append("max_backtracks(%d) >= 0 이 아니다" % cfg["max_bt"])
    if cfg["min_junctions"] < 0:
        miss.append("min_junctions(%d) >= 0 이 아니다" % cfg["min_junctions"])
    if cfg["start_road"] is not None and cfg["start_road"] not in net.length:
        miss.append("시작 도로 %s 가 맵에 없다" % cfg["start_road"])
    return miss


def out_json(obj):
    print(json.dumps(obj, ensure_ascii=False, indent=2))


def main():
    argv = sys.argv[1:]
    if not argv or argv[0] in ("-h", "--help", "help"):
        print(__doc__.strip())
        return 0

    cfg, bad = parse_args(argv)

    try:
        net = xodr_graph.Net()
        table, rows_all = map_block.nodes(net)
        table = dict(table)
        table["_all"] = rows_all
    except Exception as e:
        out_json({"status": "FAILED", "failure_code": "F7", "seed": cfg["seed"],
                  "reason": "맵을 읽지 못했다: %s" % e,
                  "explored": {"steps_attempted": 0, "backtracks": 0,
                               "roads_visited": [], "dead_ends": []},
                  "suggestions": ["VTD_XODR 확인: PYTHONPATH=src python3 -m vtd_tools.config"]})
        return 1
    junc = junction_roads(net)

    miss = precheck(cfg, bad, net)
    if miss:
        out_json({"status": "INVALID_INPUT", "failure_code": "F6", "missing": miss})
        return 2

    cfg["pool"] = start_pool(net, table, junc, cfg["start_road"])
    if not cfg["pool"]:
        where = ("도로 %s 에" % cfg["start_road"]) if cfg["start_road"] else "맵 전체에"
        sample = [nid(n) for n in start_pool(net, table, junc)[:8]]
        out_json({"status": "FAILED", "failure_code": "F7", "seed": cfg["seed"],
                  "reason": "%s 출발 가능한 (주행 차선 + 후속 도로가 있는) 지점이 없다" % where,
                  "explored": {"steps_attempted": 0, "backtracks": 0,
                               "roads_visited": [], "dead_ends": [cfg["start_road"] or ""]},
                  "suggestions": ["출발 가능한 도로 예: %s" % ", ".join(sample)] if sample else []})
        return 1

    print("맵 도로 %d, 교차로 %d, 노드 %d, 출발 후보 %d"
          % (len(net.length), len(net.junction), len(rows_all), len(cfg["pool"])),
          file=sys.stderr)

    routes, failures, seen = [], [], {}
    for k in range(cfg["n"]):
        seed = cfg["seed"] + k
        print("--- seed %d ---" % seed, file=sys.stderr)
        r = make_one(net, table, junc, seed, k + 1, cfg, seen)
        if not r.get("ok"):
            print("    실패 %s: %s" % (r["failure_code"], r["reason"]), file=sys.stderr)
            failures.append(dict(r, index=k + 1))
            continue

        base = cfg["out"] or "gen"
        stem = "%s_%d" % (base, seed) if cfg["out"] is None or cfg["n"] > 1 else base
        dst = paths.out(stem + ".csv")
        with open(dst, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["seq", "x", "y"])
            for n, row in enumerate(r["rows"], 1):
                w.writerow([n, row["x_s"], row["y_s"]])   # 노드 테이블의 문자 그대로
        side = paths.out(stem + ".json")
        with open(side, "w") as f:
            json.dump({"route": r["route"], "selection_log": r["selection_log"],
                       "checks": r["checks"]}, f, ensure_ascii=False, indent=2)
        print("    waypoint %d 개, 재현 경로 %.0f m, 이탈 최대 %.2f m -> %s, %s"
              % (len(r["rows"]), r["length_m"], r["max_wp_offset_m"], dst, side),
              file=sys.stderr)

        entry = {"index": k + 1, "seed": seed, "route_id": r["route"]["route_id"],
                 "file": dst, "json": side,
                 "waypoints": len(r["rows"]),
                 "length_m": round(r["length_m"], 1),
                 "walk_m": r["route"]["total_length_m"],
                 "roads": r["roads"], "junctions": r["route"]["junctions"],
                 "max_wp_offset_m": round(r["max_wp_offset_m"], 2),
                 "start_road": r["route"]["road_sequence"][0],
                 "end_road": r["route"]["road_sequence"][-1],
                 "steps": r["steps"], "backtracks": r["backtracks"]}
        if cfg["n"] == 1:
            entry["route"] = r["route"]
        routes.append(entry)

    if routes and not failures:
        out_json({"status": "OK", "requested": cfg["n"], "succeeded": len(routes),
                  "routes": routes})
        return 0
    if routes:
        out_json({"status": "PARTIAL", "requested": cfg["n"], "succeeded": len(routes),
                  "routes": routes,
                  "failures": [{k2: v for k2, v in f.items() if k2 != "ok"} for f in failures]})
        return 3
    f0 = failures[0]
    body = {"status": "FAILED", "failure_code": f0["failure_code"], "seed": f0["seed"],
            "reason": f0["reason"], "explored": f0["explored"], "suggestions": f0["suggestions"]}
    if "checks" in f0:
        body["checks"] = f0["checks"]
    if cfg["n"] > 1:
        body["requested"] = cfg["n"]
        body["succeeded"] = 0
        body["failures"] = [{k2: v for k2, v in f.items() if k2 != "ok"} for f in failures]
    out_json(body)
    return 1


if __name__ == "__main__":
    sys.exit(main())

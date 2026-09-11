#!/usr/bin/env python3
"""
경로 각 지점의 '차로 구성'을 xodr 에서 미리 뽑아 .lanes.csv 로 만든다. (읽기 전용)

  vtd route_lanes course.route.csv                 -> course.route.lanes.csv
  vtd route_lanes course.route.csv 출력.csv

왜 미리 계산하나
  막힌 상황에서 우회하려면 "옆 차로가 있는가 / 그게 주행 차로인가 / 경계가 실선인가"를
  알아야 한다. 이걸 주행 중에 실시간으로 계산하면 두 함정에 걸린다.
    - 합류부에서 laneSection 이 바뀌면 차선 번호가 밀린다
    - 교차로 안에서는 snap() 이 옆 도로를 잡는다
  둘 다 실제로 오판을 만든 함정이다 (docs/system_report.md 의 "laneSection 차선 번호
  밀림", "교차로 snap 튐"). 경로는 주행 전에 확정되므로 오프라인에서 표로 만들어 두면
  주행 중에는 station 조회만 하면 된다. route_curvature 가 곡률에 대해 하는 것과 같다.

  이 도구는 표만 만든다. 주행 코드는 건드리지 않는다.

세 가지 함정을 어떻게 피했나

  1. driving 차로만 센다
     sidewalk / border / none / parking 은 전부 뺀다. 보도 침범은 안내문 5번 중대 -6 이라
     "옆에 뭔가 있다"를 차로로 세면 안 된다.
     (이 맵의 lane type 실측: driving 3282 / border 1903 / sidewalk 1027 / none 422 /
      parking 1. shoulder 는 이 맵에 없다.)

  2. 차선 번호가 밀려도 my_lane 은 안 튄다
     xodr 의 lane id 를 그대로 쓰지 않는다. **우측 주행차로부터의 순번**을 쓴다.
     laneSection 이 바뀌어 번호가 통째로 밀려도 물리적으로 같은 자리면 순번은 같다.
     원본 번호는 xodr_lane 에 따로 남겨 진단용으로 쓴다.

     실측 (data/course.route.csv, road 429):
       station 147.61  driving [2,3,4,5]    xodr_lane +4  t +11.98  my_lane 2
       station 154.74  driving [2,3,4,5]    xodr_lane +4  t +11.86  my_lane 2
       station 163.97  driving [2,3,4,5,6]  xodr_lane +5  t +11.79  my_lane 2
       station 170.17  driving [2,3,4,5,6]  xodr_lane +5  t +11.73  my_lane 2
     23 m 를 가는 동안 t 는 0.25 m 밖에 안 움직였는데 xodr_lane 은 +4 -> +5 로 밀린다.
     my_lane 은 2 로 고정이다. 이게 "차로 변경 3곳" 오판의 정체였다.

  3. 교차로 내부는 값을 안 쓴다
     road@junction 이 -1 이 아닌 도로는 junction=1 로 표시하고 **차로 칸을 전부 비운다.**
     지우지 않고 비우는 이유: 행은 있어야 station 조회가 빈틈없이 되고, 값을 채우면
     그게 곧 오판의 재료가 되기 때문이다. "회전 직전 급차선변경 7곳"이 전부 이 착시였다.
     (이 맵은 도로 651개 중 499개가 교차로 내부다. 적은 예외가 아니다.)

     **어느 도로에 붙일지는 기준선까지의 거리로 정하지 않는다** (2026-09-10 수정).
     거리로 고르면 두 가지가 동시에 깨진다.
       - 넓은 도로는 제 기준선이 멀다. laneOffset 과 차로 폭이 쌓이면 주행차로
         한복판이 기준선에서 12 m 넘게 떨어진다. 예전 상한 MAXD=12.0 이 course 의
         135점(약 68 m, 전부 road 429)을 "snap 실패"로 날렸다. 그 구간은 3차로다.
       - 교차로 진입부에서는 옆 연결도로의 기준선이 더 가깝다. 그래서 일반 도로
         위에 있는 90점이 "교차로 내부"로 찍혔다.
     그래서 pick_road 가 **경로점을 실제로 주행차로 안에 품고 있는 도로**를 고른다.
     품는 도로가 여럿이면 교차로가 아닌 쪽이 이긴다. 아무도 안 품으면 그때만
     예전처럼 최근접 기준선으로 간다.

좌/우는 전부 '차량 진행 기준'이다 — 도로 t 부호가 아니다
  도로 기준선의 t 는 진행 방향이 반대면 좌우가 뒤집힌다. 표를 읽는 쪽이 매번 부호를
  따지게 만들면 그 자체가 함정이 된다. 그래서 이 표의 left/right 는 항상 운전석 기준이다.
  우측통행이라 '좌측'은 언제나 중앙선 쪽이다.
  절대 t 가 필요하면 my_t 를 쓰되, 도로가 바뀌면 기준선이 바뀌어 값이 튄다는 것을
  기억할 것 (system_report.md "t 기준선 착시").

컬럼
  station     경로상 거리 [m]  (route.csv 의 traveled 그대로)
  road_id     그 지점이 붙은 도로
  s           그 도로에서의 s [m]
  dir         +1 = s 증가 방향 주행, -1 = 감소 방향
  junction    1 이면 교차로 내부 -> 아래 차로 칸이 전부 빈칸
  ambiguous   1 이면 **일반 도로와 교차로 연결도로가 이 점을 동시에 품었고**,
              pick_road 가 "일반 도로가 이긴다"로 정했다는 뜻이다. 값은 채워져
              있지만 판정 근거가 하나가 아니었다는 표시다. 조용히 정하면 읽는
              쪽이 그걸 모른다. (course 에서는 0점. 당일 경로에서는 볼 것.)
  junc_ahead  이 지점에서 경로를 따라 **다음 교차로 구간까지 남은 거리 [m]**.
              차로 값이 멀쩡해도 그게 교차로 3 m 앞이면 "옆 차로가 있다"를
              우회 여지로 읽으면 안 된다. 차로변경 한 번에 필요한 점등거리가
              7.9 m/s 기준 23.7 m 이므로, 나갔다 복귀하려면 최소 47.4 m 다.
              교차로 행 자신은 0.00, 앞에 교차로가 더 없으면 빈칸.
  n_lanes     같은 방향 주행(driving) 차로 수
  my_lane     내 차로. **우측 주행차로부터 1, 2, 3...**  (밀리지 않는 번호)
  xodr_lane   원본 lane id (-4, +5 ...). 진단용
  my_t        기준선 대비 절대 t [m]. 진단용
  lane_w      내 차로 폭 [m]
  left_t      경로점에서 좌 경계선까지 [m]  (좌측 여유. lane_w 의 절반이면 정중앙)
  right_t     경로점에서 우 경계선까지 [m]
  left_lane   좌측 옆 주행차로의 my_lane 값. 없으면 빈칸
  left_dt     그 차로 중심까지의 횡거리 [m]. 횡방향 목표로 그대로 쓸 수 있다
  left_mark   좌 경계선 종류 (broken / solid / solid solid / none)
  left_color  좌 경계선 색 (yellow / standard)
  right_lane  우측 옆 주행차로의 my_lane 값. 없으면 빈칸
  right_dt    그 차로 중심까지의 횡거리 [m]
  right_mark  우 경계선 종류
  right_color 우 경계선 색

  다차로 계획용 (2026-09-12 추가. 아래 넷은 **경로점 기준 부호 있는 횡거리**, + 가 운전석 좌측)
  lane_cs     같은 방향 주행차로 **전부**의 중심 횡거리, 우측 차로부터 ';' 로 이어 쓴다.
              my_lane 번째 값이 내 차로 중심이다 (경로가 차로 중앙이면 0 근처).
  lane_ws     그 차로들의 폭 [m], 같은 순서
  lane_bm     인접 차로 사이 경계선 종류 (n_lanes-1 개). k 번째 = k 번 차로와 k+1 번 차로 사이
  drv_r       가장 우측 주행차로의 우측 가장자리 (그 너머는 보도·border)
  drv_l       가장 좌측 주행차로의 좌측 가장자리 (= 중앙선. 그 너머는 반대 방향)
              차체가 [drv_r, drv_l] 안에 있으면 중앙선도 보도도 안 밟는다.

  차로를 옮겨도 되는지는 **type** 으로 판단한다. broken = 넘어도 됨,
  solid / solid solid = 넘으면 안 됨.

  **색으로 중앙선을 판단하면 안 된다.** 이 맵은 차도의 바깥쪽 가장자리도 solid/yellow
  로 칠해 놨다 (road 418 의 lane -4, lane +5 가 그렇다 — 원본 xodr 확인).
  중앙선을 확실히 짚으려면 `my_lane == n_lanes` 인 행의 left_mark 를 본다.
  그게 lane 0 의 roadMark, 즉 진짜 중앙선이다.
  실측 예: road 418 lane 0 = `solid solid`/yellow, road 346 lane 0 = broken/yellow.

경계선을 어느 차로에서 읽나
  OpenDRIVE 에서 <roadMark> 는 그 차로의 **바깥쪽(기준선에서 먼 쪽) 경계**를 뜻한다.
  우측통행에서 바깥쪽은 곧 운전석 우측이므로
    우 경계선 = 내 차로 자신의 roadMark
    좌 경계선 = 중앙선 쪽으로 한 칸 안쪽 차로의 roadMark (|id|=1 이면 lane 0 = 중앙선)

  원본 xodr 로 대조 확인했다 (2026-09-09):
    road 346  lane 0 = broken/yellow,  lane -1 = solid/standard
              -> 표: left broken/yellow, right solid/standard  (일치)
    road 418  lane -3 = broken/standard, lane -4 = solid/yellow
              -> 표: left broken/standard, right solid/yellow  (일치)

검증 결과 (data/course.route.csv, 2026-09-09)
  차로 수 3곳 전부 일치
    station 1052~1143 -> 4차로 92점 전부 (road 418)
    station  952~ 975 -> 2차로 23점 전부 (road 465)
    station       514 -> 1차로        (road 346)
  (2026-09-10 의 도로 선택 수정 뒤에도 이 세 곳은 그대로다.)

재검증 (2026-09-10, 도로 선택 수정)
  기준선을 STEP 0.2 m 로 다시 깔고(샘플 164,786개) 수선의 발을 |u| <= 0.25 m 로
  좁혀 잡은 것을 **정답**으로 삼아 표 전체를 대조했다.
    정답: 일반 도로 856점 / 교차로만 303점 / 어느 주행차로에도 없는 점 0
    고치기 전  일치  939점 (81.0%)   비어야 할 이유가 없는데 빈 행 220
    고친 뒤    일치 1149점 (99.1%)   같은 행 10
  **교차로인데 값이 채워진 행은 두 판 모두 0개다.** 남은 10점은 전부 교차로 경계의
  한 점짜리이고, 값을 채우는 쪽이 아니라 비우는 쪽으로 틀린다. 안전한 방향이다.
  (경계에서 값을 채우게 허용을 풀면 그 10점은 살지만 교차로 안에 값이 채워진 행이
   25개 생긴다. 그래서 풀지 않았다.)

  예전에 값이 채워져 있던 636행 중 632행은 핵심 컬럼이 **한 글자도 안 바뀌었다.**
  바뀐 4행은 교차로 경계라 값이 비워진 것이다 (station 431.43 / 482.33 / 668.92 /
  915.48). 즉 이 수정은 기존 값을 흔들지 않고 빠져 있던 것만 채운다.

  route_curvature 는 아직 MAXD=12.0 이다. 그건 주행 컨트롤러가 먹는 값이라
  같이 안 고쳤다. 두 도구의 실패 점수가 더는 같지 않다.
"""
import csv
import math
import re
import sys

from vtd_tools import paths
from vtd_tools import xodr_signals as X
from vtd_tools.xodr_graph import Net

STEP = 1.0     # 도로 기준선 샘플 간격 [m]   (route_curvature 와 같은 값)
CELL = 10.0    # 공간 해시 셀 크기 [m]
# 경로점에서 이 거리 안의 기준선만 후보로 본다.
# 12.0 이었는데 그 값이 course 의 135점(약 68 m)을 통째로 날렸다. 기준선까지의 거리는
# '도로까지의 거리'가 아니다 - laneOffset 과 차로 폭이 쌓이면 주행차로 한복판이
# 기준선에서 12 m 넘게 떨어진다 (road 429 s=198.29 에서 lane +3 중심 t = +12.59).
# course 의 최댓값이 12.64 m 라 여유를 두고 20.0 으로 올렸다. 멀리 있는 도로를
# 잘못 무는 것은 아래 pick_road 의 '실제로 품고 있는가' 판정이 막는다.
MAXD = 20.0
HDG_K = 3      # 진행 방향을 잡을 때 앞뒤로 볼 점 개수 (route_turns 와 같은 방식)

FIELDS = ["station", "road_id", "s", "dir", "junction", "ambiguous", "junc_ahead",
          "n_lanes", "my_lane", "xodr_lane", "my_t", "lane_w",
          "left_t", "right_t",
          "left_lane", "left_dt", "left_mark", "left_color",
          "right_lane", "right_dt", "right_mark", "right_color",
          "lane_cs", "lane_ws", "lane_bm", "drv_r", "drv_l"]


def load_junction_flag(path):
    """road@junction 을 읽는다. '-1' 이면 일반 도로, 그 밖은 교차로 내부 연결도로."""
    src = open(path, encoding="utf-8", errors="replace").read()
    out = {}
    for m in re.finditer(r'<road\b([^>]*)>', src):
        a = dict(re.findall(r'(\w+)="([^"]*)"', m.group(1)))
        if "id" in a:
            out[a["id"]] = a.get("junction", "-1") != "-1"
    return out


def load_roadmarks(path):
    """{road_id: [(laneSection s0, {lane_id: [(sOffset, type, color)...]})...]}

    xodr_extract 의 roadmark 모드와 같은 것을 보되, 거기는 색 분포만 세므로
    여기서는 (구간, 차선, sOffset) 까지 들고 있어야 한다. 구조는 Net 의 laneSection
    파싱과 같은 모양으로 맞춘다.
    """
    src = open(path, encoding="utf-8", errors="replace").read()
    out = {}
    for rm in re.finditer(r'<road\b([^>]*)>(.*?)</road>', src, re.S):
        ra = dict(re.findall(r'(\w+)="([^"]*)"', rm.group(1)))
        rid = ra.get("id")
        if rid is None:
            continue
        secs = []
        for sm in re.finditer(r'<laneSection ([^>]*)>(.*?)</laneSection>', rm.group(2), re.S):
            sa = dict(re.findall(r'(\w+)="([^"]*)"', sm.group(1)))
            marks = {}
            for lm in re.finditer(r'<lane ([^>]*)>(.*?)</lane>', sm.group(2), re.S):
                la = dict(re.findall(r'(\w+)="([^"]*)"', lm.group(1)))
                got = []
                for mm in re.finditer(r'<roadMark ([^>]*?)/?>', lm.group(2)):
                    ma = dict(re.findall(r'(\w+)="([^"]*)"', mm.group(1)))
                    got.append((float(ma.get("sOffset", 0.0)),
                                ma.get("type", ""), ma.get("color", "")))
                got.sort()
                if got:
                    marks[la.get("id")] = got
            secs.append((float(sa.get("s", 0.0)), marks))
        secs.sort()
        out[rid] = secs
    return out


def mark_at(marks, rid, s0, lid, ds):
    """(도로, laneSection s0, lane id) 의 ds 지점에 적용되는 roadMark (type, color)."""
    for sec_s0, lanes in marks.get(rid, ()):
        if abs(sec_s0 - s0) > 1e-6:
            continue
        got = lanes.get(str(lid))
        if not got:
            return "", ""
        cur = None
        for off, typ, col in got:
            if off <= ds + 1e-9:
                cur = (typ, col)
            else:
                break
        return cur if cur else ("", "")
    return "", ""


def build_grid(roads):
    """도로 기준선을 STEP 간격으로 샘플링해 공간해시로 색인 (route_curvature 와 같은 패턴)."""
    samples = []
    for rid, geoms in roads.items():
        for g in geoms:
            n = max(1, int(g["length"] / STEP))
            for i in range(n):
                ds = i * g["length"] / n
                try:
                    x, y, h = X.eval_geometry(g, ds)
                except Exception:
                    continue
                samples.append((x, y, rid, g["s"] + ds, h))
    grid = {}
    for i, sm in enumerate(samples):
        grid.setdefault((int(sm[0] // CELL), int(sm[1] // CELL)), []).append(i)
    return samples, grid


def snap_candidates(samples, grid, px, py):
    """MAXD 안에 있는 도로마다 기준선이 가장 가까운 샘플 하나씩. 가까운 순으로.

    예전에는 최근접 샘플 하나만 돌려줬다. 그게 교차로 진입부에서 옆 연결도로를
    집어 그 지점을 '교차로 내부'로 만들었다 (course 에서 90점). 후보를 다 넘기고
    고르는 일은 pick_road 가 한다.
    """
    cx, cy = int(px // CELL), int(py // CELL)
    r = int(MAXD // CELL) + 1          # MAXD 를 바꿔도 탐색 창이 따라오게 (예전엔 ±2 고정)
    best = {}
    for dx in range(-r, r + 1):
        for dy in range(-r, r + 1):
            for i in grid.get((cx + dx, cy + dy), ()):
                sm = samples[i]
                d2 = (sm[0] - px) ** 2 + (sm[1] - py) ** 2
                if d2 > MAXD * MAXD:
                    continue
                cur = best.get(sm[2])
                if cur is None or d2 < cur[0]:
                    best[sm[2]] = (d2, sm)
    return [v[1] for v in sorted(best.values(), key=lambda z: z[0])]


def lane_span(net, rid, s):
    """그 지점에서 driving 차로가 덮는 t 구간 목록. 도로면의 '실제 폭'이다."""
    s0, lanes = net.section_at(rid, s)
    ds = s - s0
    out = []
    for lid, info in lanes.items():
        if int(lid) == 0 or info["type"] != "driving":
            continue
        c = net.lane_center_t(rid, lid, s)
        w = net.lane_width(info, ds)
        out.append((min(c - w / 2.0, c + w / 2.0), max(c - w / 2.0, c + w / 2.0)))
    return out


def pick_road(net, is_junction, cands, px, py):
    """후보 중 경로점을 '실제로 주행차로 안에 품고 있는' 도로를 고른다.

    기준선까지의 거리로 고르면 안 된다. 넓은 도로는 자기 기준선이 멀고, 교차로
    연결도로는 남의 차로 위를 지나가면서 기준선만 가깝다. 그래서 순위를 이렇게 둔다.

      1) 교차로가 아닌 도로가 품고 있으면 그것        -> 차로 번호가 의미를 갖는다
      2) 교차로 연결도로가 품고 있으면 그것            -> 교차로로 표시하고 값은 비운다
      3) 아무도 안 품으면 예전대로 최근접 기준선       -> 마지막 보루

    반환 (sample, how, ambiguous).
    how 는 "plain" / "junction" / "nearest".
    ambiguous 는 **일반 도로와 교차로 연결도로가 동시에 이 점을 품어서** 위 1)이
    2)를 이겨 정한 경우다. 그때는 "일반 도로가 이긴다"가 조용한 판단이 되므로
    표에 드러내야 한다. course 에서는 0점이지만 당일 경로에서는 안 그럴 수 있다.
    """
    inside_junction = None
    hit_plain = False
    for sm in cands:
        h = sm[4]
        # 종방향(u)을 먼저 본다. 이걸 빼면 교차로 한복판의 점이 진입도로의 '끝점'
        # 샘플로 t 를 계산해 그 도로 안에 있는 것처럼 나온다 (실측: 교차로 297 -> 59).
        # 샘플 간격이 STEP 이므로 수선의 발이면 |u| 는 반 칸 안쪽이다. 기하 레코드가
        # 짧아 한 점만 찍히는 경우까지 덮으려고 1.5 칸을 준다.
        u = (px - sm[0]) * math.cos(h) + (py - sm[1]) * math.sin(h)
        if abs(u) > 1.5 * STEP:
            continue
        # 수선의 발이 그 도로의 s 범위 밖이면 그 도로 위가 아니다. 이걸 빼면 교차로
        # 입구의 점이 진입도로의 마지막 샘플에 붙어 값이 채워진다 (실측 25점).
        s_proj = sm[3] + u
        if s_proj < -1e-6 or s_proj > net.length.get(sm[2], 0.0) + 1e-6:
            continue
        t = -(px - sm[0]) * math.sin(h) + (py - sm[1]) * math.cos(h)
        if not any(a - 1e-6 <= t <= b + 1e-6 for a, b in lane_span(net, sm[2], sm[3])):
            continue
        if not is_junction.get(sm[2], False):
            if hit_plain is False:
                hit_plain = sm          # 가장 가까운 일반 도로. 바로 안 돌려준다 -
            continue                    # 교차로 연결도로도 품는지 끝까지 봐야 한다
        if inside_junction is None:
            inside_junction = sm
    if hit_plain is not False:
        return hit_plain, "plain", inside_junction is not None
    if inside_junction is not None:
        return inside_junction, "junction", False
    return cands[0], "nearest", False


def blank(station, road_id="", s="", junction=""):
    row = {k: "" for k in FIELDS}
    row["station"] = "%.2f" % station
    row["road_id"] = road_id
    row["s"] = s
    row["junction"] = junction
    return row


def main():
    src = paths.find(sys.argv[1] if len(sys.argv) > 1 else "course.route.csv")
    if len(sys.argv) > 2:
        out = paths.out(sys.argv[2])
    else:
        base = src[:-4] if src.endswith(".csv") else src
        out = base + ".lanes.csv"

    route = [(float(r["x"]), float(r["y"]), float(r["traveled"]))
             for r in csv.DictReader(open(src))]
    if len(route) < 10:
        sys.exit("경로 점이 너무 적다 (%d점): %s" % (len(route), src))

    xodr = str(X.DEFAULT_XODR)
    print("맵 읽는 중: %s" % xodr)
    net = Net(xodr)
    is_junction = load_junction_flag(xodr)
    marks = load_roadmarks(xodr)
    roads, _ = X.load_roads(xodr)
    samples, grid = build_grid(roads)
    print("  도로 %d개 (교차로 내부 %d개) / 기준선 샘플 %d개"
          % (len(roads), sum(1 for v in is_junction.values() if v), len(samples)))

    def heading(i):
        a = route[max(0, i - HDG_K)]
        b = route[min(len(route) - 1, i + HDG_K)]
        return math.atan2(b[1] - a[1], b[0] - a[0])

    rows = []
    n_miss = n_junc = n_nolane = 0
    n_held = n_guess = n_amb = 0  # 포함 판정으로 살린 점 / 최근접으로 간 점 / 동점(ambiguous)
    for i, (px, py, station) in enumerate(route):
        cands = snap_candidates(samples, grid, px, py)
        if not cands:
            n_miss += 1
            rows.append(blank(station))
            continue
        best, how, amb = pick_road(net, is_junction, cands, px, py)
        n_amb += 1 if amb else 0
        if how == "nearest":
            n_guess += 1
        elif best is not cands[0]:
            n_held += 1           # 최근접이 아닌 도로를 골랐다 = 예전이면 틀렸을 점
        _, _, rid, s, h = best

        if is_junction.get(rid, False):
            n_junc += 1
            rows.append(blank(station, rid, "%.2f" % s, "1"))
            continue


        # 기준선에서 경로점까지의 부호 있는 횡거리 (route_curvature 와 같은 식)
        t = -(px - best[0]) * math.sin(h) + (py - best[1]) * math.cos(h)
        d = 1 if math.cos(heading(i) - h) >= 0 else -1

        lanes = net.driving_lanes(rid, s, d)
        if not lanes:
            n_nolane += 1
            rows.append(blank(station, rid, "%.2f" % s, "0"))
            continue

        s0, sec_lanes = net.section_at(rid, s)
        ds = s - s0
        center = {lid: net.lane_center_t(rid, str(lid), s) for lid in lanes}

        # 운전석 우측 -> 좌측 순서로 세운다.
        # +t 는 도로 heading 의 좌측이다. 그래서 dir=+1 이면 t 가 작은 쪽이 우측,
        # dir=-1 이면 진행 방향이 뒤집혀 t 가 큰 쪽이 우측이 된다.
        order = sorted(lanes, key=lambda l: center[l], reverse=(d < 0))
        my = min(lanes, key=lambda l: abs(center[l] - t))
        k = order.index(my)

        sign = 1 if my > 0 else -1
        w = net.lane_width(sec_lanes[str(my)], ds)
        # 안쪽(중앙선 쪽) = 운전석 좌측. 바깥쪽 = 운전석 우측.
        t_inner = center[my] - sign * w / 2.0
        t_outer = center[my] + sign * w / 2.0

        row = {
            "station": "%.2f" % station,
            "road_id": rid,
            "s": "%.2f" % s,
            "dir": "%+d" % d,
            "junction": "0",
            "ambiguous": "1" if amb else "0",
            "n_lanes": len(lanes),
            "my_lane": k + 1,
            "xodr_lane": "%+d" % my,
            "my_t": "%.2f" % t,
            "lane_w": "%.2f" % w,
            "left_t": "%.2f" % abs(t_inner - t),
            "right_t": "%.2f" % abs(t_outer - t),
        }

        # 좌 경계선 = 한 칸 안쪽 차로의 roadMark (|id|=1 이면 lane 0 = 중앙선)
        lm, lc = mark_at(marks, rid, s0, my - sign, ds)
        rm, rc = mark_at(marks, rid, s0, my, ds)
        row["left_mark"], row["left_color"] = lm, lc
        row["right_mark"], row["right_color"] = rm, rc

        if k + 1 < len(order):                       # 좌측 옆 차로
            nb = order[k + 1]
            row["left_lane"] = k + 2
            row["left_dt"] = "%.2f" % abs(center[nb] - center[my])
        if k - 1 >= 0:                               # 우측 옆 차로
            nb = order[k - 1]
            row["right_lane"] = k
            row["right_dt"] = "%.2f" % abs(center[nb] - center[my])

        # 다차로 계획용. 경로점 기준 부호 있는 횡거리로 적는다 (+ 운전석 좌측).
        # +t 는 도로 heading 의 좌측이므로 dir=+1 이면 그대로, dir=-1 이면 뒤집는다.
        offs = [d * (center[l] - t) for l in order]
        wids = [net.lane_width(sec_lanes[str(l)], ds) for l in order]
        # 인접 차로 사이 경계선 = 둘 중 안쪽(|id| 작은) 차로의 roadMark. order 는 우->좌
        # 이고 우측통행에서 좌측이 안쪽이므로 order[i+1] 의 것이다 (위 left_mark 와 같은 규칙).
        bms = [mark_at(marks, rid, s0, order[i + 1], ds)[0] or "none"
               for i in range(len(order) - 1)]
        row["lane_cs"] = ";".join("%.2f" % v for v in offs)
        row["lane_ws"] = ";".join("%.2f" % v for v in wids)
        row["lane_bm"] = ";".join(bms)
        row["drv_r"] = "%.2f" % (offs[0] - wids[0] / 2.0)
        row["drv_l"] = "%.2f" % (offs[-1] + wids[-1] / 2.0)

        rows.append(row)

    # junc_ahead: 이 지점에서 경로를 따라 다음 교차로 구간까지 남은 거리 [m].
    # 왜 필요한가 - 차로 값이 멀쩡히 채워져 있어도 그게 교차로 3 m 앞이면
    # "옆 차로가 있다"를 우회 여지로 읽으면 안 된다. 표를 읽는 쪽이 매번
    # 앞 행들을 훑어 세게 만들면 그 자체가 함정이 된다. 그래서 같이 적는다.
    # 교차로 행 자신은 0.00 이고, 앞에 교차로가 더 없으면 빈칸이다.
    nxt = None
    for r in reversed(rows):
        st = float(r["station"])
        if r["junction"] == "1":
            nxt = st
        r["junc_ahead"] = "" if nxt is None else "%.2f" % (nxt - st)

    with open(out, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=FIELDS)
        w.writeheader()
        w.writerows(rows)

    ok = len(rows) - n_miss - n_junc - n_nolane
    print("경로 %d점 -> %s" % (len(route), out))
    print("  차로 확정 %d점 / 교차로 내부 %d점(빈칸) / 주행차로 없음 %d점 / snap 실패 %d점"
          % (ok, n_junc, n_nolane, n_miss))
    print("  도로 선택: 최근접이 품음 %d / 최근접이 아닌 도로가 품음 %d / 아무도 안 품음 %d"
          % (len(rows) - n_miss - n_held - n_guess, n_held, n_guess))
    print("  ambiguous(일반도로와 교차로 연결도로가 동시에 품음): %d점" % n_amb)

    good = [r for r in rows if r["n_lanes"] != ""]
    if good:
        from collections import Counter
        cn = Counter(int(r["n_lanes"]) for r in good)
        print("  차로 수 분포: " + "  ".join("%d차로 %d점" % (k, v) for k, v in sorted(cn.items())))
        for side in ("left", "right"):
            cm = Counter("%s-%s" % (r[side + "_mark"] or "?", r[side + "_color"] or "?")
                         for r in good)
            print("  %-5s 경계선: " % side
                  + "  ".join("%s %d" % (k, v) for k, v in cm.most_common()))
        solid = sum(1 for r in good
                    if r["left_mark"].startswith("solid") or r["right_mark"].startswith("solid"))
        print("  한쪽이라도 실선인 점: %d" % solid)


if __name__ == "__main__":
    main()

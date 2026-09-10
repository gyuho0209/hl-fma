#!/usr/bin/env python3
"""
xodr 의 횡단보도 <object> 를 경로상 거리(station) 구간으로 바꿔 .crosswalk.csv 로 만든다.

  vtd route_crosswalks course.route.csv        -> course.route.crosswalk.csv
  vtd route_crosswalks course.route.csv 출력.csv

왜 필요한가
  안내문 12번: "1 km/h 이하로 3초 이상 횡단보도 위 정지" 는 경미 -3 이다.
  **무엇이 횡단보도인지부터 갈라야 한다** - is_crosswalk 의 주석을 먼저 볼 것.
  정지선 앞에서 서는 것은 맞지만, 그 정지 지점이 횡단보도를 밟고 있으면 감점이다.
  주행 중에 판정하려면 "지금 station 이 횡단보도 구간 안인가" 하나만 보면 되게
  미리 구간으로 잘라 둔다. route_stoplines / route_curvature 와 같은 방식이다.

어떻게 station 으로 바꾸나
  횡단보도는 (road, s, t) 로 놓여 있고 경로는 station 으로 매겨져 있다. 둘을 잇는
  것이 .lanes.csv 다 - 거기에 station 마다 road_id 와 s 가 이미 들어 있고,
  **교차로 행에도 road_id 와 s 는 채워져 있다**(차로 칸만 빈다). 횡단보도는 대개
  교차로 진입부에 있으므로 이 점이 중요하다.
  월드 좌표로 최근접 매칭을 하지 않는 이유: 교차로에서 옆 도로의 횡단보도를
  집는다. route_lanes 가 겪은 것과 같은 함정이다.

구간 길이를 어떻게 잡나
  <object> 의 length 는 물체 자기 축(hdg) 방향 길이다. 이 맵의 횡단보도(RM_532_*)
  는 hdg 가 0 또는 pi 라 그 축이 도로 s 축과 나란하다. 즉 length 가 **진행 방향
  깊이**(6.0 m 141개 / 8.0 m 42개)이고 width 가 도로를 가로지르는 폭(8~28 m)이다.
  이름 뒷자리가 그 치수다 (RM_532_6_8 = 6 x 8 m).
  s 축 위 차지 구간은 s +- length*|cos(hdg)| / 2 로 잡는다.
  (hdg 가 0/pi 가 아닌 것이 있어서 투영을 쓴다.)

  **깨진 항목이 하나 있다.** road 700 object 1059 `crosswalk_6x7m.flt` 의
  length 가 2.79e-76, width 가 9.83e+252 다. xodr 원본이 그렇다 (2026-09-11 확인).
  이름의 6x7m 을 근거로 깊이 6.0 m 로 대체하고 note 에 표시한다. 이 값을 그대로
  쓰면 구간 길이가 0 이 되어 "밟지 않는다" 로 조용히 넘어간다.

컬럼
  station_start / station_end   경로상 구간 [m]
  road_id                       그 횡단보도가 놓인 도로
  s_start / s_end               그 도로에서의 s 구간 [m]
  n_marks                       합쳐진 <object> 수
  note                          주의사항 (없으면 빈칸)

이 도구는 표만 만든다. 주행 코드는 건드리지 않는다.
"""
import csv
import math
import re
import sys

from vtd_tools import paths
from vtd_tools import xodr_signals as X

MERGE_GAP = 1.0     # m, s 축에서 이만큼 안쪽이면 같은 횡단보도로 합친다
SPLIT_GAP = 5.0     # m, station 이 이만큼 벌어지면 같은 도로를 다시 지난 것으로 본다
FALLBACK_LEN = 6.0  # m, length 가 깨진 항목에 쓸 깊이 (이름의 6x7m 근거)

FIELDS = ["station_start", "station_end", "road_id",
          "s_start", "s_end", "n_marks", "note"]


def is_crosswalk(name):
    """진짜 횡단보도인가. **이름에 Crosswalk 이 들었다고 횡단보도가 아니다.**

    이 맵에서 가장 많은 'Rm_Warning_Crosswalk_JPN_03.flt' (400개) 은 횡단보도가
    아니라 그 **예고 표시**(진행방향 5.0 x 1.5 m, 차로마다 하나씩 찍힌 마름모)다.
    이름의 Warning 이 그 뜻이다. 이걸 횡단보도로 세면 감점 구간이 실제보다
    30 m 쯤 앞에 찍힌다. (2026-09-11 에 내가 실제로 그렇게 만들었다가 잡았다.)

    거리로 갈랐다 - 같은 도로 위에서만 비교:
      RM_532_*           -> 가장 가까운 정지선까지 중앙값  4.74 m (최소 3.52)
      Warning_Crosswalk  -> 가장 가까운 RM_532 까지 중앙값 33.85 m
    정지선 바로 앞에 있는 쪽이 횡단보도다. 34 m 는 예고 표시 거리다.
    """
    if name.startswith("RM_532"):          # 횡단보도 본체 (깊이 6.0 / 8.0 m)
        return True
    if "Warning" in name:                  # 예고 마름모 - 횡단보도가 아니다
        return False
    return "ross" in name                  # SgRMPelicanCross…, crosswalk_6x7m…


def load_crosswalks(path):
    """{road_id: [(s_lo, s_hi, note), ...]}  - s 축 위 구간으로."""
    src = open(path, encoding="utf-8", errors="replace").read()
    out, n_obj, n_bad = {}, 0, 0
    for rm in re.finditer(r'<road\b([^>]*)>(.*?)</road>', src, re.S):
        rid = X.attrs(rm.group(1)).get("id")
        for om in re.finditer(r'<object ([^>]*?)/?>', rm.group(2)):
            oa = X.attrs(om.group(1))
            if not is_crosswalk(oa.get("name", "")):
                continue
            n_obj += 1
            s = float(oa["s"])
            hdg = float(oa.get("hdg", 0.0))
            ln = float(oa.get("length", 0.0))
            note = ""
            if not (0.5 <= ln <= 20.0):                 # xodr 원본이 깨진 항목
                ln, note = FALLBACK_LEN, "length 깨짐 - %s 로 대체" % FALLBACK_LEN
                n_bad += 1
            depth = abs(ln * math.cos(hdg))             # s 축 위 깊이
            out.setdefault(rid, []).append((s - depth / 2.0, s + depth / 2.0, note))
    return out, n_obj, n_bad


def merge(spans):
    """겹치거나 MERGE_GAP 안쪽인 구간을 합친다."""
    spans = sorted(spans)
    merged = []
    for lo, hi, note in spans:
        if merged and lo - merged[-1][1] <= MERGE_GAP:
            merged[-1][1] = max(merged[-1][1], hi)
            merged[-1][2] += 1
            if note and note not in merged[-1][3]:
                merged[-1][3].append(note)
        else:
            merged.append([lo, hi, 1, [note] if note else []])
    return merged


def main():
    src = paths.find(sys.argv[1] if len(sys.argv) > 1 else "course.route.csv")
    base = src[:-4] if src.endswith(".csv") else src
    lanes = base + ".lanes.csv"
    out = paths.out(sys.argv[2]) if len(sys.argv) > 2 else base + ".crosswalk.csv"
    try:
        rows = list(csv.DictReader(open(lanes)))
    except OSError:
        sys.exit("차로 표가 없다: %s\n  먼저 만들 것:  vtd route_lanes %s"
                 % (lanes, sys.argv[1] if len(sys.argv) > 1 else "course.route.csv"))

    xodr = str(X.DEFAULT_XODR)
    cw, n_obj, n_bad = load_crosswalks(xodr)
    print("맵 읽는 중: %s" % xodr)
    print("  횡단보도 <object> %d개 / 도로 %d개%s"
          % (n_obj, len(cw), "  (length 깨진 항목 %d개는 %.1f m 로 대체)" % (n_bad, FALLBACK_LEN)
             if n_bad else ""))

    # 경로가 지나는 (road, s) 를 station 과 함께 들고 있는다. 교차로 행도 쓴다.
    by_road = {}
    for r in rows:
        if not r["road_id"] or not r["s"]:
            continue
        by_road.setdefault(r["road_id"], []).append((float(r["s"]), float(r["station"])))

    recs = []
    for rid, spans in cw.items():
        if rid not in by_road:
            continue
        for lo, hi, n, notes in merge(spans):
            hit = [(s, st) for s, st in by_road[rid] if lo - 1e-9 <= s <= hi + 1e-9]
            if not hit:
                continue
            # 같은 도로를 경로가 두 번 지날 수 있다 (course 는 road 418 을 두 번
            # 지난다: station 276~388 과 1041~1152). station 이 이어지는 덩어리로
            # 쪼개지 않으면 두 통과가 한 구간으로 뭉쳐 832 m 짜리 헛구간이 나온다.
            hit.sort(key=lambda z: z[1])
            runs, cur = [], [hit[0]]
            for prev, nxt in zip(hit, hit[1:]):
                if nxt[1] - prev[1] > SPLIT_GAP:
                    runs.append(cur)
                    cur = []
                cur.append(nxt)
            runs.append(cur)
            for run in runs:
                sts = [st for _, st in run]
                ss = [s for s, _ in run]
                # 경로점이 1 m 간격이라 min/max 를 그대로 쓰면 구간이 최대 1 m 씩
                # 짧게 잡힌다. 감점 판정에서는 짧게 잡는 쪽이 위험하다("안 밟았다"로
                # 넘어간다). 그래서 s 경계 lo/hi 까지 선형으로 늘린다.
                a = min(run, key=lambda z: z[1])        # station 이 가장 작은 점
                b = max(run, key=lambda z: z[1])
                ds = abs(b[0] - a[0])
                k = (b[1] - a[1]) / ds if ds > 1e-6 else 1.0
                if b[0] >= a[0]:                       # s 가 커지는 방향으로 주행
                    st0, st1 = a[1] - (a[0] - lo) * k, b[1] + (hi - b[0]) * k
                else:                                  # s 가 작아지는 방향
                    st0, st1 = a[1] - (hi - a[0]) * k, b[1] + (b[0] - lo) * k
                recs.append({
                    "station_start": "%.2f" % st0,
                    "station_end": "%.2f" % st1,
                    "road_id": rid,
                    "s_start": "%.2f" % min(ss),
                    "s_end": "%.2f" % max(ss),
                    "n_marks": n,
                    "note": "; ".join(notes),
                })

    recs.sort(key=lambda r: float(r["station_start"]))
    with open(out, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=FIELDS)
        w.writeheader()
        w.writerows(recs)

    total = sum(float(r["station_end"]) - float(r["station_start"]) for r in recs)
    print("경로가 지나는 횡단보도 %d곳 -> %s" % (len(recs), out))
    print("  합계 %.1f m" % total)
    for r in recs:
        print("   station %8s ~ %8s  (%4.1f m)  road %-5s s %7s~%-7s  오브젝트 %d개 %s"
              % (r["station_start"], r["station_end"],
                 float(r["station_end"]) - float(r["station_start"]),
                 r["road_id"], r["s_start"], r["s_end"], r["n_marks"], r["note"]))


if __name__ == "__main__":
    main()

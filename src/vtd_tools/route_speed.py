#!/usr/bin/env python3
"""
경로 구간별 속도 상한을 한 표로 만든다 — 노면표시 제한속도와 곡률 상한을 나란히. (읽기 전용)

  vtd route_speed course.route.csv          -> course.route.speed.csv
  vtd route_speed course.route.csv 출력.csv

**xodr 에는 제한속도 정보가 없다.** 확인한 것 (2026-09-11):
  <speed> 0개 / maxSpeed 0개 / <type> 0개.  <signal> 646개는 전부 신호등 코드
  (1000008 / 1000012 / 1000020) 이고 제한속도 표지가 하나도 없다.
  그래서 지도에서 얻을 수 있는 유일한 근거는 **노면에 칠해진 숫자 표시**(<object>) 다.

  roadmark_speed_30.flt   30 km/h   지도 전체 71개
  RM_517_50.flt           50 km/h   지도 전체 69개
  RM_518.flt              **뜻 미확인**  지도 전체 77개
    크기(5.0 x 0.83)가 화살표·RM_517_50 과 같은 계열이고, course 에서는 30 구간
    직후에 5개가 250 m 에 걸쳐 반복된다. 해제 표시라면 한 번이면 될 자리다.
    이름만으로 단정하지 않는다. limit 칸을 비우고 지나간다.

어린이보호구역은 이 표로 특정되지 않는다
  적색 포장은 **osgb(시각)에만 있고 xodr 에는 없다** (road_cam.py 독스트링과 같은 결론).
  이 표가 주는 것은 '30 이 칠해진 지점' 이지 '적색 포장의 경계' 가 아니다.
  표시는 구역 안쪽에 찍히므로 실제 구역은 표가 말하는 것보다 **넓다.**
  경계를 확정하려면 IG 창에서 vtd road_cam --snapshot 을 station 을 옮겨가며 찍어야 한다.

  그래도 이 표가 쓸모 있는 이유: 순항을 올리면 30 구간이 처음으로 구속력을 갖는데,
  --camera 는 IG 창이 있는 PC 에서만 된다. station 기반이면 카메라 없이도 감속할 수 있다.

곡률 상한
  v = sqrt(A_LAT_MAX * R) 이고 R 은 .curv.csv 에서 온다 (route_curvature 가 xodr
  기준선에서 직접 계산한 값). A_LAT_MAX 는 drive_ego_route 와 같은 2.5 를 쓴다.

컬럼
  station_start / station_end   구간 [m]
  mark                          그 구간을 정한 노면표시 (30 / 50 / 518? / 미상)
  limit_ms                      제한속도 [m/s]. 미상이면 빈칸
  v_curve_min / v_curve_p5      구간 안의 곡률 상한 최솟값 / 5백분위 [m/s]
  bottleneck                    curve / limit / unknown - 어느 쪽이 실제로 낮은가
  note                          주의사항

이 도구는 표만 만든다. 주행 코드는 건드리지 않는다.
"""
import csv
import math
import re
import sys

from vtd_tools import paths
from vtd_tools import xodr_signals as X

A_LAT_MAX = 2.5        # m/s^2, drive_ego_route 와 같은 값
MATCH_TOL = 3.0        # m, 노면표시 s 와 경로 s 를 같은 지점으로 볼 허용치

# 노면표시 이름 -> (표시 이름, 제한속도 m/s 또는 None)
MARKS = {
    "roadmark_speed_30.flt": ("30", 30 / 3.6),
    "RM_517_50.flt":         ("50", 50 / 3.6),
    "RM_518.flt":            ("518?", None),      # 뜻 미확인 - 위 독스트링 참조
}

FIELDS = ["station_start", "station_end", "mark", "limit_ms",
          "v_curve_min", "v_curve_p5", "bottleneck", "note"]


def load_marks(path):
    """[(road_id, s, 표시이름)] - 지도 전체의 속도 노면표시."""
    src = open(path, encoding="utf-8", errors="replace").read()
    out = []
    for rm in re.finditer(r'<road\b([^>]*)>(.*?)</road>', src, re.S):
        rid = X.attrs(rm.group(1)).get("id")
        for om in re.finditer(r'<object ([^>]*?)/?>', rm.group(2)):
            a = X.attrs(om.group(1))
            hit = MARKS.get(a.get("name", ""))
            if not hit:
                continue
            try:
                out.append((rid, float(a["s"]), hit[0]))
            except (KeyError, ValueError):
                continue
    return out


def main():
    src = paths.find(sys.argv[1] if len(sys.argv) > 1 else "course.route.csv")
    base = src[:-4] if src.endswith(".csv") else src
    out = paths.out(sys.argv[2]) if len(sys.argv) > 2 else base + ".speed.csv"
    try:
        lanes = list(csv.DictReader(open(base + ".lanes.csv")))
    except OSError:
        sys.exit("차로 표가 없다: %s.lanes.csv\n  먼저:  vtd route_lanes %s"
                 % (base, sys.argv[1] if len(sys.argv) > 1 else "course.route.csv"))
    curv = {}
    try:
        for r in csv.DictReader(open(base + ".curv.csv")):
            if r["radius"]:
                curv[float(r["station"])] = float(r["radius"])
    except OSError:
        sys.exit("곡률 표가 없다: %s.curv.csv\n  먼저:  vtd route_curvature %s"
                 % (base, sys.argv[1] if len(sys.argv) > 1 else "course.route.csv"))

    by_road = {}
    for r in lanes:
        if r["road_id"] and r["s"]:
            by_road.setdefault(r["road_id"], []).append((float(r["s"]), float(r["station"])))

    xodr = str(X.DEFAULT_XODR)
    marks = load_marks(xodr)
    print("맵 읽는 중: %s" % xodr)
    print("  속도 노면표시 %d개 (지도 전체) - xodr 에 <speed>/maxSpeed/<type> 은 0개다"
          % len(marks))

    # 경로 위로 옮긴다
    hits = []
    for rid, s, name in marks:
        for ss, st in by_road.get(rid, ()):
            if abs(ss - s) <= MATCH_TOL:
                hits.append((st, name))
    hits.sort()
    # 같은 표시가 차로마다 하나씩 있으므로 8 m 안쪽은 한 지점으로 묶는다
    merged = []
    for st, name in hits:
        if merged and merged[-1][1] == name and st - merged[-1][0] <= 8.0:
            continue
        merged.append((st, name))
    print("  경로 위 표시 %d지점: %s"
          % (len(merged), "  ".join("%.0f(%s)" % m for m in merged)))

    end = float(lanes[-1]["station"])
    segs = []
    prev = 0.0
    cur = "미상"
    for st, name in merged:
        if name != cur:
            if st > prev:
                segs.append((prev, st, cur))
            cur, prev = name, st
    segs.append((prev, end, cur))

    cs = sorted(curv)
    rows = []
    for a, b, name in segs:
        vs = sorted(math.sqrt(A_LAT_MAX * curv[s]) for s in cs if a <= s <= b)
        if not vs:
            continue
        lim = MARKS_LIMIT.get(name)
        vmin, vp5 = vs[0], vs[max(0, int(len(vs) * 0.05))]
        if lim is None:
            who, note = "unknown", "표시 뜻 미확인 - limit 없이 곡률만 유효"
        elif vmin < lim:
            who, note = "curve", ""
        else:
            who, note = "limit", ""
        rows.append({"station_start": "%.2f" % a, "station_end": "%.2f" % b,
                     "mark": name, "limit_ms": "" if lim is None else "%.2f" % lim,
                     "v_curve_min": "%.2f" % vmin, "v_curve_p5": "%.2f" % vp5,
                     "bottleneck": who, "note": note})

    with open(out, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=FIELDS)
        w.writeheader()
        w.writerows(rows)
    print("구간 %d개 -> %s" % (len(rows), out))
    for r in rows:
        print("   station %8s ~ %8s  %-5s  제한 %-6s  곡률 최소 %-6s p5 %-6s  병목 %s"
              % (r["station_start"], r["station_end"], r["mark"],
                 r["limit_ms"] or "-", r["v_curve_min"], r["v_curve_p5"], r["bottleneck"]))


MARKS_LIMIT = {v[0]: v[1] for v in MARKS.values()}
MARKS_LIMIT["미상"] = None

if __name__ == "__main__":
    main()

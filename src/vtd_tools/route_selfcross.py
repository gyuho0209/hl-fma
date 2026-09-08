#!/usr/bin/env python3
"""
경로가 자기 자신에게 되돌아오는 구간(유턴·회차로)을 찾는다. 경고만 하고 막지 않는다.

  vtd route_selfcross course.route.csv

왜 필요한가
  주행 프로그램은 물체를 경로에 투영해 '앞에 있나'를 판단하는데, 그 투영은
  현재 인덱스부터 앞으로 SPAN 점만 본다 (drive_ego_route.py:294 project_on_path).
  경로가 그 창 안에서 자기 옆으로 되돌아오면, **이미 지나친 물체가 앞쪽 구간에
  투영되어 '전방 물체'로 잡힌다.** 없는 보행자에 서면 교착 -> 미완주다.

  실측 (2026-09-08): 되돌아오는 구간이 있는 lefttest.route.csv 에서
  보행자 오탐 11건 / 선행차 오탐 20건. 되돌아오지 않는 course·gen_100·
  long_course 는 0건.

왜 route_turns 의 유턴 판정을 안 쓰나
  route_turns.py:46 의 UTURN_DEG=150 은 '25 m 창의 heading 변화' 기준이라
  반경 9.5 m 미만의 급한 유턴만 잡는다. 반경 30 m 짜리 넓은 회차로는 안 걸리는데
  오탐은 그런 경우에도 난다. 오탐의 실제 조건은 회전각이 아니라 **투영 창 안에서의
  기하적 근접**이라 그것만 직접 본다.

무엇을 출력하나
  되돌아오는 구간의 station 범위. 0곳이면 '없음'.
  **종료코드는 항상 0 이다** - 이 검사로 주행을 막지 않는다. 판단은 사람이 한다.
"""
import csv
import math
import sys

from vtd_tools import paths

SPAN = 70     # 점, project_on_path 의 span 과 같은 값 (drive_ego_route.py:294)
SKIP = 10     # 점, 바로 뒤 점은 당연히 가까우므로 이만큼 건너뛰고 본다
NEAR = 3.0    # m, 이보다 가까우면 '되돌아왔다'로 본다 (통로 반폭 1.6 m 의 약 2배)
MERGE_M = 20.0  # m, 이만큼 떨어지면 다른 구간으로 친다


def find(pts, span=SPAN, skip=SKIP, near=NEAR, merge=MERGE_M):
    """되돌아오는 구간 목록 [(시작station, 끝station, 최소거리), ...]"""
    out = []
    for i in range(len(pts)):
        best = None
        for j in range(i + skip, min(i + span, len(pts))):
            d = math.hypot(pts[i][0] - pts[j][0], pts[i][1] - pts[j][1])
            if d < near and (best is None or d < best):
                best = d
        if best is None:
            continue
        if out and pts[i][2] - out[-1][1] < merge:
            out[-1][1] = pts[i][2]
            out[-1][2] = min(out[-1][2], best)
        else:
            out.append([pts[i][2], pts[i][2], best])
    return out


def main():
    src = paths.find(sys.argv[1] if len(sys.argv) > 1 else "course.route.csv")
    try:
        pts = [(float(r["x"]), float(r["y"]), float(r["traveled"]))
               for r in csv.DictReader(open(src))]
    except (OSError, KeyError) as e:
        print("경로 파일을 못 읽었다: %s (%s)" % (src, e))
        return 0                      # 이 검사로는 절대 막지 않는다
    if len(pts) < SPAN:
        print("경로 점이 %d개뿐이라 검사를 건너뛴다" % len(pts))
        return 0

    hits = find(pts)
    if not hits:
        print("  되돌아오는 구간 없음 (유턴·회차로 오탐 위험 없음)")
        return 0

    print("  ** 되돌아오는 구간 %d곳 - 없는 물체에 제동할 수 있다 **" % len(hits))
    for a, b, d in hits:
        print("     station %.0f ~ %.0f m  (최소 %.2f m 까지 접근)" % (a, b, d))
    print("     주행 중 이 구간에서 '주변 N: 보행자Xm' 이 뜨면 오탐일 수 있다.")
    print("     10초 넘게 막히면 교착 경고가 뜬다 - 그때 판단할 것.")
    return 0


if __name__ == "__main__":
    sys.exit(main())

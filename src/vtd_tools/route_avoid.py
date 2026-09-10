#!/usr/bin/env python3
"""
경로에서 '옆 차로로 나갔다 돌아올 수 있는 구간'만 뽑아 .avoid.csv 로 만든다. (읽기 전용)

  vtd route_avoid course.route.csv            -> course.route.avoid.csv
  vtd route_avoid course.route.csv 출력.csv

입력은 route_lanes 가 만든 .lanes.csv 다. 없으면 먼저 그것부터 만들어야 한다.

왜 별도 표인가
  .lanes.csv 는 '점' 단위다. 주행 중에 "지금 옆 차로가 있나"는 알려주지만
  "여기서 나가면 돌아올 수 있나"는 못 알려준다. 그건 앞으로 몇 m 가 남았는지,
  그 사이에 차로가 사라지지 않는지, 교차로가 끼어들지 않는지를 다 봐야 정해진다.
  주행 중에 그걸 계산하면 늦고, 한 점이라도 잘못 보면 중간에 갇힌다.
  경로는 주행 전에 확정되므로 구간 단위로 미리 잘라 둔다.

구간이 되는 조건 (하나라도 깨지면 거기서 구간이 끊긴다)
  1. junction != 1           교차로 내부는 차로 번호가 의미가 없다
  2. n_lanes >= 2            같은 방향 주행차로가 둘 이상
  3. 넘을 쪽에 옆 차로가 있고 그 경계가 broken
                             solid / solid solid 는 넘으면 안 된다.
                             **색으로 판단하지 않는다** - 이 맵은 차도 바깥 가장자리도
                             solid/yellow 다 (route_lanes 독스트링 참조).
  4. lane_w >= MIN_LANE_W    내 차로가 차체보다 넓어야 한다.
                             이걸 빼면 안 된다 - course 의 station 1092~1111 에서
                             주행차로가 3.00 m -> 0.00 m 로 소멸한다(테이퍼). 그 구간을
                             "4차로니까 옆으로 빠질 수 있다"로 읽으면 없는 차로로 나간다.
                             정지차 A1 을 놓았던 station 1100.45 의 lane_w 가 1.64 m 라
                             차폭 1.886 m 보다 좁다. [확인됨, 2026-09-10 실측]
  5. 길이 >= MIN_LEN         나갔다 돌아오려면 차로변경이 두 번이다.
                             규정이 '차로 변경 3초 전 점등' 이므로 한 번에
                             SPEED_REF x 3초 = 23.7 m, 두 번이면 47.4 m 다.

좌/우를 따로 뽑는다
  좌측 우회와 우측 우회는 조건이 다르다(경계선 종류도 옆 차로 유무도). 한 구간에서
  양쪽 다 되면 두 행으로 나온다. side 칸을 보고 고른다.

컬럼
  side               left / right. **운전석 기준**이다 (도로 t 부호가 아니다)
  start_station      구간 시작 [m]
  end_station        구간 끝 [m]. 이 지점까지는 원래 차로로 돌아와 있어야 한다
  return_by_station  **복귀를 시작해야 하는 마지막 지점** [m] = end_station - 23.7
                     여기를 넘겨서 나가 있으면 점등 3초를 못 채우고 구간이 끝난다
  off_min            나가려면 최소 이만큼은 나가야 한다 [m]
                     = 구간 내 max(경계까지 거리 + 자차 반폭). 이보다 작게 움직이면
                     차체가 원래 차로에 걸친 채로 남는다
  off_max            나가도 되는 최대 [m] = 구간 내 min(옆 차로 중심까지 거리)
                     구간 어느 지점에서도 옆 차로 중심을 넘지 않는 값이다
  n_lanes            구간 내 최소 차로 수
  lane_w_min         구간 내 최소 차로 폭 [m]. 여유를 직접 계산할 때 쓴다
  note               끊긴 이유나 주의사항

  off_min > off_max 이면 그 구간은 애초에 성립하지 않는다 (표에 안 나온다).

이 도구는 표만 만든다. 주행 코드는 건드리지 않는다.
"""
import csv
import sys

from vtd_tools import paths

EGO_HALF_W = 0.943      # m, 자차 반폭 (hl_vtd_config.json, drive_ego_route.py:147 과 같은 값)
LANE_MARGIN = 0.30      # m, 차로 폭에서 차체 말고 남겨둘 최소 여유 (양쪽 합)
MIN_LANE_W = 2 * EGO_HALF_W + LANE_MARGIN      # 2.19 m
SPEED_REF = 7.9         # m/s, 순항 기준 (route_turns 와 같은 값)
SIG_SEC = 3.0           # s, 규정: 차로변경 3초 전 점등
LANE_CHANGE_M = SPEED_REF * SIG_SEC            # 23.7 m
MIN_LEN = 2 * LANE_CHANGE_M                    # 47.4 m

FIELDS = ["side", "start_station", "end_station", "return_by_station",
          "off_min", "off_max", "n_lanes", "lane_w_min", "note"]


def ok(row, side):
    """이 점에서 side 쪽으로 나갈 수 있나. (되면 None, 안 되면 이유 문자열)"""
    if row["junction"] == "1":
        return "교차로"
    if not row["n_lanes"]:
        return "차로 미확정"
    if int(row["n_lanes"]) < 2:
        return "1차로"
    if not row[side + "_lane"]:
        return "옆 차로 없음"
    if not row[side + "_mark"].startswith("broken"):
        return "경계 %s" % (row[side + "_mark"] or "미상")
    if float(row["lane_w"]) < MIN_LANE_W:
        return "차로 폭 %.2f m" % float(row["lane_w"])
    return None


def summarize(side, run):
    a, b = float(run[0]["station"]), float(run[-1]["station"])
    off_min = max(float(r[side + "_t"]) + EGO_HALF_W for r in run)
    off_max = min(float(r[side + "_dt"]) for r in run)
    return {
        "side": side,
        "start_station": "%.2f" % a,
        "end_station": "%.2f" % b,
        "return_by_station": "%.2f" % (b - LANE_CHANGE_M),
        "off_min": "%.2f" % off_min,
        "off_max": "%.2f" % off_max,
        "n_lanes": min(int(r["n_lanes"]) for r in run),
        "lane_w_min": "%.2f" % min(float(r["lane_w"]) for r in run),
        "note": "",
    }, off_min, off_max


def main():
    src = paths.find(sys.argv[1] if len(sys.argv) > 1 else "course.route.csv")
    base = src[:-4] if src.endswith(".csv") else src
    lanes = base + ".lanes.csv"
    out = paths.out(sys.argv[2]) if len(sys.argv) > 2 else base + ".avoid.csv"
    try:
        rows = list(csv.DictReader(open(lanes)))
    except OSError:
        sys.exit("차로 표가 없다: %s\n  먼저 만들 것:  vtd route_lanes %s"
                 % (lanes, sys.argv[1] if len(sys.argv) > 1 else "course.route.csv"))
    if not rows:
        sys.exit("차로 표가 비었다: %s" % lanes)

    print("차로 표 %d점 읽음: %s" % (len(rows), lanes))
    print("  조건: 교차로 아님 / 같은 방향 2차로 이상 / 넘을 쪽 broken /"
          " 차로 폭 >= %.2f m / 길이 >= %.1f m" % (MIN_LANE_W, MIN_LEN))

    out_rows, dropped = [], []
    for side in ("left", "right"):
        run = []
        for r in rows + [None]:
            bad = "끝" if r is None else ok(r, side)
            if bad is None:
                run.append(r)
                continue
            if run:
                a, b = float(run[0]["station"]), float(run[-1]["station"])
                rec, omin, omax = summarize(side, run)
                if b - a < MIN_LEN:
                    dropped.append((side, a, b, "길이 %.1f m < %.1f" % (b - a, MIN_LEN)))
                elif omin > omax:
                    dropped.append((side, a, b, "off_min %.2f > off_max %.2f" % (omin, omax)))
                else:
                    # 끊긴 이유가 '차로 폭' 이면 복귀할 차로 자체가 없어진다.
                    # 그때 return_by_station 을 그대로 두면 "여기까지 돌아와라" 로 읽히는데,
                    # 돌아갈 곳이 없으므로 정반대 지시가 된다. course 의 station
                    # 1092~1111 이 그렇다 - 주행차로가 3.00 -> 0.00 m 로 테이퍼되고
                    # 경로도 my_t -11.70 -> -8.55 로 왼쪽에 붙는다. [확인됨 2026-09-10]
                    if bad.startswith("차로 폭"):
                        rec["return_by_station"] = ""
                        rec["note"] = ("구간 끝에서 자기 차로가 소멸 - 테이퍼 %s. "
                                       "복귀 대상 차로가 없다 - 회피가 아니라 "
                                       "합류로 처리할 것" % bad)
                    else:
                        rec["note"] = "끊긴 이유: %s" % bad
                    out_rows.append(rec)
            run = []

    out_rows.sort(key=lambda r: (float(r["start_station"]), r["side"]))
    with open(out, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=FIELDS)
        w.writeheader()
        w.writerows(out_rows)

    total = sum(float(r["end_station"]) - float(r["start_station"]) for r in out_rows)
    print("회피 가능 구간 %d개 -> %s" % (len(out_rows), out))
    print("  합계 %.0f m" % total)
    for r in out_rows:
        print("   %-5s station %8s ~ %8s  (%5.1f m)  복귀시작 %8s  오프셋 %s~%s m  %d차로  최소폭 %s"
              % (r["side"], r["start_station"], r["end_station"],
                 float(r["end_station"]) - float(r["start_station"]),
                 r["return_by_station"], r["off_min"], r["off_max"],
                 r["n_lanes"], r["lane_w_min"]))
    if dropped:
        print("  조건은 맞았지만 탈락한 구간 %d개:" % len(dropped))
        for side, a, b, why in dropped:
            print("   %-5s station %8.2f ~ %8.2f   %s" % (side, a, b, why))


if __name__ == "__main__":
    main()

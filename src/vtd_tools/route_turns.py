#!/usr/bin/env python3
"""
경로 CSV 에서 좌/우회전 지점을 미리 계산해 .turn.csv 로 만든다.

  vtd route_turns course.route.csv course.route.turn.csv

왜 미리 계산하나
  주행 중에는 heading 을 위치 미분으로만 알 수 있어 잡음이 크다. 경로는 주행 전에
  확정되므로, 어디서 몇 도 도는지 미리 재두면 주행 중에는 station 조회만 하면 된다.

어떻게 판정하나
  각 점의 heading 을 앞뒤 3점으로 잡고(잡음 억제), 앞으로 WIN m 구간의 누적
  heading 변화를 본다. TURN_DEG 를 넘으면 회전, 부호로 좌(1)/우(2)를 가른다.
  (heading 은 atan2(dy,dx) 라 반시계=좌회전=양수)

  실측 2026-09-07: 대회 코스는 임계 25~80도 어디로 잡아도 좌 0 / 우 5 로 같다.
  창을 20/25/30 m 로 바꿔도 같다. 판정이 임계값에 무감각해서 여유를 크게 잡았다.

유턴은 왜 빼나
  누적 heading 변화를 +-180도로 접기(norm) 때문에, 유턴은 +179 로도 -179 로도
  나온다. 그래서 같은 유턴 한 번이 좌/우 구간으로 동시에 잡혀 서로 겹친다
  (2026-09-07 역순 코스 실측: 겹치는 쌍 10개, 그중 방향 충돌 4쌍).
  지시등을 반대로 켜는 건 안 켜는 것보다 나쁠 수 있어서 유턴은 아예 뺀다.
  경계값 근거: 실측상 진짜 회전은 |각| <= 105도, 유턴은 >= 176도로 확실히 갈린다.
  110~170 어느 값을 써도 결과가 같아서 가운데인 150 을 쓴다.
  [미확인] 규정에 유턴 시 지시등 의무가 있는지는 확인된 바 없다.

언제 켜나
  규정이 "차로 변경 시 3초 내 미점등 -3점" 이므로, 회전 시작 3초보다 더 일찍 켠다.
  LEAD_SEC(4.0초) x SPEED_REF 로 거리를 잡는다. 7.9 m/s 면 31.6 m 전.
  3초(23.7 m)가 아니라 4초로 잡는 이유: 점등 지점을 순항보다 빠르게 통과해도
  3초가 남도록 하기 위해서다 (속도가 순항의 133% 여도 3초 확보).
"""
import csv, math, sys
from vtd_tools import paths

SRC = paths.find(sys.argv[1] if len(sys.argv) > 1 else "course.route.csv")
OUT = paths.out(sys.argv[2] if len(sys.argv) > 2 else "course.route.turn.csv")

WIN       = 25.0    # m, 누적 heading 변화를 보는 창
TURN_DEG  = 45.0    # 도, 이보다 크면 회전으로 본다
MERGE_M   = 8.0     # m, 이만큼 떨어지면 다른 회전으로 본다
LEAD_SEC  = 4.0     # s, 회전 시작 이만큼 전에 켠다 (규정 3초 + 여유 1초)
SPEED_REF = 7.9     # m/s, 리드거리 환산 기준 (순항속도)
OFF_AFTER = 5.0     # m, 회전이 끝나고 이만큼 더 간 뒤 끈다
UTURN_DEG = 150.0   # 도, 이보다 크면 유턴으로 보고 회전 목록에서 뺀다 (아래 설명)

LEAD_M = LEAD_SEC * SPEED_REF        # 31.6 m

pts = [(float(r["x"]), float(r["y"]), float(r["traveled"]))
       for r in csv.DictReader(open(SRC))]
if len(pts) < 10:
    sys.exit("경로 점이 너무 적다 (%d점): %s" % (len(pts), SRC))

def norm(a):
    while a >  math.pi: a -= 2*math.pi
    while a < -math.pi: a += 2*math.pi
    return a

def hdg(i, k=3):
    a = pts[max(0, i-k)]; b = pts[min(len(pts)-1, i+k)]
    return math.atan2(b[1]-a[1], b[0]-a[0])

H = [hdg(i) for i in range(len(pts))]

# 앞으로 WIN m 구간의 누적 heading 변화
delta, j = [0.0]*len(pts), 0
for i in range(len(pts)):
    while j < len(pts)-1 and pts[j][2] - pts[i][2] < WIN:
        j += 1
    delta[i] = math.degrees(norm(H[j] - H[i]))

# 회전 구간으로 묶는다
segs, cur = [], None
for i, d in enumerate(delta):
    s = 1 if d > TURN_DEG else (2 if d < -TURN_DEG else 0)
    if not s:
        continue
    if cur is None or cur[0] != s or pts[i][2] - cur[2] > MERGE_M:
        cur = [s, pts[i][2], pts[i][2], d]
        segs.append(cur)
    else:
        cur[2] = pts[i][2]
        if abs(d) > abs(cur[3]):
            cur[3] = d

# 유턴은 부호가 불안정해서 뺀다 (좌/우 구간이 같은 자리에 동시에 잡힌다)
uturn = [x for x in segs if abs(x[3]) > UTURN_DEG]
segs  = [x for x in segs if abs(x[3]) <= UTURN_DEG]

with open(OUT, "w", newline="") as f:
    w = csv.writer(f)
    w.writerow(["on_station", "off_station", "signal", "turn_deg", "start_station"])
    for s, a, b, d in segs:
        w.writerow(["%.2f" % max(0.0, a - LEAD_M), "%.2f" % (b + OFF_AFTER),
                    s, "%.1f" % d, "%.2f" % a])

print("회전 %d곳 (좌 %d / 우 %d) -> %s"
      % (len(segs), sum(1 for x in segs if x[0] == 1),
         sum(1 for x in segs if x[0] == 2), OUT))
print("  창 %.0fm / 임계 %.0f도 / 리드 %.1f초(%.1fm) / 종료여유 %.1fm"
      % (WIN, TURN_DEG, LEAD_SEC, LEAD_M, OFF_AFTER))
for s, a, b, d in segs:
    print("   %s회전  점등 %7.2f m -> 소등 %7.2f m   (회전 %.1f~%.1f m, %.0f도)"
          % ("좌" if s == 1 else "우", max(0.0, a-LEAD_M), b+OFF_AFTER, a, b, d))
for s, a, b, d in uturn:
    print("   !! 유턴으로 보고 제외: %.1f~%.1f m (%.0f도) - 지시등 안 켬" % (a, b, d))

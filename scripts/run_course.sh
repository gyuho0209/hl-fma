#!/usr/bin/env bash
# 대회 현장 절차: 받은 waypoint CSV 하나로 주행 준비를 끝낸다.
#
#   scripts/run_course.sh course.csv            # 경로 생성 + 점검 (약 60초)
#   scripts/run_course.sh course.csv 7.9        # 순항속도까지 정해 주행 명령을 찍어준다
#   scripts/run_course.sh course.csv 7.9 --drive   # 점검 통과하면 바로 주행
#
# 입력은 대회가 주는 waypoint CSV (seq,x,y).
# 출력은 전부 입력과 같은 폴더에 만든다.
#   <이름>.route.csv         주행 경로
#   <이름>.route.stops.csv   정지선   (drive_ego_route 가 이름으로 자동으로 찾는다)
#   <이름>.route.curv.csv    도로 곡률 (  "                                    )
#   <이름>.route.turn.csv    지시등 구간
#   <이름>.route.lanes.csv   차로 구성 (회피가 쓴다)
#   <이름>.route.avoid.csv   회피 가능 구간 (없으면 회피가 꺼진다)
#
# 왜 스크립트인가: 이 셋을 손으로 순서대로 치면 60초인데, 15분 제한에서
# 오타 한 번이 그보다 비싸다. 그리고 이상한 CSV 는 일찍 잡아야 한다.
set -u

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
VTD="$ROOT/bin/vtd"

SRC="${1:-}"
SPEED="${2:-}"
DRIVE=0
for a in "$@"; do [ "$a" = "--drive" ] && DRIVE=1; done

if [ -z "$SRC" ]; then
    sed -n '2,14p' "${BASH_SOURCE[0]}" | sed 's/^# \?//'
    exit 2
fi
[ -f "$SRC" ] || { echo "!! 입력 파일이 없다: $SRC"; exit 1; }

# 절대경로로 만들어 넘긴다. paths.out() 은 구분자 없는 이름을 무조건 data/ 로 돌리므로,
# 맨이름(course.csv)으로 부르면 산출물이 data/ 로 가고 아래 점검은 cwd 에서 찾다 깨진다.
BASE="$(cd "$(dirname "$SRC")" && pwd)/$(basename "$SRC" .csv)"
ROUTE="$BASE.route.csv"
T0=$(date +%s)
say() { printf '\n=== %s  (%ds 경과) ===\n' "$1" "$(( $(date +%s) - T0 ))"; }
die() { printf '\n!! %s\n' "$1"; shift; for l in "$@"; do printf '   %s\n' "$l"; done; exit 1; }

say "1/4  경로 생성"
"$VTD" make_route_seq "$SRC" "$ROUTE" || die "경로 생성 실패" \
    "waypoint 가 도로에 안 붙었거나(스냅 실패), 두 waypoint 사이에 길이 없다." \
    "출력의 'seq N -> M 경로를 찾지 못했습니다' 줄에서 어느 구간인지 확인할 것." \
    "대응: 그 구간 waypoint 를 도로 쪽으로 몇 m 옮겨 다시 돌린다."

say "2/4  정지선 추출"
# 맵에서 정지선·신호 원본부터 다시 뽑는다 (둘이 합쳐 1.4초).
# 이 둘은 맵에서 나오는 파일인데 여기서 안 만들면 data/ 의 옛 맵 것이 그대로 쓰인다.
# 대회 맵이 다르면 정지선이 통째로 어긋나고 아무도 모른다. 캐시를 믿느니 매번 만든다.
"$VTD" xodr_stoplines && "$VTD" xodr_signals || die "맵에서 정지선/신호를 못 뽑았다" \
    "VTD_XODR (또는 config.toml 의 [vtd] xodr) 가 대회 맵을 가리키는지 확인할 것." \
    "지금 값 보기:  PYTHONPATH=src python3 -m vtd_tools.config"
"$VTD" make_route_stops "$ROUTE" "$BASE.route.stops.csv" || die "정지선 추출 실패" \
    "대응: 이 파일 없이도 달릴 수는 있다. --ignore-lights 로 신호를 끄고 주행."

say "3/4  도로 곡률 추출"
"$VTD" route_curvature "$ROUTE" "$BASE.route.curv.csv" || die "곡률 추출 실패" \
    "대응: 이 파일 없이도 달릴 수는 있다. --no-road-curv 로 폴리라인 곡률 사용."

say "3.5/4  방향지시등 구간 추출"
"$VTD" route_turns "$ROUTE" "$BASE.route.turn.csv" || die "지시등 구간 추출 실패" \
    "대응: 이 파일 없이도 달릴 수는 있다. 지시등이 항상 소등될 뿐이다 (규정상 회전마다 -3점)."

# 차로 표와 회피 구간표. 이 둘이 없으면 drive_ego_route 가 '횡오프셋 회피 비활성'
# 경고만 찍고 달린다 - 막히면 탈출 사다리 2단계(순항 회피)를 건너뛰고 3단계(정지
# 탈출)·4단계(관통, -6 감수)로 간다. 2026-09-11 까지 이 스크립트가 둘을 안 만들어서
# 당일 경로로는 회피가 늘 꺼져 있었다.
# avoid 는 lanes 를 읽으므로 순서가 이렇다. lanes 가 18초쯤 걸린다 (course 1159점).
say "3.6/4  차로 표 추출"
"$VTD" route_lanes "$ROUTE" || die "차로 표 추출 실패" \
    "대응: 이 파일 없이도 달릴 수는 있다. 회피(탈출 사다리 2단계)가 꺼질 뿐이다." \
    "      막히면 3단계 정지 탈출 / 4단계 관통(-6 감수)으로 간다." \
    "      이 경우 3.7 단계(회피 구간표)도 만들 수 없으므로 건너뛰고 주행한다."

say "3.7/4  회피 구간표 추출"
"$VTD" route_avoid "$ROUTE" || die "회피 구간표 추출 실패" \
    "대응: 이 파일 없이도 달릴 수는 있다. 회피(탈출 사다리 2단계)가 꺼질 뿐이다." \
    "      막히면 3단계 정지 탈출 / 4단계 관통(-6 감수)으로 간다."

say "4/4  점검"
PYTHONPATH="$ROOT/src" python3 - "$SRC" "$ROUTE" "$BASE.route.stops.csv" "$BASE.route.curv.csv" <<'PY'
import csv, math, sys
src, route, stops, curv = sys.argv[1:5]

wp  = [(int(r["seq"]), float(r["x"]), float(r["y"])) for r in csv.DictReader(open(src))]
pts = [(float(r["x"]), float(r["y"]), float(r["traveled"])) for r in csv.DictReader(open(route))]
wp.sort()

bad = []
print("  waypoint %d개 (seq %d~%d)" % (len(wp), wp[0][0], wp[-1][0]))
if [s for s, _, _ in wp] != list(range(wp[0][0], wp[0][0] + len(wp))):
    bad.append("seq 가 연속이 아니다 - 대회가 준 파일이 맞는지 확인할 것")

print("  경로 %d점, 길이 %.0f m" % (len(pts), pts[-1][2]))
if len(pts) < 10:
    bad.append("경로 점이 너무 적다 (%d점) - 생성이 사실상 실패했다" % len(pts))

worst = 0.0
for s, x, y in wp:
    d = min(math.hypot(px - x, py - y) for px, py, _ in pts)
    worst = max(worst, d)
    if d > 5.0:
        bad.append("seq %d 가 생성 경로에서 %.1f m 떨어져 있다" % (s, d))
print("  waypoint 가 경로에서 벗어난 최대 거리: %.2f m" % worst)

try:
    rows = list(csv.DictReader(open(stops)))
    n_sig = sum(1 for r in rows if r["signalized"] == "1")
    print("  정지선 %d곳 (신호 있음 %d)  <- 주행은 신호 있는 %d곳만 쓴다" % (len(rows), n_sig, n_sig))
    if n_sig == 0:
        bad.append("신호 있는 정지선이 0곳이다 - 주행이 신호를 전혀 안 본다 (맵이 맞는지 확인)")
except OSError:
    bad.append("정지선 파일을 못 읽었다")

try:
    rows = list(csv.DictReader(open(curv)))
    miss = sum(1 for r in rows if not r["radius"])
    rate = 100.0 * miss / max(1, len(rows))
    print("  곡률 %d점 중 매칭 실패 %d점 (%.0f%%)" % (len(rows), miss, rate))
    if rate > 30.0:
        bad.append("곡률 매칭 실패가 %.0f%% 다 - 코너 감속이 부실해진다" % rate)
except OSError:
    bad.append("곡률 파일을 못 읽었다")

if bad:
    print("\n  ** 확인 필요 **")
    for b in bad:
        print("   - " + b)
    sys.exit(3)
print("\n  이상 없음")
PY
CHECK=$?

# 되돌아오는 구간(유턴·회차로) 경고. 경고만 하고 주행을 막지 않으므로 CHECK 에 안 넣는다.
"$VTD" route_selfcross "$ROUTE" || true

ELAPSED=$(( $(date +%s) - T0 ))
printf '\n----------------------------------------\n'
printf '준비 완료  (총 %d초)\n' "$ELAPSED"
printf '  경로     %s\n' "$ROUTE"
printf '  정지선   %s\n' "$BASE.route.stops.csv"
printf '  곡률     %s\n' "$BASE.route.curv.csv"
printf '  지시등   %s\n' "$BASE.route.turn.csv"
printf '  차로     %s\n' "$BASE.route.lanes.csv"
printf '  회피     %s\n' "$BASE.route.avoid.csv"

if [ "$CHECK" -ne 0 ]; then
    printf '\n!! 점검에서 걸린 항목이 있다. 위를 보고 판단할 것.\n'
    printf '   그래도 달리려면 아래 명령을 직접 실행한다.\n'
fi

CMD="$ROOT/bin/vtd drive_ego_route $ROUTE ${SPEED:-7.9}"
printf '\n주행:\n  %s\n' "$CMD"
printf '\n먼저 시나리오를 올릴 것:\n  %s/scripts/reload_scenario.sh <시나리오.xml>\n' "$ROOT"

if [ "$DRIVE" -eq 1 ] && [ "$CHECK" -eq 0 ]; then
    printf '\n--drive: 주행 시작\n'
    exec "$ROOT/bin/vtd" drive_ego_route "$ROUTE" "${SPEED:-7.9}"
fi

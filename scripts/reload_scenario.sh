#!/usr/bin/env bash
# 시나리오 파일을 고친 뒤 디스크에서 다시 읽어 재시작한다.
# GUI의 Init/Start만 눌러서는 반영되지 않는다 (TaskControl이 옛 사본을 캐싱함).
#
#   ./reload_scenario.sh HL_FMA_VTD_LivingLab_EgoRoute.xml
#
# **단계가 하나라도 실패하면 거기서 멈춘다.** 그리고 마지막에 **정말 그 시나리오가
# 올라갔는지 확인한다.** 예전에는 네 단계를 다 "성공"으로 찍고 끝났는데 SCP 가
# 엉뚱한 호스트로 나가 아무것도 안 닿은 일이 있었다 (2026-09-11, 세션 A 두 번).
# 올렸다고 생각하고 주행하면 엉뚱한 시나리오가 도는 채로 끝난다.
set -u
D="$(dirname "$0")"
. "$D/_env.sh"

DEFAULT="HL_FMA_VTD_LivingLab_EgoRoute.xml"      # race_day.sh 가 쓰는 것과 같은 것
S="${1:-$DEFAULT}"
if [ $# -eq 0 ]; then
    echo "!! 시나리오를 안 줬다 -> 기본값 $DEFAULT 을 쓴다."
    echo "!!   당일에는 파일명을 반드시 인자로 줄 것. (예전 기본값은 NewPlayer.xml 이었다)"
fi

TC=/tmp/taskRec_TaskControl.txt
before=0
[ -f "$TC" ] && before=$(grep -ac "scenario file is" "$TC" || true)

echo "보내는 곳: $VTD_HOST:$VTD_SCP_PORT   시나리오: $S"

step () {   # step "이름" '<SCP>' 대기초
    echo "[$1] $2"
    if ! "$D/_scp.sh" "$2"; then
        echo "!! [$1] 에서 멈춘다. VTD 에 명령이 안 닿았다." >&2
        echo "!!   VTD 가 이 PC 에서 돌면:  VTD_HOST=127.0.0.1 $0 $S" >&2
        exit 1
    fi
    sleep "$3"
}

step "1/4 Stop"         '<SimCtrl><Stop/></SimCtrl>'                          3
step "2/4 LoadScenario" "<SimCtrl><LoadScenario filename=\"$S\"/></SimCtrl>"  8
step "3/4 Init"         '<SimCtrl><Init/></SimCtrl>'                         10
step "4/4 Start"        '<SimCtrl><Start/></SimCtrl>'                         3

# --- 정말 올라갔나 -------------------------------------------------------------
echo
echo "--- 확인 ---"
if [ ! -f "$TC" ]; then
    echo "!! $TC 가 없다 - VTD 가 다른 PC 에서 도는 것으로 보인다."
    echo "!!   **여기서는 확인이 안 된다.** VTD PC 에서 직접 볼 것:"
    echo "!!     grep -a 'scenario file is' $TC | tail -1"
    echo "!!   그리고 도로 수로도 가른다 (우리 맵 651 / Germany_2018 데모 135)."
    exit 0
fi
after=$(grep -ac "scenario file is" "$TC" || true)
if [ "$after" -le "$before" ]; then
    echo "!! TaskControl 이 새 시나리오를 안 읽었다 (로그 줄이 안 늘었다: $before -> $after)." >&2
    echo "!!   명령은 나갔는데 반영이 안 된 것이다. 다시 실행할 것." >&2
    exit 1
fi
LOADED=$(grep -a "scenario file is" "$TC" | tail -1 | sed 's/.*scenario file is <\(.*\)>.*/\1/')
echo "실제 로드됨: $LOADED"
if [ "$(basename "$LOADED")" != "$(basename "$S")" ]; then
    echo "!! 요청한 것과 다르다: 요청 $(basename "$S") / 실제 $(basename "$LOADED")" >&2
    exit 1
fi
echo "요청과 일치."
grep -a -A5 "Player selections:" /tmp/taskRec_Traffic.txt 2>/dev/null | tail -6 \
  || echo "(플레이어 수는 확인 못 함 - /tmp/taskRec_Traffic.txt 없음)"
echo
echo "Ego 는 EXT, 나머지는 INT 여야 정상이다."

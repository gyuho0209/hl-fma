#!/usr/bin/env bash
# **로컬 1대 연습용이다. 대회 당일에는 쓰지 않는다.**
# 이 PC 에서 VTD 실행 -> 시나리오 로드 -> 참가자 인터페이스 대기 -> 주행 시작.
#
# 당일은 2대 구성이다 - VTD 는 운영측 PC 에서 돌고 시나리오도 운영측이 올린다.
# 이 스크립트는 그 둘을 이 PC 에서 직접 하므로 절차 자체가 안 맞는다.
# 또 TASK_HOST 기본값이 127.0.0.1 이라 config.toml 의 host 도 안 따른다.
# 당일 절차는 docs/race_day_cheatsheet.md ("당일 쓰지 않는 명령" 표에 이 스크립트가 있다).
# (2026-09-11 까지 이 주석이 "대회/사전테스트 당일" 이라고 적고 있었다.)
#
# 사용법:
#   scripts/race_day.sh          # 순항속도 기본 7.9 m/s
#   scripts/race_day.sh 10       # 순항속도 지정
#
# 사전조건: data/course.route.csv 가 이미 만들어져 있을 것.
#   (USB 원본 CSV -> data/course.csv 로 복사 -> scripts/run_course.sh data/course.csv 로 생성)
#   자세한 순서는 docs/race_day_cheatsheet.md 참고.
set -u

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
VTD_BIN_DIR="$HOME/VIRES/VTD.2025.2/bin"
SCENARIO="HL_FMA_VTD_LivingLab_EgoRoute.xml"
ROUTE="$ROOT/data/course.route.csv"
SPEED="${1:-7.9}"
TASK_HOST="${VTD_HOST:-127.0.0.1}"
TASK_PORT="${VTD_TASK_PORT:-9910}"
SCP_PORT="${VTD_SCP_PORT:-48179}"
BOOT_TIMEOUT=120     # VTD 기동 대기 상한
PORT_TIMEOUT=60      # 9910 열림 대기 상한
POLL_INTERVAL=2
SETTLE_SEC=5         # 모든 태스크가 뜬 뒤 SCP 명령을 보내기까지의 여유
EXPECTED_TASKS=5     # 00_HL_VTD 셋업이 띄우는 태스크 수 (ParamServer/TaskControl/Traffic/VtGui/hlvtdMediaMTX)
VTD_LOG=/tmp/race_day_vtdStart.log

T0=$(date +%s)
say() { printf '\n=== %s  (%ds 경과) ===\n' "$1" "$(( $(date +%s) - T0 ))"; }
die() { printf '\n!! %s\n' "$1"; exit 1; }

# 포트가 실제로 접속을 받는지 한 번 확인한다.
port_open() {
    (exec 3<>"/dev/tcp/$TASK_HOST/$1") 2>/dev/null || return 1
    exec 3>&- 3<&- 2>/dev/null
    return 0
}

# VTD 가 모든 태스크 기동을 끝냈는지 기다린다.
#
# 프로세스 존재 + 48179 포트 바인딩만으로 판단하면 안 된다. TaskControl/VtGui 는
# 실행 2초 만에 뜨고 VtGui 가 포트를 바로 잡지만, 그때 SCP 명령을 보내면
# TaskControl 이 "No handling STOP/START" 로 거부한다 (2026-09-04 실측).
# VTD 자신이 찍는 "task <X> success [task running = true]" 5줄을 기다리는 게 확실하다.
wait_for_boot() {
    local waited=0 n=0
    while [ "$waited" -lt "$BOOT_TIMEOUT" ]; do
        n=$(grep -c "success \[task running = true\]" "$VTD_LOG" 2>/dev/null); n=${n:-0}
        if [ "$n" -ge "$EXPECTED_TASKS" ] && port_open "$SCP_PORT"; then
            sleep "$SETTLE_SEC"      # 마지막 태스크가 자리잡을 여유
            return 0
        fi
        sleep "$POLL_INTERVAL"
        waited=$((waited + POLL_INTERVAL))
        printf '  ...기동 대기 (%ds/%ds, 태스크 %s/%s)\n' "$waited" "$BOOT_TIMEOUT" "$n" "$EXPECTED_TASKS"
    done
    return 1
}

# 참가자 인터페이스(9910)가 열릴 때까지 기다린다.
wait_for_task_port() {
    local waited=0
    while [ "$waited" -lt "$PORT_TIMEOUT" ]; do
        if port_open "$TASK_PORT"; then
            return 0
        fi
        sleep "$POLL_INTERVAL"
        waited=$((waited + POLL_INTERVAL))
        printf '  ...대기 중 (%ds/%ds)\n' "$waited" "$PORT_TIMEOUT"
    done
    return 1
}

attempt_reload() {
    "$ROOT/scripts/reload_scenario.sh" "$SCENARIO"
}

kill_scenario_editor() {
    # docs/field_card.md: Scenario Editor 가 열려 있으면 시나리오 파일을 조용히 덮어쓴다.
    # VTD 기동 시 셋업이 자동으로 띄우므로 여기서 닫는다.
    if pgrep -f "ScenarioEditor/scenarioEditor" > /dev/null 2>&1; then
        pkill -f "xterm.*-title ScenarioEditor" 2>/dev/null
        pkill -f "ScenarioEditor/scenarioEditor" 2>/dev/null
        sleep 1
        echo "  자동 실행된 ScenarioEditor 를 닫았다 (시나리오 파일 덮어쓰기 방지)"
    fi
}

[ -f "$ROUTE" ] || die "경로 파일이 없다: $ROUTE
   먼저 CSV를 복사하고 run_course.sh 를 돌려 이 파일을 만들 것.
   docs/race_day_cheatsheet.md 참고."

say "0/5  기존 VTD 프로세스 정리"
if pgrep -f "VIRES/VTD.2025.2/Runtime/Core/SimServer/simServer" > /dev/null 2>&1 \
   || pgrep -f "VIRES/VTD.2025.2/bin/vtdStart.sh" > /dev/null 2>&1 \
   || pgrep -f "^/bin/bash ./vtdStart.sh" > /dev/null 2>&1; then
    echo "  기존 VTD가 떠 있다 - 정리 후 새로 시작한다"
    "$VTD_BIN_DIR/vtdStop.sh" > /dev/null 2>&1
    sleep 2
    pkill -9 -f "vtdStart.sh" 2>/dev/null
    pkill -9 -f "VIRES/VTD.2025.2/Runtime/Core/SimServer/simServer" 2>/dev/null
    pkill -9 -f "VIRES/VTD.2025.2/Runtime/Core/VtGui/Vtgui" 2>/dev/null
    pkill -9 -f "SimServer/startSlave.sh" 2>/dev/null
    pkill -9 -f "ParamServer/paramServer" 2>/dev/null
    pkill -9 -f "TaskControl/taskControl" 2>/dev/null
    pkill -9 -f "Traffic/ghostdriver" 2>/dev/null
    pkill -9 -f "ScenarioEditor/scenarioEditor" 2>/dev/null
    pkill -9 -f "Runtime/Tools/ViTee/viTee" 2>/dev/null
    for t in ParamServer TaskControl Traffic hlvtdMediaMTX hlvtdLidarSender ScenarioEditor; do
        pkill -9 -f "xterm.*-title $t" 2>/dev/null
    done
    sleep 2
    echo "  정리 완료"
else
    echo "  기존 VTD 없음, 바로 진행"
fi

say "1/5  VTD 실행"
: > "$VTD_LOG"    # 이전 실행 로그의 success 줄을 잘못 세지 않도록 비운다
# vtdStart.sh 의 마지막 줄은 scpGenerator -w (응답 대기)다. SCP 가 안 붙으면 거기서
# 그대로 매달리므로, 종료를 기다리지 않고 백그라운드로 띄운다. 준비 확인은 아래 폴링이 한다.
( cd "$VTD_BIN_DIR" && DISPLAY="${DISPLAY:-:1}" nohup ./vtdStart.sh > "$VTD_LOG" 2>&1 & )
echo "  vtdStart.sh 백그라운드 실행 (로그: $VTD_LOG)"

say "2/5  VTD 태스크 기동 완료 대기 (최대 ${BOOT_TIMEOUT}s)"
if wait_for_boot; then
    echo "  태스크 ${EXPECTED_TASKS}개 기동 완료 + SCP 포트($SCP_PORT) 응답 확인"
else
    die "VTD가 ${BOOT_TIMEOUT}초 안에 안 떴다.
   $VTD_LOG 를 확인할 것."
fi
kill_scenario_editor

say "3/5  시나리오 로드 ($SCENARIO)"
attempt_reload
echo ""

say "4/5  참가자 인터페이스($TASK_HOST:$TASK_PORT) 대기 (최대 ${PORT_TIMEOUT}s)"
if wait_for_task_port; then
    echo "  포트 열림 확인"
else
    echo "  !! ${PORT_TIMEOUT}초 안에 포트가 안 열렸다 - 한 번 더 리로드 시도"
    attempt_reload
    echo ""
    if wait_for_task_port; then
        echo "  재시도 후 포트 열림 확인"
    else
        die "재시도까지 실패 - 참가자 인터페이스($TASK_HOST:$TASK_PORT)가 안 열렸다.
   VTD 화면을 직접 확인할 것 (TaskControl 창의 에러, Information 팝업 등).
   Traffic 로그도 볼 것:  grep -n 'not existent\\|Config-Error' /tmp/taskRec_Traffic.txt"
    fi
fi

# NO_DRIVE=1 이면 VTD 만 띄우고 멈춘다 (카메라 ROI 보정처럼 주행 전에 화면을 봐야 할 때).
# 대회 당일에는 쓰지 않는다.
if [ "${NO_DRIVE:-0}" = "1" ]; then
    say "5/5  건너뜀 (NO_DRIVE=1) - VTD 만 띄웠다"
    echo "  주행하려면:  ./bin/vtd drive_ego_route $ROUTE $SPEED"
    exit 0
fi

say "5/5  주행 시작 ($ROUTE, ${SPEED} m/s)"
echo "  이 시점부터는 대회 규정상 컨트롤러 PC를 조작하면 안 된다."
exec "$ROOT/bin/vtd" drive_ego_route "$ROUTE" "$SPEED" ${DRIVE_ARGS:-}

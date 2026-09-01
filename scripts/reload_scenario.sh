#!/usr/bin/env bash
# 시나리오 파일을 고친 뒤 디스크에서 다시 읽어 재시작한다.
# GUI의 Init/Start만 눌러서는 반영되지 않는다 (TaskControl이 옛 사본을 캐싱함).
# 사용법: ./reload_scenario.sh [시나리오파일명]
S="${1:-HL_FMA_VTD_LivingLab_NewPlayer.xml}"
D="$(dirname "$0")"
echo "[1/4] Stop";          "$D/_scp.sh" '<SimCtrl><Stop/></SimCtrl>';                      sleep 3
echo "[2/4] LoadScenario";  "$D/_scp.sh" "<SimCtrl><LoadScenario filename=\"$S\"/></SimCtrl>"; sleep 8
echo "[3/4] Init";          "$D/_scp.sh" '<SimCtrl><Init/></SimCtrl>';                      sleep 10
echo "[4/4] Start";         "$D/_scp.sh" '<SimCtrl><Start/></SimCtrl>';                     sleep 3
echo "--- Traffic 플레이어 구성 확인 (Ego는 EXT, New Player는 INT여야 정상) ---"
grep -a -A4 "Player selections:" /tmp/taskRec_Traffic.txt | tail -6

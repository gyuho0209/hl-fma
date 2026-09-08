#!/usr/bin/env bash
# 배경화면 런처 ③ : 사전테스트 (네트워크 확인 -> 접속 -> 경로 점검 -> 주행)
#
# 선배 PC 스크립트의 대응물이다. 이 PC 에는 ROS 가 없어서
# (/opt/ros 없음, ~/vtd_ws 없음) source 두 줄은 넣지 않았다.
# 이 저장소는 파이썬 표준 라이브러리만 쓴다.
ROOT="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/../.." && pwd)"; cd "$ROOT" || { echo "!! 저장소를 찾지 못했다"; read -r _; exit 1; }
scripts/start_pretest.sh "$@"
echo
read -r -p "엔터를 누르면 창을 닫는다 " _

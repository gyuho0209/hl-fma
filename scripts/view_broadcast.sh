#!/usr/bin/env bash
# mainRS_Broadcast 창(채널 0x08)만 차 앞 전방 시점으로 잡는다.
# 사용법: ./view_broadcast.sh ["Ego"] [앞으로m] [높이m]
#
# 왜 필요한가: 기본 시점은 Ego 기준점(뒤차축 중심)에 붙어 있어서 차체와 바퀴가
# 화면을 덮는다 ("차 안에서 찍는 것처럼" 보인다). 카메라를 차 앞으로 빼고 올린다.
#
# 채널 마스크(0x08)를 주므로 mainRS / mainRS_LiDAR / mainRS_TopView 는 안 건드린다.
# 참가자 전방 카메라 스트림(RTSP "front")은 mainRS 쪽 공유메모리(0x0816A)에서
# 나오므로 이 창을 옮겨도 영향이 없다 (Plugins/HLVTD/Runtime/sensor_stream_runner.py:15).
#
# dp 부호 주의: ViewRelative 의 dp 는 **양수가 아래쪽**이다. 창 설정에 -15° 숙임
# (VisualBroadcastDisplay.xml offsetHPR="0 -15 0") 이 박혀 있어 dp=-0.26 으로 상쇄해야
# 수평이 된다. VTD 표본 시나리오도 같은 규약이다 (Scenarios/Parking.xml:109).
#
# 실행 중 상태라서 VTD 를 재기동하면 사라진다 - 그때 다시 돌린다.
P="${1:-Ego}"; FWD="${2:-3.0}"; UP="${3:-2.2}"
"$(dirname "$0")/_scp.sh" "<Camera name=\"CAM_BC\" showOwner=\"true\"><PosRelative player=\"$P\" dx=\"$FWD\" dy=\"0.0\" dz=\"$UP\"/><ViewRelative dh=\"0.0\" dp=\"-0.26\" dr=\"0.0\"/><Set channel=\"0x08\"/></Camera>"
echo "전방 시점 (mainRS_Broadcast, 채널 0x08) -> $P (앞 ${FWD}m / 높이 ${UP}m)"

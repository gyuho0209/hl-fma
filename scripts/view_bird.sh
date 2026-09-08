#!/usr/bin/env bash
# 지정한 차량을 위에서 내려다보는 조감 시점.  사용법: ./view_bird.sh "New Player" [높이거리]
#
# !! 경고 (2026-09-07 확인)
#  - view_chase.sh / view_bird.sh / view_top.sh 는 셋 다 같은 카메라 이름
#    "VIEW_CAMERA" 로 SCP 를 보낸다. 나중에 실행한 것이 앞의 것을 덮어쓴다.
#  - 원래 시점으로 되돌리려면 VTD 를 재기동해야 한다.
#  - drive_ego_route --camera 로 주행하는 중에는 실행하지 말 것.
#    시점이 바뀌면 mainRS 창이 도로를 안 비춰 노면색(어린이보호구역) 판정이 깨진다.
P="${1:-New Player}"; D="${2:-80.0}"
"$(dirname "$0")/_scp.sh" "<Camera name=\"VIEW_CAMERA\" showOwner=\"true\"><Frustum near=\"1.0\" far=\"3000.0\" fovHor=\"70.0\" fovVert=\"42.0\"/><PosTether player=\"$P\" distance=\"$D\" azimuth=\"0.0\" elevation=\"1.1\" slew=\"1\"/><ViewPlayer player=\"$P\"/><Set/></Camera>"
echo "조감 시점 -> $P (거리 ${D}m)"

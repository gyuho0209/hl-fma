#!/usr/bin/env bash
# 지정한 차량 바로 위에서 수직으로 내려다보는 시점 (차선 침범 확인용).
# 사용법: ./view_top.sh "Ego" [높이m]
P="${1:-Ego}"; D="${2:-15.0}"
"$(dirname "$0")/_scp.sh" "<Camera name=\"VIEW_CAMERA\" showOwner=\"true\"><Frustum near=\"1.0\" far=\"200.0\" fovHor=\"60.0\" fovVert=\"60.0\"/><PosTether player=\"$P\" distance=\"$D\" azimuth=\"0.0\" elevation=\"1.5708\" slew=\"1\"/><ViewPlayer player=\"$P\"/><Set/></Camera>"
echo "수직 하향 시점 -> $P (높이 ${D}m)"

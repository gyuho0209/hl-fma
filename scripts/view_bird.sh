#!/usr/bin/env bash
# 지정한 차량을 위에서 내려다보는 조감 시점.  사용법: ./view_bird.sh "New Player" [높이거리]
P="${1:-New Player}"; D="${2:-80.0}"
"$(dirname "$0")/_scp.sh" "<Camera name=\"VIEW_CAMERA\" showOwner=\"true\"><Frustum near=\"1.0\" far=\"3000.0\" fovHor=\"70.0\" fovVert=\"42.0\"/><PosTether player=\"$P\" distance=\"$D\" azimuth=\"0.0\" elevation=\"1.1\" slew=\"1\"/><ViewPlayer player=\"$P\"/><Set/></Camera>"
echo "조감 시점 -> $P (거리 ${D}m)"

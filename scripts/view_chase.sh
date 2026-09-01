#!/usr/bin/env bash
# 지정한 차량을 뒤에서 따라가는 넓은 시점.  사용법: ./view_chase.sh "New Player" [거리]
P="${1:-New Player}"; D="${2:-25.0}"
"$(dirname "$0")/_scp.sh" "<Camera name=\"VIEW_CAMERA\" showOwner=\"true\"><Frustum near=\"1.0\" far=\"1500.0\" fovHor=\"70.0\" fovVert=\"42.0\"/><PosTether player=\"$P\" distance=\"$D\" azimuth=\"0.0\" elevation=\"0.35\" slew=\"1\"/><ViewPlayer player=\"$P\"/><Set/></Camera>"
echo "추적 시점 -> $P (거리 ${D}m)"

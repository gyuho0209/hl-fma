#!/usr/bin/env python3
"""Ego 출발점을 주행 경로의 시작점으로 맞춘다 (시나리오 <Init> 교체).

사용법:  vtd set_ego_start <경로.route.csv> [시나리오.xml]
         시나리오를 생략하면 HL_FMA_VTD_LivingLab_EgoRoute.xml 을 쓴다.

왜 필요한가:
  make_ego_scenario 는 Ego 출발점을 Path03 으로 하드코딩해서 넣는다
  (<PosRoute/> + <PathRef PathId="3"/>). 대회에서 받은 새 waypoint 로 경로를
  만들어도 Ego 는 옛 출발점에 그대로 남아, drive_ego_route 가
  "지금 위치가 경로에서 N m 떨어져 있습니다" 로 주행을 거부한다.

무엇을 하는가:
  경로 CSV 의 첫 점 좌표와 진행 방향을 읽어 Ego 의 <Init> 을
  <PosAbsolute X Y Z Direction AlignToRoad="true"/> 로 바꾼다.
  (Doc/Manuals/Scenario.xsd 기준: Init 은 Speed? + Pos* 택1 + PathRef* 구조,
   Direction 은 angle_t = 0~2pi 라디안)
  원본 시나리오는 .bak 으로 백업한다.
"""
import csv
import math
import os
import re
import shutil
import sys
import xml.dom.minidom

from vtd_tools import paths

HEADING_LOOKAHEAD_M = 2.0      # 방향 계산에 쓸 최소 전방 거리 (바로 다음 점은 간격이 좁아 각이 튄다)

route_arg = sys.argv[1] if len(sys.argv) > 1 else "course.route.csv"
ROUTE = paths.find(route_arg)
SCN = sys.argv[2] if len(sys.argv) > 2 else str(paths.SCENARIO_DIR / "HL_FMA_VTD_LivingLab_EgoRoute.xml")

if not os.path.exists(ROUTE):
    sys.exit("경로 파일이 없습니다: %s" % ROUTE)
if not os.path.exists(SCN):
    sys.exit("시나리오 파일이 없습니다: %s" % SCN)

# --- 1. 경로 시작점과 진행 방향 -------------------------------------------------
with open(ROUTE, encoding="utf-8") as fp:
    rows = list(csv.DictReader(fp))
if len(rows) < 2:
    sys.exit("경로 점이 너무 적습니다 (%d점): %s" % (len(rows), ROUTE))

x0, y0 = float(rows[0]["x"]), float(rows[0]["y"])
ahead = None
for r in rows[1:]:
    if math.hypot(float(r["x"]) - x0, float(r["y"]) - y0) >= HEADING_LOOKAHEAD_M:
        ahead = r
        break
if ahead is None:
    ahead = rows[-1]
heading = math.atan2(float(ahead["y"]) - y0, float(ahead["x"]) - x0) % (2.0 * math.pi)

print("경로 시작점: (%.3f, %.3f)  진행방향: %.6f rad (%.1f deg)"
      % (x0, y0, heading, math.degrees(heading)))

# --- 2. 시나리오의 Ego <Init> 교체 ---------------------------------------------
s = open(SCN, encoding="utf-8").read()
orig_len = len(s)

m = re.search(r'(<Description[^>]*Name="Ego"[^>]*/>\s*\n)(\s*)<Init>.*?</Init>', s, re.S)
if not m:
    sys.exit("Ego 의 <Init> 블록을 찾지 못했습니다: %s" % SCN)

old_init = m.group(0)
prev = re.search(r'<PosAbsolute[^>]*X="([-\d.eE+]+)"[^>]*Y="([-\d.eE+]+)"', old_init)
if prev:
    print("이전 출발점: PosAbsolute (%.3f, %.3f)" % (float(prev.group(1)), float(prev.group(2))))
else:
    pr = re.search(r'PathId="(\d+)"', old_init)
    print("이전 출발점: %s" % ("PathRef PathId=%s (경로 상대 위치)" % pr.group(1) if pr else "형식 미상"))

indent = m.group(2)
new_init = (m.group(1) + indent + "<Init>\n"
            + indent + '    <Speed Value="0.0000000000000000e+00"/>\n'
            + indent + '    <PosAbsolute X="%.16e" Y="%.16e" Z="0.0000000000000000e+00" '
                       'Direction="%.16e" AlignToRoad="true"/>\n' % (x0, y0, heading)
            + indent + "</Init>")
s = s[:m.start()] + new_init + s[m.end():]

# --- 3. 검증 -------------------------------------------------------------------
if 'Control="external"' not in s or 'Name="Ego"' not in s:
    sys.exit("Ego 의 external 설정이 사라졌습니다 - 저장하지 않았습니다")
xml.dom.minidom.parseString(s)          # XML 문법 검사

# --- 4. 백업 후 저장 -----------------------------------------------------------
shutil.copy2(SCN, SCN + ".bak")
open(SCN, "w", encoding="utf-8").write(s)
print("백업: %s.bak" % SCN)
print("저장: %s  (%d -> %d bytes)" % (SCN, orig_len, len(s)))

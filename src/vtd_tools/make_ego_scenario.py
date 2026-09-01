#!/usr/bin/env python3
"""
New Player 시나리오를 바탕으로 'Ego 전용' 시나리오를 만든다.
  - Ego 출발점을 Path03 시작점(C)으로 옮긴다.  Control="external" 은 그대로 둔다.
  - New Player 를 제거한다.
  - Path02 시절의 Ego PlayerActions(트리거)를 제거한다.
원본은 건드리지 않고 새 파일로 저장한다.
"""
import re, sys, os, shutil

from vtd_tools import paths

SRC = sys.argv[1] if len(sys.argv) > 1 else \
    str(paths.SCENARIO_DIR / "HL_FMA_VTD_LivingLab_NewPlayer.xml")
DST = sys.argv[2] if len(sys.argv) > 2 else \
    str(paths.SCENARIO_DIR / "HL_FMA_VTD_LivingLab_EgoRoute.xml")

s = open(SRC, encoding="utf-8").read()
orig_len = len(s)

# 1) New Player 의 <Player> 블록 통째로 제거
m = re.search(r'\n\s*<Player>\s*\n\s*<Description[^>]*Name="New Player"[^>]*/>.*?</Player>', s, re.S)
if not m:
    sys.exit("New Player 블록을 찾지 못했습니다.")
new_player_block = m.group(0)
s = s.replace(new_player_block, "")
print("- New Player 제거 (%d bytes)" % len(new_player_block))

# 2) PlayerActions 제거 (New Player 것과 Path02 시절 Ego 것)
for pat in [r'\n\s*<PlayerActions Player="New Player"\s*/>',
            r'\n\s*<PlayerActions Player="Ego">.*?</PlayerActions>',
            r'\n\s*<PlayerActions Player="Ego"\s*/>']:
    s, n = re.subn(pat, "", s, flags=re.S)
    if n: print("- PlayerActions 제거 x%d" % n)

# 3) Ego 의 <Init> 를 Path03 시작점으로 교체
m = re.search(r'(<Description[^>]*Name="Ego"[^>]*/>\s*\n)(\s*)<Init>.*?</Init>', s, re.S)
if not m:
    sys.exit("Ego 의 <Init> 블록을 찾지 못했습니다.")
indent = m.group(2)
new_init = (m.group(1) + indent + "<Init>\n"
            + indent + '    <Speed Value="0.0000000000000000e+00"/>\n'
            + indent + "    <PosRoute/>\n"
            + indent + '    <PathRef StartS="0.0000000000000000e+00" EndAction="stop" '
                       'TargetS="5.0000000000000000e+03" StartLane="-1" PathId="3"/>\n'
            + indent + "</Init>")
s = s[:m.start()] + new_init + s[m.end():]
print("- Ego 출발점 -> Path03 시작점 (track 30, lane -1, s=0)")

# 검증
assert 'Control="external"' in s and 'Name="Ego"' in s, "Ego의 external 설정이 사라졌습니다"
assert "New Player" not in s, "New Player 잔재가 남아 있습니다"
import xml.dom.minidom
xml.dom.minidom.parseString(s)          # XML 문법 검사

if os.path.exists(DST):
    shutil.copy2(DST, DST + ".bak")
open(DST, "w", encoding="utf-8").write(s)
print("저장: %s  (%d -> %d bytes)" % (DST, orig_len, len(s)))

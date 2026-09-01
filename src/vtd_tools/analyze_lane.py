#!/usr/bin/env python3
"""
주행 중 차선 이탈을 정량화한다.
RDB pkg5(ROAD_POS: laneId, laneOffset) + pkg6(LANE_INFO: width, type) + pkg9(위치, 누적거리)

바퀴 밖으로 나간 양 = |laneOffset| + 차폭/2 - 차선폭/2   (양수면 차선을 밟은 것)
"""
import sys, re
from collections import defaultdict

DUMP = sys.argv[1]
HALF_W = 1.886 / 2.0                     # 아이오닉6 차폭의 절반
LANE_TYPE = {0: "none", 1: "driving", 2: "?", 3: "?", 4: "?", 5: "?", 6: "border", 7: "?"}

txt = open(DUMP, errors="replace").read()
msgs = re.split(r"message: version", txt)[1:]

frames = {}
for b in msgs:
    tm = re.search(r"simTime = ([\d.]+)", b)
    if not tm:
        continue
    t = float(tm.group(1))
    f = frames.setdefault(t, {})
    m = re.search(r"name\s+= Ego\s+.*?position\s+x/y/z = ([-\d.]+) / ([-\d.]+).*?distance = ([\d.]+)", b, re.S)
    if m:
        f["xy"] = (float(m.group(1)), float(m.group(2)))
        f["dist"] = float(m.group(3))
    m = re.search(r"playerId\s+roadId\s+laneId\s+flags[^\n]*\n\s*"
                  r"1\s+(\d+)\s+(-?\d+)\s+0x[0-9a-fA-F]+\s+([-+\d.]+)\s+([-+\d.]+)\s+([-+\d.]+)", b)
    if m:
        f["rp"] = {"road": m.group(1), "lane": int(m.group(2)),
                   "s": float(m.group(3)), "t": float(m.group(4)), "off": float(m.group(5))}
    lanes = {}
    for lm in re.finditer(r"playerId roadId\s+id neighborMask[^\n]*\n((?:\s+\d+\s+\d+\s+[-+\d]+[^\n]*\n)+)", b):
        for row in lm.group(1).strip().split("\n"):
            c = row.split()
            if len(c) >= 15 and c[0] == "1":
                lanes[int(c[2])] = {"width": float(c[9]), "type": int(c[14])}
    if lanes:
        f["lanes"] = lanes

out = []
for t in sorted(frames):
    f = frames[t]
    if "rp" not in f or "dist" not in f:
        continue
    lid = f["rp"]["lane"]
    li = f.get("lanes", {}).get(lid)
    if not li or li["width"] <= 0:
        continue
    over = abs(f["rp"]["off"]) + HALF_W - li["width"] / 2.0
    out.append((t, f["dist"], f["rp"]["road"], lid, f["rp"]["off"], li["width"], li["type"], over))

if not out:
    sys.exit("분석할 프레임이 없습니다")

print("분석 프레임 %d개 (주행 %.0f m)\n" % (len(out), out[-1][1]))

# 1) 주행차선이 아닌 곳에 있었던 구간
notdriving = [r for r in out if r[6] != 1]
print("주행차선(type=1)이 아닌 차선에 있던 프레임: %d개 (%.2f%%)"
      % (len(notdriving), 100.0*len(notdriving)/len(out)))
if notdriving:
    print("   구간(누적거리 m):")
    seg = []
    for r in notdriving:
        if seg and r[1] - seg[-1][1] < 5: seg.append(r)
        else:
            if seg: print("     %7.1f ~ %7.1f m  road=%s lane=%d type=%d"
                          % (seg[0][1], seg[-1][1], seg[0][2], seg[0][3], seg[0][6]))
            seg = [r]
    if seg: print("     %7.1f ~ %7.1f m  road=%s lane=%d type=%d"
                  % (seg[0][1], seg[-1][1], seg[0][2], seg[0][3], seg[0][6]))

# 2) 차선을 밟은 구간
over = [r for r in out if r[7] > 0]
print("\n차선을 밟은 프레임(바퀴가 선 밖): %d개 (%.2f%%)" % (len(over), 100.0*len(over)/len(out)))
segs, cur = [], []
for r in over:
    if cur and r[1] - cur[-1][1] < 5: cur.append(r)
    else:
        if cur: segs.append(cur)
        cur = [r]
if cur: segs.append(cur)
print("   %-20s %-7s %-6s %-9s %-9s %s" % ("구간(m)", "road", "lane", "최대초과", "차선폭", "최대offset"))
for g in segs:
    w = max(g, key=lambda r: r[7])
    print("   %8.1f~%8.1f %-7s %-6d %+8.3fm %8.2fm %+8.3fm"
          % (g[0][1], g[-1][1], w[2], w[3], w[7], w[5], w[4]))

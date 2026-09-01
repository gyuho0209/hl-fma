#!/usr/bin/env python3
"""
'차체가 차선 경계를 넘었는가' 를 센다 (감점 기준에 맞춘 엄격한 측정).

같은 프레임의 LANE_INFO 에서만 폭을 읽는다 (캐시 안 씀 - 캐시는 값이 오염된다).
넘은 양 = |laneOffset| + 차폭/2 - 차선폭/2
넘어간 쪽 이웃 차선의 xodr 타입도 같이 본다.
"""
import sys, re

from vtd_tools import paths

HALF_W = 1.886 / 2.0
X = str(paths.XODR)
src = open(X, encoding="utf-8", errors="replace").read()
xtype = {}
for rm in re.finditer(r'<road\b([^>]*)>(.*?)</road>', src, re.S):
    rid = re.search(r'id="(\d+)"', rm.group(1)).group(1)
    for lm in re.finditer(r'<lane ([^>]*)>', rm.group(2)):
        a = dict(re.findall(r'(\w+)="([^"]*)"', lm.group(1)))
        xtype[(rid, a.get("id"))] = a.get("type")

# ROAD_POS / LANE_INFO / OBJECT_STATE 는 각각 별도 메시지로 오므로 simTime 으로 묶는다
txt = open(sys.argv[1], errors="replace").read()
byt = {}
for b in re.split(r"message: version", txt)[1:]:
    tm = re.search(r"simTime = ([\d.]+)", b)
    if not tm:
        continue
    rec = byt.setdefault(float(tm.group(1)), {})
    d = re.search(r"name\s+= Ego\s+.*?distance = ([\d.]+)", b, re.S)
    if d:
        rec["dist"] = float(d.group(1))
    p = re.search(r"playerId\s+roadId\s+laneId\s+flags[^\n]*\n\s*1\s+(\d+)\s+(-?\d+)\s+0x[0-9a-fA-F]+"
                  r"\s+([-+\d.]+)\s+([-+\d.]+)\s+([-+\d.]+)", b)
    if p:
        rec["rp"] = (p.group(1), p.group(2), float(p.group(5)))
    for lm in re.finditer(r"playerId roadId\s+id neighborMask[^\n]*\n((?:\s+\d+\s+\d+\s+[-+\d]+[^\n]*\n)+)", b):
        for row in lm.group(1).strip().split("\n"):
            c = row.split()
            if len(c) >= 15 and c[0] == "1":
                rec.setdefault("lanes", {})[(c[1], c[2])] = float(c[9])

frames = []
last_dist = None
for t in sorted(byt):
    r = byt[t]
    if "dist" in r:
        last_dist = r["dist"]
    if "rp" in r and "lanes" in r and last_dist is not None:
        frames.append((last_dist, r["rp"][0], r["rp"][1], r["rp"][2], r["lanes"]))

if not frames:
    sys.exit("프레임 없음")

res = []
for dist, road, lane, off, lanes in frames:
    w = lanes.get((road, lane))
    if not w or w <= 0.1:
        continue
    over = abs(off) + HALF_W - w / 2.0
    # 넘어간 쪽 이웃 차선. OpenDRIVE 에서 +t 는 항상 왼쪽(차선번호 증가) 방향이다.
    li = int(lane)
    nb = str(li + 1) if off > 0 else str(li - 1)
    res.append((dist, road, lane, off, w, over, xtype.get((road, nb), "?"), xtype.get((road, lane), "?")))

print("폭 자료가 같은 프레임에 온 경우: %d / %d (%.1f%%)"
      % (len(res), len(frames), 100.0*len(res)/len(frames)))
touch = [r for r in res if r[5] > 0]
print("차체가 차선 경계를 넘은 프레임: %d개 (%.2f%%)" % (len(touch), 100.0*len(touch)/len(res)))
bad = [r for r in touch if r[6] != "driving"]
print("그중 넘어간 쪽이 주행차선이 아닌 경우: %d개 (%.2f%%)\n" % (len(bad), 100.0*len(bad)/len(res)))

segs, cur = [], []
for r in bad:
    if cur and r[0] - cur[-1][0] < 6: cur.append(r)
    else:
        if cur: segs.append(cur)
        cur = [r]
if cur: segs.append(cur)
print("%-22s %-7s %-6s %-9s %-10s %s" % ("구간(m)", "road", "lane", "최대초과", "이웃타입", "현재차선"))
for g in segs:
    m = max(g, key=lambda r: r[5])
    print("%8.1f ~ %8.1f  %-7s %-6s %+8.3fm %-10s %s" % (g[0][0], g[-1][0], m[1], m[2], m[5], m[6], m[7]))

#!/usr/bin/env python3
"""RDB 덤프에서 '주행차선(driving)이 아닌 차선'에 있던 프레임을 센다. xodr 차선 타입이 기준."""
import sys, re

from vtd_tools import paths

X=str(paths.XODR)
src=open(X,encoding='utf-8',errors='replace').read()
xtype={}
for rm in re.finditer(r'<road\b([^>]*)>(.*?)</road>', src, re.S):
    rid=re.search(r'id="(\d+)"', rm.group(1)).group(1)
    for lm in re.finditer(r'<lane ([^>]*)>', rm.group(2)):
        a=dict(re.findall(r'(\w+)="([^"]*)"', lm.group(1)))
        xtype[(rid, a.get("id"))]=a.get("type")
txt=open(sys.argv[1],errors='replace').read()
dist=None; rows=[]
for b in re.split(r"message: version", txt)[1:]:
    d=re.search(r"name\s+= Ego\s+.*?distance = ([\d.]+)", b, re.S)
    if d: dist=float(d.group(1))
    p=re.search(r"playerId\s+roadId\s+laneId\s+flags[^\n]*\n\s*1\s+(\d+)\s+(-?\d+)\s+0x", b)
    if p and dist is not None: rows.append((dist,p.group(1),p.group(2)))
bad=[r for r in rows if xtype.get((r[1],r[2])) != "driving"]
print("ROAD_POS 프레임 %d개, 주행거리 %.0f m" % (len(rows), rows[-1][0] if rows else 0))
print("주행차선이 아닌 프레임: %d개 (%.2f%%)\n" % (len(bad), 100*len(bad)/len(rows) if rows else 0))
segs,cur=[],[]
for r in bad:
    if cur and r[0]-cur[-1][0]<6: cur.append(r)
    else:
        if cur: segs.append(cur)
        cur=[r]
if cur: segs.append(cur)
print("%-24s %-7s %-6s %-11s %s"%("구간(누적 m)","road","lane","xodr 타입","길이"))
for g in segs:
    print("%9.1f ~ %9.1f   %-7s %-6s %-11s %.1f m"%(g[0][0],g[-1][0],g[0][1],g[0][2],
          xtype.get((g[0][1],g[0][2]),"?"), g[-1][0]-g[0][0]))

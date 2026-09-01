#!/usr/bin/env python3
"""xodr 에서 <signal>, <object>, <roadMark> 속성을 가공 없이 추출한다. (읽기 전용)"""
import sys, xml.etree.ElementTree as ET
from collections import Counter

from vtd_tools import paths

path = sys.argv[1] if len(sys.argv) > 1 else str(paths.XODR)
mode = sys.argv[2] if len(sys.argv) > 2 else "signal"
tree = ET.parse(path)
root = tree.getroot()

if mode == "signal":
    rows = []
    for road in root.iter("road"):
        rid = road.get("id")
        for sig in road.iter("signal"):
            rows.append((rid, sig.get("id"), sig.get("name"), sig.get("type"),
                         sig.get("subtype"), sig.get("s"), sig.get("t"),
                         sig.get("dynamic"), sig.get("orientation"),
                         sig.get("country"), sig.get("value"), sig.get("zOffset")))
    print("total_signal_elements=%d" % len(rows))
    print("\t".join(["road@id","signal@id","name","type","subtype","s","t","dynamic","orientation","country","value","zOffset"]))
    for r in rows:
        print("\t".join("" if v is None else v for v in r))

elif mode == "signal_summary":
    c = Counter()
    for road in root.iter("road"):
        for sig in road.iter("signal"):
            c[(sig.get("type"), sig.get("subtype"), sig.get("name"), sig.get("dynamic"))] += 1
    print("distinct (type,subtype,name,dynamic) = %d" % len(c))
    print("\t".join(["count","type","subtype","name","dynamic"]))
    for k, v in sorted(c.items(), key=lambda kv: -kv[1]):
        print("%d\t%s" % (v, "\t".join("" if x is None else x for x in k)))

elif mode == "object_summary":
    c = Counter()
    for road in root.iter("road"):
        for ob in road.iter("object"):
            c[(ob.get("type"), ob.get("name"))] += 1
    print("distinct (type,name) = %d" % len(c))
    print("\t".join(["count","type","name"]))
    for k, v in sorted(c.items(), key=lambda kv: -kv[1]):
        print("%d\t%s" % (v, "\t".join("" if x is None else x for x in k)))

elif mode == "object":
    pat = sys.argv[3]
    print("\t".join(["road@id","object@id","name","type","s","t","zOffset","hdg","length","width","height","validLength","orientation"]))
    n = 0
    for road in root.iter("road"):
        rid = road.get("id")
        for ob in road.iter("object"):
            key = "%s|%s" % (ob.get("type") or "", ob.get("name") or "")
            if pat.lower() not in key.lower():
                continue
            n += 1
            print("\t".join("" if v is None else v for v in
                  (rid, ob.get("id"), ob.get("name"), ob.get("type"), ob.get("s"), ob.get("t"),
                   ob.get("zOffset"), ob.get("hdg"), ob.get("length"), ob.get("width"),
                   ob.get("height"), ob.get("validLength"), ob.get("orientation"))))
    print("matched=%d" % n)

elif mode == "roadmark":
    c = Counter(); rows = []
    for road in root.iter("road"):
        rid = road.get("id")
        for ls in road.iter("laneSection"):
            s_ls = ls.get("s")
            for lane in ls.iter("lane"):
                for rm in lane.findall("roadMark"):
                    col = rm.get("color")
                    c[col] += 1
                    if col not in ("white", "standard", None):
                        rows.append((rid, s_ls, lane.get("id"), lane.get("type"),
                                     rm.get("sOffset"), col, rm.get("type"), rm.get("weight"), rm.get("width")))
    print("roadMark color 분포:", dict(c))
    print("non-white/standard 개수 = %d" % len(rows))
    print("\t".join(["road@id","laneSection@s","lane@id","lane@type","roadMark@sOffset","color","type","weight","width"]))
    for r in rows:
        print("\t".join("" if v is None else v for v in r))

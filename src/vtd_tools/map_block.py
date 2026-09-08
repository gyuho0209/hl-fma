#!/usr/bin/env python3
"""
[고정 맵] 블록을 .xodr 에서 뽑는다 - 인접 리스트 / 노드 테이블 / road 길이.

  vtd map_block                        # 맵 전체 (크다. 아래 --start 로 잘라 쓸 것)
  vtd map_block --start 30 --hops 12   # road 30 에서 12 홉 안쪽만
  vtd map_block --roads 12,16,30       # 지정한 도로만
  vtd map_block --start 30 --hops 12 > /tmp/map_block.md

왜 있나
  프롬프트에 붙여넣을 [고정 맵] 을 손으로 적을 수 없다. 그리고 gen_course 가
  waypoint 좌표를 **여기서 조회만** 하도록 하려면, 좌표의 출처가 한 곳이어야 한다.
  두 도구가 같은 함수(nodes())를 쓰므로 node_id 와 좌표가 서로 어긋나지 않는다.

방향에 대하여 - 템플릿과 다른 점
  템플릿의 인접 리스트는 `road_id -> road_id` 지만, OpenDRIVE 의 연결은 **진행
  방향에 따라 다르다.** 같은 road 라도 s 증가 방향으로 갈 때와 감소 방향으로 갈 때
  갈 수 있는 곳이 다르다. 그래서 방향을 id 에 붙인다.

      12+   road 12 을 s 증가 방향으로 주행
      12-   road 12 을 s 감소 방향으로 주행

  `--undirected` 로 템플릿 그대로(`12 -> 16`) 낼 수는 있지만, 그렇게 만든 경로는
  역주행 연결을 포함할 수 있다. 기본은 방향을 붙인 쪽이다.

node_id
  맵 **전체**를 기준으로 매긴 번호다 (N0001...). --start/--roads 로 잘라내도
  번호는 그대로라, 잘라 뽑은 블록과 전체 블록의 node_id 가 서로 맞는다.
  한 도로마다 진입(a)/중간(m)/진출(b) 세 지점을, 주행 차선마다 하나씩 둔다.
"""
import math
import sys

from vtd_tools import xodr_graph
from vtd_tools import xodr_signals as X

POS = ("a", "m", "b")           # 도로 진입 / 중간 / 진출


def rid_key(rid):
    try:
        return (0, int(rid), "")
    except ValueError:
        return (1, 0, rid)


def node_key(rid, d):
    """방향을 붙인 노드 이름 (인접 리스트의 키와 같은 표기)."""
    return "%s%s" % (rid, "+" if d > 0 else "-")


def nodes(net):
    """
    노드 테이블. {(road, dir, pos): [레코드...]} 와 번호가 매겨진 목록을 준다.

    레코드: dict(node_id, road_id, lane_id, s, x, y, heading, x_s, y_s, heading_s)
    x_s/y_s/heading_s 는 **출력에 쓰는 문자열**이다. 표에 적힌 문자와 CSV/JSON 에
    적히는 문자가 같아야 하므로(자체 검증 항목), 한 번 만들어 두고 그대로 돌려쓴다.
    """
    if getattr(net, "_mb_nodes", None) is not None:
        return net._mb_nodes, net._mb_order

    table, rows = {}, []
    for rid in sorted(net.length, key=rid_key):
        L = net.length[rid]
        geoms = net.roads.get(rid)
        if not geoms or L <= 0.0:
            continue
        for d in (1, -1):
            for pos in POS:
                # 진입/진출은 주행 방향 기준이다 (d=-1 이면 s=L 에서 들어와 s=0 으로 나간다)
                frac = {"a": 0.0, "m": 0.5, "b": 1.0}[pos]
                s = L * (frac if d > 0 else 1.0 - frac)
                s = max(0.0, min(L, s))
                got = []
                for lid in net.driving_lanes(rid, s, d):
                    t = net.lane_center_t(rid, str(lid), s)
                    try:
                        x, y, h = X.road_point(geoms, s, t)
                    except Exception:
                        continue
                    if d < 0:
                        h = math.atan2(math.sin(h + math.pi), math.cos(h + math.pi))
                    got.append({"road_id": rid, "dir": d, "pos": pos, "lane_id": lid,
                                "s": s, "x": x, "y": y, "heading": h})
                if got:
                    table[(rid, d, pos)] = got
                    rows.extend(got)

    rows.sort(key=lambda r: (rid_key(r["road_id"]), -r["dir"], POS.index(r["pos"]),
                             abs(r["lane_id"]), r["lane_id"]))
    for i, r in enumerate(rows, 1):
        r["node_id"] = "N%04d" % i
        r["s_s"] = "%.2f" % r["s"]
        r["x_s"] = "%.3f" % r["x"]
        r["y_s"] = "%.3f" % r["y"]
        r["heading_s"] = "%.4f" % r["heading"]

    net._mb_nodes, net._mb_order = table, rows
    return table, rows


def within(net, start, hops):
    """start 에서 hops 홉 안에 있는 (road, dir) 집합."""
    seen = {start}
    edge = [start]
    for _ in range(hops):
        nxt = []
        for n in edge:
            for m in net.successors(n):
                if m not in seen and m[0] in net.length:
                    seen.add(m)
                    nxt.append(m)
        edge = nxt
        if not edge:
            break
    return seen


def main():
    argv = sys.argv[1:]
    if argv and argv[0] in ("-h", "--help", "help"):
        print(__doc__.strip())
        return 0

    start, hops, roads, undirected = None, 8, None, False
    i = 0
    while i < len(argv):
        a = argv[i]
        v = None
        if a.startswith("--") and "=" in a:
            a, v = a.split("=", 1)
        if a == "--undirected":
            undirected = True
            i += 1
            continue
        if v is None:
            i += 1
            v = argv[i] if i < len(argv) else None
        if a == "--start":
            start = v
        elif a == "--hops":
            hops = int(v)
        elif a == "--roads":
            roads = {r.strip() for r in (v or "").split(",") if r.strip()}
        else:
            print("모르는 인자: %s" % a, file=sys.stderr)
            return 2
        i += 1

    net = xodr_graph.Net()
    table, rows = nodes(net)

    keep = None                                     # None = 전체
    if roads is not None:
        missing = sorted(roads - set(net.length))
        if missing:
            print("맵에 없는 road: %s" % ", ".join(missing), file=sys.stderr)
            return 2
        keep = {(r, d) for r in roads for d in (1, -1)}
    elif start is not None:
        if start not in net.length:
            print("맵에 없는 road: %s" % start, file=sys.stderr)
            return 2
        keep = within(net, (start, 1), hops) | within(net, (start, -1), hops)

    def shown(rid, d):
        return keep is None or (rid, d) in keep

    pairs = []
    for rid in sorted(net.length, key=rid_key):
        for d in (1, -1):
            if not shown(rid, d):
                continue
            succ = [m for m in net.successors((rid, d)) if m[0] in net.length and shown(*m)]
            if undirected:
                names = sorted({m[0] for m in succ}, key=rid_key)
                pairs.append(("%s" % rid, names))
            else:
                names = sorted({node_key(*m) for m in succ}, key=rid_key)
                pairs.append((node_key(rid, d), names))
    if undirected:                                  # 같은 road 의 양방향을 합친다
        merged = {}
        for k, v in pairs:
            merged.setdefault(k, set()).update(v)
        pairs = [(k, sorted(merged[k], key=rid_key)) for k in sorted(merged, key=rid_key)]

    print("## 인접 리스트 (road_id -> 진행 가능한 다음 road_id)")
    if undirected:
        print("# 주의: 방향을 합쳤다. 여기서 만든 경로는 역주행 연결을 포함할 수 있다.")
    else:
        print("# 12+ = road 12 을 s 증가 방향 주행, 12- = 감소 방향. 방향까지가 하나의 노드다.")
    for k, v in pairs:
        print("%s -> %s" % (k, ", ".join(v) if v else "(없음)"))

    print()
    print("## 노드 테이블 (node_id | road_id | lane_id | s | x | y | heading)")
    print("# pos: a=진입, m=중간, b=진출 (주행 방향 기준). dir 은 road_id 뒤의 +/-.")
    print("node_id | road_id | dir | pos | lane_id | s | x | y | heading")
    n_node = 0
    for r in rows:
        if not shown(r["road_id"], r["dir"]):
            continue
        n_node += 1
        print("%s | %s | %s | %s | %d | %s | %s | %s | %s"
              % (r["node_id"], r["road_id"], "+" if r["dir"] > 0 else "-", r["pos"],
                 r["lane_id"], r["s_s"], r["x_s"], r["y_s"], r["heading_s"]))

    print()
    print("## road 길이")
    print("road_id | length_m")
    n_road = 0
    for rid in sorted(net.length, key=rid_key):
        if keep is not None and not (shown(rid, 1) or shown(rid, -1)):
            continue
        n_road += 1
        print("%s | %.2f" % (rid, net.length[rid]))

    print("\n# 요약: road %d, 노드 %d, 인접 항목 %d" % (n_road, n_node, len(pairs)),
          file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())

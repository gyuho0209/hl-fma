#!/usr/bin/env python3
"""
xodr 도로망 그래프 + 경로탐색 + 차선 중심선 생성.

노드 = (road_id, dir).  dir=+1 은 s 증가 방향 주행, -1 은 감소 방향.
간선 = 도로 직접 링크(contactPoint 로 진입 방향 결정) + 교차로 connection.
laneSection 을 전부 파싱한다 (구간마다 차선 구성이 다르다).
"""
import re, math, heapq
from vtd_tools import xodr_signals as X

XODR = X.DEFAULT_XODR


def attrs(t):
    return {k: v for k, v in re.findall(r'(\w+)="([^"]*)"', t)}


def clean_polyline(raw, max_gap=2.0):
    """
    도로 전환부에서 생기는 '갈고리'(직전 진행방향과 90도 이상 반대로 찍힌 점)를 버리고,
    남은 구멍은 선형 보간으로 메운다. 그 다음 누적거리를 다시 계산한다.
    """
    if len(raw) < 3:
        return [(x, y, 0.0) for x, y in raw]

    kept = [raw[0]]
    hdg = None
    skipped = 0
    for p in raw[1:]:
        dx, dy = p[0] - kept[-1][0], p[1] - kept[-1][1]
        n = math.hypot(dx, dy)
        if n < 1e-6:
            continue
        back = hdg is not None and (dx*hdg[0] + dy*hdg[1]) / n < 0.0
        if back and skipped < 25:
            skipped += 1                  # 도로 전환부의 짧은 갈고리만 버린다
            continue
        skipped = 0                       # 한도를 넘으면 받아들이고 방향을 다시 잡는다
        kept.append(p)
        hdg = (dx / n, dy / n)

    filled = [kept[0]]
    for p in kept[1:]:
        d = math.hypot(p[0]-filled[-1][0], p[1]-filled[-1][1])
        if d > max_gap:
            k = int(d / max_gap)
            ax, ay = filled[-1]
            for i in range(1, k + 1):
                f = i / (k + 1.0)
                filled.append((ax + (p[0]-ax)*f, ay + (p[1]-ay)*f))
        filled.append(p)

    # 도로 경계에서 차선 중심이 1~2 m 옆으로 튀는 '계단' 만 편다.
    # 전 구간에 평활을 걸면 곡선 안쪽으로 당겨져 차선 중앙에서 벗어난다(실측 확인).
    if len(filled) > 6:
        sm = [list(p) for p in filled]
        # 계단 위치 찾기: 한 스텝에서 30도 이상 꺾이는 곳
        marks = set()
        for i in range(1, len(sm)-1):
            a = (sm[i][0]-sm[i-1][0], sm[i][1]-sm[i-1][1])
            b = (sm[i+1][0]-sm[i][0], sm[i+1][1]-sm[i][1])
            na, nb = math.hypot(*a), math.hypot(*b)
            if na < 1e-9 or nb < 1e-9:
                continue
            c = max(-1.0, min(1.0, (a[0]*b[0]+a[1]*b[1])/(na*nb)))
            if math.degrees(math.acos(c)) > 30.0:
                for k in range(max(1, i-12), min(len(sm)-1, i+13)):
                    marks.add(k)
        for _ in range(25):
            new = [list(q) for q in sm]
            for i in sorted(marks):
                new[i] = [sm[i][0] + 0.35*(sm[i-1][0] + sm[i+1][0] - 2*sm[i][0]),
                          sm[i][1] + 0.35*(sm[i-1][1] + sm[i+1][1] - 2*sm[i][1])]
            sm = new
        filled = [tuple(q) for q in sm]

    out, total = [(filled[0][0], filled[0][1], 0.0)], 0.0
    for i in range(1, len(filled)):
        total += math.hypot(filled[i][0]-filled[i-1][0], filled[i][1]-filled[i-1][1])
        out.append((filled[i][0], filled[i][1], total))
    return out


class Net:
    def __init__(self, path=XODR):
        src = open(path, encoding="utf-8", errors="replace").read()
        self.roads, _ = X.load_roads(path)
        self.length, self.link, self.sections, self.junction = {}, {}, {}, {}
        self.lane_offset = {}      # road -> [(s, (a,b,c,d))]  기준선 대비 lane0 중심의 이동

        for rm in re.finditer(r'<road\b([^>]*)>(.*?)</road>', src, re.S):
            ra, body = attrs(rm.group(1)), rm.group(2)
            rid = ra["id"]
            self.length[rid] = float(ra["length"])

            # 도로 수준 <link> 는 <planView> 앞에 온다
            head = body.split("<planView>")[0]
            lk = {}
            lm = re.search(r'<link>(.*?)</link>', head, re.S)
            if lm:
                for kind in ("predecessor", "successor"):
                    e = re.search(r'<%s ([^>]*?)/?>' % kind, lm.group(1))
                    if e:
                        a = attrs(e.group(1))
                        lk[kind] = (a.get("elementType"), a.get("elementId"), a.get("contactPoint"))
            self.link[rid] = lk

            secs = []
            for sm in re.finditer(r'<laneSection ([^>]*)>(.*?)</laneSection>', body, re.S):
                s0 = float(attrs(sm.group(1))["s"])
                lanes = {}
                for lm2 in re.finditer(r'<lane ([^>]*)>(.*?)</lane>', sm.group(2), re.S):
                    a = attrs(lm2.group(1))
                    widths = []
                    for w in re.finditer(r'<width ([^>]*?)/?>', lm2.group(2)):
                        wa = attrs(w.group(1))
                        widths.append((float(wa.get("sOffset", 0.0)),
                                       tuple(float(wa.get(k, 0.0)) for k in "abcd")))
                    widths.sort()
                    lanes[a.get("id")] = {"type": a.get("type"), "widths": widths}
                secs.append((s0, lanes))
            secs.sort()
            self.sections[rid] = secs or [(0.0, {})]

            offs = []
            for om in re.finditer(r'<laneOffset ([^>]*?)/?>', body):
                oa = attrs(om.group(1))
                offs.append((float(oa.get("s", 0.0)),
                             tuple(float(oa.get(k, 0.0)) for k in "abcd")))
            offs.sort()
            self.lane_offset[rid] = offs

        for jm in re.finditer(r'<junction\b([^>]*)>(.*?)</junction>', src, re.S):
            jid = attrs(jm.group(1))["id"]
            conns = []
            for cm in re.finditer(r'<connection ([^>]*)>(.*?)</connection>', jm.group(2), re.S):
                ca = attrs(cm.group(1))
                conns.append((ca.get("incomingRoad"), ca.get("connectingRoad"), ca.get("contactPoint")))
            self.junction[jid] = conns

    # ---------- 차선 기하 ----------
    def section_at(self, rid, s):
        secs = self.sections[rid]
        cur = secs[0]
        for sec in secs:
            if sec[0] <= s + 1e-9:
                cur = sec
            else:
                break
        return cur

    def lane_width(self, info, ds):
        w = None
        for off, coef in info["widths"]:
            if off <= ds + 1e-9:
                w = (off, coef)
        if not w:
            return 0.0
        x = ds - w[0]
        a, b, c, d = w[1]
        return max(0.0, a + b*x + c*x*x + d*x**3)

    def lane_offset_at(self, rid, s):
        """<laneOffset> - 기준선에서 lane0 중심까지의 횡이동. 무시하면 최대 3.2 m 틀어진다."""
        offs = self.lane_offset.get(rid) or []
        cur = None
        for s0, coef in offs:
            if s0 <= s + 1e-9:
                cur = (s0, coef)
            else:
                break
        if not cur:
            return 0.0
        ds = s - cur[0]
        a, b, c, d = cur[1]
        return a + b*ds + c*ds*ds + d*ds**3

    def lane_center_t(self, rid, lid, s):
        s0, lanes = self.section_at(rid, s)
        ds = s - s0
        li = int(lid)
        if li == 0:
            return 0.0
        sign = 1 if li > 0 else -1
        t = 0.0
        for k in range(1, abs(li) + 1):
            info = lanes.get(str(sign * k))
            if not info:
                continue
            w = self.lane_width(info, ds)
            t += w if k < abs(li) else w / 2.0
        return self.lane_offset_at(rid, s) + sign * t

    def driving_lanes(self, rid, s, direction):
        """그 지점에서 주행 가능한 차선 목록 (진행 방향에 맞는 부호만)"""
        _, lanes = self.section_at(rid, s)
        want_neg = direction > 0                      # RHT
        out = []
        for lid, info in lanes.items():
            li = int(lid)
            if li == 0 or info["type"] != "driving":
                continue
            if (li < 0) == want_neg:
                out.append(li)
        return sorted(out, key=abs)                   # 안쪽(|id| 작은) 차선 먼저

    # ---------- 그래프 ----------
    def successors(self, node):
        rid, d = node
        kind = "successor" if d > 0 else "predecessor"
        lk = self.link.get(rid, {}).get(kind)
        out = []
        if not lk:
            return out
        etype, eid, cp = lk
        if etype == "road":
            nd = 1 if cp == "start" else -1
            if eid in self.length:
                out.append((eid, nd))
        elif etype == "junction":
            for inc, conn, ccp in self.junction.get(eid, []):
                if inc == rid and conn in self.length:
                    out.append((conn, 1 if ccp == "start" else -1))
        return out

    def route(self, start, goal_roads, max_nodes=100000):
        pq = [(0.0, start)]
        came, seen = {start: None}, set()
        while pq:
            cost, node = heapq.heappop(pq)
            if node in seen:
                continue
            seen.add(node)
            if node[0] in goal_roads:
                path = []
                while node:
                    path.append(node); node = came[node]
                return list(reversed(path)), cost
            if len(seen) > max_nodes:
                break
            for nb in self.successors(node):
                if nb not in seen:
                    came.setdefault(nb, node)
                    heapq.heappush(pq, (cost + self.length.get(nb[0], 30.0), nb))
        return None, None

    def reachable(self, start):
        seen = {start}; stack = [start]
        while stack:
            for m in self.successors(stack.pop()):
                if m not in seen:
                    seen.add(m); stack.append(m)
        return seen

    # ---------- 좌표 -> 도로 매칭 ----------
    def _build_ref_grid(self, step=1.0, cell=10.0):
        """도로 기준선을 1m 간격으로 샘플링해 공간해시로 색인한다 (route_curvature.py와 동일 패턴)."""
        if getattr(self, "_ref_samples", None) is not None:
            return
        samples = []
        for rid, geoms in self.roads.items():
            for g in geoms:
                n = max(1, int(g["length"] / step))
                for i in range(n):
                    ds = i * g["length"] / n
                    try:
                        x, y, h = X.eval_geometry(g, ds)
                    except Exception:
                        continue
                    samples.append((x, y, rid, g["s"] + ds))
        grid = {}
        for i, s in enumerate(samples):
            grid.setdefault((int(s[0] // cell), int(s[1] // cell)), []).append(i)
        self._ref_samples, self._ref_grid, self._ref_cell = samples, grid, cell

    def snap(self, x, y, max_d=30.0):
        """(x,y)에서 가장 가까운 (road_id, s)를 찾는다. max_d 안에 없으면 None."""
        self._build_ref_grid()
        cx, cy = int(x // self._ref_cell), int(y // self._ref_cell)
        best, bd = None, max_d * max_d
        for dx in (-3, -2, -1, 0, 1, 2, 3):
            for dy in (-3, -2, -1, 0, 1, 2, 3):
                for i in self._ref_grid.get((cx + dx, cy + dy), ()):
                    sx, sy, rid, s = self._ref_samples[i]
                    d2 = (sx - x) ** 2 + (sy - y) ** 2
                    if d2 < bd:
                        bd, best = d2, (rid, s)
        return best

    # ---------- 중심선 ----------
    def centerline(self, path, step=1.0, start_lane=None, s_from=None, s_to=None):
        """
        차선 중심선을 잇는다.
        차선은 '직전 점에서 가장 가까운 차선 중심' 으로 고른다 - 도로마다 차선 구성이
        달라서 '가장 안쪽 차선' 으로 고정하면 넓은 도로로 나갈 때 몇 m 씩 건너뛴다.

        s_from / s_to 는 첫 도로를 어디서 시작하고 마지막 도로를 어디서 끝낼지다.
        안 주면 도로를 통째로 훑는데, 출발/종료 지점이 도로 중간에 있으면 그만큼
        앞뒤로 더 나간 경로가 나온다 (종점 오버런). 웨이포인트의 s 를 넘겨서 자른다.
        """
        raw = []
        last = None
        for ri, (rid, d) in enumerate(path):
            geoms = self.roads.get(rid)
            if not geoms:
                continue
            L = self.length[rid]
            a = 0.0 if d > 0 else L                 # 이 도로를 훑기 시작할 s
            b = L if d > 0 else 0.0                 # 훑기를 끝낼 s
            if ri == 0 and s_from is not None:
                a = max(0.0, min(L, s_from))
            if ri == len(path) - 1 and s_to is not None:
                b = max(0.0, min(L, s_to))
            n = max(2, int(abs(b - a) / step))
            for i in range(n + 1):
                s = a + (b - a) * i / n
                s = max(0.0, min(L, s))
                lanes = self.driving_lanes(rid, s, d)
                if not lanes:
                    continue
                cands = []
                for lid in lanes:
                    t = self.lane_center_t(rid, str(lid), s)
                    try:
                        x, y, h = X.road_point(geoms, s, t)
                    except Exception:
                        continue
                    cands.append((x, y))
                if not cands:
                    continue
                if last is None:
                    if start_lane is not None and str(start_lane) in [str(l) for l in lanes]:
                        t = self.lane_center_t(rid, str(start_lane), s)
                        try:
                            x, y, h = X.road_point(geoms, s, t)
                        except Exception:
                            x, y = cands[0]
                    else:
                        x, y = cands[0]
                else:
                    x, y = min(cands, key=lambda c: (c[0]-last[0])**2 + (c[1]-last[1])**2)
                if last is not None:
                    dd = math.hypot(x - last[0], y - last[1])
                    if dd < 0.2:
                        continue
                last = (x, y)
                raw.append((x, y))
        return clean_polyline(raw)


def route_between(net, x1, y1, x2, y2):
    """(x1,y1) 근처에서 출발해 (x2,y2)가 있는 도로에 도착하는 최단경로.
    출발 방향(+1/-1)은 알 수 없으므로 둘 다 시도해 더 짧은 쪽을 쓴다.
    두 점이 같은 도로에 매칭되면 route()가 방향을 안 따지고 0m로 끝내버리므로
    (같은 도로 = 이미 목적지) s값 비교로 직접 방향을 정한다."""
    s1, s2 = net.snap(x1, y1), net.snap(x2, y2)
    if not s1 or not s2:
        return None
    rid1, st1 = s1
    rid2, st2 = s2
    if rid1 == rid2:
        d = 1 if st2 >= st1 else -1
        return [(rid1, d)], abs(st2 - st1)
    best = None
    for d in (1, -1):
        path, cost = net.route((rid1, d), {rid2})
        if path and (best is None or cost < best[1]):
            best = (path, cost)
    return best


if __name__ == "__main__":
    net = Net()
    print("도로 %d, 교차로 %d" % (len(net.length), len(net.junction)))
    r = net.reachable(("30", 1))
    print("(road 30, +s) 에서 도달 가능한 (도로,방향): %d개 / 도로 %d개" % (len(r), len({x[0] for x in r})))
    p, c = net.route(("30", 1), {"3113"})
    if p:
        print("30 -> 3113 경로: 도로 %d개, 길이 %.0f m" % (len(p), c))
        print("  ", " -> ".join(x[0] for x in p[:14]), "...")
    else:
        print("30 -> 3113 경로 없음")

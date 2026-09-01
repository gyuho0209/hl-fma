#!/usr/bin/env python3
"""
OpenDRIVE(.xodr)에서 모든 신호등/표지의 월드 좌표를 계산해 CSV로 저장한다.

도로 기준선 기하 4종을 모두 전개한다:
  line   : 직선
  arc    : 원호 (곡률 일정)
  spiral : 클로소이드 (곡률이 s에 대해 선형) - 수치적분
  poly3  : v = a + b·u + c·u² + d·u³ - 호길이를 u로 수치 역산

사용법: vtd xodr_signals [xodr경로] [출력csv]
"""
import sys, re, math, csv

from vtd_tools import paths

DEFAULT_XODR = str(paths.XODR)
# argv 는 스크립트로 직접 실행할 때만 본다 (import 시 남의 인자를 집어오면 안 된다)
_main = (__name__ == "__main__")
XODR = (sys.argv[1] if _main and len(sys.argv) > 1 else DEFAULT_XODR)
OUT  = paths.out(sys.argv[2] if _main and len(sys.argv) > 2 else "signals_world.csv")


def attrs(text):
    return {k: v for k, v in re.findall(r'(\w+)="([^"]*)"', text)}


def spiral_uv(k0, k1, L, ds, n=400):
    """클로소이드: theta(t) = k0·t + (k1-k0)·t²/(2L) 를 심프슨 적분"""
    if ds <= 0:
        return 0.0, 0.0, 0.0
    dk = (k1 - k0) / L if L > 0 else 0.0
    n = max(2, n if n % 2 == 0 else n + 1)
    h = ds / n
    su = sv = 0.0
    for i in range(n + 1):
        t = i * h
        th = k0 * t + 0.5 * dk * t * t
        w = 1 if i in (0, n) else (4 if i % 2 else 2)
        su += w * math.cos(th)
        sv += w * math.sin(th)
    f = h / 3.0
    return su * f, sv * f, k0 * ds + 0.5 * dk * ds * ds


def poly3_u_from_s(b, c, d, ds, n=200):
    """호길이 ds 에 대응하는 파라미터 u 를 수치적으로 찾는다 (단조 증가라 이분법)."""
    def arclen(u):
        if u <= 0:
            return 0.0
        m = max(2, n if n % 2 == 0 else n + 1)
        h = u / m
        tot = 0.0
        for i in range(m + 1):
            t = i * h
            dv = b + 2 * c * t + 3 * d * t * t
            w = 1 if i in (0, m) else (4 if i % 2 else 2)
            tot += w * math.sqrt(1.0 + dv * dv)
        return tot * h / 3.0
    lo, hi = 0.0, max(ds, 1.0)
    while arclen(hi) < ds:
        hi *= 2.0
        if hi > 1e6:
            break
    for _ in range(60):
        mid = 0.5 * (lo + hi)
        if arclen(mid) < ds:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


def eval_geometry(g, ds):
    """기하 레코드 g 의 시작에서 호길이 ds 만큼 간 지점의 월드 (x, y, hdg)"""
    x0, y0, hdg = g["x"], g["y"], g["hdg"]
    kind, p = g["kind"], g["params"]

    if kind == "line":
        u, v, dh = ds, 0.0, 0.0
    elif kind == "arc":
        k = p.get("curvature", 0.0)
        if abs(k) < 1e-12:
            u, v, dh = ds, 0.0, 0.0
        else:
            th = k * ds
            u, v, dh = math.sin(th) / k, (1.0 - math.cos(th)) / k, th
    elif kind == "spiral":
        u, v, dh = spiral_uv(p.get("curvStart", 0.0), p.get("curvEnd", 0.0), g["length"], ds)
    elif kind == "poly3":
        a, b, c, d = (p.get(k, 0.0) for k in "abcd")
        u = poly3_u_from_s(b, c, d, ds)
        v = a + b * u + c * u * u + d * u ** 3
        dh = math.atan(b + 2 * c * u + 3 * d * u * u)
    else:
        raise ValueError("미지원 기하: %s" % kind)

    ch, sh = math.cos(hdg), math.sin(hdg)
    return x0 + u * ch - v * sh, y0 + u * sh + v * ch, hdg + dh


def road_point(geoms, s, t):
    """도로 기준선의 s 위치에서 횡방향 t 만큼 떨어진 월드 좌표"""
    g = geoms[0]
    for cand in geoms:
        if cand["s"] <= s + 1e-9:
            g = cand
        else:
            break
    X, Y, H = eval_geometry(g, max(0.0, s - g["s"]))
    return X - t * math.sin(H), Y + t * math.cos(H), H


def load_roads(path=XODR):
    """{road_id(str): [기하 레코드...]} 와 {road_id: signal 목록} 을 돌려준다."""
    src = open(path, encoding="utf-8", errors="replace").read()
    roads, sigs = {}, {}
    for rm in re.finditer(r'<road\b([^>]*)>(.*?)</road>', src, re.S):
        ra, body = attrs(rm.group(1)), rm.group(2)
        rid = ra.get("id")
        geoms = []
        for gm in re.finditer(r'<geometry ([^>]*)>\s*<(\w+)([^>]*?)/?>', body):
            ga, kind, pa = attrs(gm.group(1)), gm.group(2), attrs(gm.group(3))
            geoms.append({"s": float(ga["s"]), "x": float(ga["x"]), "y": float(ga["y"]),
                          "hdg": float(ga["hdg"]), "length": float(ga["length"]),
                          "kind": kind, "params": {k: float(v) for k, v in pa.items()}})
        if not geoms:
            continue
        geoms.sort(key=lambda g: g["s"])
        roads[rid] = geoms
        sigs[rid] = [attrs(m.group(1)) for m in re.finditer(r'<signal ([^>]*?)/?>', body)]
    return roads, sigs


def geom_kind_at(geoms, s):
    k = geoms[0]["kind"]
    for g in geoms:
        if g["s"] <= s + 1e-9:
            k = g["kind"]
        else:
            break
    return k


def main():
    roads, sigs = load_roads()
    rows, nroad, nsig, errs = [], len(roads), 0, 0

    for rid, geoms in roads.items():
        for sa in sigs[rid]:
            if "id" not in sa or "s" not in sa:
                continue
            nsig += 1
            try:
                X, Y, H = road_point(geoms, float(sa["s"]), float(sa.get("t", 0.0)))
            except Exception as e:
                errs += 1
                continue
            rows.append({
                "signal_id": sa["id"], "road_id": rid,
                "s": "%.4f" % float(sa["s"]), "t": "%.4f" % float(sa.get("t", 0.0)),
                "x": "%.4f" % X, "y": "%.4f" % Y, "hdg": "%.6f" % H,
                "type": sa.get("type", ""), "subtype": sa.get("subtype", ""),
                "dynamic": sa.get("dynamic", ""), "orientation": sa.get("orientation", ""),
                "name": sa.get("name", ""),
            })

    with open(OUT, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print("도로 %d개, 신호 %d개 파싱 -> %d개 좌표 계산 (실패 %d)" % (nroad, nsig, len(rows), errs))
    print("저장: %s" % OUT)


if __name__ == "__main__":
    main()

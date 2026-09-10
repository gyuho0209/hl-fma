#!/usr/bin/env python3
"""정지 차량 앞에서 서고 다시 출발하는지 시험한다. VTD 없이 돈다.

    python3 -m unittest tests.test_lead_restart -v

**종방향만 본다.** fake_vtd 는 조향을 무시하고 경로 위를 그대로 따라가므로
이 시험으로 횡방향·차선이탈은 검증되지 않는다.

직선 경로를 쓰고 --ignore-lights --no-road-curv 를 붙인다. 신호나 곡률 자료가
섞이면 무엇이 차를 세웠는지 구분할 수 없기 때문이다.

앞차의 행동은 절대 시각이 아니라 **자차가 실제로 멈춘 뒤**에 건다. 시각으로
못박았더니 자차가 아직 감속 중일 때 이벤트가 터져 시험이 무의미해졌다
(정지까지 기동 1.5초 + 가감속 10초가 걸린다).
"""
import csv
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "tests"))

import fake_vtd                                    # noqa: E402

V_CRUISE = 6.0
LEAD_STATION = 40.0        # 앞차를 놓는 경로상 거리 [m]
SETTLE = 2.0               # s, 자차가 이만큼 멈춰 있으면 앞차가 움직인다


class Lead:
    """앞차 한 대. 자차가 SETTLE 초 동안 서 있으면 그때부터 act 를 한다.

    act = None    그대로 서 있는다
          "depart" u [m/s] 로 앞으로 간다
          "vanish" 배열에서 통째로 사라진다 (컷오프·가림)
          "aside"  옆으로 비킨다 (배열에는 남고 통로에서만 빠진다)
    """

    def __init__(self, act=None, u=2.0, station=LEAD_STATION, oid=7):
        self.act, self.u, self.station, self.oid = act, u, station, oid
        self.srv = None            # 시험이 서버를 만든 뒤 꽂아 준다
        self.trigger_t = None      # 자차가 멈춘 것을 확인한 시각
        self._still_since = None

    def __call__(self, t):
        srv = self.srv
        if self.trigger_t is None and srv is not None:
            if srv.ego_v < 0.1 and srv.ego_dist > 1.0:      # 출발 전 0 과 구분
                if self._still_since is None:
                    self._still_since = t
                elif t - self._still_since >= SETTLE:
                    self.trigger_t = t
            else:
                self._still_since = None

        here = {"id": self.oid, "x": self.station, "y": 0.0, "speed": 0.0}
        if self.trigger_t is None or self.act is None:
            return here
        dt = t - self.trigger_t
        if self.act == "vanish":
            return None
        if self.act == "depart":
            return {"id": self.oid, "x": self.station + self.u * dt,
                    "y": 0.0, "speed": self.u}
        if self.act == "aside":
            return {"id": self.oid, "x": self.station,
                    "y": min(6.0, 2.0 * dt), "speed": 0.0}
        return here


def straight_route(path, length=300.0, step=1.0):
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["x", "y", "traveled"])
        d = 0.0
        while d <= length:
            w.writerow(["%.3f" % d, "0.000", "%.3f" % d])
            d += step


class LeadCase(unittest.TestCase):
    def drive(self, spec, seconds):
        with tempfile.TemporaryDirectory() as d:
            route = Path(d) / "straight.csv"
            straight_route(route)
            with open(route) as f:
                rows = [(float(r["x"]), float(r["y"]), float(r["traveled"]))
                        for r in csv.DictReader(f)]
            srv = fake_vtd.TaskServer(0, route=rows, dynamic=True, objects=[spec])
            spec.srv = srv
            srv.start()
            self.addCleanup(srv.stop)
            env = {**os.environ, "PYTHONPATH": str(ROOT / "src"), "PYTHONUNBUFFERED": "1",
                   "VTD_HOST": "127.0.0.1", "VTD_TASK_PORT": str(srv.port)}
            p = subprocess.Popen(
                [sys.executable, "-m", "vtd_tools", "drive_ego_route", str(route),
                 str(V_CRUISE), "--ignore-lights", "--no-road-curv"],
                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                env=env, cwd=d)
            try:
                out, _ = p.communicate(timeout=seconds)
            except subprocess.TimeoutExpired:
                p.terminate()
                try:
                    out, _ = p.communicate(timeout=10)
                except subprocess.TimeoutExpired:
                    p.kill()
                    out, _ = p.communicate()
        return out, srv

    def v_at(self, srv, t):
        """t 초 시점의 ego 속도 (그 시각 이하의 마지막 표본)."""
        got = 0.0
        for tt, _d, vv, _a in srv.trace:
            if tt <= t:
                got = vv
        return got

    def stopped_gap(self, srv, spec):
        return spec.station - max(d for _t, d, _v, _a in srv.trace)

    def assert_stopped(self, spec, out):
        self.assertIsNotNone(spec.trigger_t,
                             "자차가 앞차 앞에서 멈추지 않았다\n" + out[-1500:])

    # ---- 기존 동작 보존 ----
    def test_stops_behind_a_stopped_car(self):
        spec = Lead()
        out, srv = self.drive(spec, 25)
        self.assert_stopped(spec, out)
        gap = self.stopped_gap(srv, spec)
        self.assertGreater(gap, 4.5, "너무 가까이 붙었다 (gap %.2f m)" % gap)
        self.assertLess(gap, 8.0, "너무 멀리 섰다 (gap %.2f m)" % gap)

    def test_restarts_when_the_car_departs(self):
        spec = Lead(act="depart", u=2.0)
        out, srv = self.drive(spec, 32)
        self.assert_stopped(spec, out)
        self.assertLess(self.v_at(srv, spec.trigger_t - 0.2), 0.1, "멈춰 있지 않았다")
        self.assertGreater(self.v_at(srv, spec.trigger_t + 3.0), 0.8,
                           "앞차가 떠났는데 재출발하지 않았다\n" + out[-1500:])

    # ---- 이번 수정이 막는 것 ----
    def test_does_not_launch_when_the_car_only_vanishes(self):
        """사라짐 != 비켜 줌. 가려졌을 수도 있으므로 잠깐 서 있다 천천히 뗀다."""
        spec = Lead(act="vanish")
        out, srv = self.drive(spec, 32)
        self.assert_stopped(spec, out)
        self.assertLess(self.v_at(srv, spec.trigger_t + 0.4), 0.3,
                        "사라진 즉시 튀어나갔다 (수정 전 동작)\n" + out[-1500:])
        self.assertLess(self.v_at(srv, spec.trigger_t + 1.2), 1.8,
                        "재출발 램프가 안 걸렸다\n" + out[-1500:])
        self.assertGreater(self.v_at(srv, spec.trigger_t + 6.0), 2.0,
                           "결국 재출발은 해야 한다\n" + out[-1500:])
        self.assertIn("배열에 없다", out, "사라짐 확인 로그가 없다\n" + out[-1500:])

    def test_restarts_at_once_when_the_car_pulls_aside(self):
        """배열에 남아 있으면 비켜 준 것이다. 기다리지 않는다."""
        spec = Lead(act="aside")
        out, srv = self.drive(spec, 32)
        self.assert_stopped(spec, out)
        self.assertGreater(self.v_at(srv, spec.trigger_t + 4.0), 1.0,
                           "비켜 줬는데 재출발하지 않았다\n" + out[-1500:])
        self.assertIn("통로에서 빠졌다", out, "비킴 확인 로그가 없다\n" + out[-1500:])


if __name__ == "__main__":
    unittest.main()

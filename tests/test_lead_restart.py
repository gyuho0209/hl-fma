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
import re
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
        # 실물은 (77.6, 83.6] m 에서 잘린다. 그걸 흉내내야 '관측 시간' 판정이 뜻을 갖는다.
        if srv is not None and self.station - srv.ego_dist > 80.0:
            return None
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


class RearCar:
    """자차 뒤를 따라오는 차. 항상 back [m] 뒤에 있고 speed 로 다가온다고 보고한다.

    단계 A 의 뒤차 판정은 speed 필드와 자차 좌표계 위치만 보므로 이 형태로 충분하다.
    """

    def __init__(self, back=30.0, speed=12.0, oid=9):
        self.back, self.speed, self.oid = back, speed, oid
        self.srv = None

    def __call__(self, t):
        srv = self.srv
        if srv is None:
            return None
        return {"id": self.oid, "x": srv.ego_dist - self.back, "y": 0.0,
                "speed": self.speed}


def straight_route(path, length=300.0, step=1.0):
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["x", "y", "traveled"])
        d = 0.0
        while d <= length:
            w.writerow(["%.3f" % d, "0.000", "%.3f" % d])
            d += step


class DriveHarness:
    """가짜 서버에 컨트롤러를 붙여 돌리는 공통부. 이 클래스 자체는 시험이 아니다.

    unittest.TestCase 를 상속하면 아래 두 시험 클래스가 서로의 시험까지 다시 돌린다.
    한 번에 30초씩 걸리는 시험이라 그 중복이 그대로 시간이 된다.
    """

    def drive(self, spec, seconds, cruise=V_CRUISE, lanes=False, lateral=False):
        specs = spec if isinstance(spec, (list, tuple)) else [spec]
        with tempfile.TemporaryDirectory() as d:
            route = Path(d) / "straight.csv"
            straight_route(route)
            if lanes:
                straight_lanes(Path(d) / "straight.lanes.csv")
                straight_avoid(Path(d) / "straight.avoid.csv")
            with open(route) as f:
                rows = [(float(r["x"]), float(r["y"]), float(r["traveled"]))
                        for r in csv.DictReader(f)]
            srv = fake_vtd.TaskServer(0, route=rows, dynamic=True, lateral=lateral,
                                      objects=specs)
            for sp in specs:
                sp.srv = srv
            srv.start()
            self.addCleanup(srv.stop)
            env = {**os.environ, "PYTHONPATH": str(ROOT / "src"), "PYTHONUNBUFFERED": "1",
                   "VTD_HOST": "127.0.0.1", "VTD_TASK_PORT": str(srv.port)}
            p = subprocess.Popen(
                [sys.executable, "-m", "vtd_tools", "drive_ego_route", str(route),
                 str(cruise), "--ignore-lights", "--no-road-curv"],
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
        # trace 항목 길이는 모드에 따라 다르다(lateral 이면 ego_y 가 붙는다). 인덱스로 본다.
        got = 0.0
        for r in srv.trace:
            if r[0] <= t:
                got = r[2]
        return got

    def stopped_gap(self, srv, spec):
        return spec.station - max(r[1] for r in srv.trace)

    def assert_stopped(self, spec, out):
        self.assertIsNotNone(spec.trigger_t,
                             "자차가 앞차 앞에서 멈추지 않았다\n" + out[-1500:])

AVOID_END = 255.0        # 합성 구간의 끝. 이 뒤는 교차로로 만들어 복귀가 필요하게 한다
AVOID_RETURN_BY = 231.0  # end - 23.7 (route_avoid 와 같은 규칙)


def straight_avoid(path, side="left", start=0.0, end=AVOID_END,
                   return_by=AVOID_RETURN_BY, off_min=2.5, off_max=3.2):
    """합성 경로용 회피 구간표. route_avoid 가 만드는 것과 같은 형식."""
    cols = ["side", "start_station", "end_station", "return_by_station",
            "off_min", "off_max", "n_lanes", "lane_w_min", "note"]
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=cols)
        w.writeheader()
        w.writerow({"side": side, "start_station": "%.2f" % start,
                    "end_station": "%.2f" % end,
                    "return_by_station": ("%.2f" % return_by) if return_by is not None else "",
                    "off_min": "%.2f" % off_min, "off_max": "%.2f" % off_max,
                    "n_lanes": "2", "lane_w_min": "3.20", "note": "시험용"})


def straight_lanes(path, length=300.0, step=1.0, left_dt=3.2, lane_w=3.2):
    """직선 경로용 차로 표. 왼쪽만 broken 으로 열어 둔다 (오른쪽은 없음).

    my_lane=1 < n_lanes=2 라 왼쪽 경계가 중앙선이 아니다 - side_ok 가 통과시킨다.
    """
    cols = ["station", "road_id", "s", "dir", "junction", "ambiguous", "junc_ahead",
            "n_lanes", "my_lane", "xodr_lane", "my_t", "lane_w",
            "left_t", "right_t", "left_lane", "left_dt", "left_mark", "left_color",
            "right_lane", "right_dt", "right_mark", "right_color"]
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=cols)
        w.writeheader()
        d = 0.0
        while d <= length:
            # 구간 끝 뒤는 교차로로 둔다 - sec_needs_return 이 이걸 보고 복귀를 정한다
            junc = "1" if d > AVOID_END else "0"
            # 교차로까지 남은 거리. 예전에는 전부 "0" 이었는데 이건 '교차로 바로 앞'
            # 이라는 뜻이라, 복귀 마감을 junc_ahead 로 보는 지금은 매 프레임 복귀가 걸린다.
            ja = "" if junc == "1" else "%.2f" % max(0.0, AVOID_END - d)
            w.writerow({"station": "%.2f" % d, "road_id": "1", "s": "%.2f" % d,
                        "dir": "1", "junction": junc, "ambiguous": "0", "junc_ahead": ja,
                        "n_lanes": "2", "my_lane": "1", "xodr_lane": "-1",
                        "my_t": "0.00", "lane_w": "%.2f" % lane_w,
                        "left_t": "1.60", "right_t": "1.60",
                        "left_lane": "2", "left_dt": "%.2f" % left_dt,
                        "left_mark": "broken", "left_color": "standard",
                        "right_lane": "", "right_dt": "", "right_mark": "", "right_color": ""})
            d += step


class LadderCase(DriveHarness, unittest.TestCase):
    """탈출 사다리 4단계 - 끝내 안 비키는 차 뒤에서 LADDER_T2 가 지나면 관통한다.

    fake_vtd 도 VTD 처럼 충돌 물리가 없어 차체가 겹친 채 지나간다. 그래서 여기서
    보는 것은 '물리' 가 아니라 '판정' 이다: 멈춘다 -> 신호가 안 잡는 막힘 시간을
    센다 -> T2 에 대상 하나만 감속을 끄고 지나간다 -> 지나면 정상으로 돌아온다."""

    def test_rams_through_a_car_that_never_moves(self):
        spec = Lead()                               # act=None - 영구 정지
        out, srv = self.drive(spec, 80)
        self.assert_stopped(spec, out)
        self.assertIn("4단계 관통 시도", out, out[-2000:])
        self.assertIn("4단계 완료", out, out[-2000:])
        passed = max(r[1] for r in srv.trace) - spec.station
        self.assertGreater(passed, 5.0, "대상 앞으로 나가지 못했다 (%.1f m)" % passed)
        self.assertNotIn("4단계 중단", out, out[-2000:])


class LeadCase(DriveHarness, unittest.TestCase):
    """정지 차량 앞에서 서고 다시 출발하는지."""

    # ---- 기존 동작 보존 ----
    def test_stops_behind_a_stopped_car(self):
        spec = Lead()
        out, srv = self.drive(spec, 25)
        self.assert_stopped(spec, out)
        # 원점이 뒷축이라 trace 의 거리차는 뒷축간이다. 정작 따져야 하는 것은
        # 범퍼 사이라 drive_ego_route.bumper_gap 과 같은 식으로 환산해 본다
        # (fake_vtd 기본 length 4.394).
        gap = self.stopped_gap(srv, spec)
        bump = gap - 3.808 - 0.35 * 4.394
        self.assertGreater(bump, 0.5,
                           "앞차에 너무 붙었다 (뒷축간 %.2f, 범퍼 %.2f m)" % (gap, bump))
        self.assertLess(bump, 3.0,
                        "너무 멀리 섰다 (뒷축간 %.2f, 범퍼 %.2f m)" % (gap, bump))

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


class AvoidProbeCase(DriveHarness, unittest.TestCase):
    """단계 A - '지금이라면 회피를 시작했을 것' 판정. 제어에는 안 쓰이고 로그만 나온다.

    판정이 서려면 v >= 6.0 m/s 여야 하고(13.74*(23.7/v + 1.5) <= 75), 앞차까지 남은
    거리가 29.7~75 m 구간이어야 한다. 그래서 순항 7.9, 앞차 station 100 으로 둔다.
    이 창은 station 25~70 (약 45 m, 5.7초) 이고 필요한 연속 시간은 2.0초다.
    """

    LEAD_FAR = 100.0

    def test_reports_avoidable_when_the_rear_is_clear(self):
        spec = Lead(station=self.LEAD_FAR)
        out, _srv = self.drive(spec, 32, cruise=7.9)
        self.assertIn("지금이라면 회피를 시작했을 것", out,
                      "뒤가 비었는데 회피 가능 판정이 안 나왔다\n" + out[-2500:])
        self.assertIn("뒤 75m 비어 있음", out, out[-2500:])

    def test_does_not_report_avoidable_with_a_rear_vehicle(self):
        """이 시험이 이 작업의 핵심이다 - 뒤차가 있으면 판정이 서면 안 된다."""
        spec = Lead(station=self.LEAD_FAR)
        rear = RearCar(back=30.0, speed=12.0)
        out, _srv = self.drive([spec, rear], 32, cruise=7.9)
        self.assertNotIn("지금이라면 회피를 시작했을 것", out,
                         "뒤차가 있는데 회피 가능 판정이 나왔다\n" + out[-2500:])
        self.assertIn("뒤 30m 에 차량", out,
                      "뒤차를 사유로 찍지 않았다\n" + out[-2500:])


class AvoidOffsetCase(DriveHarness, unittest.TestCase):
    """단계 B - 횡오프셋이 제어에 들어간다.

    앞차 station 100, 순항 7.9. 판정은 앞차까지 29.7~75 m 에서 서고, 오프셋 3.2 m 를
    쌓는 데 OFF_SLOPE=0.10 기준 32 m 를 달려야 한다. 통로 반폭이 약 2.15 m 라
    21.5 m 만 달려도 통로에서 빠진다.
    """

    LEAD_FAR = 100.0

    def test_offset_engages_and_passes_the_car(self):
        spec = Lead(station=self.LEAD_FAR)
        out, srv = self.drive(spec, 40, cruise=7.9, lanes=True, lateral=True)
        self.assertIn("회피 시작", out, "오프셋이 안 들어갔다\n" + out[-2500:])
        self.assertGreater(srv.ego_dist, self.LEAD_FAR + 30.0,
                           "앞차를 못 지나갔다 (ego_dist %.1f)\n" % srv.ego_dist + out[-2500:])
        # 실제로 옆으로 비켰는지. 끝값이 아니라 **최대 횡변위**를 본다 - 지나간 뒤에는
        # 복귀해서 0 으로 돌아온다. 앞차는 y=0, 자차 반폭 0.943 + 상대 반폭 0.904.
        max_y = max(abs(r[4]) for r in srv.trace if len(r) > 4)
        self.assertGreater(max_y, 1.9, "옆으로 안 비켰다 (최대 횡변위 %.2f m)" % max_y)

    def test_returns_after_passing(self):
        spec = Lead(station=self.LEAD_FAR)
        out, _srv = self.drive(spec, 40, cruise=7.9, lanes=True, lateral=True)
        self.assertIn("회피 복귀", out, "복귀하지 않았다\n" + out[-2500:])
        tail = out.split("회피 복귀", 1)[1]
        self.assertNotIn("오프셋 +3", tail[-800:], "복귀 뒤에도 오프셋이 남아 있다")

    def test_no_offset_with_a_rear_vehicle(self):
        spec = Lead(station=self.LEAD_FAR)
        rear = RearCar(back=30.0, speed=12.0)
        out, _srv = self.drive([spec, rear], 40, cruise=7.9, lanes=True, lateral=True)
        self.assertNotIn("회피 시작", out, "뒤차가 있는데 오프셋이 들어갔다\n" + out[-2500:])

    def test_regression_no_objects_no_offset(self):
        """(iv) 오프셋을 안 쓰는 동안 예전과 같아야 한다.

        벽시계 폐루프라 두 주행이 비트 단위로 같아질 수 없어 '옛 코드와 동일'을
        실행으로 증명하지는 못한다. 대신 오프셋 경로가 아예 안 밟히는지를 본다.
        """
        class NoObj:
            srv = None

            def __call__(self, t):
                return None
        out, srv = self.drive(NoObj(), 30, cruise=7.9, lanes=True)
        # 기동 로그의 "횡오프셋 회피 사용 가능" 과 안 겹치게 태그·문장으로 본다
        self.assertNotIn("[오프셋", out, "물체가 없는데 오프셋이 붙었다\n" + out[-2000:])
        self.assertNotIn("회피 시작", out, "물체가 없는데 회피가 발동했다\n" + out[-2000:])
        self.assertNotIn("지금이라면", out, "물체가 없는데 회피 판정이 났다\n" + out[-2000:])
        errs = [float(m) for m in re.findall(r"횡오차 *([0-9.]+) m", out)]
        self.assertTrue(errs, "주행 로그가 없다\n" + out[-2000:])
        # 레일 모드에서는 가짜 서버가 자차를 경로 점 사이에 보간해 놓는데 컨트롤러의
        # 횡오차는 가장 가까운 경로 '점' 까지의 거리다. 점 간격이 1.0 m 라 중간에서
        # 0.5 m 가 기하학적 상한이다 - 추종 오차가 아니다. 그 위로 문턱을 둔다.
        self.assertLess(max(errs), 0.55, "횡오차 최대 %.2f m" % max(errs))
        self.assertGreater(srv.ego_dist, 100.0, "주행이 진행되지 않았다")


if __name__ == "__main__":
    unittest.main()

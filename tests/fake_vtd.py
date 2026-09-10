#!/usr/bin/env python3
"""VTD 없이 재연결을 시험하기 위한 가짜 서버 (127.0.0.1 전용).

VTD가 하는 두 스트림을 흉내낸다.
  TaskServer : 참가자 인터페이스(기본 9910). 1109 B DataPacket 을 50 Hz 로 보낸다.
  RdbServer  : RDB 스트림(기본 48190). pkg 9 OBJECT_STATE 프레임을 보낸다.

시나리오 리로드처럼 연결이 끊기는 상황을 만들 수 있다.
  drop_after=3, drops=1          3초 뒤 연결을 한 번 끊는다 (바로 다시 받아준다)
  outage=2                       끊은 뒤 2초 동안 포트를 아예 닫는다 (접속 재시도를 시험)

단독 실행도 된다:
  python3 tests/fake_vtd.py task --port 9910 --drop-after 5 --outage 2
  python3 tests/fake_vtd.py rdb  --port 48190 --drop-after 5
"""
import math
import socket
import struct
import sys
import threading
import time

HOST = "127.0.0.1"
PACKET = 1109                       # 참가자 DataPacket 크기
ELEM = 208                          # RDB_OBJECT_STATE_t
HDR = struct.Struct("<HHIIId")      # magicNo, version, headerSize, dataSize, frameNo, simTime
ENTRY = struct.Struct("<IIIHH")     # headerSize, dataSize, elementSize, pkgId, flags
MAGIC = 35712


class _Base(threading.Thread):
    """접속을 받아 스트림을 흘려보내고, 요청하면 끊어 준다."""

    def __init__(self, port=0, *, hz=50.0, drop_after=None, drops=0, outage=0.0,
                 continuous=False):
        super().__init__(daemon=True)
        self.hz = hz
        # True 면 재연결해도 시뮬레이션 시각이 이어진다 (실제 VTD 처럼 차가 계속 움직인 상태)
        self.continuous = continuous
        self._t0 = None
        self.drop_after = drop_after
        self.drops_left = drops
        self.outage = outage
        self.stopped = threading.Event()
        self.connections = 0            # 클라이언트가 붙은 횟수
        self.drops_done = 0             # 서버가 끊은 횟수
        self.sent = 0                   # 보낸 패킷 수
        self.recv_bytes = 0             # 클라이언트가 보낸 바이트 수
        self.last_ctrl = None           # 마지막 제어 패킷
        self._listen = self._bind(port)
        self.port = self._listen.getsockname()[1]

    def _bind(self, port):
        s = socket.socket()
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        s.bind((HOST, port))
        s.listen(1)
        s.settimeout(0.2)
        return s

    def run(self):
        while not self.stopped.is_set():
            try:
                conn, _ = self._listen.accept()
            except socket.timeout:
                continue
            except OSError:
                return
            self.connections += 1
            try:
                self._serve(conn)
            except OSError:
                pass
            finally:
                try:
                    conn.close()
                except OSError:
                    pass
            if self._take_outage():
                return

    def _take_outage(self):
        """연결을 끊은 직후 포트를 잠시 닫아 '접속 자체가 실패' 하는 구간을 만든다."""
        if self.outage <= 0 or self.drops_done == 0 or self.stopped.is_set():
            return False
        self._listen.close()
        time.sleep(self.outage)
        if self.stopped.is_set():
            return True
        self._listen = self._bind(self.port)
        self.outage = 0.0               # 한 번만
        return False

    def _serve(self, conn):
        conn.settimeout(0.05)
        if self._t0 is None or not self.continuous:
            self._t0 = time.time()
        t0 = self._t0
        dt = 1.0 / self.hz
        nxt = t0
        while not self.stopped.is_set():
            if (self.drop_after is not None and self.drops_left > 0
                    and time.time() - t0 >= self.drop_after):
                self.drops_left -= 1
                self.drops_done += 1
                return                              # 연결을 끊는다
            now = time.time()
            if now >= nxt:
                nxt = now + dt
                conn.sendall(self._packet(now - t0))
                self.sent += 1
            try:
                d = conn.recv(4096)
                if not d:
                    return                          # 클라이언트가 닫음
                self.recv_bytes += len(d)
                self._on_client_data(d)
            except socket.timeout:
                pass
            time.sleep(0.002)

    def _on_client_data(self, d):
        pass

    def stop(self):
        self.stopped.set()
        try:
            self._listen.close()
        except OSError:
            pass


class TaskServer(_Base):
    """참가자 인터페이스(9910) 흉내.

    route 를 주면 그 경로를 speed[m/s] 로 달리는 ego 를 재생한다
    (경로 점 간격이 아니라 누적거리 기준이라 실제 속도가 나온다).
    안 주면 원 궤도를 돈다.

    dynamic=True 면 각본 대신 **받은 accelTgt 로 ego 를 굴린다**. 종방향만 닫힌
    루프가 된다 - 조향은 무시하고 경로 위를 그대로 따라간다. 앞차 앞에서 섰다가
    다시 출발하는 것처럼 '제어 결과가 다음 관측을 바꾸는' 시험은 이게 있어야 된다.

    objects 는 [callable(t) -> dict|None] 이다. dict 는 x, y, speed 와 선택적으로
    id/heading/length/width/height 를 갖는다. None 을 주면 그 프레임에는 배열에서
    빠진다 (컷오프·가림을 흉내낸다).
    """

    def __init__(self, port=0, *, route=None, speed=12.0, dynamic=False,
                 lateral=False, objects=None, **kw):
        # 실물 9910 은 20 Hz 로 온다. VTD 시뮬 자체는 25 Hz 인데(moduleManager 의
        # frm/t 가 정확히 25.000) 플러그인이 5프레임당 4개꼴로 내보낸다.
        # 여기 기본값이 50 이면 시험이 실물보다 2.5배 빠른 주기로 돈다.
        kw.setdefault("hz", 20.0)
        self.route = route              # [(x, y, traveled), ...]
        self.speed = speed
        self.dynamic = dynamic
        # lateral=True 면 받은 steeringTgt 로 자전거 모델을 굴린다. 조향을 무시하면
        # 횡오프셋 지령이 나가도 차가 안 움직여서 횡방향 시험이 성립하지 않는다.
        self.lateral = lateral
        self.ego_x = self.ego_y = self.ego_h = 0.0
        self.objects = list(objects or [])
        self.ego_v = 0.0                # dynamic 모드의 ego 속도 [m/s]
        self.ego_dist = 0.0             # dynamic 모드의 경로상 누적거리 [m]
        self.trace = []                 # [(t, ego_dist, ego_v, accelTgt)]
        self._last_step = None
        self.sig_id = 0
        self.sig_state = 3              # 녹색
        self._i = 0                     # 경로 탐색 캐시
        super().__init__(port, **kw)

    def _on_route(self, dist):
        """경로에서 누적거리 dist 인 지점의 (x, y, heading)"""
        r = self.route
        if dist <= r[0][2]:
            self._i = 0
        while self._i < len(r) - 2 and r[self._i + 1][2] < dist:
            self._i += 1
        a, b = r[self._i], r[self._i + 1]
        span = max(1e-6, b[2] - a[2])
        u = max(0.0, min(1.0, (dist - a[2]) / span))
        return (a[0] + u * (b[0] - a[0]), a[1] + u * (b[1] - a[1]),
                math.atan2(b[1] - a[1], b[0] - a[0]))

    def at_end(self):
        return bool(self.route) and self._i >= len(self.route) - 2

    def _packet(self, t):
        if self.dynamic and self.route:
            now = time.time()
            dt = 0.0 if self._last_step is None else min(0.2, max(0.0, now - self._last_step))
            self._last_step = now
            a = self.last_ctrl[1] if self.last_ctrl else 0.0
            self.ego_v = max(0.0, self.ego_v + a * dt)
            self.ego_dist += self.ego_v * dt
            if self.lateral:
                # 자전거 모델. 축거는 아이오닉6 의 2.95 m.
                st = self.last_ctrl[0] if self.last_ctrl else 0.0
                self.ego_h += (self.ego_v / 2.95) * math.tan(st) * dt
                self.ego_x += self.ego_v * math.cos(self.ego_h) * dt
                self.ego_y += self.ego_v * math.sin(self.ego_h) * dt
                x, y, h = self.ego_x, self.ego_y, self.ego_h
            else:
                x, y, h = self._on_route(self.ego_dist)
            self.trace.append((t, self.ego_dist, self.ego_v, a, self.ego_y))
        elif self.route:
            x, y, h = self._on_route(self.speed * t)
        else:
            x, y, h = 50.0 * math.cos(t * 0.1), 50.0 * math.sin(t * 0.1), t * 0.1
        pkt = bytearray(PACKET)
        struct.pack_into("<6f", pkt, 0, x, y, 0.0, h, 0.0, 0.0)
        slot = 0
        for spec in self.objects:
            o = spec(t) if callable(spec) else spec
            if o is None or slot >= 30:
                continue
            struct.pack_into("<Iffffffff", pkt, 24 + slot * 36,
                             int(o.get("id", slot + 2)),
                             float(o["x"]), float(o["y"]), 0.0,
                             float(o.get("heading", h)), float(o.get("speed", 0.0)),
                             float(o.get("length", 4.394)),
                             float(o.get("width", 1.808)),
                             float(o.get("height", 1.352)))
            slot += 1
        struct.pack_into("<I", pkt, 1104, self.sig_id)
        struct.pack_into("<B", pkt, 1108, self.sig_state)
        return bytes(pkt)

    def _on_client_data(self, d):
        if len(d) >= 9:
            self.last_ctrl = struct.unpack("<ffB", d[-9:])


class RdbServer(_Base):
    """RDB 스트림(48190) 흉내. 지정한 이름의 차량 하나를 직진시킨다."""

    def __init__(self, port=0, *, player="New Player", speed=10.0, **kw):
        self.player = player
        self.speed = speed
        self.frame = 0
        super().__init__(port, **kw)

    def _object(self, t):
        b = bytearray(ELEM)
        b[8:8 + len(self.player)] = self.player.encode("latin1")
        x, y = self.speed * t, 0.0
        struct.pack_into("<ddd", b, 64, x, y, 0.0)
        struct.pack_into("<f", b, 88, 0.0)
        struct.pack_into("<dd", b, 112, self.speed, 0.0)
        struct.pack_into("<f", b, 192, self.speed * t)     # 누적 주행거리
        return bytes(b)

    def _packet(self, t):
        data = self._object(t)
        body = ENTRY.pack(ENTRY.size, len(data), ELEM, 9, 0) + data
        self.frame += 1
        return HDR.pack(MAGIC, 1, HDR.size, len(body), self.frame, t) + body


def _cli():
    kind = sys.argv[1] if len(sys.argv) > 1 else "task"
    def opt(name, cast, default):
        return cast(sys.argv[sys.argv.index(name) + 1]) if name in sys.argv else default
    kw = dict(port=opt("--port", int, 0),
              drop_after=opt("--drop-after", float, None),
              drops=opt("--drops", int, 1),
              outage=opt("--outage", float, 0.0),
              continuous="--continuous" in sys.argv)
    port = kw.pop("port")
    srv = (TaskServer if kind == "task" else RdbServer)(port, **kw)
    srv.start()
    print("가짜 %s 서버: %s:%d  (Ctrl+C 로 종료)" % (kind, HOST, srv.port), flush=True)
    try:
        while True:
            time.sleep(1)
            print("  접속 %d회, 끊음 %d회, 보낸 패킷 %d" %
                  (srv.connections, srv.drops_done, srv.sent), flush=True)
    except KeyboardInterrupt:
        srv.stop()


if __name__ == "__main__":
    _cli()

#!/usr/bin/env python3
"""VTD 소켓 접속 + 재연결.

VTD/모듈 재기동이나 네트워크 단절로 연결이 끊기면 예전에는 도구가 그냥 죽었다.
이 모듈은 끊기면 스스로 다시 붙는다.
(참고: 시나리오 리로드는 9910 연결을 끊지 않는다 - 실측 확인. README 참고)

    from vtd_tools import config, net

    conn = net.Client(config.TASK_PORT, name="참가자")
    conn.connect()
    while True:
        d = conn.recv(65536)
        if d is None:        # 아직 데이터 없음(타임아웃) 또는 방금 재연결함
            continue
        ...

호스트/포트/재시도 횟수는 vtd_tools.config 가 정한다 (환경변수 또는 config.toml).
"""
import socket
import sys
import threading
import time

from vtd_tools import config


class ConnectionLost(RuntimeError):
    """재시도 한도까지 갔는데도 붙지 못했다."""


class Client:
    """끊기면 스스로 다시 붙는 TCP 클라이언트.

    recv() 는 데이터(bytes) 또는 None 을 돌려준다.
    None 은 '아직 데이터가 없다' 또는 '방금 재연결했다' 는 뜻이므로,
    호출한 쪽은 파싱용 버퍼를 비우고 계속 돌면 된다 (on_reconnect 로 알려준다).
    """

    def __init__(self, port, host=None, *, name=None, connect_timeout=None,
                 recv_timeout=None, retry_delay=None, attempts=None,
                 on_reconnect=None, log=True):
        self.host = config.HOST if host is None else host
        self.port = port
        self.name = name or "%s:%d" % (self.host, port)
        self.connect_timeout = config.CONNECT_TIMEOUT if connect_timeout is None else connect_timeout
        self.recv_timeout = config.RECV_TIMEOUT if recv_timeout is None else recv_timeout
        self.retry_delay = config.RECONNECT_DELAY if retry_delay is None else retry_delay
        self.attempts = config.RECONNECT_ATTEMPTS if attempts is None else attempts  # 0 = 무한
        self.on_reconnect = on_reconnect
        self.log = log
        self.sock = None
        self.reconnects = 0          # 재연결에 성공한 횟수
        # 읽기 스레드와 송신 루프가 소켓을 공유할 수 있어서(drive_ego),
        # 세대 번호로 '이미 남이 다시 붙였는지' 를 판별한다.
        self._gen = 0
        self._lock = threading.RLock()

    # --- 접속 ---------------------------------------------------------------
    def connect(self, _first=True):
        limit = self.attempts
        tried = 0
        while True:
            tried += 1
            try:
                s = socket.create_connection((self.host, self.port),
                                             timeout=self.connect_timeout)
            except OSError as e:
                if limit and tried >= limit:
                    raise ConnectionLost("%s (%s:%d) 접속 실패 - %d회 시도: %s"
                                         % (self.name, self.host, self.port, tried, e)) from e
                self._say("접속 실패(%s) - %.1f초 후 재시도 %d/%s"
                          % (e, self.retry_delay, tried, limit or "무한"))
                time.sleep(self.retry_delay)
                continue
            s.settimeout(self.recv_timeout)
            self.sock = s
            self._gen += 1
            if _first:
                self._say("접속: %s:%d" % (self.host, self.port))
            else:
                self.reconnects += 1
                self._say("재연결 성공 (%d회째)" % self.reconnects)
            return self

    def _reconnect(self, why, gen):
        with self._lock:
            if gen != self._gen:        # 다른 스레드가 이미 다시 붙였다
                return
            self._say("연결 끊김 - %s" % why)
            self.close()
            self.connect(_first=False)
            if self.on_reconnect:
                self.on_reconnect()

    # --- 입출력 -------------------------------------------------------------
    def recv(self, bufsize=65536):
        """데이터 또는 None. 끊겼으면 재연결하고 None 을 돌려준다."""
        sock, gen = self.sock, self._gen
        try:
            d = sock.recv(bufsize)
        except socket.timeout:
            return None
        except OSError as e:
            self._reconnect("수신 오류: %s" % e, gen)
            return None
        if not d:
            self._reconnect("상대가 연결을 닫음", gen)
            return None
        return d

    def sendall(self, data):
        """보냈으면 True. 끊겼으면 재연결하고 False (이번 것은 못 보냄)."""
        sock, gen = self.sock, self._gen
        try:
            sock.sendall(data)
            return True
        except OSError as e:
            self._reconnect("전송 오류: %s" % e, gen)
            return False

    def close(self):
        if self.sock is not None:
            try:
                self.sock.close()
            except OSError:
                pass
            self.sock = None

    # --- 편의 ---------------------------------------------------------------
    def _say(self, msg):
        if self.log:
            print("[%s] %s" % (self.name, msg), file=sys.stderr, flush=True)

    def __enter__(self):
        if self.sock is None:
            self.connect()
        return self

    def __exit__(self, *exc):
        self.close()
        return False


def connect(port, **kw):
    """Client 를 만들고 바로 접속한다."""
    return Client(port, **kw).connect()


def connect_or_exit(port, *, hint="", **kw):
    """붙지 못하면 역추적 대신 한 줄만 남기고 끝낸다 (명령줄 도구용)."""
    try:
        return Client(port, **kw).connect()
    except ConnectionLost as e:
        sys.exit("%s%s" % (e, ("  (%s)" % hint) if hint else ""))

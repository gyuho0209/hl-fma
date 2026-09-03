#!/usr/bin/env python3
"""9910 오브젝트 배열을 떠서 슬롯별 내용을 표로 찍는다 (읽기 전용).

제어는 한 바이트도 보내지 않으므로 차가 움직이지 않는다.
주행 중에 다른 프로그램이 9910 을 쓰고 있으면 같이 못 붙는다 - 하나만 띄울 것.

    vtd probe_obj                 # 20초 동안 가장 많이 채워진 프레임을 보여준다
    vtd probe_obj 60              # 60초
    vtd probe_obj 20 --hex        # 슬롯 원본 바이트도 같이

자료로 남기고 나중에 보기 (사전테스트용)
    vtd probe_obj 60 --log obj.bin    # 받은 패킷을 통째로 파일에 남긴다
    vtd probe_obj obj.bin             # 그 파일에서 가장 많이 찬 프레임을 본다
    vtd probe_obj obj.bin --csv       # 모든 프레임의 모든 슬롯을 CSV 로 (표계산용)
  drive_ego_route --log 로 남긴 파일도 형식이 같아서 그대로 읽는다.

무엇을 알 수 있나
  - 지금 몇 개가 배열에 들어와 있는가 (상한 30)
  - 거리순으로 정렬돼 오는가
  - 각 슬롯의 치수로 종류가 갈리는가 (보행자 0.6x0.7x1.8 / 차량 4.4x1.8x1.4 등)
"""
import math
import os
import struct
import sys
import time

from vtd_tools import config, net

OBJ_OFFSET, OBJ_SLOT, OBJ_COUNT = 24, 36, 30
PACKET = 1109
F = struct.Struct("<Iffffffff")

ARG1 = sys.argv[1] if len(sys.argv) > 1 and not sys.argv[1].startswith("-") else None
SRC_FILE = ARG1 if ARG1 and os.path.isfile(ARG1) else None
DUR = float(ARG1) if ARG1 and not SRC_FILE else 20.0
SHOW_HEX = "--hex" in sys.argv
AS_CSV = "--csv" in sys.argv
LOG_PATH = None
for _i, _a in enumerate(sys.argv):
    if _a == "--log" and _i + 1 < len(sys.argv):
        LOG_PATH = sys.argv[_i + 1]


def kind(w, h, l):
    """drive_ego_route.kind() 와 같은 규칙 (2026-09-02 실측 기준)."""
    if w >= 1.2:
        return "차량"
    if h < 0.6:
        return "장애물"
    if l < 1.2:
        return "보행자"
    return "이륜"


def slots(pkt):
    """id!=0 인 슬롯만 (슬롯번호, 필드들) 로 준다."""
    for i in range(OBJ_COUNT):
        f = F.unpack_from(pkt, OBJ_OFFSET + i * OBJ_SLOT)
        if f[0] != 0:
            yield i, f


def each_packet():
    """파일이면 파일에서, 아니면 소켓에서 패킷을 하나씩 준다."""
    if SRC_FILE:
        with open(SRC_FILE, "rb") as f:
            while True:
                pkt = f.read(PACKET)
                if len(pkt) < PACKET:
                    return
                yield pkt
        return
    sock = net.connect_or_exit(config.TASK_PORT, name="관측",
                               hint="VTD가 Init/Start 된 상태여야 함")
    log = open(LOG_PATH, "ab") if LOG_PATH else None
    if log:
        print("패킷 원본 기록: %s" % LOG_PATH)
    buf = b""
    t0 = time.time()
    try:
        while time.time() - t0 < DUR:
            d = sock.recv(262144)
            if d is None:
                continue
            buf += d
            while len(buf) >= PACKET:
                pkt, buf = buf[:PACKET], buf[PACKET:]
                if log:
                    log.write(pkt)
                yield pkt
    finally:
        sock.close()
        if log:
            log.close()
            print("패킷 원본 %.1f MB 기록: %s" % (os.path.getsize(LOG_PATH) / 1e6, LOG_PATH))


if AS_CSV:
    # 모든 프레임의 모든 슬롯. 프레임 번호로만 순서를 매긴다 - 패킷에 시각 필드가 없다.
    print("frame,slot,id,ego_x,ego_y,x,y,dist,speed,length,width,height,kind,sig_id,sig_state")
    n_f = 0
    for pkt in each_packet():
        ex, ey = struct.unpack_from("<ff", pkt, 0)
        sig_id, = struct.unpack_from("<I", pkt, 1104)
        for i, (oid, ox, oy, oz, oh, osp, ol, ow, oht) in slots(pkt):
            print("%d,%d,%d,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%s,%d,%d"
                  % (n_f, i, oid, ex, ey, ox, oy, math.hypot(ox - ex, oy - ey),
                     osp, ol, ow, oht, kind(ow, oht, ol), sig_id, pkt[1108]))
        n_f += 1
    print("# 프레임 %d개" % n_f, file=sys.stderr)
    sys.exit(0)

best = None
frames = 0
for pkt in each_packet():
    frames += 1
    n = sum(1 for _ in slots(pkt))
    if best is None or n > best[0]:
        best = (n, pkt)

if best is None:
    sys.exit("패킷이 없습니다 (%s)" % ("파일이 비었다" if SRC_FILE else "시나리오가 Start 됐는지 확인"))

n, pkt = best
ex, ey = struct.unpack_from("<ff", pkt, 0)
print("프레임 %d개 수신, 가장 많이 채워진 프레임 기준" % frames)
print("Ego (%.2f, %.2f)   유효 슬롯 %d / %d%s\n"
      % (ex, ey, n, OBJ_COUNT, "   ** 포화 - 더 먼 것은 안 보인다 **" if n >= OBJ_COUNT else ""))

print("%4s %5s %10s %10s %8s %8s %7s %7s %7s  %s"
      % ("슬롯", "id", "x", "y", "거리", "속도", "길이", "폭", "높이", "종류"))
prev, sorted_ok = -1.0, True
for i in range(OBJ_COUNT):
    oid, ox, oy, oz, oh, osp, ol, ow, oht = F.unpack_from(pkt, OBJ_OFFSET + i * OBJ_SLOT)
    if oid == 0:
        continue
    dist = math.hypot(ox - ex, oy - ey)
    if dist < prev - 0.01:
        sorted_ok = False
    prev = dist
    print("%4d %5d %10.2f %10.2f %8.1f %8.2f %7.3f %7.3f %7.3f  %s"
          % (i, oid, ox, oy, dist, osp, ol, ow, oht, kind(ow, oht, ol)))
    if SHOW_HEX:
        off = OBJ_OFFSET + i * OBJ_SLOT
        print("       raw: %s" % pkt[off:off + OBJ_SLOT].hex(" ", 4))

print("\n거리 오름차순 정렬: %s" % ("예" if sorted_ok else "**아니오**"))
print("신호등 꼬리 5바이트: %s   (id=%d, 상태=%d)"
      % (pkt[1104:1109].hex(" "),
         struct.unpack_from("<I", pkt, 1104)[0], pkt[1108]))

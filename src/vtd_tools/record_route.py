#!/usr/bin/env python3
"""
VTD RDB(48190)를 직접 파싱해서 지정한 차량의 주행 궤적을 CSV로 기록한다.
사용법: vtd record_route "New Player" path03.csv [최대초] [최소간격m]
"""
import struct, sys, math, time

from vtd_tools import config, net, paths

PLAYER   = sys.argv[1] if len(sys.argv) > 1 else "New Player"
OUT      = paths.out(sys.argv[2] if len(sys.argv) > 2 else "route.csv")
MAXSEC   = float(sys.argv[3]) if len(sys.argv) > 3 else 400.0
MIN_STEP = float(sys.argv[4]) if len(sys.argv) > 4 else 1.0

HDR   = struct.Struct("<HHIIId")      # magicNo, version, headerSize, dataSize, frameNo, simTime
ENTRY = struct.Struct("<IIIHH")       # headerSize, dataSize, elementSize, pkgId, flags
ELEM  = 208                           # RDB_OBJECT_STATE_t

def parse_obj(b):
    name = b[8:40].split(b"\0")[0].decode("latin1")
    x, y, z = struct.unpack_from("<ddd", b, 64)
    h,      = struct.unpack_from("<f",   b, 88)
    vx, vy  = struct.unpack_from("<dd",  b, 112)
    dist,   = struct.unpack_from("<f",   b, 192)
    return name, x, y, z, h, math.hypot(vx, vy), dist

buf = b""
pts = []

def _on_reconnect():
    global buf
    buf = b""                                    # RDB 스트림을 처음부터 다시 맞춘다

s = net.connect_or_exit(config.RDB_PORT, name="RDB", on_reconnect=_on_reconnect,
                        hint="VTD가 켜져 있고 시뮬레이션이 돌아야 함")
t0 = time.time()
last_move = t0
started = False

print("기록 시작: '%s' -> %s" % (PLAYER, OUT))
try:
    while time.time() - t0 < MAXSEC:
        d = s.recv(262144)
        if d is None:                            # 데이터 없음 또는 방금 재연결
            continue
        buf += d
        while len(buf) >= HDR.size:
            magic, ver, hsize, dsize, frame, simTime = HDR.unpack_from(buf, 0)
            if magic != 35712:                       # 스트림 재동기화
                i = buf.find(struct.pack("<H", 35712), 1)
                buf = buf[i:] if i > 0 else b""
                continue
            if len(buf) < hsize + dsize:
                break
            body, buf = buf[hsize:hsize + dsize], buf[hsize + dsize:]
            off = 0
            while off + ENTRY.size <= len(body):
                ehs, eds, esz, pkg, flags = ENTRY.unpack_from(body, off)
                data = body[off + ehs: off + ehs + eds]
                off += ehs + eds
                if pkg != 9 or esz != ELEM:
                    continue
                for k in range(len(data) // ELEM):
                    name, x, y, z, h, vx, dist = parse_obj(data[k * ELEM:(k + 1) * ELEM])
                    if name != PLAYER:
                        continue
                    if vx > 0.3:
                        started = True
                        last_move = time.time()
                    if not pts or math.hypot(x - pts[-1][1], y - pts[-1][2]) >= MIN_STEP:
                        pts.append((simTime, x, y, z, h, vx, dist))
                        if len(pts) % 100 == 0:
                            print("  %5d점  t=%7.1fs  누적 %8.1fm  (%.1f, %.1f)"
                                  % (len(pts), simTime, dist, x, y))
        if started and time.time() - last_move > 40.0:
            print("차량 정지 감지 -> 기록 종료")
            break
finally:
    s.close()

with open(OUT, "w") as f:
    f.write("simTime,x,y,z,heading,speed,traveled\n")
    for p in pts:
        f.write("%.3f,%.4f,%.4f,%.4f,%.6f,%.4f,%.2f\n" % p)
print("저장 완료: %s  (%d점, 총 %.1f m)" % (OUT, len(pts), pts[-1][6] if pts else 0.0))

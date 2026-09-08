#!/usr/bin/env python3
"""
--log 로 남긴 9910 패킷에서 신호등 필드만 전 프레임 뽑아 검증한다 (오프라인).

  vtd analyze_tl run.bin                      # 상태 전이표 + id 대조
  vtd analyze_tl run.bin course.route.csv     # 경로상 위치(station)까지
  vtd analyze_tl run.bin --csv                # 전 프레임 덤프 (표계산용)
  vtd analyze_tl run.bin --hz 50              # 지속시간 환산 주파수

왜 probe_obj 로는 안 되나
  probe_obj --csv 는 object 슬롯이 채워진 프레임만 출력한다. 주변에 차가
  없는 구간은 통째로 빠져서 신호 전이를 놓친다 (실측: 3859 프레임 중 565행).
  이 도구는 슬롯과 무관하게 전 프레임을 본다.

무엇을 검증하나
  1. offset 1104(uint32 id) / 1108(uint8 state) 가정이 맞는가
     - state 가 공식 코드 0~6 안에 들어오는가
     - id 가 xodr <controller> id 에 실제로 있는가
  2. id 가 'signal id' 가 아니라 'controller id' 라는 기존 결론이 유지되는가
     - controller 가 관할하는 signal 을 signals_world.csv 에서 찾아 좌표를 대고
       보고 시점 ego 와의 거리를 잰다. 가까우면 그 controller 가 맞다.
  3. 상태 지속시간이 시나리오와 맞는가 (녹 15s / 황 3s / 적 18s)
"""
import csv
import math
import os
import re
import struct
import sys

from vtd_tools import config, paths

PACKET = 1109
OFF_ID, OFF_STATE = 1104, 1108
STATE_NAME = {0: "소등", 1: "적", 2: "황", 3: "녹", 4: "좌", 5: "녹살", 6: "점멸"}

AS_CSV = "--csv" in sys.argv
HZ = 20.0                       # 이번 실측 기본값(3859프레임 / 193초). --hz 로 바꾼다
# --hz 의 값(예: 50)은 "-" 로 시작하지 않아서 그냥 걸러내면 위치인자로 먹힌다.
args, skip = [], False
for i, a in enumerate(sys.argv[1:], 1):
    if skip:                                # 바로 앞이 --hz 였다. 이건 그 값이다
        skip = False
        continue
    if a == "--hz":
        if i + 1 < len(sys.argv):
            HZ = float(sys.argv[i + 1])
        skip = True
        continue
    if not a.startswith("-"):
        args.append(a)

if not args:
    sys.exit("사용법: vtd analyze_tl <로그.bin> [경로.route.csv] [--csv] [--hz 50]")
BIN = paths.find(args[0])
ROUTE = paths.find(args[1]) if len(args) > 1 else None

# --- 로그 읽기 -------------------------------------------------------------
size = os.path.getsize(BIN)
if size % PACKET:
    print("!! 파일 크기 %d 가 %d 의 배수가 아니다 - 잘린 패킷이 있다 (나머지 %d B)"
          % (size, PACKET, size % PACKET))
frames = []
with open(BIN, "rb") as f:
    while True:
        pkt = f.read(PACKET)
        if len(pkt) < PACKET:
            break
        x, y = struct.unpack_from("<ff", pkt, 0)
        sid, = struct.unpack_from("<I", pkt, OFF_ID)
        st, = struct.unpack_from("<B", pkt, OFF_STATE)
        frames.append((x, y, sid, st))
if not frames:
    sys.exit("프레임이 없다: %s" % BIN)

# --- 경로상 위치 -----------------------------------------------------------
route = []
if ROUTE:
    route = [(float(r["x"]), float(r["y"]), float(r["traveled"]))
             for r in csv.DictReader(open(ROUTE))]

def station(x, y):
    if not route:
        return None
    return min(route, key=lambda p: (p[0] - x) ** 2 + (p[1] - y) ** 2)[2]

# --- xodr controller -------------------------------------------------------
ctrl = {}                                   # controller id -> [signal id...]
src = open(config.XODR, encoding="utf-8", errors="replace").read()
for m in re.finditer(r'<controller\b([^>]*)>(.*?)</controller>', src, re.S):
    a = dict(re.findall(r'(\w+)="([^"]*)"', m.group(1)))
    ctrl[a.get("id")] = re.findall(r'signalId="([^"]*)"', m.group(2))

# --- signals_world.csv -----------------------------------------------------
sig_xy = {}
try:
    for r in csv.DictReader(open(paths.data("signals_world.csv"))):
        sig_xy[r["signal_id"]] = (float(r["x"]), float(r["y"]))
except OSError:
    print("!! signals_world.csv 가 없다 - 좌표 대조를 건너뛴다 (vtd xodr_signals 로 생성)")

# --- CSV 덤프 --------------------------------------------------------------
if AS_CSV:
    w = csv.writer(sys.stdout)
    w.writerow(["frame", "ego_x", "ego_y", "sig_id", "sig_state", "state_name", "station"])
    for i, (x, y, sid, st) in enumerate(frames):
        s = station(x, y)
        w.writerow([i, "%.3f" % x, "%.3f" % y, sid, st, STATE_NAME.get(st, "?"),
                    "" if s is None else "%.2f" % s])
    sys.exit(0)

# --- 요약 ------------------------------------------------------------------
print("파일: %s" % BIN)
print("프레임 %d개 (%.1f MB)   지속시간 %.1f초 @ %.0f Hz 가정" % (
    len(frames), size / 1e6, len(frames) / HZ, HZ))
if ROUTE:
    print("경로: %s (%d점, %.0f m)" % (ROUTE, len(route), route[-1][2]))

ids = sorted({f[2] for f in frames})
sts = sorted({f[3] for f in frames})
print("\n관측된 id   : %s" % ", ".join(str(i) for i in ids))
print("관측된 state: %s" % ", ".join("%d(%s)" % (s, STATE_NAME.get(s, "?")) for s in sts))

# --- offset 가정 검증 -------------------------------------------------------
print("\n=== offset 1104/1108 가정 검증 ===")
bad_st = [s for s in sts if s not in STATE_NAME]
print("  state 값이 공식 코드 0~6 안인가 : %s" % (
    "예" if not bad_st else "아니오 - 범위 밖 %s" % bad_st))
unknown = [i for i in ids if i != 0 and str(i) not in ctrl]
print("  id 가 xodr controller id 인가   : %s  (controller 총 %d개)" % (
    "예 - 전부 존재" if not unknown else "아니오 - 없는 id %s" % unknown, len(ctrl)))
as_signal = [i for i in ids if i != 0 and str(i) in sig_xy]
print("  id 를 signal id 로 보면          : %d/%d 만 존재 %s" % (
    len(as_signal), len([i for i in ids if i != 0]), as_signal or ""))

# --- 상태 전이표 -----------------------------------------------------------
print("\n=== 상태 전이 (값이 바뀐 지점만) ===")
print("%7s %7s %8s %6s %-6s %9s %9s %9s" % (
    "프레임", "지속F", "지속s", "id", "상태", "ego_x", "ego_y", "station"))
runs = []
start = 0
for i in range(1, len(frames) + 1):
    if i == len(frames) or (frames[i][2], frames[i][3]) != (frames[start][2], frames[start][3]):
        runs.append((start, i - start, frames[start]))
        start = i
for f0, n, (x, y, sid, st) in runs:
    s = station(x, y)
    print("%7d %7d %8.1f %6d %-6s %9.2f %9.2f %9s" % (
        f0, n, n / HZ, sid, STATE_NAME.get(st, "?"), x, y,
        "-" if s is None else "%.1f" % s))

# --- id 별 대조 -------------------------------------------------------------
print("\n=== id 별 controller 대조 ===")
for i in ids:
    if i == 0:
        continue
    sigs = ctrl.get(str(i), [])
    n = sum(1 for f in frames if f[2] == i)
    print("\n  id=%d  (%d 프레임, %.1f초)" % (i, n, n / HZ))
    if not sigs:
        print("     controller %d 없음 - 확인 필요" % i)
        continue
    print("     controller %d 이 관할하는 signal: %s" % (i, ", ".join(sigs)))
    # 이 id 를 처음 보고한 프레임의 ego 위치에서 각 signal 까지 거리
    first = next(f for f in frames if f[2] == i)
    for sg in sigs:
        if sg in sig_xy:
            sx, sy = sig_xy[sg]
            d = math.hypot(sx - first[0], sy - first[1])
            print("       signal %-5s (%9.2f, %9.2f)  최초보고시 ego 와 %7.1f m" % (sg, sx, sy, d))
        else:
            print("       signal %-5s signals_world.csv 에 없음" % sg)

# --- 상태별 지속시간 통계 ---------------------------------------------------
print("\n=== 상태별 지속시간 (id!=0 구간만, 시나리오 녹15/황3/적18초와 대조) ===")
per = {}
for f0, n, (x, y, sid, st) in runs:
    if sid == 0:
        continue
    per.setdefault(st, []).append(n / HZ)
for st in sorted(per):
    v = per[st]
    print("  %-6s 구간 %2d개   최소 %5.1fs  최대 %5.1fs  합계 %6.1fs" % (
        STATE_NAME.get(st, "?"), len(v), min(v), max(v), sum(v)))
print("\n주의: 지속시간은 --hz 가정값에 비례한다. 패킷에 시각 필드가 없어 실제 주기는")
print("      '프레임 수 / 주행 총초' 로만 구할 수 있다 (이번 로그: 3859 / 193초 = 20.0 Hz).")

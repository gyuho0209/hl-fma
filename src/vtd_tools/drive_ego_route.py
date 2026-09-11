#!/usr/bin/env python3
"""
Ego(아이오닉6)를 기록된 경로를 따라 자동 주행시키는 참가자 프로그램.
Pure Pursuit(순수 추종) 조향 + P제어 속도.

  vtd drive_ego_route path03.csv            # 기본 속도 12 m/s
  vtd drive_ego_route path03.csv 8          # 목표 속도 8 m/s
  vtd drive_ego_route path03.csv 12 --loop  # 끝나면 처음부터 반복
  vtd drive_ego_route path03.csv 12 --camera # 전방 카메라로 노면색을 보고 제한속도 적용

VTD 00_HL_VTD 참가자 인터페이스(TCP 9910)를 쓴다.
  서버 -> 클라 : 1109 B, 선두 24B = ego float x, y, z, h, p, r (관성좌표, h는 rad)
  클라 -> 서버 :    9 B, float steeringTgt[rad] + float accelTgt[m/s^2] + uint8 turnSignal
Ego의 기준점은 rear_axle_center 라서 Pure Pursuit을 그대로 쓸 수 있다.
"""
import struct, sys, math, time, csv

from vtd_tools import config, net, paths

CSV_PATH  = paths.find(sys.argv[1] if len(sys.argv) > 1 else "path03.csv")
V_CRUISE  = float(sys.argv[2]) if len(sys.argv) > 2 and not sys.argv[2].startswith("-") else 12.0
LOOP      = "--loop" in sys.argv
IGNORE_TL = "--ignore-lights" in sys.argv          # 신호 무시하고 달리기(예전 동작)
# 경로별 파일이 있으면 그것을 쓴다: <경로>.stops.csv / <경로>.curv.csv
# 없으면 기본 파일로 대체하는데, 그 기본 파일은 path03 용이다. 다른 경로에 쓰면
# 정지선과 곡률이 '경로상 거리(station)' 로만 맞춰지므로 조용히 엉뚱한 곳을 가리킨다.
# 그래서 대체할 때는 반드시 눈에 띄게 알린다.
import os as _os
_base = _os.path.splitext(CSV_PATH)[0]

def _pick(suffix):
    """이 경로 전용 표(<경로이름><suffix>)만 받는다. 없으면 None.

    예전에는 없으면 data/route_stops.csv · data/route_curvature.csv 로 **조용히 대체**
    했다. 그건 8월 22일에 만든 다른 경로의 표라(첫 신호 정지선 305.70 / 신호 36~41,
    이 코스는 223.76 / 54~59) station 으로만 맞추면 엉뚱한 곳에 서고 진짜 정지선은
    지나친다. 곡률도 같다 - 실제 급커브에 순항 속도로 들어간다. '대체' 도 '끄기' 도
    감점이지만, 모르는 채 틀린 표로 달리는 것이 가장 나쁘다. 주행 중에 발견하면 늦으니
    시작할 때 크게 알리고 그 기능을 끈다 (2026-09-11, 당일 리허설에서 확인)."""
    own = _base + suffix
    return own if _os.path.exists(own) else None


def _missing(lines, fix):
    print("!" * 72)
    for ln in lines:
        print(ln)
    print("!!   만들려면: %s" % fix)
    print("!" * 72)


STOPS_CSV = _pick(".stops.csv")
CURV_CSV  = _pick(".curv.csv")
TURN_CSV  = _base + ".turn.csv"      # 없으면 지시등을 끈다 (있으면만 쓴다)
NO_CURV   = "--no-road-curv" in sys.argv   # 예전(경로 폴리라인) 곡률로 되돌리기
# --camera : 전방 카메라(IG 창) 화면의 노면 색으로 제한속도를 정한다.
# 적색 포장(어린이보호구역) -> 30 km/h 미만, 회색 아스팔트 -> 50 km/h.
# 보호구역은 xodr 에 없고 눈에만 보이므로 카메라로만 알 수 있다. 자세한 건 road_cam.py.
USE_CAM   = "--camera" in sys.argv
CAM_WINDOW = None
for _i, _a in enumerate(sys.argv):
    if _a == "--cam-window" and _i + 1 < len(sys.argv):
        CAM_WINDOW = sys.argv[_i + 1]
# --log <파일> : 받은 9910 패킷을 통째로 남긴다 (사전테스트 자료 수집용).
# 화면 로그는 1초에 한 줄, 가까운 3개만 찍으므로 원본이 남지 않는다. 원본을 그대로
# 두면 지금 안 읽는 필드까지 나중에 다시 볼 수 있다. 읽기: vtd probe_obj <파일> --csv
LOG_PATH = None
for _i, _a in enumerate(sys.argv):
    if _a == "--log" and _i + 1 < len(sys.argv):
        LOG_PATH = sys.argv[_i + 1]
# 이어붙이기다. 중간에 끊고 다시 띄워도 앞의 자료가 안 날아간다.
LOG_FILE = open(LOG_PATH, "ab") if LOG_PATH else None
# 보낸 제어값은 9910 패킷에 되돌아오지 않는다 (offset 1084~1108 전수 확인, 2026-09-07).
# 지시등이 실제로 켜졌는지 확인할 수단이 없으므로 보낸 쪽에서 따로 남긴다.
CTRL_LOG = open(LOG_PATH + ".ctrl.csv", "w", newline="") if LOG_PATH else None
if CTRL_LOG:
    CTRL_LOG.write("station,steer,accel,signal\n")

WHEELBASE   = 2.95     # m, 아이오닉6
LD_MIN      = 6.0      # m, 최소 전방주시거리
LD_MAX      = 22.0     # m
LD_GAIN     = 1.1      # Ld = LD_GAIN * v + LD_MIN
LD_CURVE    = 0.5      # 코너에서는 Ld <= LD_CURVE * 도로반경 으로 제한
LD_FLOOR    = 4.0      # m, 그래도 이보다 짧게는 안 본다
LOOK_AHEAD_M= 15       # 점(≈m), Ld 를 정할 때 이만큼 앞의 곡률까지 본다
V_MIN_CORNER= 2.5      # m/s, 코너 최저 허용속도
LAT_WARN    = 0.6      # m, 횡오차가 이보다 커지면 스스로 보수적으로 전환
LAT_LIMIT   = 2.0      # m, 이 정도 벗어나면 최대한 보수적으로
STEER_LIMIT = 0.55     # rad, 앞바퀴 조향 한계
A_LAT_MAX   = 2.5      # m/s^2, 곡선에서 허용할 횡가속도
ACC_MAX     = 2.0      # m/s^2
DEC_MAX     = -3.5     # m/s^2
KP_SPEED    = 0.9
GOAL_TOL    = 6.0      # m, 종점 근처인지 보는 위치 확인용 (도달 판정 자체는 GOAL_PAST)
# 뒷축이 종점을 이만큼 지나야 도달로 본다. 안내문이 "실제 종료 판정은 운영측이 제공하는
# 종료 지점 좌표를 기준으로 한다" 고 하는데, 우리가 쓰는 종점은 경로 CSV 의 마지막
# 점이라 그 좌표와 같다는 보장이 없다. 그리고 종점을 더 지나는 대가는 0 이다 -
# 감점 항목에 없다. 여유를 두는 것이 순이득이다.
GOAL_PAST   = 2.0      # m
GOAL_EXT    = 30.0     # m, 경로를 종점 너머로 직선 연장하는 길이 (GOAL_PAST + LD_MAX 22 + 여유)
# 종점을 이 속도로 지난다. 도달 뒤에는 멈추기만 하는데, 7.9 m/s 로 지나면 정지거리
# 8.9 m 에 GOAL_PAST 2 m 까지 종점 너머 약 11 m 를 더 간다. 종점 뒤 도로 형상은 우리
# 표에 없어서(경로·곡률 표가 종점에서 끝난다) 거기서 연석을 밟을 수 있다
# (2026-09-11 AvoidA 사다리 주행, 종점 직후 보도블럭 - 사용자 관찰). 2 m/s 면 정지거리
# 0.6 m 라 종점 너머 약 2.6 m 에서 선다. 감속에 드는 시간은 약 2 s 다.
V_GOAL      = 2.0      # m/s
OFFTRACK    = 25.0     # m, 경로에서 이만큼 벗어나면 중단

# --- 신호 처리 ---
# 참가자 패킷 offset 1104 = int32 신호등 id, offset 1108 = uint8 신호 상태.
# 공식 "인터페이스 API" 스펙의 상태 코드:
#   0 미할당 · 1 적색 · 2 황색 · 3 녹색 · 4 좌회전 · 5 녹색+좌회전 · 6 점멸
# 이 맵 실측(2026-09-01): 녹색은 5 로만 오고 3 은 한 번도 안 나왔다.
# 주기도 시나리오와 일치(녹 15s / 황 3s / 적 18s). 그래서 3·4·5 를 모두 통과로 본다.
#
# id 는 '맵의 signal id' 가 아니라 'xodr controller id' 다 (2026-09-01 확정).
#   근거: 주행 중 id=11 이 보고됐는데 맵에는 signal id 11 이 없다(7~14 결번).
#         반면 controller id 11 은 존재하고 signal 54·55·58 을 관할한다.
#   컨트롤러는 id 를 0/비0 으로만 쓰므로 주행에는 영향 없다.
TL_RED, TL_YELLOW, TL_GREEN = {1}, {2}, {3, 4, 5}

# --- 차량 기하 ---
# **우리가 받는 좌표의 원점은 뒷축이다.** (세션 B 확정, 2026-09-11: 보고 heading 과
# 이동방향의 차이 beta 를 곡률에 적합해 d = 0.235 m. 뒷축 예측 0 과 맞고 차체중심
# 1.384 와는 6배 어긋난다. 직선부 beta 중앙값 0.0001 rad, 곡률 구간 넷에서 d 0.19~0.39
# 로 일정.) HyundaiIoniq6_23.xml 의 앞 오버행 0.864 / 뒤 오버행 1.040 비대칭도 뒷축
# 원점일 때만 성립한다. 그래서 station·gap·d_o 는 전부 '뒷축 기준' 이고, 범퍼를
# 따지는 자리에서는 DIST_FRONT 를 명시적으로 더해야 한다.
DIST_FRONT = 3.808     # m, 뒷축 -> 앞범퍼 (HyundaiIoniq6_23.xml DistFront)
DIST_REAR  = 1.040     # m, 뒷축 -> 뒷범퍼 (DistRear). 전장 4.848
# 완주 판정이 '뒷바퀴 축이 종료 지점 통과' 라 경로 추종 쪽은 보정할 것이 없다.

STOP_BEFORE = 4.1      # m, 정지선 앞 이만큼 여유를 두고 선다 (뒷축 기준)
                       #    3.0 이면 앞범퍼가 정지선 +0.808 로 **넘어간다** - 안내문
                       #    항목 7 '정지선 통과: 중대' -6 이 신호마다 걸린다.
                       #    4.1 은 세션 B 가 기록 로그 26건의 정지 오차 분포에서 낸
                       #    값이다 (안전창 3.73~4.54). 실측은 언더슛이 대부분으로
                       #    중앙값 -0.318 m, 정상 24건이 -1.07~-0.28 이었다.
                       #    아래 `dist <= 0.8` 임계가 만드는 편향이 그 분포에 이미
                       #    들어 있으므로 따로 더하지 않는다.
                       #    (너무 가까이 가면 신호 관할 구간을 벗어나 id=0 이 된다)
PASSED_MARGIN = 3.0    # m, 정지선을 이만큼 지나면 '통과' 로 본다
# 황색에 '설 수 있는가' 를 볼 때 정지거리에 곱하는 배수. v^2/(2*|DEC_MAX|) 는 제어
# 지연을 모른다. 실측 두 건(2026-09-11 Standoff 주행, 3.0 m/s 에서 황색)에서 실제
# 정지거리가 이론의 약 1.3~1.5배였다 (1초 요약이라 +-0.5 m). [추정]
# 크게 잡으면 '설 수 있었는데 지나감' 이 되는데, 황색 통과는 감점 항목이 아니다.
# 작게 잡으면 '서다가 선을 넘음' 이 되고 그건 항목 7 중대 -6 이다. 그래서 크게 잡는다.
STOP_LAG = 1.5

# --- 주변 object ---
# 참가자 패킷 offset 24 부터 36B * 30슬롯 = object[30] (id=0 인 슬롯은 무효).
# 필드 순서/크기는 "인터페이스 API" 문서(Object(Array=30) 항목) 기준이며,
# New Player를 옆에 붙여서 실제로 받은 length/width/height가 RDB 실측치
# (4.394 / 1.808 / 1.352)와 일치하는 것으로 오프셋과 필드 순서를 검증했다.
OBJ_OFFSET = 24
OBJ_SLOT   = 36
OBJ_COUNT  = 30
OBJ_FIELDS = struct.Struct("<Iffffffff")   # id, x,y,z, heading, speed, length,width,height

# 패킷에는 종류를 알려주는 필드가 없다 (스펙에도 없고, 36B 가 위 9개로 꽉 찬다).
# 대신 치수로 가른다. 2026-09-02 실측값:
#     보행자                   0.55~0.60 x 0.63~0.70 x 1.63~1.80
#       종류·외형에 따라 다르다. 0.60/0.70/1.80 은 2026-09-02 실측,
#       0.550/0.630/1.625 는 female_adult/Hannah3 실측 (2026-09-08).
#     자전거                   1.90 x 0.65 x 1.10
#     차량                     4.39 x 1.81 x 1.35
#     라바콘(공사물)           0.30 x 0.30 x 0.32
# 폭 0.70 -> 1.81, 높이 0.32 -> 1.10 처럼 간격이 넓어서 단순 규칙으로 충분하다.
# 주의: 트럭/이륜차 등 실측 못 한 종류가 대회 맵에 있으면 다시 봐야 한다.
def kind(o):
    if o["width"]  >= 1.2:  return "차량"
    if o["height"] <  0.6:  return "장애물"
    if o["length"] <  1.2:  return "보행자"
    return "이륜"

def parse_objects(pkt):
    """id!=0 인 슬롯만 dict 리스트로 반환. 좌표는 Ego와 동일한 월드 좌표계.
    가까운 것부터 정렬돼 온다 (실측 확인)."""
    out = []
    for i in range(OBJ_COUNT):
        oid, x, y, z, heading, speed, length, width, height = OBJ_FIELDS.unpack_from(pkt, OBJ_OFFSET + i*OBJ_SLOT)
        if oid == 0:
            continue
        o = {"id": oid, "x": x, "y": y, "z": z, "heading": heading,
             "speed": speed, "length": length, "width": width, "height": height}
        o["kind"] = kind(o)
        out.append(o)
    return out
BRAKE_COMFORT = 1.8    # m/s^2, 신호 감속에 쓸 감속도
CREEP = 0.3            # m/s, 이 아래면 정지로 본다

# --- 보행자 대응 ---
# 자차 반폭 0.943 m (hl_vtd_config.json) + 여유. 통로 안에 들어오면 선다.
PED_KINDS    = ("보행자", "이륜")
PED_HALF_W   = 1.6     # m, 경로 중심에서 이 안쪽을 '내 통로' 로 본다
PED_HALF_L   = 0.275   # m, 보행자 반깊이 (RDB length 0.55)
PED_CLEAR    = 1.0     # m, 앞범퍼와 보행자 사이에 남길 거리. **여기가 여유다**
# gap 은 뒷축 기준이므로 앞범퍼까지 DIST_FRONT 를 먼저 빼야 한다.
# 예전 값 4.0 은 앞범퍼가 0.192 m, 보행자 반깊이를 빼면 -0.083 m 로 접촉이었다.
# 지금까지 안 걸린 것은 정지 언더슛 -0.32 가 우연히 여유를 만든 덕이고, 그건
# 신호 정지선의 분포지 보행자 제동(연속 sqrt 프로파일)의 분포가 아니다.
# 운에 기대지 않도록 여유를 상수로 꺼내 둔다. 항목 10·14 둘 다 중대 -6.
PED_STOP_GAP = DIST_FRONT + PED_HALF_L + PED_CLEAR    # 5.083 m
PED_LOOK     = 40.0    # m, 이보다 먼 보행자는 무시
PED_BRAKE    = 2.5     # m/s^2, 보행자 감속에 쓸 감속도 (신호보다 단호하게)

# --- 선행차 대응 ---
# 보행자와 달리 '서는' 게 아니라 '맞춰 가는' 것이다. 앞차가 달리면 그 속도로,
# 앞차가 서면 차간을 두고 선다.
# object 의 speed 는 스칼라 속력임을 실측 확인했다 (2026-09-02, 위치 미분과 대조).
# RDB 의 speed.x 가 X성분인 것과 달라서 그대로 써도 된다.
LEAD_HALF_W   = 1.8    # m, 이 안쪽이면 같은 차로로 본다 (옆/맞은편 차로는 걸러진다)
LEAD_LOOK     = 60.0   # m
LEAD_TIME_GAP = 1.6    # s, 유지할 차간 시간
LEAD_BRAKE    = 2.5    # m/s^2
# 정지 차간은 상수로 둘 수 없다. gap 은 **뒷축에서 앞차 뒷축까지** 라, 실제 범퍼
# 간격은 gap - DIST_FRONT - 앞차의 뒷오버행이다. 패킷은 length 만 주고 오버행은
# 안 준다. 실측 비율이 0.215/0.195 이므로 0.35 를 쓰면 안전측이다.
# 예전 상수 6.0 은 Brera(4.394) 상대 범퍼 1.33 m 였지만, 버스급(뒷오버행 3.0)이면
# -0.81 m 로 충돌이다. 대회 오브젝트 차종이 미확인이라 식으로 간다.
LEAD_REAR_FRAC  = 0.35   # 상대차 뒷오버행을 length 의 이 비율로 본다 (안전측)
LEAD_BUMPER_GAP = 1.0    # m, 정지 시 범퍼 사이에 남길 거리 (보행자 PED_CLEAR 와 같은 뜻)


def lead_min_gap(o):
    """앞차 o 에 대해 정지 시 유지할 뒷축간 거리."""
    return DIST_FRONT + LEAD_REAR_FRAC * o["length"] + LEAD_BUMPER_GAP


def bumper_gap(o, gap):
    """뒷축간 거리 gap 에서 추정한 실제 범퍼 사이 거리 (안전측: 뒷오버행 과대추정)."""
    return gap - DIST_FRONT - LEAD_REAR_FRAC * o["length"]


def _rect(cx, cy, psi, front, rear, half_w):
    c, sn = math.cos(psi), math.sin(psi)
    return [(cx + px*c - py*sn, cy + px*sn + py*c)
            for px, py in ((front, half_w), (front, -half_w),
                           (-rear, -half_w), (-rear, half_w))]


def _seg_d(p, a, b):
    dx, dy = b[0]-a[0], b[1]-a[1]
    l2 = dx*dx + dy*dy
    u = 0.0 if l2 == 0.0 else max(0.0, min(1.0, ((p[0]-a[0])*dx + (p[1]-a[1])*dy)/l2))
    return math.hypot(p[0]-(a[0]+u*dx), p[1]-(a[1]+u*dy))


def _inside(p, P):
    sgn = None
    for i in range(len(P)):
        a, b = P[i], P[(i+1) % len(P)]
        c = (b[0]-a[0])*(p[1]-a[1]) - (b[1]-a[1])*(p[0]-a[0])
        if sgn is None:
            sgn = c > 0
        elif (c > 0) != sgn:
            return False
    return True


def rect_clear(x, y, hh, o):
    """자차 사각형과 물체 사각형 사이 최소 이격 [m]. 겹치면 0.

    통로 판정(corridor)은 경로 기준 횡거리라 '실제로 몇 m 스쳤나' 를 못 준다.
    설계 여유가 SIDE_MARGIN 0.30 m 뿐이라 추종 오차가 그걸 먹을 수 있어서,
    기동 중 최소 이격을 직접 재 둔다. 물체 원점도 뒷축이므로 앞/뒤를 나눠 준다."""
    _ro = LEAD_REAR_FRAC * o["length"]
    A = _rect(x, y, hh, DIST_FRONT, DIST_REAR, EGO_HALF_W)
    B = _rect(o["x"], o["y"], o["heading"], o["length"] - _ro, _ro,
              max(0.1, o["width"] * 0.5))
    for p in A:
        if _inside(p, B):
            return 0.0
    for p in B:
        if _inside(p, A):
            return 0.0
    d = 1e9
    for P, Q in ((A, B), (B, A)):
        for p in P:
            for i in range(len(Q)):
                d = min(d, _seg_d(p, Q[i], Q[(i+1) % len(Q)]))
    return d


def creep_cap():
    """AVOID_A_LAT 을 넘지 않는 최대 크립 속도.

    저속 게인(OFF_SLOPE_SLOW, Ld=LD_FLOOR)이 만드는 선회반경에서 역산한다.
    steer = atan(2*WB*m/Ld), R = WB/tan(steer) -> v_max = sqrt(a_lat * R)."""
    st = math.atan(2.0*WHEELBASE*OFF_SLOPE_SLOW / LD_FLOOR)
    return math.sqrt(AVOID_A_LAT * WHEELBASE / math.tan(st))


def avoid_standoff(o, mag):
    """정지물 o 를 mag 만큼 비켜 가려면 그 앞 이만큼(뒷축간)에 서야 한다.

    램프 거리 + 추종 지연 + 내 앞 오버행 + 상대 뒷 오버행. 승용(4.394)에 mag 3.20
    이면 11.85 + 12.0 + 3.808 + 1.538 = 29.2 m 다.
    사각형 대 사각형 기하의 하한은 최대 조향에서 7.58 m 지만, 그건 최대 조향 S자를
    오차 없이 따라갈 때의 값이라 쓸 수 없다 - 실제로 지령하는 것은 램프다."""
    return (mag / OFF_SLOPE_SLOW + OFF_RAMP_LAG
            + DIST_FRONT + LEAD_REAR_FRAC * o["length"])


# 회피 상수들이 쓰는 대표값. 승용차(length 4.4) 기준이며, 발동 창 폭을 바꾸지
# 않으려고 예전 6.0 을 그대로 둔다. AVOID_DECIDE 의 뒷축/범퍼 문제는 별건이다
# (로그로 실제 범퍼 여유를 같이 찍어 실측으로 판단한다).
LEAD_GAP_NOM  = 6.0
# 앞차가 통로에서 빠졌을 때.
# 빠짐은 두 가지다 - 정말 비켜 준 것과, 가려지거나 컷오프 밖으로 나간 것.
# 지금까지는 둘을 구분하지 않아서, 빠진 다음 프레임에 accel +2.00 m/s^2 (ACC_MAX
# 포화) 가 나가고 3초면 5.79 m/s 다. 5.82 m 앞에 차가 그대로 서 있으면 그대로 받는다.
# (2026-09-10 계산: 현재 속도법을 복제해 확인)
#
# 구분은 시간이 아니라 'id 가 배열에 아직 있는가' 로 한다. 있으면 옆으로 비킨
# 것이므로 바로 뗀다. 통째로 사라졌을 때만 잠깐 더 보고, 그 뒤에도 천천히 뗀다.
#   근거: data/*.bin 과 survey/logs/0909/* 13개(56,373프레임, 20 Hz)에서 결번
#   구간 18개를 재보니 전부 79.6~80.0 m 의 컷오프 경계 왕복이었고(중앙값 39.3s,
#   최대 59.6s), 60 m 안쪽 결번은 0건, 단일 프레임 깜빡임도 0건이었다.
#   그 18건은 전부 80 m 밖이라 자차를 세우지 못하므로 아래 분기에 들어올 수 없다.
# LEAD_LOST_HOLD 는 그래서 분포에서 나온 값이 아니다. 이 패치에서 유일하게 측정
# 근거가 없는 상수이고, 비용으로 정했다 - 막힘 1회당 0.5초(900초 예산의 0.06%).
LEAD_LOST_HOLD = 0.5   # s, 배열에서 통째로 사라진 앞차를 이만큼 더 기다린다
LEAD_GO_RAMP   = 1.5   # m/s^2, 재출발할 때 목표속도를 올리는 기울기
LEAD_GO_FLOOR  = 0.6   # m/s, 램프 시작값
                       #      CREEP(0.3) 이하로 시작하면 v_t <= CREEP 규칙이
                       #      accel 을 DEC_MAX 로 덮어써서 영원히 못 뗀다
# 앞차를 '영구히 안 비킬 것' 으로 확정하는 시간. 신호 대기와 구분해야 하므로
# 교착 판정에서 sig_holds 를 같이 본다.
LEAD_STATIC_HOLD = 8.0  # s

# --- 단계 A: 회피 예비 판정 (관측 전용) ---
# "지금이라면 회피를 시작했을 것" 을 판정해 로그로만 남긴다. 제어에 안 쓴다.
# 실제 횡오프셋을 넣을지는 이 로그를 보고 정한다.
#
# 왜 '정지 전' 인가. 정지에서 출발하면 차로 하나 옮기는 데 6.30초가 걸리고(순항 7.9,
# 재출발 램프 포함) 접근속도 13.74 m/s 인 뒤차 기준 필요 여유가 83~98 m 다. 볼 수 있는
# 거리(약 80 m)를 넘어 확인 자체가 불가능하다. 달리면서 시작하면 3.00초 / 38 m 라
# 여유가 2배다. 그래서 판정은 정지하기 전에 서야 한다. (2026-09-10 계산)
AVOID_WATCH    = 75.0   # m, 관측 상한. 컷오프 경계에서 객체가 깜빡이므로 그 밴드 밖에 둔다
                        #    (data/*.bin 13개의 결번 18건이 전부 79.6~80.0 m 였다)
AVOID_LANE_LON = 23.7   # m, 차로 하나 옮기는 데 드는 종방향 거리
AVOID_DECIDE   = AVOID_LANE_LON + LEAD_GAP_NOM   # m, 이보다 가까워지면 이미 늦다
AVOID_OBS      = 1.0    # s, 조건이 이만큼 연속 유지돼야 판정한다.
                        #    is_static() 은 이걸 대신하지 못한다 - 처음 본 순간
                        #    max_speed=0 이라 바로 True 를 돌려주므로, 방금 배열에
                        #    나타난 물체를 거르는 것은 이 조건뿐이다. 20 Hz 에서
                        #    20프레임이면 움직임 판별에 충분해 2.0 -> 1.0 으로 줄였다.
                        #    2.0 이면 발동 창이 좁아 재현성이 없었다 (실측: 같은 배치의
                        #    AvA1 을 한 주행에서는 잡고 다음 주행에서는 놓쳤다)
AVOID_CHAIN    = 12.0   # m, 정지 차량을 한 줄로 묶는 간격 (LEAD_GAP_NOM 의 2배).
                        #    뒷축간 거리라 실제 범퍼 간격은 이보다 4.848 m 짧다 -
                        #    12 m 로 8 m 대기열이 이어진 실측이 이걸로 설명된다
AVOID_STOPLINE = 20.0   # m, 줄 맨 앞 차 앞 이 안에 신호 정지선이 있으면 금지. 50 -> 20 (2026-09-12):
                        #    50 이면 정지선 24~47 m 앞의 고장차를 전부 '신호 대기 줄' 로 보고 관통했다
                        #    (mixed 실측: 택시·주차차 2대). 움직이는 차는 애초에 후보가 아니고(is_static),
                        #    녹색 1 s 면제도 있으므로 줄로 오판할 위험은 적색에 처음 본 차뿐이다.
                        #    15 m 였는데 실측에서 정지선 22.1 m 앞 차가 빠져나갔다.
                        #    면제 둘(회전 차로·녹색 전이)이 생겨 넓혀도 대가가 작다.
                        #    조립값이다 - STOP_BEFORE 3.0 + 차 반길이 2.2 + 정지 오버슛 1.0
                        #    의 2배. 우리 자료에 '신호에 걸려 선 차량' 표본이 0건이라
                        #    (통로 안 정지차 1,453표본이 전부 시험용 A1 한 대) 실측을 못 했다.
AVOID_REAR_HEAD = 1.5   # s, 뒤차에 남겨야 할 차간 시간
AVOID_REAR_V   = 13.74  # m/s, 뒤차 속도를 못 봤을 때 가정할 값 (run_0907_0439 실측)
AVOID_SAME_DIR = 0.5236 # rad(30도), 이 안이면 같은 방향으로 본다
OBJ_RING_SEC   = 3.0    # s, id별로 들고 있을 이력 길이

# --- 단계 B: 횡오프셋 회피 (제어에 연결된다) ---
# 경로를 바꾸지 않고 목표점만 법선으로 민다. off_cmd 는 '의도한 횡변위' 이므로 추종
# 판정에서 빼야 한다 - 안 빼면 LAT_WARN(0.6)에 걸려 Ld 0.40배, 속도 0.35배가 된다.
OFF_MAX   = 3.5    # m, 지령 가능한 최대 횡오프셋 (차로 하나)
# avoid.csv 의 return_by_station 이 end_station - 23.7 로 잡혀 있다. 차로변경 1회를
# 23.7 m 로 본 값이라 램프도 같은 전제로 맞춘다. 안 맞추면 구간 끝에서 복귀가 안 끝난다.
OFF_SLOPE = 0.135  # m/m, 3.2 m 를 23.7 m 에 옮긴다 (진입각 7.7도). 시간이 아니라 거리
                   #      기준이라 저속에서 진입각이 커지지 않는다
OFF_RET_MARGIN = 5.0   # m, 복귀 마감 앞에 두는 여유
OFF_BACK_LOOK = 40.0   # m, 복귀 전에 원래 차로 앞을 이만큼 본다. LEAD_LOOK(60)보다 짧고
                       #    복귀 램프(21~24 m)보다 길게 잡았다. 실측 근거는 없다
OFF_LOCK = 30.0        # m, 복귀 뒤 이만큼은 재발동을 막는다. 램프 길이(21~24 m)보다
                       #    길어야 복귀가 끝나기 전에 다시 나가지 않는다
OFF_SETTLED = 0.1      # m, off_cmd 가 목표에 이만큼 이내로 붙으면 '자리 잡았다' 로 본다
OFF_STAY_AHEAD = 50.0  # m, 실선 경계에서 '머물러도 되는가' 를 볼 때 앞으로 훑는 거리.
                       #    복귀에 실물 실측 36 m 가 들고 스캔 간격이 5 m 라 최대 5 m
                       #    늦게 발견한다. 36 + 5 + 여유 = 50.
OFF_STAY_SCAN = 5.0    # m, 그 스캔 간격
OFF_STAY_JUNC = 50.0   # m, 교차로까지 이만큼은 남아야 머문다. junc_ahead 는 행에서
                       #    직접 읽어 스캔 오차가 없으므로 45 면 충분하지만, 교차로에
                       #    오프셋을 든 채 들어가면 되돌릴 방법이 없다(안에서는 차로
                       #    번호가 의미를 잃는다). 차로 소멸은 복귀로 회복되지만
                       #    이건 아니라서 더 보수적으로 잡는다.
GREEN_WAIT = 1.0       # s, 녹색이 된 뒤 이만큼 지나도 줄 머리가 안 움직이면 신호
                       #    대기가 아니라 장애물이다. 안내문 항목 8 이 '정지선 30 m
                       #    이내 이유 없는 정차 5초 이상' 이라 판정+기동이 5초 안에
                       #    시작돼야 한다. 3.0 이었는데 기다리는 동안 감속해 들어가
                       #    발동 창을 먹었다 (실측: 녹색 1.1 s 만에 결정 시점 30 m 를
                       #    지남). 20 Hz 에서 20프레임이면 '안 움직인다' 판정에 충분하다.
                       #    [미확인] VTD 교통 차량이 녹색 후 1 s 안에 출발하는지 - 더
                       #    늦으면 진짜 신호 대기 줄을 장애물로 오판한다.
OFF_RAMP_REAL = 36.0   # m, 오프셋 기동이 실제로 끝나는 거리 (실물 실측: v=3.0 에서
                       #    35 m, v=5.0 에서 36 m)
# --- 정지 상태에서 옆으로 빠지기 (standoff 회피) ---
# 순항 중 기동과 다른 모드다. 앞이 확정 정지물이면 lead_min_gap 이 아니라 훨씬 뒤에
# 서서, 옆으로 나갈 거리를 **서기 전에** 만들어 둔다. 지금까지는 6.35 m 뒤에 섰고
# 실제 범퍼 여유가 1.68 m 라, 횡변위 2.15 m 에 필요한 전진 4~8 m 를 낼 방법이
# 물리적으로 없었다 (상수를 풀어도, 기어가도, Ld 를 줄여도 안 된다).
OFF_SLOPE_SLOW = 0.27  # m/m, 정지에서 나갈 때의 램프. Ld=LD_FLOOR(4.0) 에서
                       #      steer = atan(2*WB*m/Ld) = 0.379 rad = 한계의 69% 다.
                       #      0.40 이면 97% 라 곡선이나 추종 오차가 겹치면 포화한다.
OFF_RAMP_LAG   = 12.0  # m, 지령 램프가 끝난 뒤 차가 실제로 도착할 때까지의 추가 거리.
                       #    실측 두 점(v=3.0 지령23.7/도착35, v=5.0 지령23.7/도착36)의
                       #    추가 거리가 11.3 / 12.3 으로 거의 같다. 배수(1.5배)로 읽을
                       #    수도 있지만 두 점 다 m=0.135 라 다른 m 으로 외삽할 근거가
                       #    없다. 지연은 조향·요각 시간상수에서 나오지 램프 기울기에서
                       #    나오지 않으므로(1차 지연이면 추가 거리는 m 에 로그로만
                       #    의존한다) 가법이 맞다. 틀렸을 때 대가도 비대칭이다 -
                       #    배수가 틀리면 접촉, 가법이 틀리면 6 m 더 뒤에 선다.
                       #    [미확인] m=0.27 실주행으로 확정할 것: 도착 17.8 이면 배수,
                       #    23.9 면 가법.
STANDOFF_CREEP = 3.0   # m/s, standoff 에서 옆으로 빠지는 동안 낼 속도. 램프가 거리
                       #      기준이라 v=0 이면 오프셋이 영영 안 자란다. 실측 지연을
                       #      잰 조건(v=3.0~5.0)과 맞춘다. 아래 상한에도 걸린다.
# 회피 기동에서 허용할 횡가속. A_LAT_MAX(2.5)를 전역으로 올리면 build_speed_profile
# 이 곡선 순항 속도를 전부 다시 계산해 교차로 회전부가 검증 안 된 값으로 바뀐다.
# 그래서 회피 전용으로 따로 둔다. 값은 같은 2.5 인데, 지금은 걸리지 않는다 -
# OFF_SLOPE_SLOW 0.27 + Ld 4.0 이면 R=7.41 m 이므로 크립 3.0 에서 횡가속이
# 1.22 m/s^2 (0.12 g) 다. 상한이 하는 일은 크립을 올릴 때 자동으로 막는 것이다:
# 허용 최대 크립 = sqrt(AVOID_A_LAT * R) = 4.30 m/s.
# 타이어 한계(마른 노면 0.8~0.9 g)와는 무관하고, 평가 15개 항목에 횡가속 기준은
# 없다. 승차감·회복 여지를 위한 값이다.
AVOID_A_LAT = 2.5      # m/s^2
OFF_STOPLINE_MARGIN = 5.0   # m, 정지선 앞에 남길 여유
TURN_LOOK = 75.0       # m, 이 안에 회전이 있으면 회전 차로를 따진다
OFF_ARRIVE = 0.5       # m, 차가 지령에서 이만큼 이내로 따라와야 '도착' 으로 본다.
                       #    실물 램프 지연이 6~9 m 구간에서 최대 1.3 m 였다 - 그 아래로
                       #    떨어진 뒤에야 폭 추종을 켠다
OFF_PASS  = 12.0   # m, 막은 물체를 이만큼 지나야 복귀를 시작한다
# 자기 차로가 이보다 좁으면 복귀하지 않는다. road 418 의 lane -4 는 station 1092~1111
# 에서 3.00 -> 0.00 m 로 테이퍼되어 소멸하고(1100 에서 1.64 m 로 차폭 1.886 보다 좁다),
# 경로의 my_t 도 -11.70 -> -8.55 로 이미 왼쪽으로 합류한다. 돌아갈 차로가 없는데
# 복귀를 지시하면 정반대로 몬다. [확인됨](세션 B, xodr 원본)
OFF_KEEP_W = 2.19  # m, 차폭 1.886 + 여유 0.30
# 위 값들은 v >= 6.0 m/s 를 요구한다. 13.74*(23.7/v + 1.5) <= 75 를 풀면 v >= 5.99 다.
# 즉 느리게 굴러가는 상태에서는 관측 범위가 필요 범위를 못 덮어 판정이 안 선다.


def ego_frame(o, x, y, h):
    """물체를 자차 좌표계로. (앞 +, 좌 +). 경로가 아니라 자차 기준이라 뒤도 잡힌다.

    project_on_path 는 현재 인덱스 앞쪽 70점만 봐서 뒤 물체를 구조적으로 못 잡는다.
    이 식은 run_0907_0439 의 추월 사례로 검증했다 (횡 여유 1.18 m - 세션 B 관측과 일치)."""
    dx, dy = o["x"] - x, o["y"] - y
    return (dx*math.cos(h) + dy*math.sin(h), -dx*math.sin(h) + dy*math.cos(h))

# --- 통로 폭 ---
# 고정 폭만 쓰면 넓은 물체를 놓친다. 예를 들어 LEAD_HALF_W=1.8 은 승용차(폭 1.8) 가
# 횡 1.9 m 에 있을 때 무시하는데, 자차 반폭 0.943 + 상대 반폭 0.9 = 1.84 라 실제로는 스친다.
# 그래서 '자차 반폭 + 상대 반폭 + 여유' 와 기존 상수 중 큰 쪽을 쓴다.
# (기존 상수를 하한으로 두어 검증된 동작이 좁아지지 않게 한다)
EGO_HALF_W  = 0.943    # m, hl_vtd_config.json 의 distLeftM/distRightM
SIDE_MARGIN = 0.30     # m

def corridor(o, floor):
    return max(floor, EGO_HALF_W + o["width"] * 0.5 + SIDE_MARGIN)

# --- 교착 ---
STUCK_WARN = 10.0      # s, 이만큼 막혀 있으면 경고를 찍기 시작한다

# --- 탈출 사다리 ---
# 1단계 정상 정지 -> 2단계 순항 회피 -> 3단계 정지 탈출 -> 4단계 관통.
# 목표가 '완주 최우선, 감점 감수' 로 바뀌었다 (2026-09-11). 완주 212 s 에 제한 900 s 라
# 여유가 688 s 다.
# 4단계 근거: VTD 는 자차와 정지 차량 사이에 충돌 물리가 없다. 실측(Ram.xml, AvA4)에서
# 1 m/s 와 4 m/s 모두 차체가 완전히 겹친 채 관통했다 - 자차 v 는 명령값 그대로,
# 경로 횡거리 변화 0.03 m 이하, 헤딩 변화 0.007 rad 이하, 상대 변위 0.000 m,
# [RESPAWN] 0건. 채점이 이 겹침을 충돌로 세는지는 [미확인] 이고 -6 을 감수한다.
#
# 타이머는 **신호가 잡고 있지 않은 시간만** 센다. 적색에 줄 선 차를 관통하면 곧바로
# 적색 정지선에 서야 해서 감점만 먹고 얻는 게 없다. 이 맵 주기(녹 15/황 3/적 18 s)에서
# T2 25 s 를 채우려면 녹색 1.5번이라 벽시계로 최악 약 60 s. 진짜 신호 대기 줄이면
# 첫 녹색 안에 움직여 is_static 이 풀린다. 막힘 3회여도 180 s < 688 s.
LADDER_T1 = 10.0       # s, 3단계. standoff 게이트가 static_held >= 8 s 를 요구하므로 그보다 길게.
                       #    lead_min_gap 에 섰으면 범퍼 여유 1.68 m 라 3단계는 기하학적으로
                       #    불가능하다 - standoff 에 섰을 때만 이 동안 저절로 발동한다.
LADDER_T2 = 25.0       # s, 4단계 관통
RAM_V = 4.0            # m/s, 관통 속도. 실측에서 겹침 시간이 가장 짧았다 (2.24 s, 1 m/s 는 9.2 s)
RAM_KINDS = ("차량", "장애물")      # 보행자·이륜은 절대 관통하지 않는다
RAM_CLEAR = 0.5        # m, 뒷범퍼가 상대 앞범퍼를 이만큼 지나면 통과로 본다
RAM_LAT_JUMP = 1.5     # m, 관통 중 경로 횡거리가 시작 대비 이만큼 변하면 중단.
                       #    0.5 였는데 곡선(R 27~35) 단일 차로에서 추종 오차 흔들림(+0.19 -> -0.31)에
                       #    걸려 이미 지난 차 앞에서 영원히 섰다 (mixed 실측 2026-09-12). 순간 이동만 잡는다.
RAM_RETRY_WAIT = 5.0   # s, 관통이 중단된 뒤 이만큼 서 있다가 사다리를 다시 돌린다
RAM_RETRY_MAX = 3      # 회, 같은 대상에 관통을 다시 시도하는 상한. 넘으면 그 자리에 선다
RAM_STALL = 10.0       # s, 관통 중 이만큼 진전(0.5 m)이 없으면 중단
RESPAWN_JUMP = 5.0     # m, 한 프레임에 이보다 멀리 옮겨지면 리스폰으로 본다
RESPAWN_LOG = "/tmp/taskRec_ModuleManager.txt"   # 플러그인 [RESPAWN] 로그 (있을 때만 본다)

def load_path(p):
    pts = []
    with open(p) as f:
        for row in csv.DictReader(f):
            pts.append((float(row["x"]), float(row["y"]), float(row["traveled"])))
    if not pts:
        sys.exit("경로 파일에 점이 없습니다: %s" % p)
    out = [pts[0]]
    for q in pts[1:]:
        if math.hypot(q[0]-out[-1][0], q[1]-out[-1][1]) > 0.5:
            out.append(q)
    return out

def norm(a):
    while a >  math.pi: a -= 2*math.pi
    while a < -math.pi: a += 2*math.pi
    return a

def curvature3(path, i, j, k):
    """세 점의 외접원 곡률 [1/m].  R = abc/(4K), K = area2/2  ->  k = 2*area2/(abc)"""
    (x1,y1),(x2,y2),(x3,y3) = path[i][:2], path[j][:2], path[k][:2]
    a = math.hypot(x2-x1, y2-y1); b = math.hypot(x3-x2, y3-y2); c = math.hypot(x3-x1, y3-y1)
    if a*b*c < 1e-9:
        return 0.0
    area2 = abs((x2-x1)*(y3-y1) - (y2-y1)*(x3-x1))
    return 2.0 * area2 / (a*b*c)


def curvature_multiscale(path, i, bases=(2.0, 4.0, 8.0)):
    """
    여러 기선으로 재서 가장 큰 곡률을 쓴다.
    짧은 기선은 급커브를, 긴 기선은 완만한 곡선을 잘 잡는다. 고정 기선은 한쪽을 놓친다.
    """
    st = path[i][2]
    best = 0.0
    for b in bases:
        j = _idx_near(path, st - b)
        k = _idx_near(path, st + b)
        if j == i or k == i:
            continue
        best = max(best, curvature3(path, j, i, k))
    return best


def _idx_near(path, station):
    lo, hi = 0, len(path) - 1
    while lo < hi:
        mid = (lo + hi) // 2
        if path[mid][2] < station:
            lo = mid + 1
        else:
            hi = mid
    return lo

def load_curv(p):
    """(station, radius) 목록. 기준선에서 3m 넘게 떨어진 매칭은 신뢰하지 않고 버린다."""
    try:
        rows = list(csv.DictReader(open(p)))
    except OSError:
        print("경고: %s 없음 -> 경로 폴리라인 곡률로 대체" % p)
        return []
    out = []
    for r in rows:
        if not r["radius"]:
            continue
        # lat 은 도로 기준선에서 경로까지의 거리다. laneOffset 이 큰 도로(road 429)는
        # 정상 주행차로 한복판이 12 m 를 넘는다. route_curvature.py 의 MAXD 와 같은
        # 값이어야 하고, 그보다 작으면 생성기가 살려 낸 행을 여기서 다시 버린다.
        # (2026-09-10 실측: 재생성된 course.route.curv.csv 에서 |lat|>12.0 인 행이
        #  133개, 전부 station 0~150 구간이다. 12.0 이면 그 133행이 그대로 버려진다.)
        if r["lat"] and abs(float(r["lat"])) > 20.0:
            continue
        out.append((float(r["station"]), float(r["radius"])))
    out.sort()
    # 중앙값 필터 (±3점) - 튀는 매칭 제거
    sm = []
    for i in range(len(out)):
        w = sorted(x[1] for x in out[max(0, i-3):i+4])
        sm.append((out[i][0], w[len(w)//2]))
    return sm


def load_stops(p):
    """신호가 딸린 정지선만 쓴다.

    make_route_stops 는 신호 없는 정지선까지 함께 적는다(2.8km 코스에서 27곳 중 14곳).
    그걸 그대로 읽으면 ahead[0] 이 엉뚱한 정지선을 가리켜, 관계없는 교차로의 적색에
    수백 m 앞에서 서거나 반대로 진짜 신호 정지선이 가려진다.
    signalized 컬럼이 없는 옛 파일은 예전처럼 전부 쓴다."""
    try:
        rows = list(csv.DictReader(open(p)))
    except OSError:
        print("경고: %s 없음 -> 신호 처리 비활성" % p)
        return []
    out = sorted(float(r["station"]) for r in rows if r.get("signalized", "1") == "1")
    if len(out) != len(rows):
        print("정지선 %d곳 중 신호 없는 %d곳 제외" % (len(rows), len(rows) - len(out)))
    return out


path = load_path(CSV_PATH)
# 종료 지점은 연장 **전** 경로의 마지막 점이다. 판정은 이 점과 마지막 구간 방향으로 한다.
GOAL = path[-1]
GOAL_H = math.atan2(path[-1][1] - path[-2][1], path[-1][0] - path[-2][0])
# 경로를 종점 너머로 직선 연장한다. 연장이 없으면 끝에서 추종점이 종점 자신이라
# dist 가 0 으로 가며 조향이 한계까지 흔들리고, 지나면 추종점이 **뒤로** 간다 -
# 종점을 GOAL_PAST 만큼 지나갈 수가 없다. 마지막 구간 방향이 곧 그 자리의 도로
# 방향이고, 연장 구간에서 곡률은 0, 차로·정지선·곡률 표는 범위 밖이라 영향이 없다.
_n_real = len(path)
for _k in range(1, int(GOAL_EXT) + 1):
    path.append((GOAL[0] + _k*math.cos(GOAL_H), GOAL[1] + _k*math.sin(GOAL_H),
                 GOAL[2] + _k))
if IGNORE_TL:
    stops = []
elif STOPS_CSV is None:
    _missing(["!! stops 표 없음 - 적색 정지 비활성 (항목 7 위험)",
              "!!   %s 가 없다. 다른 경로의 표는 쓰지 않는다."
              % _os.path.basename(_base + ".stops.csv")],
             "./bin/vtd make_route_stops %s %s" % (CSV_PATH, _base + ".stops.csv"))
    stops = []
else:
    stops = load_stops(STOPS_CSV)
if NO_CURV:
    curv = []
elif CURV_CSV is None:
    _missing(["!! curv 표 없음 - 도로 곡률 없이 폴리라인만 사용",
              "!!   %s 가 없다. 다른 경로의 표는 쓰지 않는다."
              % _os.path.basename(_base + ".curv.csv")],
             "./bin/vtd route_curvature %s %s" % (CSV_PATH, _base + ".curv.csv"))
    curv = []
else:
    curv = load_curv(CURV_CSV)


def load_turns(p):
    """방향지시등 구간. (점등station, 소등station, 신호값) 목록."""
    try:
        rows = list(csv.DictReader(open(p)))
    except OSError:
        print("경고: %s 없음 -> 방향지시등 항상 소등" % _os.path.basename(p))
        print("      만들려면: ./bin/vtd route_turns %s %s"
              % (_os.path.basename(CSV_PATH), _os.path.basename(p)))
        return []
    return [(float(r["on_station"]), float(r["off_station"]), int(r["signal"]))
            for r in rows]

turns = load_turns(TURN_CSV)

# 차로 구성표. 정지선·곡률과 달리 **대체하지 않는다** - 이 표는 '옆 차로로 나가도
# 되는가' 를 정하므로, 다른 경로의 표로 대체하면 중앙선을 넘거나 보도로 나가는
# 판단을 하게 된다. 없으면 회피를 끄는 것이 맞다.
LANES_CSV = _base + ".lanes.csv"


def load_lanes(p):
    try:
        rows = list(csv.DictReader(open(p)))
    except OSError:
        print("경고: %s 없음 -> 횡오프셋 회피 비활성 (만들려면: ./bin/vtd route_lanes %s)"
              % (_os.path.basename(p), _os.path.basename(CSV_PATH)))
        return []

    def num(v):
        try:
            return float(v)
        except (TypeError, ValueError):
            return None

    def nums(v):
        try:
            return [float(z) for z in v.split(";")] if v else []
        except (AttributeError, ValueError):
            return []
    out = [{"station": float(r["station"]),
            "junction": r.get("junction", "") == "1",
            "n_lanes": num(r.get("n_lanes")), "my_lane": num(r.get("my_lane")),
            "lane_w": num(r.get("lane_w")),
            "junc_ahead": num(r.get("junc_ahead")),
            "left_t": num(r.get("left_t")), "right_t": num(r.get("right_t")),
            "left_dt": num(r.get("left_dt")), "left_mark": r.get("left_mark", ""),
            "right_dt": num(r.get("right_dt")), "right_mark": r.get("right_mark", ""),
            # 다차로 계획용 (route_lanes 2026-09-12). 옛 표에는 없다 -> 빈 목록 / None
            "cs": nums(r.get("lane_cs")), "ws": nums(r.get("lane_ws")),
            "bm": (r.get("lane_bm") or "").split(";") if r.get("lane_bm") else [],
            "drv": ((num(r.get("drv_r")), num(r.get("drv_l")))
                    if num(r.get("drv_r")) is not None and num(r.get("drv_l")) is not None
                    else None)}
           for r in rows]
    out.sort(key=lambda z: z["station"])
    print("차로 표 %d점 로드 (횡오프셋 회피 사용 가능)" % len(out))
    return out


lanes = load_lanes(LANES_CSV)
# 다차로 계획 모드. 아래 '다차로 계획' 블록 참조. 표에 lane_cs 가 없으면(옛 표) 옛 동작이다.
MULTI = (not ("--avoid-classic" in sys.argv)) and any(r["cs"] for r in lanes)
if lanes:
    print("회피 모드: %s" % ("다차로 계획 (최대 %d차로, 양쪽, 중앙선·보도 밖 금지)" % 2 if MULTI
                          else ("옛 방식 (--avoid-classic)" if "--avoid-classic" in sys.argv
                                else "!! 옛 방식 - 차로표에 lane_cs 없음 (run_course.sh 로 표를 다시 만들 것)")))

# '나갔다 돌아올 수 있는 구간' 표 (route_avoid). 없으면 회피를 끈다 - 구간표 없이
# 나가면 교차로 앞에서 못 돌아오고 갇힌다.
AVOID_CSV = _base + ".avoid.csv"


def load_avoid(p):
    try:
        rows = list(csv.DictReader(open(p)))
    except OSError:
        print("경고: %s 없음 -> 횡오프셋 회피 비활성 (만들려면: ./bin/vtd route_avoid %s)"
              % (_os.path.basename(p), _os.path.basename(CSV_PATH)))
        return []
    out = []
    for r in rows:
        rb = r.get("return_by_station", "")
        out.append({"side": +1 if r["side"] == "left" else -1,
                    "start": float(r["start_station"]), "end": float(r["end_station"]),
                    "return_by": float(rb) if rb else None,
                    "off_min": float(r["off_min"]), "off_max": float(r["off_max"]),
                    "note": r.get("note", "")})
    print("회피 구간표 %d개 로드" % len(out))
    return out


avoid_secs = load_avoid(AVOID_CSV)


def sec_needs_return(sec):
    """구간 end 다음이 교차로면 복귀해야 한다.

    avoid.csv 의 return_by 는 end - 23.7 을 기계적으로 붙인 값이라, 구간이 끊긴 이유가
    교차로인지 경계가 solid 로 바뀐 것인지 구분이 없다. 차로가 그대로 이어지는데(①:
    end 이후에도 n=3, lane_w 3.20) 돌아오면 오히려 solid 를 넘게 된다. 그래서 여기서
    직접 본다. [확인됨](2026-09-11, lanes.csv end+1 m)"""
    if sec["return_by"] is None:
        return False
    row = lane_at(sec["end"] + 1.0)
    return bool(row and row["junction"])


def lane_span_ok(row, signed, sign):
    """오프셋 위치가 목표 차로 안인가. (판정, 하한, 상한). 자료가 없으면 (None,None,None).

    left_dt - left_t 가 옆 차로 반폭이다 (실측 확인: 1.60/1.60, 1.65/1.65, st985 에서 1.38).
    그래서 목표 차로는 경로 기준 [경계, 2*중심 - 경계] 구간이고, 자차 반폭만큼 좁혀 본다."""
    if row is None:
        return None, None, None
    dt = row["left_dt"] if sign > 0 else row["right_dt"]
    bt = row["left_t"] if sign > 0 else row["right_t"]
    if dt is None or bt is None:
        return None, None, None
    inner, outer = bt + EGO_HALF_W, 2.0*dt - bt - EGO_HALF_W
    if outer < inner:
        return None, None, None
    return (inner <= abs(signed) <= outer), inner, outer


def turn_lane_needed(station):
    """앞 TURN_LOOK 안의 회전이 지금과 다른 차로를 요구하는가. (요구?, 설명).

    [추정] 이다. route_turns 는 회전 방향만 주고 '그 회전에 몇 번 차로가 필요한가'는
    어느 표에도 없다. 우회전이면 맨 우측(my_lane==1), 좌회전이면 맨 좌측
    (my_lane==n_lanes) 이 필요하다고 본다. 전용 회전 차로가 따로 있으면 틀린다.
    틀렸을 때 대가는 불필요한 차로 변경(-3)이고, 안 하면 회전 차로에 못 들어가
    미완주다."""
    row = lane_at(station)
    if row is None or not row["my_lane"] or not row["n_lanes"]:
        return False, ""
    for on_s, off_s, sg in turns:
        if not (0.0 <= on_s - station <= TURN_LOOK):
            continue
        want = 1 if sg == 2 else row["n_lanes"]
        if row["my_lane"] != want:
            return True, "%s회전(%.0f m 앞) 차로 %d 필요, 지금 %d [추정]" % (
                "우" if sg == 2 else "좌", on_s - station, want, int(row["my_lane"]))
    return False, ""


def stay_ok(row, station, signed_now, sign):
    """실선 경계 바깥(옆 차로)에 그대로 머물러도 되는가.

    (a) 지금 그 차로 안에 제대로 있고  (b) 앞에 교차로가 없고  (c) 그 차로가 계속된다.
    셋 다여야 머문다. 하나라도 아니면 실선을 넘어서라도 복귀하는 편이 낫다."""
    inside, _lo, _hi = lane_span_ok(row, signed_now, sign)
    if inside is not True:
        return False
    ja = row["junc_ahead"]
    if ja is None or ja < OFF_STAY_JUNC:
        return False
    st_ = station
    while st_ <= station + OFF_STAY_AHEAD:
        r2 = lane_at(st_)
        if r2 is None or r2["junction"]:
            return False
        dt2 = r2["left_dt"] if sign > 0 else r2["right_dt"]
        if dt2 is None or abs(dt2) < 0.5:
            return False               # 그 차로가 없어진다
        st_ += OFF_STAY_SCAN
    return True


def path_lane_ok(row, idx, station, objs, sign, signed_now=0.0):
    """원래 차로로 돌아가도 되는가. (가능?, 안 되는 사유, 막은 물체).

    막은 물체는 (앞 거리 m, 종류) 또는 None. 마감 복귀 가지가 이 숫자를 로그에 쓴다 -
    사유 문자열을 되파싱하지 않으려고 따로 돌려준다. gap > 0 만 세므로 **바로 옆**
    (gap <= 0)에 나란히 있는 차는 여기 안 잡힌다 - 그건 OFF_PASS 가 맡는 몫이다.

    [알려진 한계, 대회 전에는 안 고친다] 실측으로 발동했다 (2026-09-11 AvoidA 1회차):
    AvA3 옆을 지나다 뒷축이 AvA3 뒷축을 1.3 m 지나는 순간 gap 이 음수가 되어 이
    검사에서 빠졌고, _in is False(허용 폭 0.42 m 초과)로 복귀가 시작됐다. 그때 AvA3
    앞범퍼는 우리 뒷축보다 1.6 m 앞이었다 - **나란히 있는 채로 돌아가기 시작했다.**
    최소 이격 1.172 m 로 버틴 것은 복귀 램프(20.7 m)가 느렸기 때문이다. 고치려면
    상대 앞범퍼까지 보도록 이 함수의 구조를 바꿔야 한다.

    범위를 벗어났다는 것은 '표와 실제가 어긋났다' 는 뜻이지 '원래 차로가 안전하다' 는
    뜻이 아니다. 검증할 수 있는 셋만 보고, 하나라도 못 넘으면 옮기지 않는다."""
    if row is None:
        return False, "차로 표 없음", None
    if row["junction"]:
        return False, "교차로", None
    if row["lane_w"] is not None and row["lane_w"] < OFF_KEEP_W:
        return False, "원래 차로 폭 %.2f m" % row["lane_w"], None
    # 경계는 '막는 조건' 이 아니라 '비용' 이다. 이미 넘어와 있는 상태에서 돌아가는 것은
    # 새로 실선을 넘는 것과 다른 질문이다. broken 이면 비용이 없고, solid 면 '머무는
    # 것' 이 검증될 때만 머문다. 검증이 안 되면 실선을 넘어서라도 돌아온다 -
    # 교차로에 오프셋을 든 채 들어가거나 차로가 없어진 자리에 서는 것이 더 나쁘다.
    if side_ok(row, sign) is None:
        if not stay_ok(row, station, signed_now, sign):
            return True, "", None    # 실선을 넘어 복귀 (호출부가 로그로 밝힌다)
        return False, "머물러도 된다 (경계 %s, 교차로까지 %s m)" % (
            (row["left_mark"] if sign > 0 else row["right_mark"]) or "없음",
            ("%.0f" % row["junc_ahead"]) if row["junc_ahead"] is not None else "?"), None
    for o in objs:
        if o["kind"] == "장애물":
            continue
        s_o, d_o = project_on_path(o["x"], o["y"], idx)
        if s_o is None or abs(d_o) > corridor(o, LEAD_HALF_W):
            continue
        gap = s_o - station
        if 0.0 < gap < OFF_BACK_LOOK:
            return False, "원래 차로 %.0fm 앞에 %s" % (gap, o["kind"]), (gap, o["kind"])
    return True, "", None


def avoid_sec(st):
    for s_ in avoid_secs:
        if s_["start"] <= st <= s_["end"]:
            return s_
    return None


def lane_at(st):
    if not lanes:
        return None
    lo, hi = 0, len(lanes) - 1
    while lo < hi:
        mid = (lo + hi) // 2
        if lanes[mid]["station"] < st:
            lo = mid + 1
        else:
            hi = mid
    return lanes[lo]


def side_ok(row, which):
    """그쪽으로 나가도 되는가. 되면 옆 차로 중심까지의 횡거리, 아니면 None.

    broken 경계만 허용한다. 중앙선 판정은 색이 아니라 my_lane == n_lanes 로 한다 -
    이 맵은 차도 바깥 가장자리도 solid/yellow 라 색으로는 못 가른다
    (route_lanes.py:78-82). 넘으면 역주행이다."""
    dt = row["left_dt"] if which > 0 else row["right_dt"]
    mark = (row["left_mark"] if which > 0 else row["right_mark"]) or ""
    if dt is None or abs(dt) < 0.5:
        return None
    if "broken" not in mark or "solid" in mark:
        return None
    if which > 0 and row["my_lane"] and row["n_lanes"] and row["my_lane"] >= row["n_lanes"]:
        return None
    return abs(dt)


def avoid_offset(st, slope=OFF_SLOPE):
    """(구간, 부호, 크기) 또는 None. 방향은 구간표가 정한다.

    필요한 여유가 구간마다 다르다.
      복귀해야 하는 구간(end 다음이 교차로) -> 나가고(L) 지나고 돌아올(L) 여유
      복귀 안 하는 구간                      -> 나갈(L) 여유만
    slope 는 램프 기울기다. 정지 기동은 OFF_SLOPE_SLOW 로 돌기 때문에 필요 여유가
    순항의 절반이다 - 같은 값을 쓰면 정지 지점에서 거부되어 서놓고 갇힌다.
    """
    sec = avoid_sec(st)
    if sec is None:
        return None
    # return_by 가 비어 있으면 route_avoid 가 '돌아올 차로가 없다' 고 판정한 구간이다.
    # 이 코스에서는 구간 ⑤(1040.87~1097.09) 하나뿐이고, 표의 비고가 직접 적어 뒀다:
    #   "구간 끝에서 자기 차로가 소멸 - 테이퍼 차로 폭 2.07 m. 복귀 대상 차로가 없다
    #    - 회피가 아니라 합류로 처리할 것"
    # 그런데 예전에는 sec_needs_return 이 False 가 되어 '나갈 여유만' 검사하고 발동해
    # 버렸다. 실측 두 주행(2026-09-11, drive1/drive2)에서 둘 다 station 1041 에 발동한
    # 뒤 1095 에서 앞차 범퍼 0.2 m 에 갇혀 완주하지 못했다. 발동 시점에는
    # 램프(21)+OFF_PASS(12) 여유가 있었지만, 그 뒤 standoff 목표를 유지할 여유가
    # 없어져(1066 부터 avoid_offset 이 None) 정지 목표가 lead_min_gap 으로 되돌아간다.
    # 나갔다 돌아올 수 없는 구간은 애초에 나가지 않는다.
    if sec["return_by"] is None:
        return None
    row = lane_at(st)
    if row is None or row["junction"]:
        return None
    dt = side_ok(row, sec["side"])
    if dt is None:
        return None
    mag = min(max(dt, sec["off_min"]), sec["off_max"], OFF_MAX)
    lane_change = mag / slope
    if sec_needs_return(sec):
        if st + 2.0*lane_change + OFF_PASS > sec["return_by"]:
            return None
    else:
        if st + lane_change + OFF_PASS > sec["end"]:
            return None
    return sec, sec["side"], mag


def avoid_offset_why(st, slope=OFF_SLOPE):
    """avoid_offset 이 None 을 준 이유를 사람이 읽을 문장으로. 판정은 한 줄도 안 바꾼다 -
    같은 조건을 같은 순서로 다시 볼 뿐이다 (진단 로그용, 2026-09-12)."""
    sec = avoid_sec(st)
    if sec is None:
        return "회피 구간표 밖 (station %.1f)" % st
    if sec["return_by"] is None:
        return "구간 %.1f~%.1f 은 돌아올 차로가 없는 구간(return_by 없음)" % (sec["start"], sec["end"])
    row = lane_at(st)
    if row is None:
        return "차로표 행 없음"
    if row["junction"]:
        return "교차로 안 (row.junction)"
    dt = side_ok(row, sec["side"])
    if dt is None:
        _m = (row["left_mark"] if sec["side"] > 0 else row["right_mark"]) or "-"
        return "side_ok 거부: %s쪽 경계 %s, dt=%s, my_lane=%s/n_lanes=%s" % (
            "좌" if sec["side"] > 0 else "우", _m,
            row["left_dt"] if sec["side"] > 0 else row["right_dt"], row["my_lane"], row["n_lanes"])
    mag = min(max(dt, sec["off_min"]), sec["off_max"], OFF_MAX)
    lane_change = mag / slope
    if sec_needs_return(sec):
        need = st + 2.0*lane_change + OFF_PASS
        if need > sec["return_by"]:
            return ("복귀 여유 부족: st %.1f + 2x램프 %.1f + OFF_PASS %.0f = %.1f > return_by %.1f (mag %.2f)"
                    % (st, lane_change, OFF_PASS, need, sec["return_by"], mag))
    else:
        need = st + lane_change + OFF_PASS
        if need > sec["end"]:
            return ("구간 끝 여유 부족: st %.1f + 램프 %.1f + OFF_PASS %.0f = %.1f > end %.1f (mag %.2f)"
                    % (st, lane_change, OFF_PASS, need, sec["end"], mag))
    return "거부 사유 없음 (avoid_offset 과 불일치 - 확인 필요)"


def standoff_room(st, o, gap, v):
    """앞차 o (gap m 앞) 를 standoff 로 세워서 지나갈 여유가 구간에 남았는가.

    발동 여유(avoid_offset)와 다른 질문이다. 발동은 '지금 나갈 수 있나' 이고, 이쪽은
    '앞차 앞 standoff 에 서서 거기서 나갈 수 있나' 다. 둘을 같이 안 보면 실측처럼
    된다 (2026-09-11 drive1/2): station 1041 에 발동할 때는 여유가 있었는데 1066 부터
    avoid_offset 이 None 이 되어 정지 목표가 조용히 lead_min_gap 으로 되돌아가고,
    차가 앞차 범퍼 0.2 m 까지 붙어 갇혔다.

    기준은 자차가 아니라 **상대 위치** s_o = st + gap 다. 램프는 정지 지점과 상대차
    사이에서 끝난다 - avoid_standoff 가 램프+지연+오버행의 합이라 설계상 그렇다.
    조건 셋이다:
      (a) **정지 지점에서 정지 기동이 성립한다.** 여기가 핵심이다 - standoff 로 서
          놓고 발동이 거부되면 그 자리에 갇힌다. 그래서 판정을 따로 쓰지 않고
          avoid_offset 을 정지 지점 station 으로 직접 불러 본다. 기울기는 실제로
          쓸 OFF_SLOPE_SLOW 를 넘긴다.
      (b) 지금 여기서 standoff 까지 아직 감속할 수 있다. 앞차 로직이
          v_t = sqrt(2*LEAD_BRAKE*(gap - want)) 이므로 필요 거리는
          standoff + v^2/(2*LEAD_BRAKE) 다.
      (c) 상대를 OFF_PASS 만큼 지나는 지점이 복귀 마감(또는 구간 끝) 안에 있다"""
    sec = avoid_sec(st)
    if sec is None:
        return False
    row = lane_at(st)
    if row is None or row["junction"]:
        return False
    dt = side_ok(row, sec["side"])
    if dt is None:
        return False
    mag = min(max(dt, sec["off_min"]), sec["off_max"], OFF_MAX)
    end = sec["return_by"] if sec_needs_return(sec) else sec["end"]
    if end is None:
        return False
    s_o = st + gap
    stand = avoid_standoff(o, mag)
    if avoid_offset(s_o - stand, OFF_SLOPE_SLOW) is None:
        return False                                   # (a)
    if gap < stand + v*v/(2.0*LEAD_BRAKE):
        return False                                   # (b)
    return s_o + OFF_PASS <= end                       # (c)


# ===================== 다차로 계획 (2026-09-12) =====================
# 목표가 바뀌었다 (규호, 2026-09-12 새벽): "차량을 최대한 잘 피하되 중앙선과 보도블럭은 절대
# 밟지 않는다." 옛 회피(구간표가 정한 한쪽 옆 차로 하나)는 slalom10 에서 57 m 에 갇혔다 -
# 58.5 의 차와 62.5 의 옆차가 두 차로를 같이 막는데 두 칸 옆 차로는 비어 있었다.
#
# 여기서는 차로표의 lane_cs(같은 방향 주행차로 전부의 중심)로 차로마다 '앞이 몇 m 비었나' 를
# 재고, 가장 길게 빈 차로로 최대 AVOID_MAX_LANES 칸까지 옮긴다. 양쪽 다 본다.
#   - 같은 방향 주행차로 묶음 [drv_r, drv_l] 밖은 후보가 아니다 -> 중앙선·보도는 구조적으로
#     못 나간다. clamp_offset 이 매 프레임 오프셋을 그 안으로 자른다 (2중 안전망).
#   - 실선(solid)은 '막는 조건' 이 아니라 '비용' 이다. 정지 차량 뒤에 서서 관통하는 것(-6,
#     충돌)보다 실선 차로변경(-3)이 싸다. 갈 데가 없을 때만 넘는다.
#   - 옛 회피 구간표(avoid.csv)는 발동 조건에 안 쓴다. 교차로 전 복귀는 junc_ahead 로 직접 잰다.
#   - 기동은 셋 중 하나다: 순항(기울기 0.135) -> 안 되면 저속(0.27, 속도를 SLOW_V_CAP 까지
#     줄이고 달리며) -> 안 되면 standoff 에 서서 정지 기동(0.27). 순항 기울기로는 차로 하나에
#     23.7 m 가 들어 두 칸이면 47 m 인데, 저속 기울기면 12 m 라 좁은 틈에서도 나간다.
# --avoid-classic 이면 이 계획기를 끄고 옛 동작 그대로다. 차로표에 lane_cs 가 없어도 옛 동작이다.
AVOID_CLASSIC = "--avoid-classic" in sys.argv
AVOID_MAX_LANES = 2      # 한 번에 옮기는 최대 차로 수
LANE_W_NOM = 3.2         # m, 차로 하나 옮기는 횡거리의 대표값 (기동 길이 계산용)
LANE_GAIN_MIN = 10.0     # m, 옆 차로가 지금 차로보다 이만큼은 더 비어야 옮긴다 (왔다갔다 방지)
LANE_SOLID_COST = 20.0   # m, 실선 하나 넘는 비용 (빈 거리에서 뺀다)
LANE_CHANGE_COST = 5.0   # m, 차로 하나 옮기는 비용
LANE_PATH_BONUS = 3.0    # m, 경로 차로(원래 차로)를 조금 더 쳐 준다
EDGE_MARGIN = 0.15       # m, 차로 묶음 가장자리에서 차체까지 남길 여유
SLOW_V_CAP = 4.0         # m/s, 저속 기울기(0.27)로 달리며 옮길 때의 속도 상한. creep_cap() 4.3 아래
LANE_LOOK = AVOID_WATCH  # m, 빈 거리를 재는 상한
OBST_CORE = 1.0          # m, 장애물(콘)이 경로/차로 중심에서 이 안에 있을 때만 '막는다' 로 본다 (문 콘 제외)
FIN_NO_AVOID = 40.0      # m, 경로 끝 이 안에서는 장애물 회피를 하지 않는다 (종료선 콘)
LANE_SCAN = 5.0          # m, 차로가 계속되는지 표를 훑는 간격
RETURN_FREE = LANE_LOOK - 5.0   # m, 원래 차로가 이만큼 비어 보이면 돌아간다
RETURN_SOLID_WAIT = 30.0        # m, 복귀에 실선을 넘어야 하면 마감 여유가 이 아래로 줄 때까지 기다린다
PLAN = {}                # avoid_probe 가 세운 마지막 계획 (단계 B 가 읽는다)
PLAN_STATE = {"r": 0}    # 지금 목표 차로의 상대 번호 (0 = 경로 차로). 단계 B 가 갱신한다


def project_signed(px, py, from_idx, span=70):
    """project_on_path 와 같되 횡거리에 부호를 준다 (+ 좌). (station, 부호 횡거리) / (None, None).

    project_on_path 는 hypot 이라 좌우가 없다. 오프셋 0 일 때는 abs 와 같아 차이가 없지만,
    두 칸 옆 차로에 나가 있을 때 반대쪽 두 칸 옆 차가 '통로 안' 으로 잡힌다. 다차로 모드는
    이걸 쓴다."""
    best = (None, None, 1e18)
    for i in range(from_idx, min(from_idx + span, len(path) - 1)):
        ax, ay, sa = path[i]
        bx, by, sb = path[i + 1]
        dx, dy = bx - ax, by - ay
        L2 = dx*dx + dy*dy
        if L2 < 1e-12:
            continue
        u = max(0.0, min(1.0, ((px-ax)*dx + (py-ay)*dy) / L2))
        cx, cy = ax + u*dx, ay + u*dy
        d = math.hypot(px - cx, py - cy)
        if d < best[2]:
            sgn = 1.0 if (dx*(py - cy) - dy*(px - cx)) >= 0.0 else -1.0
            best = (sa + u*(sb-sa), sgn*d, d)
    return best[0], best[1]


def clamp_offset(row, off):
    """차체가 같은 방향 주행차로 묶음 [drv_r, drv_l] 안에 머물게 오프셋을 자른다.

    중앙선(drv_l 너머)과 보도(drv_r 너머)를 막는 마지막 안전망이다. 표가 없거나 교차로면
    손대지 않는다. 묶음이 차폭보다 좁으면(테이퍼) 어느 쪽으로 자를 근거가 없어 그대로 둔다."""
    if row is None or row["junction"] or row["drv"] is None:
        return off
    lo = row["drv"][0] + EGO_HALF_W + EDGE_MARGIN
    hi = row["drv"][1] - EGO_HALF_W - EDGE_MARGIN
    if lo > hi:
        return off
    return max(lo, min(hi, off))


def lane_free(objs, idx, station, row, pose=None):
    """차로마다 앞이 몇 m 비었나. {r: [free_m, 막는 물체]}. r = 경로 차로 기준 상대 번호 (+ 좌).

    막는 물체 = 처음 본 뒤 한 번도 안 움직인 차량·장애물(콘). 보행자는 종방향 로직이 세운다.
    물체가 어느 차로에 있는지는 **그 물체 자리의** 차로 중심으로 판정한다 (차로 폭이 변한다).
    옆에 나란히 있는 차(앞범퍼가 아직 뒷축 앞)는 그 차로를 0 m 로 막는다 - 들어가면 안 된다.
    pose=(x,y,h) 를 주면 뒤에 있는 물체를 자차 좌표계로 거른다. project_signed 는 앞쪽만 훑어
    지나친 차가 첫 점에 붙어 gap 0·엉뚱한 횡거리로 나온다 (Stop165 실측 2026-09-12: 지나친
    차가 두 칸 옆 차로를 '0 m' 로 막았다)."""
    if row is None or row["junction"] or not row["cs"] or not row["my_lane"]:
        return None
    L = row["cs"]
    k0 = int(row["my_lane"]) - 1
    free = {k - k0: [LANE_LOOK, None] for k in range(len(L))}
    for o in objs:
        if o["kind"] not in RAM_KINDS or is_static(o["id"]) is not True:
            continue
        if pose is not None:
            fwd, _lf = ego_frame(o, *pose)
            if fwd < -o["length"] - 1.0:
                continue                                  # 앞범퍼가 뒷축 뒤 - 지나쳤다
        s_o, d_o = project_signed(o["x"], o["y"], idx)
        if s_o is None:
            continue
        gap = s_o - station
        if pose is not None and fwd < 0.0:
            gap = fwd                                     # 나란히 있는 차: 투영 대신 자차 기준
        if gap < -o["length"] - 1.0 or gap >= LANE_LOOK:
            continue
        r2 = lane_at(s_o)
        if r2 is not None and not r2["junction"] and r2["cs"] and r2["my_lane"]:
            L2, k02 = r2["cs"], int(r2["my_lane"]) - 1
        else:
            L2, k02 = L, k0
        half = EGO_HALF_W + o["width"] * 0.5 + SIDE_MARGIN
        if o["kind"] == "장애물":
            half = OBST_CORE                          # 문 콘(차로 가장자리)은 차로를 막지 않는다
        for k, c in enumerate(L2):
            if abs(d_o - c) < half:
                r = k - k02
                if r in free and max(0.0, gap) < free[r][0]:
                    free[r] = [max(0.0, gap), o]
    return free


def free_shift(free, ds):
    """지금 잰 빈 거리를 ds 만큼 앞의 지점 기준으로 옮긴다 (standoff 지점 판정용)."""
    return {r: [max(0.0, f - ds), o] for r, (f, o) in free.items()}


def lane_continues(station, r, reach):
    """상대 차로 r 이 station 부터 reach 만큼 앞까지 계속 있는가 (교차로 아님, 폭 >= 차폭+여유)."""
    st_ = station
    while st_ <= station + reach:
        r2 = lane_at(st_)
        if r2 is None or r2["junction"] or not r2["cs"] or not r2["my_lane"]:
            return False
        k = r + int(r2["my_lane"]) - 1
        if k < 0 or k >= len(r2["cs"]) or r2["ws"][k] < OFF_KEEP_W:
            return False
        st_ += LANE_SCAN
    return True


def solids_between(row, r_a, r_b):
    """row 지점에서 상대 차로 r_a 에서 r_b 로 가며 넘는 실선 수. 표가 없으면 None."""
    if row is None or row["junction"] or not row["cs"] or not row["my_lane"]:
        return None
    k0 = int(row["my_lane"]) - 1
    n = 0
    for m in range(min(r_a, r_b), max(r_a, r_b)):
        b = m + k0
        if 0 <= b < len(row["bm"]) and row["bm"][b].startswith("solid"):
            n += 1
    return n


def plan_lane(free, row, station, r_cur, slope, v, want_gain=True):
    """지금 차로 r_cur 대신 갈 차로. (계획 dict, 사유) - 계획이 None 이면 사유가 이유다.

    slope 가 OFF_SLOPE_SLOW 면 '속도를 SLOW_V_CAP 까지 줄여 저속 기울기로 옮기는' 계획이라
    감속 거리가 앞에 붙는다. v=0 을 주면 서 있는 상태(standoff)에서의 계획이다.
    want_gain=False 는 복귀 판정용 - 원래 차로가 지금보다 더 빌 필요는 없고 갈 수만 있으면 된다."""
    L, W, B = row["cs"], row["ws"], row["bm"]
    k0 = int(row["my_lane"]) - 1
    if r_cur not in free:
        return None, "지금 차로 %+d 가 표에 없다" % r_cur
    cur_free = free[r_cur][0]
    lon = LANE_W_NOM / slope
    d_dec = 0.0
    if slope == OFF_SLOPE_SLOW and v > SLOW_V_CAP:
        d_dec = (v*v - SLOW_V_CAP*SLOW_V_CAP) / (2.0*LEAD_BRAKE)
    need_cur = d_dec + lon + LEAD_GAP_NOM        # 첫 칸을 벗어나기 전에 막는 물체에 닿으면 안 된다
    if cur_free < need_cur:
        return None, "지금 차로 여유 %.0f < 필요 %.0f (기울기 %.3f)" % (cur_free, need_cur, slope)
    ja = row["junc_ahead"]
    best, why = None, []
    for r in sorted(free, key=lambda z: (abs(z - r_cur), -z)):
        n = abs(r - r_cur)
        if r == r_cur or n > AVOID_MAX_LANES:
            continue
        k = r + k0
        if k < 0 or k >= len(L):
            continue
        fr = free[r][0]
        if want_gain and fr < cur_free + LANE_GAIN_MIN:
            why.append("%+d:%.0f" % (r, fr))
            continue
        step = 1 if r > r_cur else -1
        ok, solids, m = True, 0, r_cur
        for i in range(1, n + 1):
            m_prev, m = m, r_cur + step*i
            b = min(m_prev, m) + k0                       # bm[k] = k 번 차로와 k+1 번 차로 사이
            if 0 <= b < len(B) and B[b].startswith("solid"):
                solids += 1
            if i < n:                                     # 중간 차로: 지나가는 동안 비어야 한다
                fm = free[m][0] if m in free else 0.0
                need = d_dec + (i + 1)*lon + LEAD_GAP_NOM
                if fm < need:
                    ok, _w = False, "%+d 중간 %.0f<%.0f" % (m, fm, need)
                    break
        if not ok:
            why.append(_w)
            continue
        if fr < d_dec + n*lon + LEAD_GAP_NOM:             # 목표 차로에서 기동이라도 끝나야 한다
            why.append("%+d:%.0f" % (r, fr))
            continue
        reach = d_dec + n*lon + OFF_PASS
        if not lane_continues(station, r, reach):
            why.append("%+d 차로 끊김" % r)
            continue
        # 복귀 거리도 이 계획의 기울기로 잰다. 저속 기동은 지나가는 동안 느려서 복귀도 짧게 돈다
        # (순항 기울기로 재면 회피 구간표가 허용하던 자리(Stop165 류, 교차로 47 m 앞)도 거부된다)
        if r != 0 and ja is not None and ja < reach + abs(r)*lon + OFF_RET_MARGIN:
            why.append("%+d 교차로 %.0fm" % (r, ja))
            continue
        score = fr - LANE_CHANGE_COST*n - LANE_SOLID_COST*solids + (LANE_PATH_BONUS if r == 0 else 0.0)
        if best is None or score > best["score"]:
            best = {"r": r, "n": n, "solids": solids, "off": L[k], "lon": lon,
                    "d_dec": d_dec, "free": fr, "score": score, "slope": slope}
    if best is None:
        return None, "갈 차로 없음 [%s]" % " ".join(why)
    if best["solids"] and want_gain:
        # 실선을 넘어야 하는 계획이면, 아직 발동 여유가 남아 있는 동안 앞에서 점선으로 바뀌는지
        # 본다. 바뀌면 거기까지 기다린다 (Stop165 실측 2026-09-12: 107 에서 실선을 넘어 나갔는데
        # 130 부터 점선이었고 차는 165 에 있었다). 마지막 발동 지점 = 지금 차로 여유가 필요량과
        # 같아지는 곳. 그 전에 점선이 안 나오면 실선을 넘는다.
        s_last = station + cur_free - need_cur - 2.0
        st_ = station + LANE_SCAN
        while st_ <= s_last:
            r2 = lane_at(st_)
            n2 = solids_between(r2, r_cur, best["r"])
            if n2 == 0:
                return None, "실선 - station %.0f 부터 점선이라 기다림 (마지막 발동 %.0f)" % (st_, s_last)
            st_ += LANE_SCAN
    return best, ""


def free_text(free):
    return " ".join("%+d:%.0f" % (r, f) for r, (f, _o) in sorted(free.items()))


def standoff_plan(objs, idx, station, o, gap, v, r_cur, off_now, pose=None):
    """앞의 정지차 o (gap m 앞) 앞 standoff 에 서서 다차로 정지 기동으로 빠져나갈 수 있는가.
    되면 (기동 횡거리 mag, standoff 거리), 아니면 None. standoff_room 의 다차로판이다."""
    row = lane_at(station)
    free = lane_free(objs, idx, station, row, pose)
    if free is None:
        return None
    # 계획은 **서게 될 자리** 기준으로 세운다. 지금 자리는 1차로 도로인데 앞차 자리부터 2차로로
    # 넓어지는 경우가 있다 (mixed 실측 2026-09-12: road 420 -> 465, 택시 960). 지금 자리로 먼저
    # 계획하면 옆 차로가 없어 standoff 를 못 잡고 범퍼 0.4 m 에 선다. 차로 하나 폭으로 자리를
    # 어림한 뒤 그 자리의 표로 계획하고, 계획이 나오면 실제 횡거리로 다시 잰다.
    stand = avoid_standoff(o, LANE_W_NOM)
    for _ in range(2):
        st2 = station + gap - stand                     # 서게 될 자리
        row2 = lane_at(st2)
        if row2 is None or row2["junction"] or not row2["cs"]:
            return None
        pl2, _ = plan_lane(free_shift(free, st2 - station), row2, st2, r_cur, OFF_SLOPE_SLOW, 0.0)
        if pl2 is None:                                  # (a) 정지 지점에서 성립해야 한다
            return None
        mag = abs(pl2["off"] - off_now)
        stand_new = avoid_standoff(o, mag)
        if abs(stand_new - stand) < 0.5:
            break
        stand = stand_new
    # (b) 아직 그 자리에 설 수 있어야 한다. 한계 감속(DEC_MAX)으로 본다 - 앞차 속도법이
    # LEAD_BRAKE 로 제동을 **시작하는** 거리가 정확히 stand + v^2/(2*LEAD_BRAKE) 라, 같은 값으로
    # 재면 제동이 시작되는 순간 조건이 깨져 standoff 가 조용히 풀린다 (gen_203 실측 2026-09-12:
    # [standoff 28m] 가 두 번 찍히고 사라져 범퍼 0.4 m 에 섰다). 한 번 잡은 standoff 는
    # 호출부가 같은 앞차인 동안 들고 있는다 (standoff_hold).
    if gap < stand + v*v/(2.0*abs(DEC_MAX)):
        return None
    return mag, stand


def project_on_path(px, py, from_idx, span=70):
    """(px,py) 를 경로에 투영해 (경로상 거리, 횡거리) 를 준다. 못 찾으면 (None, None).
    현재 인덱스 앞쪽 span 구간만 본다 - 매 프레임 전 구간을 훑을 이유가 없다."""
    best = (None, None, 1e18)
    for i in range(from_idx, min(from_idx + span, len(path) - 1)):
        ax, ay, sa = path[i]
        bx, by, sb = path[i + 1]
        dx, dy = bx - ax, by - ay
        L2 = dx*dx + dy*dy
        if L2 < 1e-12:
            continue
        u = max(0.0, min(1.0, ((px-ax)*dx + (py-ay)*dy) / L2))
        cx, cy = ax + u*dx, ay + u*dy
        d = math.hypot(px - cx, py - cy)
        if d < best[2]:
            best = (sa + u*(sb-sa), d, d)
    return best[0], best[1]


def snap_index(px, py, from_idx=0):
    """지금 위치에 가장 가까운 경로 인덱스와 그 거리.

    주행 루프는 인덱스를 한 프레임에 80점까지만 미는데, 그 창을 안 쓰고 끝까지 훑는다.
    시작할 때(from_idx=0)와 재연결 뒤에 쓴다 - 둘 다 '지금 어디냐' 를 창 없이
    다시 잡아야 하는 경우다. 뒤로는 안 가므로 재연결 때는 현재 인덱스부터 본다."""
    bi, bd = from_idx, 1e18
    for j in range(from_idx, len(path)):
        d2 = (path[j][0] - px)**2 + (path[j][1] - py)**2
        if d2 < bd:
            bd, bi = d2, j
    return bi, math.sqrt(bd)


def road_radius(station, ahead=0.0):
    """station 부터 ahead 앞까지의 최소 도로반경. 자료가 없으면 None."""
    if not curv:
        return None
    lo, hi = station, station + ahead
    best = None
    for s_, r_ in curv:
        if s_ < lo - 2.0:
            continue
        if s_ > hi + 2.0:
            break
        best = r_ if best is None else min(best, r_)
    return best
print("경로 %d점 로드: 시작(%.1f, %.1f) -> 종점(%.1f, %.1f)"
      % (_n_real, path[0][0], path[0][1], GOAL[0], GOAL[1]))
print("정지선 %d곳 로드  (신호 처리 %s)" % (
    len(stops), "끔" if IGNORE_TL else ("켬" if stops else "!! 표 없음 - 적색 정지 비활성")))
print("방향지시등 %d곳 로드 (좌 %d / 우 %d)"
      % (len(turns), sum(1 for t in turns if t[2] == 1),
         sum(1 for t in turns if t[2] == 2)))
print("도로 곡률 %d점 로드  (%s)" % (len(curv), "경로 폴리라인 곡률 사용" if NO_CURV or not curv
                                      else "xodr 도로 곡률 참고"))
if LOG_FILE:
    print("패킷 원본 기록: %s  (읽기: vtd probe_obj %s --csv)" % (LOG_PATH, LOG_PATH))


def build_speed_profile(path):
    """
    경로 전체의 허용속도를 미리 만든다.
      1) 각 점에서 곡률로 코너 한계속도  v = sqrt(a_lat / k)
      2) 뒤에서 앞으로 전파해, 앞의 느린 지점까지 감속할 수 있는 속도로 낮춘다
         v[i] = min(v[i], sqrt(v[i+1]^2 + 2*a_brake*ds))
    고정된 '전방 몇 m' 같은 상수가 없다. 속도가 빠르면 자동으로 더 멀리 본다.
    """
    n = len(path)
    kap = [0.0]*n
    for i in range(n):
        kap[i] = curvature_multiscale(path, i)
        if curv:                                  # xodr 자료가 있으면 더 급한 쪽을 택한다
            R = road_radius(path[i][2], 0.0)
            if R and R > 0.1:
                kap[i] = max(kap[i], 1.0/R)
    v = [V_CRUISE]*n
    for i in range(n):
        if kap[i] > 1e-6:
            v[i] = max(V_MIN_CORNER, min(V_CRUISE, math.sqrt(A_LAT_MAX / kap[i])))
    for i in range(n-2, -1, -1):
        ds = max(0.1, path[i+1][2] - path[i][2])
        v[i] = min(v[i], math.sqrt(v[i+1]*v[i+1] + 2.0*abs(DEC_MAX)*0.8*ds))
    return kap, v


kappa_of, vplan = build_speed_profile(path)
# 종점과 연장 구간은 V_GOAL 이하. 그 앞은 같은 감속 규칙으로 뒤에서 앞으로 전파한다.
for _i in range(_n_real - 1, len(vplan)):
    vplan[_i] = min(vplan[_i], V_GOAL)
for _i in range(_n_real - 2, -1, -1):
    _ds = max(0.1, path[_i+1][2] - path[_i][2])
    vplan[_i] = min(vplan[_i], math.sqrt(vplan[_i+1]**2 + 2.0*abs(DEC_MAX)*0.8*_ds))
_slow = sum(1 for x in vplan if x < V_CRUISE - 0.05)
print("속도 계획: %d/%d 점이 순항속도 미만, 최저 %.2f m/s" % (_slow, len(vplan), min(vplan)))

state = {"x": None, "y": 0.0, "h": 0.0, "t": 0.0, "sig_id": 0, "sig_state": 0, "objects": []}

# --- 관측 전용: id별 이력 ---
# 제어에 안 쓴다. 사전테스트에서 (1) 다객체 상황에서 id 가 안정적인가
# (2) 공사물이 배열에 뜨는가 를 로그로 남기는 것이 목적이다.
# id 안정성은 단일 객체(id=2)에서만 실측됐다 - 다객체는 미확인.
#   근거: data/run_0907_*.bin 6개에서 고유 id 가 1개뿐이었고, 그 id=2 는
#         755프레임 결번(컷오프 밖) 뒤에도 같은 id 로 돌아왔다 (2026-09-10 실측).
OBJ_HIST = {}          # id -> {"first_t", "last_t", "max_speed", "kind"}
OBJ_STATIC_V = 0.15    # m/s, 이 아래만 본 객체를 '한 번도 안 움직였다' 로 본다

# 움직이는 차량 기록. 제어에는 안 쓴다 - 교통 차(Lead Vehicle 등)가 차로변경·회전을
# 어떻게 하는지(걸린 거리·시간, 횡방향 궤적 모양, 회전 속도) 나중에 보려는 자료다.
# 한 번이라도 움직인 '차량' 만, 매 프레임 한 줄. 경로 투영은 나중에 오프라인으로 한다.
TRAFFIC_LOG = _os.environ.get("TRAFFIC_LOG",
                              "/tmp/traffic_%d.csv" % int(time.time()))
_traffic_f = None


def log_traffic(objs, now, x, y, h, station):
    global _traffic_f
    for o in objs:
        if o["kind"] != "차량" or is_static(o["id"]) is not False:
            continue
        if _traffic_f is None:
            try:
                _traffic_f = open(TRAFFIC_LOG, "w")
            except OSError:
                return
            _traffic_f.write("t,id,x,y,heading,speed,length,width,"
                             "ego_x,ego_y,ego_h,ego_station\n")
            print("교통 차량 기록: %s" % TRAFFIC_LOG)
        _traffic_f.write("%.3f,%d,%.3f,%.3f,%.4f,%.3f,%.3f,%.3f,%.3f,%.3f,%.4f,%.2f\n"
                         % (now, o["id"], o["x"], o["y"], o["heading"], o["speed"],
                            o["length"], o["width"], x, y, h, station))


def note_objects(objs, now, x, y, h):
    for o in objs:
        r = OBJ_HIST.setdefault(o["id"], {"first_t": now, "max_speed": 0.0})
        r["last_t"] = now
        r["kind"] = o["kind"]
        r["max_speed"] = max(r["max_speed"], o["speed"])
        # 최근 이력. 뒤차가 '옆 차로로 먼저 빠진 뒤' 추월하는 것을 사후에 읽으려면 필요하다.
        fwd, left = ego_frame(o, x, y, h)
        ring = r.setdefault("ring", [])
        ring.append((now, fwd, left, o["speed"], o["heading"]))
        while ring and now - ring[0][0] > OBJ_RING_SEC:
            ring.pop(0)


def is_static(oid):
    """최초 관측 이후 한 번도 움직인 적 없음. 없던 id 면 None(모름)."""
    r = OBJ_HIST.get(oid)
    return None if r is None else (r["max_speed"] < OBJ_STATIC_V)


def static_held(oid, now):
    """움직인 적 없는 채로 관측된 시간 [s]. 한 번이라도 움직였으면 0."""
    r = OBJ_HIST.get(oid)
    if r is None or r["max_speed"] >= OBJ_STATIC_V:
        return 0.0
    return now - r["first_t"]


def respawn_logged(off):
    """off 바이트 이후 플러그인 로그에 [RESPAWN] 이 새로 찍혔는가. (찍힘?, 새 off).

    로그가 없는 PC(VTD 가 다른 PC)면 (False, None) - 그때는 순간 이동 감지만 남는다.
    시나리오 재시작 때 찍히는 'history cleared' 와 지도 로드(RESPAWN_MAP)는 뺀다."""
    try:
        with open(RESPAWN_LOG, "rb") as f:
            f.seek(0, 2)
            end = f.tell()
            if off is None or end < off:        # 처음이거나 로그가 돌았다
                return False, end
            f.seek(max(off, end - 262144))
            buf = f.read()
    except OSError:
        return False, None
    for ln in buf.splitlines():
        if b"[RESPAWN]" in ln and b"history cleared" not in ln:
            return True, end
    return False, end


STANDOFF_TOL = 3.0     # m, standoff 목표보다 이만큼 가까이 섰어도 정지 기동을 허용한다. 제동 지연으로
                       #    0.6~2 m 짧게 서는 것이 상수라(mixed 실측 2026-09-12: 목표 29.6 에 29.0 / 28.0 에
                       #    서서 영영 '자리 아님'), 그 몫을 여유로 둔다. 램프 지연 12 m 안에 흡수된다.
STANDOFF_EXTRA = 2.0   # m, 서는 목표는 필요 거리보다 이만큼 앞에 둔다 (같은 이유 - 실제로는 더 가까이 선다)


def standoff_ok(o, gap, mag, now):
    """정지 상태에서 옆으로 나갈 수 있는가. AVOID_DECIDE 와 **별개의 예산**이다.

    AVOID_DECIDE 는 상대와 속도차가 있을 때 램프를 도는 동안 거리가 줄어드는 것을
    감당하는 시간 예산이다. 상대속도가 0 이면 그 항이 사라지고 남는 것은 거리뿐이며,
    그 거리가 avoid_standoff(o, mag) 다.

    서는 판정(is_static, 첫 프레임)보다 세게 본다 - 뒤에 서는 것은 공짜지만 옆으로
    나가는 것은 되돌리기 어렵다."""
    return (static_held(o["id"], now) >= LEAD_STATIC_HOLD
            and gap >= avoid_standoff(o, mag) - (STANDOFF_TOL if MULTI else 0.0))


def avoid_probe(objs, x, y, h, v, idx, station, sig_id, sig_st, now, off=0.0):
    """단계 A - '지금 회피를 시작할 수 있는 상황인가'. 제어에 안 쓴다.

    (가능?, 사유) 를 돌려준다. 사유는 왜 되는지/안 되는지를 사람이 읽을 문장이다.
    후보 자체가 없으면 사유를 비워서 조용히 있는다."""
    # 1) 통로 안에 서 있는 차들을 경로상 거리 순으로 모은다
    stalled = []
    _proj = project_signed if MULTI else project_on_path
    for o in objs:
        # 다차로 모드는 장애물(콘 등)도 회피 후보다 - 예전에는 차량만 모아서 차로를 막은 콘 3개를
        # 그대로 밟고 지났다 (mixed 시나리오 실측 2026-09-12). 통로 폭은 콘의 실제 반폭으로 잰다
        # (승용차용 하한 1.8 을 쓰면 종료선 양쪽 콘(횡 1.9)이 걸릴 뻔하다). 종방향 로직은
        # 장애물에 감속하지 않는 것이 그대로라, 회피가 안 서면 예전처럼 밟고 지난다.
        if o["kind"] != "차량" and not (MULTI and o["kind"] == "장애물"):
            continue
        s_o, d_o = _proj(o["x"], o["y"], idx)
        if s_o is None:
            continue
        # 장애물은 **차로 한복판**(경로에서 OBST_CORE 안)에 있을 때만 후보다. 종료선 라바콘은 차로
        # 양쪽 가장자리에 서는 문(gate)이라 후보가 아니다 - 간격 2.5 m(±1.25) 콘을 후보로 잡고
        # 옆 차로로 나가 왼쪽 콘을 스쳤다 (cones25 실측 2026-09-12). 경로 끝 FIN_NO_AVOID 안도 뺀다.
        if o["kind"] == "장애물" and (abs(d_o - off) >= OBST_CORE or path[-1][2] - station < FIN_NO_AVOID):
            continue
        # 복귀 판정용. project_on_path 는 앞쪽 70점만 보므로 지나친 뒤에는 못 찾는다.
        # 마지막으로 본 station 을 남겨 두면 그 값으로 '지나쳤는가' 를 셀 수 있다.
        # 자차 좌표계로 앞에 있을 때만 갱신한다. project_on_path 는 앞쪽 70점만 보므로
        # 지나친 차도 앞쪽 어딘가에 투영돼 station 이 계속 커진다. 그러면 '지나쳤는가'
        # 판정이 영원히 성립하지 않는다 (2026-09-11 시험에서 복귀 실패로 드러남).
        _r = OBJ_HIST.get(o["id"])
        if _r is not None and ego_frame(o, x, y, h)[0] > 0.0:
            _r["last_station"], _r["length"] = s_o, o["length"]
        _cw = corridor(o, 0.0 if o["kind"] == "장애물" else LEAD_HALF_W)
        if abs(d_o - off) > _cw or is_static(o["id"]) is not True:
            continue
        gap = s_o - station
        if 0.0 < gap < AVOID_WATCH:
            stalled.append((gap, o))
    if not stalled:
        return False, "", None
    stalled.sort(key=lambda z: z[0])

    # 줄로 잇는다. 대기열은 배열에 다 보이므로 길이를 추정하지 않고 직접 센다.
    chain = [stalled[0]]
    for g, o in stalled[1:]:
        if g - chain[-1][0] <= AVOID_CHAIN:
            chain.append((g, o))
    near_gap, near_o = chain[0]
    head_gap = chain[-1][0]

    # (a) 신호가 잡고 있다 - **정지선 표가 없을 때만** 쓴다.
    # sig_id 에는 거리 조건이 없다. 정지선 223.8 의 신호가 219.8 m 전부터 잡히므로
    # (실측 2026-09-11: station 4 에서 이미 id=11 적색), 200 m 앞 신호가 41 m 앞
    # 장애물의 회피를 막는 일이 실제로 일어났다. 정지선 표가 있으면 아래 (b) 가
    # 거리까지 보고 정확히 판정하므로 (a) 는 필요 없다.
    # --ignore-lights 는 신호를 무시하고 달리는 모드라 회피만 신호로 막을 이유가 없다.
    # 남는 경우는 '정지선 자료를 못 만든' 사고뿐이고, 그때는 신호 필드가 유일한 증거다.
    if not stops and not IGNORE_TL and sig_id and (sig_st in TL_RED or sig_st in TL_YELLOW):
        return False, "신호(id=%d 상태%d)가 잡고 있다 [정지선 표 없음]" % (sig_id, sig_st), None
    # (b) 줄 맨 앞 차 앞에 신호 정지선이 있다
    if stops:
        near_line = [t_ for t_ in stops
                     if 0.0 <= t_ - (station + head_gap) <= AVOID_STOPLINE]
        if near_line:
            _tl, _tw = turn_lane_needed(station)
            _grn = (green_since is not None and now - green_since >= GREEN_WAIT)
            if _tl:                       # 면제 1 - 회전 차로가 다르면 정상 주행이다
                why = " [정지선 %.1f 이나 %s]" % (near_line[0], _tw)
            elif _grn:                    # 면제 2 - 녹색인데 안 움직이면 장애물이다
                why = " [정지선 %.1f 이나 녹색 후 %.1fs 미이동]" % (
                    near_line[0], now - green_since)
            else:
                return False, "줄 맨 앞 차 %.0fm 앞에 정지선(%.1f)" % (
                    head_gap, near_line[0]), None
        else:
            why = ""
        # 안전장치 - 정지선 전에 기동이 끝나야 한다. 걸친 채 비스듬히 서면 안 된다.
        # **그 정지선에서 실제로 설 때만** 의미가 있다. 녹색이면 거기서 서지 않고
        # 지나가며, 녹색에 차로를 바꾸며 정지선을 지나는 것은 감점 항목에 없다.
        # 예전에는 신호와 무관하게 걸어서, 정지선 22 m 앞 고장차(AvA4) 뒤에서 녹색
        # 89초 동안 76프레임을 이 사유로 거부했다 (2026-09-11 AvoidA 1회차).
        #   적색·황색 -> 유지 (선다)
        #   녹색      -> 면제 (안 선다)
        #   sig_id=0  -> 유지. 신호 정지선 앞인데 상태를 모르는 것이라 설 가능성을
        #                배제할 수 없다. 실측상 id 는 정지선 110~220 m 전에 잡히므로
        #                이 검사가 걸리는 41 m 안에서 0 이면 이상 상황이다.
        #   무신호     -> 해당 없음. load_stops 가 signalized=1 만 싣는다.
        # 남는 위험: 녹색에 발동한 뒤 기동 중(약 4.5 s)에 황색이 되면 딜레마 로직이
        # 서기로 할 수 있다. 황색은 3 s 라 드물지만 0 은 아니다.
        _sl = [t_ for t_ in stops if t_ > station]
        _green = bool(sig_id) and sig_st in TL_GREEN
        if (_sl and not _green
                and _sl[0] - station < OFF_RAMP_REAL + OFF_STOPLINE_MARGIN):
            return False, "정지선 %.0fm 앞 - 기동(%.0fm)이 정지선을 넘는다" % (
                _sl[0] - station, OFF_RAMP_REAL), None
    else:
        why = " [정지선자료없음]"
    # (c) 줄이 관측 상한까지 이어진다 - 맨 앞을 못 봤다
    if head_gap > AVOID_WATCH - 5.0:
        return False, "줄이 %.0fm 까지 이어진다 - 맨 앞을 못 본다" % head_gap, None
    # (d) 관측이 짧다
    seen_for = now - OBJ_HIST.get(near_o["id"], {}).get("first_t", now)
    if seen_for < AVOID_OBS:
        return False, "관측 %.1fs (필요 %.1fs)" % (seen_for, AVOID_OBS), None

    # 정지 기동인가. AVOID_DECIDE 와 뒤차 예산 둘 다 이 값에 따라 달라진다
    # (standoff_ok 주석 참고). 상대속도가 0 이면 순항 기동의 시간 항이 필요 없다.
    # 기울기는 실제로 쓸 것을 넘긴다. 정지 기동은 OFF_SLOPE_SLOW 로 램프를 돌기
    # 때문에, 순항 기울기로 여유를 재면 성립하는 자리도 거부된다.
    if MULTI:
        # 다차로 계획. 여유 판정(결정 시점·중간 차로·차로 계속·교차로 전 복귀)은 전부
        # plan_lane 안에 있다. 순항 -> 저속 -> standoff 순으로 성립하는 첫 것을 쓴다.
        PLAN.clear()
        _row = lane_at(station)
        _fr = lane_free(objs, idx, station, _row, (x, y, h)) if _row is not None else None
        if _fr is None:
            return False, "차로표 없음/교차로 (station %.0f)" % station, None
        _rc = PLAN_STATE["r"]
        # 서 있으면 순항·저속 계획은 뜻이 없다 (v=0 으로 뒤차 예산이 346 m 가 나와 거부됐다 - mixed 실측)
        _pl, _w1 = (plan_lane(_fr, _row, station, _rc, OFF_SLOPE, v) if v >= CREEP else (None, "정지 중"))
        _mode, _w2, _w3 = "cruise", "", ""
        if _pl is None and v >= CREEP:
            _pl, _w2 = plan_lane(_fr, _row, station, _rc, OFF_SLOPE_SLOW, v)
            _mode = "slow"
        if _pl is None:
            _pl, _w3 = plan_lane(_fr, _row, station, _rc, OFF_SLOPE_SLOW, 0.0)
            _mode = "standoff"
            if _pl is not None and not standoff_ok(near_o, near_gap, abs(_pl["off"] - off), now):
                return False, "정지 기동 자리 아님: 앞차 %.0fm(범퍼 %.1fm), 필요 %.1f, 정지관측 %.1fs [빈 거리 %s]" % (
                    near_gap, bumper_gap(near_o, near_gap),
                    avoid_standoff(near_o, abs(_pl["off"] - off)), static_held(near_o["id"], now),
                    free_text(_fr)), None
        if _pl is None:
            return False, "순항: %s / 저속: %s / 정지: %s [빈 거리 %s]" % (
                _w1, _w2 or "-", _w3, free_text(_fr)), None
        PLAN.update(_pl)
        PLAN["mode"], PLAN["free_txt"] = _mode, free_text(_fr)
        _stand = _mode == "standoff"
        _so = None
    else:
        _so = avoid_offset(station, OFF_SLOPE_SLOW)
        _stand = _so is not None and standoff_ok(near_o, near_gap, _so[2], now)
    if near_gap < AVOID_DECIDE and not MULTI:
        if not _stand:
            # 범퍼 여유를 같이 찍는다. near_gap 은 뒷축간이라 실제 여유가 4.8 m 짧다.
            # AVOID_DECIDE 를 그만큼 키우면 발동 창이 더 좁아지므로, 고치기 전에
            # 실측으로 본다 (세션 B 와 합의, 2026-09-11).
            return False, "이미 %.0fm(범퍼 %.1fm) - 결정 시점(%.0fm) 지남%s" % (
                near_gap, bumper_gap(near_o, near_gap), AVOID_DECIDE,
                "" if _so is None else
                " [정지기동 %.1f 필요, 정지관측 %.1fs]" % (
                    avoid_standoff(near_o, _so[2]),
                    static_held(near_o["id"], now))), None

    # 뒤차. 차로를 가리지 않는다 - 뒤차가 옆 차로로 먼저 빠진 뒤 추월한 실측이 있어
    # '목표 차로가 지금 비었나' 로는 늦는다. 여유가 2배라 차로를 안 가려도 된다.
    worst_v, worst_d = 0.0, None
    for o in objs:
        if o["kind"] != "차량":
            continue
        fwd, _left = ego_frame(o, x, y, h)
        if fwd >= 2.0 or -fwd > AVOID_WATCH:
            continue
        dh = norm(o["heading"] - h)
        if abs(dh) > AVOID_SAME_DIR:
            continue                                   # 맞은편은 뺀다
        close = o["speed"]*math.cos(dh) - v
        if close > worst_v:
            worst_v, worst_d = close, -fwd
    if worst_d is not None:
        return False, "뒤 %.0fm 에 차량(접근 %.1f m/s)" % (worst_d, worst_v), None

    # 관측 범위가 필요 범위를 덮는가. 못 덮으면 '비어 보이는 것' 이 근거가 못 된다.
    #
    # 이 규칙은 **순항 중 차로변경** 용이다. 빠르게 오는 차 앞으로 끼어드는 상황을
    # 막으려고, 기동에 걸리는 시간 동안 미관측 차(관측 상한 밖, AVOID_REAR_V)가
    # 달려올 거리를 요구한다. 정지 상황에 그대로 쓰면 안 된다 - 두 가지가 다르다:
    #   1) 자차가 이미 서서 차로를 막고 있다. 뒤차는 우리가 움직이든 아니든 감속해야
    #      한다. 원래 차로를 비우는 것이 그 상황을 나쁘게 만들지 않는다.
    #   2) 끼어드는 것이 아니라 정지에서 빠져나오는 것이다. 속도차를 만들며 진입하는
    #      것과 달리, 뒤/옆의 차는 처음부터 우리를 보고 있다.
    # 그래서 정지 기동에서는 기동 시간 항을 뺀다. 관측된 접근차 검사(위)는 그대로
    # 남으므로 AVOID_WATCH 75 m 안은 여전히 다 본다. 시간 항을 그대로 두면 크립
    # 3.0 m/s 에서 필요 130 m 가 나와 게이트가 영구히 닫힌다 - 그것을 피하려고
    # 크립을 6.5 로 올리면 횡가속이 5.7 m/s^2 (0.58 g) 가 되어, 회복 여지가 큰 쪽
    # (천천히 나가기)을 버리고 급한 쪽을 택하게 된다.
    if _stand:
        t_lane = 0.0
    elif MULTI:
        # 차로 하나당 시간. 저속 기동은 SLOW_V_CAP 로 달리며 12 m 씩 옮긴다 (3.0 s).
        t_lane = PLAN["lon"] / max((SLOW_V_CAP if PLAN["mode"] == "slow" else v), 1.0)
    else:
        t_lane = AVOID_LANE_LON / max(v, 1.0)
    need = AVOID_REAR_V * (t_lane + AVOID_REAR_HEAD)
    if need > AVOID_WATCH:
        return False, "필요 %.0fm > 관측 %.0fm (v %.1f m/s 로는 확인 불가)" % (
            need, AVOID_WATCH, v), None

    if MULTI:
        why += " [%s 계획: 차로 %+d -> %+d (%d칸, 실선 %d, 빈 %.0fm) 빈 거리 %s]" % (
            {"cruise": "순항", "slow": "저속", "standoff": "정지"}[PLAN["mode"]],
            PLAN_STATE["r"], PLAN["r"], PLAN["n"], PLAN["solids"], PLAN["free"], PLAN["free_txt"])
    return True, "앞차 %.0fm(줄 %d대) · 뒤 %.0fm 비어 있음 · 진입 %.1fs 필요 %.0fm%s" % (
        near_gap, len(chain), AVOID_WATCH, t_lane, need, why), near_o["id"]

buf = b""
resync = False

def _on_reconnect():
    """재연결 직후엔 패킷 버퍼와 속도 추정을 버린다.

    끊긴 동안 차는 계속 움직였는데 위치 미분으로 속도를 구하므로,
    그대로 두면 큰 dt 때문에 속도가 엉뚱하게 나온다."""
    global buf, resync
    buf, resync = b"", True

s = net.connect_or_exit(config.TASK_PORT, name="참가자", on_reconnect=_on_reconnect,
                        hint="VTD가 Init/Start 된 상태여야 함")

def read_pose():
    """최신 DataPacket 하나를 읽어 자세를 갱신"""
    global buf
    while True:
        while len(buf) >= 1109:
            pkt, buf = buf[:1109], buf[1109:]
            if LOG_FILE:
                LOG_FILE.write(pkt)                   # 제어에 안 쓴 밀린 패킷도 남긴다
            if len(buf) < 1109:                       # 밀린 패킷은 버리고 최신만 사용
                x, y, z, h, p, r = struct.unpack_from("<6f", pkt, 0)
                sig_id, = struct.unpack_from("<I", pkt, 1104)
                sig_st, = struct.unpack_from("<B", pkt, 1108)
                state.update(x=x, y=y, h=h, t=time.time(),
                             sig_id=sig_id, sig_state=sig_st,
                             objects=parse_objects(pkt))
                return True
        d = s.recv(65536)
        if d is None:                             # 데이터 없음 또는 방금 재연결
            return False
        buf += d

def send(steer, accel, signal=0):
    steer = max(-STEER_LIMIT, min(STEER_LIMIT, steer))
    accel = max(DEC_MAX, min(ACC_MAX, accel))
    s.sendall(struct.pack("<ffB", steer, accel, signal))
    return steer, accel

# 첫 자세 수신까지 최대 30초 대기 (리로드 직후엔 데이터 재개가 늦을 수 있다)
try:
    for _ in range(15):
        if read_pose():
            break
    else:
        sys.exit("참가자 인터페이스에서 자세 데이터를 못 받았습니다 (Init/Start 상태 확인)")
except net.ConnectionLost as e:
    sys.exit("%s" % e)

# 지금 위치에서 경로 인덱스를 잡는다.
# 0 으로 고정하면 경로 중간에서 다시 띄웠을 때 즉시 이탈 판정으로 죽는다
# (실측 2026-09-02: 258 m 지점에서 재기동 -> '경로에서 184.0m 이탈' -> 0초 종료).
# 주행 중에는 뒤로 안 가려고 앞쪽 창만 보지만, 시작할 때는 기준이 없으니 전 구간을 본다.
_bi, _bd = snap_index(state["x"], state["y"])
if _bd > OFFTRACK:
    sys.exit("지금 위치가 경로에서 %.0f m 떨어져 있습니다 - 경로 파일이나 시나리오를 확인하세요" % _bd)
if _bi > 0:
    print("경로 %.0f m 지점에서 이어갑니다 (경로에서 %.2f m)" % (path[_bi][2], _bd))

# 이어받는 경우 차가 이미 달리고 있다. 속도를 0 으로 시작하면 한 사이클 동안
# 불필요한 가속이 나가므로, 재연결 때와 같이 그 지점의 계획 속도로 시작한다.
idx, v, prev, misses = _bi, (vplan[_bi] if _bi > 0 else 0.0), (state["x"], state["y"], state["t"]), 0
commit_pass = None      # 황색에 통과하기로 결정한 정지선 (그 선을 지날 때까지 유지)
stop_said = None        # 정지선 계측을 정지선마다 한 번만 찍는다
stop_warned = 0.0       # '적색인데 못 선다' 경고 throttle
stuck_since, stuck_last = None, 0.0     # 교착 감지
# 선행차 상태. '앞차가 안 보인다' 를 '비켜 줬다' 로 바로 번역하지 않기 위한 전부다.
lead_seen = None        # 마지막으로 통로 안에서 본 앞차 {"id", "gap"}
lead_lost_at = None     # 그 앞차가 배열에서 사라지기 시작한 시각
go_since = None         # 재출발 램프 시작 시각
blocked_static = False  # 앞차가 영구 정지로 확정됨 (횡방향 회피가 붙을 자리)
lad_t = 0.0             # 탈출 사다리 타이머 - 신호가 안 잡는 동안의 막힘 시간 [s]
lad_id = None           # 그 막힘의 대상
lad_said1 = False
ram = None              # 4단계 진행 중이면 dict(id, front, t0, s0, sg0, prog_t, prog_s, log_off)
ram_done = set()        # 관통 끝난 id
ram_halt = None         # 중단 사유. 설정되면 그 자리에 선다 (RAM_RETRY_WAIT 뒤 다시 시도)
ram_halt_t = None       # 중단 시각
ram_tries = {}          # id -> 관통 시도 횟수
last_xy = None          # 리스폰(순간 이동) 감지용
avoid_ok_since = None   # 단계 A 조건이 연속으로 성립하기 시작한 시각
avoid_ok_said = 0.0     # '가능' 출력 throttle
avoid_said = 0.0        # '불가' 출력 throttle
avoid_note = ""         # 1초 로그에 붙일 짧은 표시
off_cmd = 0.0           # 현재 지령 횡오프셋 [m] (+ 좌)
off_tgt = 0.0           # 목표 횡오프셋
off_slow = False        # 정지 상태에서 발동한 기동인가 (저속 게인을 쓴다)
steer = 0.0             # 마지막 조향 지령 (종점 정지 중에도 유지한다)
curve = None            # (7) 곡선 구간 횡오차 기록: dict(s0, rmin, smin, smax)
yaw_ring = []           # (t, heading) - 요레이트 실측용. 저속 기동 계측에만 쓴다
yaw_said = 0.0
clear_min = None        # (7) 기동 중 상대차와의 최소 이격 [m]
clear_min_at = None
off_last_t = None       # 램프 적분용
avoid_side_sign = 0     # +1 좌 / -1 우
avoid_target_id = None  # 지금 피하고 있는 물체
avoid_sec_cur = None    # 지금 들어가 있는 회피 구간
avoid_said_b = 0.0
avoid_lock_until = -1e9  # 이 station 을 넘어야 재발동한다
standoff_hold = None     # 다차로 모드: 잡아 둔 standoff {"id", "stand"} (standoff_plan 주석 참고)
green_since = None       # 신호가 녹색으로 바뀐 시각
prev_sig_id = 0          # 오프셋 중 관할 신호가 바뀌는지 보기 위한 직전 값
t_start, last_log = time.time(), 0.0
cam = None
if USE_CAM:
    from vtd_tools import road_cam
    cam = road_cam.RoadCam(CAM_WINDOW or road_cam.WINDOW_PAT, verbose=True).start()
    if cam.wait_ready():
        print("카메라 준비됨 - 노면 %s (제한 %.1f m/s)" % (cam.zone, cam.limit_mps()))
    else:
        print("!! 카메라 첫 판정이 안 섰다 (%s)" % (cam.error or "화면이 아직 안 그려짐"))
        print("!!   판정이 설 때까지는 원래 속도계획대로 달린다. 창 확인: vtd road_cam --list")

print("주행 시작. Ctrl+C 로 중단.")

try:
    while True:
        if not read_pose():
            misses += 1
            if misses > 10:                     # 20초 넘게 무응답이면 포기
                print("데이터 수신 끊김"); break
            continue
        misses = 0
        if resync:                              # 재연결 직후
            resync = False
            # 끊긴 동안에도 차는 계속 움직였다. 인덱스부터 지금 위치에서 다시 잡는다.
            # 그대로 두면 전진 창(80점)이 못 따라잡아 허위 이탈로 끝난다
            # (실측: 11초 단절 -> 132 m 전진 -> '경로에서 53.1m 이탈 -> 정지').
            # 속도도 마찬가지다. 위치 미분으로 구하므로 큰 dt 로 만든 값은 버리고
            # 그 지점의 계획 속도로 다시 시작한다 (0 으로 시작하면 헛가속이 한 번 나간다).
            idx, _d = snap_index(state["x"], state["y"], idx)
            v, prev = vplan[idx], (state["x"], state["y"], state["t"])
            print("재연결 - 경로 %.0f m 지점에서 재개 (경로에서 %.2f m) "
                  "속도 추정 재시작 v=%.1f m/s (%d회째)"
                  % (path[idx][2], _d, v, s.reconnects))
            continue
        x, y, h, t = state["x"], state["y"], state["h"], state["t"]
        note_objects(state["objects"], t, x, y, h)
        log_traffic(state["objects"], t, x, y, h, path[idx][2])

        dt = t - prev[2]
        _jumped = last_xy is not None and math.hypot(x - last_xy[0], y - last_xy[1]) > RESPAWN_JUMP
        if dt > 0.01 and not _jumped:
            v = 0.7*v + 0.3*(math.hypot(x-prev[0], y-prev[1]) / dt)   # 위치 미분 + 평활
            prev = (x, y, t)
        elif _jumped:
            # 순간 이동한 프레임은 미분에서 뺀다. 넣으면 5~14 m 점프가 100~280 m/s 로 들어가
            # 평활 뒤에도 v 8~10 이 되어 최대 제동이 나간다 (goalcone2 실측 2026-09-12, 리스폰 7회).
            # 리스폰 뒤 실제 속도는 0 에 가까우므로 0 에서 다시 잰다.
            v, prev = 0.0, (x, y, t)
        if last_xy is not None:
            _jump = math.hypot(x - last_xy[0], y - last_xy[1])
            if _jump > RESPAWN_JUMP:
                print("!! [RESPAWN] 의심: 한 프레임에 %.1f m 이동 (%.1f,%.1f)->(%.1f,%.1f) - 속도 추정 0 에서 재시작"
                      % (_jump, last_xy[0], last_xy[1], x, y))
                if ram is not None:
                    ram_halt = "리스폰 의심 (%.1f m 순간 이동)" % _jump
        last_xy = (x, y)

        # 진행한 만큼 경로 인덱스 전진 (뒤로는 안 감)
        best, bd = idx, 1e18
        for j in range(idx, min(idx+80, len(path))):
            d2 = (path[j][0]-x)**2 + (path[j][1]-y)**2
            if d2 < bd: bd, best = d2, j
        idx = best
        lateral = math.sqrt(bd)

        # ---- 단계 B: 오프셋 램프와 추종 잔차 ----
        # off_cmd == 0 이면 track_err 는 lateral 과 **같은 값**이다. 오프셋을 안 쓰는
        # 동안 예전과 한 치도 달라지지 않게 하려고 분기로 못박는다.
        _dt_off = 0.0 if off_last_t is None else max(0.0, min(0.5, t - off_last_t))
        off_last_t = t
        _j = min(idx + 1, len(path) - 1)
        _hp = math.atan2(path[_j][1] - path[idx][1], path[_j][0] - path[idx][0])
        signed = (-(x - path[idx][0])*math.sin(_hp) + (y - path[idx][1])*math.cos(_hp))
        # 램프는 열린 루프다. 닫힌 루프(차가 따라온 만큼만 미는 게이트)를 시험했는데,
        # 게이트가 오차를 OFF_LAG_MAX 로 묶으면 조향이 e/Ld^2 에 묶여 한계의 2~5% 만
        # 쓰이고 램프가 70~110 m 로 늘어졌다. 그 결론은 fake_vtd 자전거 모델에서 나온
        # 것이고, 실물 VTD 에서는 열린 루프 램프가 28 m 에 완료되고 조향도 0.065
        # (한계의 12%) 였다. 하네스의 횡추종이 실물보다 느리다. [확인됨 2026-09-11]
        _slope_now = OFF_SLOPE_SLOW if off_slow else OFF_SLOPE
        if off_cmd != off_tgt:
            _step = _slope_now * v * _dt_off           # 시간이 아니라 주행거리 기준
            off_cmd += max(-_step, min(_step, off_tgt - off_cmd))
            if abs(off_cmd - off_tgt) < 1e-3:
                off_cmd = off_tgt
        if off_cmd == 0.0:
            track_err = lateral            # 오프셋을 안 쓰면 예전 값 그대로 (회귀 없음)
        else:
            track_err = math.hypot(x - (path[idx][0] - off_cmd*math.sin(_hp)),
                                   y - (path[idx][1] + off_cmd*math.cos(_hp)))

        if lateral > OFFTRACK:
            print("경로에서 %.1fm 이탈 -> 정지" % lateral); send(0.0, DEC_MAX); break

        # 종점 도달? 완주 판정은 **뒷바퀴 축이 종료 지점을 통과**하는 것이고, 우리가
        # 받는 좌표의 원점이 곧 뒷축이므로 보정 없이 그대로 쓸 수 있다.
        # 예전 조건(hypot < GOAL_TOL and idx > len-5)은 '가까이 왔다' 였다. 이 경로에서
        # idx > len-5 는 station 1149.03 이라 **종점까지 3.06 m 남은 지점에서 참**이 된다.
        # 거기서 서면 미완주인데 도달로 보고한다. 주행 5 는 7.9 m/s 로 가속 중에 걸려
        # 감속 관성으로 넘어갔을 뿐이다 (2026-09-11).
        # 그래서 마지막 구간 방향으로 투영해 '지났는가' 를 직접 본다. 운영측 종료 좌표와
        # 우리 종점이 다를 수 있어 GOAL_PAST 만큼 더 지나서 판정한다. GOAL_TOL 은
        # 엉뚱한 곳에서 참이 되지 않게 하는 위치 확인용으로만 남긴다.
        _past = ((x - GOAL[0])*math.cos(GOAL_H) + (y - GOAL[1])*math.sin(GOAL_H))
        if math.hypot(GOAL[0]-x, GOAL[1]-y) < GOAL_TOL and _past >= GOAL_PAST:
            print("종점 도달 (뒷축이 종료 지점을 %.2f m 지났다). 감속 정지." % _past)
            # 조향을 0 으로 두면 바퀴를 가운데 둔 채 직진한다. 마지막 조향을 유지한다.
            for _ in range(120):
                read_pose(); send(steer, DEC_MAX); time.sleep(0.02)
            if LOOP:
                idx = 0; print("--loop: 처음부터 다시"); continue
            break

        # 전방주시점 - 곡률과 현재 추종상태에 따라 매 프레임 다시 정한다
        station_now = path[idx][2]
        # 현재 지점의 곡률만 보면 직선에서 급커브로 갑자기 바뀔 때 늦게 꺾는다.
        # (실측 2026-09-02: 경로 577 m 에서 R=108 이라 Ld=13.9 로 멀리 보다가,
        #  581 m 부터 R=11 로 꺾이는 구간에서 횡오차가 1.14 m 까지 벌어졌다)
        # 그래서 앞쪽 LOOK_AHEAD_M 안의 가장 급한 곡률에 미리 맞춘다.
        k_here = max(kappa_of[idx:min(idx + LOOK_AHEAD_M, len(kappa_of))], default=0.0)
        R_here = (1.0 / k_here) if k_here > 1e-6 else None
        Ld = max(LD_MIN, min(LD_MAX, LD_GAIN*v + LD_MIN))
        if R_here is not None:
            Ld = max(LD_FLOOR, min(Ld, LD_CURVE * R_here))
        # 경로에서 벌어지고 있으면 더 짧게 본다 (모르는 상황에서도 스스로 조여든다)
        if track_err > LAT_WARN:
            f = max(0.40, 1.0 - (track_err - LAT_WARN) / LAT_LIMIT)
            Ld = max(LD_FLOOR, Ld * f)
        # 정지 기동 중에는 가장 짧게 본다. OFF_SLOPE_SLOW 0.27 을 내려면
        # steer = atan(2*WB*m/Ld) 이 Ld=4.0 에서 0.379 rad(한계의 69%)여야 하고,
        # Ld 가 길면 같은 기울기에 조향이 모자라 램프를 못 따라간다.
        if off_slow and not MULTI:
            Ld = LD_FLOOR
        tgt = len(path)-1
        if MULTI and (off_cmd != 0.0 or off_tgt != 0.0):
            # 다차로 모드: 전방주시점을 **오프셋을 준 경로** 위에서 찾는다.
            # (1) 거리는 민 점까지 잰다. 원래 경로점까지 재면 오프셋(6.4)이 Ld(6.0)보다 클 때
            #     모든 점이 Ld 밖이라 첫 점(옆·뒤)이 잡혀 조향이 ±0.55 로 포화한다 (실측
            #     2026-09-12 slalom10, 정지 중 74 m).
            # (2) 미는 양은 '지금 지령' 이 아니라 **그 점 자리에서의 램프 값** 이다. 지금 지령으로
            #     밀면 짧은 Ld 에 램프 지연(3 m 안팎)이 통째로 횡오차가 되어 조향이 포화하고
            #     차가 튄다 (실측 같은 날: 기울기 0.27, Ld 4 에서 횡오차 11 m, 중앙선 넘음).
            #     램프 선 위의 점을 쫓게 하면 경로 추종과 같은 문제가 된다.
            _dir = 1.0 if off_tgt > off_cmd else -1.0
            _dofs = abs(off_tgt - off_cmd)

            def _shifted(j):
                _k = min(j + 1, len(path) - 1)
                _ht = math.atan2(path[_k][1] - path[j][1], path[_k][0] - path[j][0])
                _o = off_cmd + _dir*min(_dofs, _slope_now*max(0.0, path[j][2] - station_now))
                return path[j][0] - _o*math.sin(_ht), path[j][1] + _o*math.cos(_ht)
            for j in range(idx, len(path)):
                _sx, _sy = _shifted(j)
                if math.hypot(_sx - x, _sy - y) >= Ld:
                    tgt = j; break
            tx, ty = _shifted(tgt)
        else:
            for j in range(idx, len(path)):
                if math.hypot(path[j][0]-x, path[j][1]-y) >= Ld:
                    tgt = j; break
            tx, ty = path[tgt][:2]
            if off_cmd != 0.0:                             # 목표점을 법선으로 민다
                _k = min(tgt + 1, len(path) - 1)
                _ht = math.atan2(path[_k][1] - ty, path[_k][0] - tx)
                tx, ty = tx - off_cmd*math.sin(_ht), ty + off_cmd*math.cos(_ht)

        alpha = norm(math.atan2(ty-y, tx-x) - h)
        dist  = max(1e-3, math.hypot(tx-x, ty-y))
        steer = math.atan2(2.0*WHEELBASE*math.sin(alpha), dist)

        # 곡선 구간마다 횡오차 최소/최대(부호: + 좌)를 프레임 단위로 잡는다. 1초 요약은
        # 곡선 한가운데 최댓값을 놓친다. 우회전에서 + 는 바깥, 좌회전에서 - 가 바깥이다.
        if R_here is not None and R_here < 30.0 and off_cmd == 0.0:
            if curve is None:
                curve = {"s0": station, "rmin": R_here, "smin": signed, "smax": signed}
            curve["rmin"] = min(curve["rmin"], R_here)
            curve["smin"] = min(curve["smin"], signed)
            curve["smax"] = max(curve["smax"], signed)
        elif curve is not None:
            print("== [곡선] station %.0f~%.0f, R 최소 %.0f m, 횡오차 %+.2f ~ %+.2f m (+좌)"
                  % (curve["s0"], station, curve["rmin"], curve["smin"], curve["smax"]))
            curve = None

        # 조향 지령 대비 실제 요레이트. 저속 기동에서만 찍는다 - 지금까지 램프 실측은
        # 조향이 한계의 7~12% 인 영역뿐이라, 0.38 rad(69%) 에서 차가 따라오는지가
        # 미관측이다. 자전거 모델이면 요레이트 = v*tan(steer)/WB 다. 실측이 이보다
        # 작으면 AVOID_A_LAT 상한이 아니라 **조향 응답**이 상한이라는 뜻이다.
        yaw_ring.append((t, h))
        while yaw_ring and t - yaw_ring[0][0] > 0.30:
            yaw_ring.pop(0)
        if off_slow and abs(steer) > 0.10 and v > 0.5 and len(yaw_ring) >= 3 \
                and t - yaw_said > 0.5:
            _dt_y = yaw_ring[-1][0] - yaw_ring[0][0]
            if _dt_y > 0.1:
                yaw_said = t
                _meas = norm(yaw_ring[-1][1] - yaw_ring[0][1]) / _dt_y
                _theo = v * math.tan(steer) / WHEELBASE
                print("[요레이트] 조향 %+.3f(한계 %.0f%%) v %.2f | 실측 %+.3f 이론 %+.3f"
                      " 비 %.2f | 횡가속 실측 %.2f m/s^2 (%.2f g)"
                      % (steer, 100*abs(steer)/STEER_LIMIT, v, _meas, _theo,
                         (_meas/_theo) if abs(_theo) > 1e-6 else 0.0,
                         abs(_meas)*v, abs(_meas)*v/9.81))

        # 목표속도: 미리 만든 속도 계획 (곡률 + 감속 후방전파). 고정 전방거리 없음.
        v_t = vplan[idx]
        if track_err > LAT_WARN:
            f = max(0.35, 1.0 - (track_err - LAT_WARN) / LAT_LIMIT)
            v_t = max(V_MIN_CORNER, v_t * f)

        # ---- 카메라: 노면 색으로 제한속도 ----
        # 곡률 계획(vplan)은 '이 코너를 안 넘어지고 도는 속도'고, 이건 '법으로 허용된 속도'다.
        # 둘 중 낮은 쪽을 따른다. 카메라가 죽거나 판정이 아직 없으면 None 이 와서
        # 아무것도 안 깎는다 (fail-open: 카메라 고장으로 차가 서면 그게 더 손해다).
        cam_note = ""
        if cam is not None:
            lim = cam.limit_mps()
            if lim is not None:
                if lim < v_t:
                    v_t = lim
                cam_note = cam.note()

        # ---- 신호 처리 ----
        station = path[idx][2]                 # 경로상 현재 위치 [m]
        sig_id, sig_st = state["sig_id"], state["sig_state"]
        # 녹색으로 바뀐 시각. avoid_probe 의 (b) 면제 2 가 이걸 본다.
        if sig_st in TL_GREEN:
            if green_since is None:
                green_since = t
        else:
            green_since = None
        # 차로를 옮기면 관할 controller 가 달라질 수 있다 (좌회전 화살표 등).
        # 실제로 일어나는지 실측으로 보려고 남긴다.
        if off_cmd != 0.0 and sig_id != prev_sig_id:
            print("-- 오프셋 유지 중 관할 신호 변경: id %d -> %d (상태 %d, station %.0f, 오프셋 %+.2f)"
                  % (prev_sig_id, sig_id, sig_st, station, off_cmd))
        prev_sig_id = sig_id
        tl_note = ""
        if stops and sig_id:
            ahead = [t for t in stops if t - station > -PASSED_MARGIN]
            if commit_pass is not None and station > commit_pass + PASSED_MARGIN:
                commit_pass = None                      # 그 정지선을 지났으니 해제
            if ahead and commit_pass == ahead[0]:
                tl_note = " [황색 통과중]"
            elif ahead:
                dist = ahead[0] - STOP_BEFORE - station
                # 앞범퍼가 정지선에 닿기까지 뒷축이 갈 수 있는 거리. 이 안에 못 서면
                # 서는 것 자체가 '정지선 통과' 다.
                _room = ahead[0] - DIST_FRONT - station
                _need = STOP_LAG * v*v / (2.0*abs(DEC_MAX))
                if (sig_st in TL_YELLOW and v > CREEP and _need > _room):
                    # 황색이고 앞범퍼를 선 뒤에 세울 수 없다 -> 지나간다.
                    # **dist 판정보다 먼저** 봐야 한다. 예전에는 dist <= 0.8 이면 딜레마
                    # 판정을 건너뛰고 바로 정지를 명령해서, 녹색으로 선을 지나던 중 황색이
                    # 켜지자 선 위에 섰다 (실측 2026-09-11 Standoff 주행, 3.0 m/s:
                    # 223.76 에서 앞범퍼 +1.008, 915.33 에서 +1.958). 7.9 m/s 였다면
                    # 정지거리 8.9 m 라 교차로 안에 섰을 것이다.
                    commit_pass = ahead[0]      # 한 번 통과 결정하면 번복하지 않는다
                    tl_note = " [황색 통과 - 선 전에 못 섬 %.1f>%.1fm]" % (_need, _room)
                elif sig_st in TL_RED or sig_st in TL_YELLOW:
                    if sig_st in TL_RED and v > CREEP and _need > _room \
                            and t - stop_warned > 3.0:
                        # 적색은 그래도 선다 (교차 차량). 황색 없이 적색을 처음 본 경우라
                        # 이상 상황이다 - 사후에 알 수 있게 남긴다.
                        stop_warned = t
                        print("!! 적색인데 정지선 전에 못 선다: 필요 %.1f m > 여유 %.1f m"
                              " (station %.1f, v %.2f)" % (_need, _room, station, v))
                    if dist <= 0.8:
                        v_t = 0.0
                        tl_note = " [정지선 대기]"
                        # 앞범퍼가 정지선을 넘었는지는 0.1 m 단위로 봐야 한다.
                        # 1초 요약은 station 을 %.0f 로 찍어 +-0.5 m 라 판정에 못 쓴다.
                        # 허용은 [-2.0, 0]: 양수면 항목 7 '정지선 통과' 중대 -6,
                        # -2.0 보다 뒤면 정지선 미달로 경미 -3.
                        if v < CREEP and stop_said != ahead[0]:
                            stop_said = ahead[0]
                            _fb = station + DIST_FRONT - ahead[0]
                            print("== [정지선] %.2f 에 정지: 자차(뒷축) %.2f, 앞범퍼 %+.3f m"
                                  " %s (STOP_BEFORE %.1f)"
                                  % (ahead[0], station, _fb,
                                     "OK" if -2.0 <= _fb <= 0.0 else
                                     ("!! 정지선 통과" if _fb > 0.0 else "!! 미달"),
                                     STOP_BEFORE))
                    else:
                        # 딜레마(황색에 못 섬) 판정은 위에서 먼저 했다. 여기는 설 수 있는 경우.
                        # 목표속도: 여유롭게 감속하되, 가까워지면 확실히 0 으로 수렴시킨다
                        v_t = min(v_t, math.sqrt(2.0*BRAKE_COMFORT*dist))
                        if dist < 10.0:
                            v_t = min(v_t, dist * 0.55)     # 선형 테이퍼
                        tl_note = " [%s 감속 %.1fm]" % ("적색" if sig_st in TL_RED else "황색", dist)
                elif sig_st in TL_GREEN and dist < 60:
                    tl_note = " [녹색]"

        # ---- 보행자(무단횡단) 대응 ----
        # 신호를 지키는 보행자는 신호 로직이 이미 막아준다(적색이면 어차피 선다).
        # 남는 건 신호와 무관하게 경로로 들어오는 경우뿐이라, 횡단보도가 아니라
        # '내 경로를 침범하는가' 만 본다. 회피는 하지 않고 제동만 한다 -
        # 조향으로 피하면 차선이탈 -> 리스폰이라 감점보다 시간 손실이 크다.
        ped_note = ""
        for o in state["objects"]:
            if o["kind"] not in PED_KINDS:
                continue
            s_o, d_o = project_on_path(o["x"], o["y"], idx)
            if s_o is None:
                continue
            gap = s_o - station
            if not (0.0 < gap < PED_LOOK):
                continue
            # 내가 그 지점에 닿기까지 걸리는 시간 동안 보행자가 옆으로 올 수 있는 거리를
            # 통로 폭에 더한다. 멀수록 넓게 보므로 뛰어들기를 미리 잡는다.
            reach = corridor(o, PED_HALF_W) + o["speed"] * (gap / max(v, 1.0))
            if abs(d_o - off_cmd) > reach:   # 오프셋만큼 비켜 있으면 그만큼 안 겹친다
                continue
            v_t = min(v_t, math.sqrt(2.0 * PED_BRAKE * max(0.0, gap - PED_STOP_GAP)))
            ped_note = " [%s %.0fm 횡%.1fm]" % (o["kind"], gap, abs(d_o))
            break                                  # 배열이 가까운 순이라 첫 건이 가장 급하다

        # ---- 선행차 대응 ----
        # 앞차 속도까지 LEAD_BRAKE 로 줄일 수 있는 최대 속도로 목표를 깎는다.
        #   차간이 원하는 만큼이면 -> 앞차 속도로 수렴 (추종)
        #   차간이 모자라면       -> 앞차보다 느리게 (벌린다)
        #   앞차가 서 있으면      -> 0 으로 수렴 (lead_min_gap() 뒤에 정지)
        # 앞차가 움직이면 v_t 는 매 프레임 vplan 에서 새로 시작하므로 저절로 풀린다
        # (계산: 앞차가 1.0 m/s 로 출발하면 0.26초 만에 자차가 움직인다). 그래서
        # 여기서 상태를 드는 이유는 재출발이 아니라 '안 보임' 을 구분하기 위해서다.
        lead_note = ""
        lead = None
        for o in state["objects"]:
            if o["kind"] != "차량":
                continue
            if ram is not None and o["id"] == ram["id"]:
                continue                           # 4단계 대상에 한해서만 감속을 끈다
            if MULTI:
                # 부호 있는 횡거리로 본다 (두 칸 옆에 나가 있을 때 반대쪽 두 칸 옆 차가 통로에
                # 잡히던 것을 막는다). 램프 중에는 '그 차 자리에 닿을 때의 오프셋' 으로
                # 통로를 잡는다 - 중간 차로를 가로지르는 동안 그 차로의 차를 앞차로 보고
                # 서 버리면 램프가 거리 기준이라 영영 못 나간다. 실물 지연(OFF_RAMP_LAG)만큼
                # 늦게 도착한다고 보아 보수적으로 잰다.
                s_o, d_o = project_signed(o["x"], o["y"], idx)
                if s_o is None:
                    continue
                gap = s_o - station
                _dir = 1.0 if off_tgt >= off_cmd else -1.0
                _reach = max(0.0, gap - OFF_RAMP_LAG) * _slope_now
                _off_at = off_cmd + _dir * min(abs(off_tgt - off_cmd), _reach)
                if abs(d_o - _off_at) > corridor(o, LEAD_HALF_W):
                    continue
            else:
                s_o, d_o = project_on_path(o["x"], o["y"], idx)
                if s_o is None or abs(d_o - off_cmd) > corridor(o, LEAD_HALF_W):
                    continue                           # 옆 차로/맞은편은 걸러진다
                gap = s_o - station
            if not (0.0 < gap < LEAD_LOOK):
                continue
            lead = (o, gap)
            break

        if lead is not None:
            o_lead, gap = lead
            want = lead_min_gap(o_lead) + LEAD_TIME_GAP * v
            # 확정 정지물이고 회피 구간 안이면 **훨씬 뒤에** 선다. 옆으로 나갈 거리를
            # 서기 전에 만들어 두는 것이 목적이다 - 일단 lead_min_gap 에 서면 범퍼
            # 여유가 1.68 m 라 어떤 게인으로도 못 빠져나간다.
            # 회피가 불가능한 구간이면 avoid_offset 이 None 이라 그냥 lead_min_gap 이다.
            # 서는 판정은 is_static(첫 프레임)으로 한다 - 뒤에 서는 것은 공짜다.
            # standoff 로 서려면 '서서 나갈 여유' 까지 있어야 한다. 발동 여유만 보면
            # 접근 중에 목표가 조용히 lead_min_gap 으로 되돌아간다 (standoff_room 주석).
            # 이미 옆으로 나가는 중(순항 발동)이면 걸지 않는다. 오프셋이 자라면 대상이
            # 통로에서 빠지는데, 그 전에 standoff 가 걸리면 기동 중에 감속한다
            # (실측: AvoidA 1회차 st 279~292 에서 v 7.65 -> 4.52).
            if MULTI:
                # 다차로판. 옆 차로에 자리 잡고 있다가 거기서 또 막힌 경우도 standoff 를 잡는다.
                _sp = (standoff_plan(state["objects"], idx, station, o_lead, gap, v,
                                     PLAN_STATE["r"], off_cmd, (x, y, h))
                       if off_tgt == off_cmd and is_static(o_lead["id"]) is True else None)
                if _sp is not None:
                    standoff_hold = {"id": o_lead["id"], "stand": _sp[1]}
                elif standoff_hold is not None and standoff_hold["id"] == o_lead["id"] \
                        and off_tgt == off_cmd:
                    _sp = (None, standoff_hold["stand"])     # 한 번 잡은 standoff 는 유지한다
                else:
                    standoff_hold = None
                _sd = _sp[1] + STANDOFF_EXTRA if _sp is not None else None
            else:
                _so = (avoid_offset(station, OFF_SLOPE_SLOW)
                       if off_tgt == 0.0 and off_cmd == 0.0
                       and is_static(o_lead["id"]) is True
                       and standoff_room(station, o_lead, gap, v) else None)
                _sd = avoid_standoff(o_lead, _so[2]) if _so is not None else None
            if _sd is not None and _sd > want:
                want = _sd
                lead_note = " [standoff %.0fm]" % _sd
            # 옆으로 빠지는 동안에는 앞차가 통로에 있어도 기어간다. 램프가 거리
            # 기준이라 v=0 이면 오프셋이 영영 안 자라기 때문이다. 평소 서던 자리
            # (범퍼 LEAD_BUMPER_GAP)까지만 허용하므로 지금보다 나빠지지 않는다.
            # 멈추라고 판단한 지점에서 실제로 멈추려면 제동거리가 필요하다. 예전에는
            # 범퍼 여유 1.0 에서 크립을 끊어, 관성으로 0.8 m 더 가 6.0 m 에 섰다
            # (want 6.8, 실측 2026-09-11 drive1).
            # 다차로 모드에서는 '옆 차로에서 원래 차로로 되돌아가는 계획' 도 기동이라
            # off_tgt != 0 이 아니라 off_tgt != off_cmd 로 본다.
            if (((off_tgt != off_cmd) if MULTI else (off_tgt != 0.0))
                    and avoid_target_id == o_lead["id"]
                    and bumper_gap(o_lead, gap)
                        > LEAD_BUMPER_GAP + v*v/(2.0*abs(DEC_MAX))):
                _cr = min(STANDOFF_CREEP, creep_cap())
                if _cr > v_t:            # 실제로 올릴 때만 찍는다. 순항 중이면 안 찍힌다
                    lead_note = " [회피 크립 %.1f]" % _cr
                    v_t = _cr
            v_t = min(v_t, math.sqrt(max(0.0, o_lead["speed"]**2 + 2.0*LEAD_BRAKE*(gap - want))))
            lead_note += " [앞차 %.0fm(범퍼 %.1fm) %.1fm/s]" % (
                gap, bumper_gap(o_lead, gap), o_lead["speed"])
            lead_seen = {"id": o_lead["id"], "gap": gap}
            lead_lost_at, go_since = None, None
        elif lead_seen is not None and v < CREEP:
            # 서 있는데 앞차가 통로에 없다. 두 경우를 갈라야 한다.
            if any(o["id"] == lead_seen["id"] for o in state["objects"]):
                # 배열에는 있다 = 옆으로 비켰거나 지나갔다. 기다릴 이유가 없다.
                print("앞차 id=%d 가 통로에서 빠졌다 (%.1f m 앞) - 재출발"
                      % (lead_seen["id"], lead_seen["gap"]))
                lead_seen, lead_lost_at, go_since = None, None, t
                blocked_static = False
            else:
                # 배열에서 통째로 사라졌다. 컷오프·가림과 구분이 안 된다.
                if lead_lost_at is None:
                    lead_lost_at = t
                if t - lead_lost_at < LEAD_LOST_HOLD:
                    v_t = 0.0
                    lead_note = " [앞차 사라짐 %.1fs 확인]" % (t - lead_lost_at)
                else:
                    print("앞차 id=%d 가 %.1f초째 배열에 없다 (%.1f m 앞) - 재출발"
                          % (lead_seen["id"], t - lead_lost_at, lead_seen["gap"]))
                    lead_seen, lead_lost_at, go_since = None, None, t
                    blocked_static = False
        else:
            # 달리는 중이었거나 애초에 잡은 앞차가 없다 - 예전처럼 아무것도 안 한다
            lead_seen, lead_lost_at = None, None

        # 저속 기동(기울기 0.27, Ld 4.0)으로 달리며 옮기는 동안은 속도를 묶는다. 그 조향
        # (0.379 rad, R 7.4 m)에서 4.0 m/s 면 횡가속 2.2 m/s^2 로 AVOID_A_LAT 안이다.
        # 순항 7.9 로 그 조향을 내면 8.4 m/s^2 라 안 된다.
        if MULTI and off_slow and off_cmd != off_tgt and v_t > SLOW_V_CAP:
            v_t = SLOW_V_CAP
            lead_note += " [저속 기동 %.1f]" % SLOW_V_CAP

        # 재출발 램프. 확인이 끝난 뒤에도 목표속도를 한 번에 올리지 않는다.
        # 확인이 틀렸을 때(가려졌던 것) 받는 속도를 줄이는 것이 목적이다.
        if go_since is not None:
            ramp = LEAD_GO_FLOOR + LEAD_GO_RAMP * (t - go_since)
            if ramp >= v_t:
                go_since = None                    # 계획 속도를 따라잡았다 - 램프 종료
            else:
                v_t = min(v_t, ramp)
                lead_note = " [재출발 %.1f m/s]" % v_t

        # ---- 교착 감지 ----
        # 앞차나 보행자가 안 비키면 무한정지한다. 15분 제한에서 이건 미완주로 직결된다.
        # 자동으로 뚫는 방법은 없다 - 차로 폭 3.0 m 에서 승용차(1.8 m)가 막으면
        # 옆 차로로 나가는 것은 단계 B 가 맡는다. 여기서는 '신호 때문에 선 것' 과
        # 구분해 크게 알리기만 한다 - 회피가 왜 안 붙었는지는 avoid_probe 가 찍는다.
        # 시간 누적과 경고 출력을 나눈다. 막힌 채로 신호가 적색으로 한 바퀴 돌면
        # '신호 때문'이 되어 타이머가 되감기는데, 차는 여전히 막혀 있다.
        # 그래서 누적은 계속하고 출력만 신호가 안 잡을 때 한다.
        blocker = (ped_note or lead_note).strip()
        sig_holds = ("대기" in tl_note) or ("감속" in tl_note)
        if v < CREEP and v_t <= CREEP and blocker:
            if stuck_since is None:
                stuck_since = t
            held = t - stuck_since
            # 앞차가 '영구히 안 비킬 차' 인지 확정한다. is_static() 은 '처음 본 뒤 한 번도
            # 안 움직였다' 라서, 적색에 이미 서 있던 차를 처음 보면 참이 된다. 그래서
            # 신호가 잡고 있는 동안(sig_holds)은 세지 않는다.
            # 아직 제어에 안 쓴다 - 횡방향 회피가 붙을 자리를 만들고, 그 전까지는
            # '이건 기다려도 안 풀린다' 를 사람에게 알리는 용도다.
            if (not blocked_static and not sig_holds and held > LEAD_STATIC_HOLD
                    and lead_seen is not None and is_static(lead_seen["id"]) is True):
                blocked_static = True
                print("!! 앞차 id=%d 는 처음 본 뒤 한 번도 안 움직였다 (%.0f초 정지)"
                      " - 기다려서 풀릴 상황이 아니다" % (lead_seen["id"], held))
            if held > STUCK_WARN and not sig_holds and t - stuck_last > 3.0:
                stuck_last = t
                print("!! %.0f초째 막혀 있다 %s - 신호는 %s"
                      % (held, blocker, "없음(id=0)" if not sig_id else "id=%d 상태%d" % (sig_id, sig_st)))
                print("!!   횡방향 회피가 안 붙는 상황이다 - 사유는 위 '회피 후보' 줄을 볼 것.")
                print("!!   15분 제한이면 Ctrl+C 로 끊고 상황을 눈으로 확인할 것.")
        else:
            stuck_since = None
            if v > CREEP:
                blocked_static = False             # 다시 움직이기 시작했으면 해제

        # ---- 탈출 사다리 (1 정지 -> 2 순항 회피 -> 3 정지 탈출 -> 4 관통) ----
        # 1·2·3단계는 위의 기존 로직이 그대로 맡는다. 여기서는 막힌 시간을 세고 T2 에
        # 4단계를 연다. 대상은 '처음 본 뒤 한 번도 안 움직인' 차량/장애물뿐이다 -
        # 보행자·이륜이 막고 있으면(ped_note) 세지 않는다.
        _lo = None
        if lead_seen is not None:
            for o in state["objects"]:
                if o["id"] == lead_seen["id"]:
                    _lo = o
                    break
        _blk = (ram is None and ram_halt is None and v < CREEP and v_t <= CREEP
                and not ped_note and bool(lead_note) and _lo is not None
                and _lo["kind"] in RAM_KINDS and is_static(_lo["id"]) is True
                and _lo["id"] not in ram_done)
        if not _blk:
            lad_t, lad_id, lad_said1 = 0.0, None, False
        else:
            if lad_id != _lo["id"]:
                lad_t, lad_id, lad_said1 = 0.0, _lo["id"], False
            if not sig_holds:                  # 신호가 잡는 동안은 멈춰 둔다
                lad_t += _dt_off
            if lad_t >= LADDER_T1 and not lad_said1:
                lad_said1 = True
                print("!! 교착 %.0f초 - 3단계(정지 탈출) 대기 (대상 id=%d). standoff 에 서"
                      " 있지 않으면 성립하지 않는다 (범퍼 여유 %.1f m)"
                      % (lad_t, lad_id, bumper_gap(_lo, lead_seen["gap"])))
            if lad_t >= LADDER_T2:
                _s, _d = project_on_path(_lo["x"], _lo["y"], idx)
                if _s is not None:
                    # 상대 앞범퍼. 뒷오버행을 0 으로 보고(원점=맨 뒤) 가장 앞에 둔다 -
                    # 통과를 늦게 판정하는 쪽이 안전하다. 4 m/s 에서 약 1 m 손해뿐이다.
                    _off0 = respawn_logged(None)[1]
                    # 횡 기준은 '경로 대비' 가 아니라 '오프셋 지령 대비' 다 - 복귀 램프 중에 관통이 시작되면
                    # 지령이 움직여 signed 만 보면 급변으로 오판한다 (mixed 실측 2026-09-12: +2.06 -> +0.54 중단)
                    ram = {"id": lad_id, "front": _s + _lo["length"], "t0": t,
                           "s0": station, "sg0": signed - off_cmd, "prog_t": t, "prog_s": station,
                           "log_off": _off0, "log_t": t}
                    print("!! 교착 %.0f초 - 4단계 관통 시도 (대상 id=%d, 항목 14 -6 감수)"
                          % (lad_t, lad_id))
                    print("!!   %s %.1fx%.1f m, 앞범퍼 station %.1f 까지 %.1f m/s"
                          % (_lo["kind"], _lo["length"], _lo["width"], ram["front"], RAM_V))
                    lad_t, lad_id, lad_said1 = 0.0, None, False

        # ---- 단계 A: 회피 예비 판정 (관측 전용, 제어에 안 쓴다) ----
        _ok, _why, _tid = avoid_probe(state["objects"], x, y, h, v, idx, station,
                                      sig_id, sig_st, t, off_cmd)
        if _ok:
            if avoid_ok_since is None:
                avoid_ok_since = t
            _held = t - avoid_ok_since
            avoid_note = " [회피가능 %.1fs]" % _held
            if _held >= AVOID_OBS and t - avoid_ok_said > 3.0:
                avoid_ok_said = t
                print("** 지금이라면 회피를 시작했을 것 (%.1fs 연속) - %s" % (_held, _why))
                print("**   station %.0f, v %.1f m/s. 제어는 그대로 간다 (관측 전용)."
                      % (station, v))
        else:
            avoid_ok_since = None
            avoid_note = (" [회피불가 %s]" % _why) if _why else ""
            if _why and t - avoid_said > 5.0:
                avoid_said = t
                print("-- 회피 후보 있으나 안 됨: %s (station %.0f, v %.1f)"
                      % (_why, station, v))

        # ---- 단계 B: 발동과 복귀 ----
        if MULTI:
            # ---- 다차로 계획 모드 (2026-09-12). 옛 분기 둘은 아래 elif 그대로다 ----
            _row = lane_at(station)
            # 안전망: 오프셋을 같은 방향 주행차로 묶음 안으로 자른다 (중앙선·보도 밖 금지).
            # 오프셋 0 은 경로 그 자체라 손대지 않는다 (경로는 생성기가 차로 안에 그렸다).
            if off_tgt != 0.0:
                off_tgt = clamp_offset(_row, off_tgt)
            if off_cmd != 0.0:
                off_cmd = clamp_offset(_row, off_cmd)
            _settled_now = (abs(off_cmd - off_tgt) <= OFF_SETTLED
                            and abs(signed - off_cmd) <= OFF_ARRIVE)
            _settled = _settled_now and abs(off_cmd) > OFF_SETTLED
            if (_ok and PLAN and avoid_ok_since is not None and ram is None and ram_halt is None
                    and t - avoid_ok_since >= AVOID_OBS and station >= avoid_lock_until
                    and _settled_now and PLAN["r"] != PLAN_STATE["r"]):
                _new = clamp_offset(_row, PLAN["off"])
                _mode = PLAN["mode"]
                print("** 회피 시작(다차로): 차로 %+d -> %+d, 오프셋 %+.2f -> %+.2f [%s 기동%s]"
                      " (station %.0f, v %.1f m/s, 대상 id=%s, 실선 %d개) 빈 거리 %s"
                      % (PLAN_STATE["r"], PLAN["r"], off_cmd, _new,
                         {"cruise": "순항", "slow": "저속 %.1f m/s" % SLOW_V_CAP,
                          "standoff": "정지"}[_mode],
                         "" if _mode == "cruise" else " - 램프 %.2f, 목표점은 램프 선 위" % OFF_SLOPE_SLOW,
                         station, v, _tid, PLAN["solids"], PLAN["free_txt"]))
                if PLAN["solids"]:
                    print("!!   실선을 넘는 계획이다 - 갈 데가 없어 감수한다 (항목 6 위험)")
                avoid_side_sign = 1 if _new > off_cmd else -1
                off_tgt, avoid_target_id, PLAN_STATE["r"] = _new, _tid, PLAN["r"]
                PLAN_STATE["k_abs"] = None
                off_slow = _mode != "cruise"
                avoid_sec_cur = None
                if PLAN["r"] == 0:
                    avoid_lock_until = station + OFF_LOCK
            elif off_tgt != 0.0 or off_cmd != 0.0:
                if _row is None or _row["junction"] or not _row["cs"]:
                    if t - avoid_said_b > 3.0:
                        avoid_said_b = t
                        print("!! 오프셋 유지 중 차로 확인 불가 (%s, station %.0f, 오프셋 %+.2f)"
                              % ("표 없음" if _row is None else "교차로", station, off_cmd))
                else:
                    # 절대 차로 추종 모드: 경로가 앞에서 내 차로로 옮겨 오는 경우(종료 차로 맞춤 구간)에
                    # 켜진다. r 을 매 프레임 '내 절대 차로 - 경로 차로' 로 다시 재서, 경로가 내 차로에
                    # 오면 r=0 이 되어 오프셋이 자연히 0 이 된다.
                    if PLAN_STATE.get("k_abs") is not None:
                        _r_now = PLAN_STATE["k_abs"] - (int(_row["my_lane"]) - 1)
                        if _r_now != PLAN_STATE["r"]:
                            PLAN_STATE["r"] = _r_now
                            if _r_now == 0:
                                print("** 경로가 내 차로로 왔다 - 오프셋 해제 (station %.0f, 오프셋 %+.2f)" % (station, off_cmd))
                                off_tgt, avoid_target_id, PLAN_STATE["k_abs"] = 0.0, None, None
                                avoid_lock_until = station + OFF_LOCK
                    _k = PLAN_STATE["r"] + int(_row["my_lane"]) - 1
                    if _settled:
                        # 자리 잡은 뒤에는 저속 게인을 끈다 - Ld 4.0 으로 순항하면 안 된다.
                        # 복귀 램프는 순항 기울기로 돈다 (아래 마감 계산도 그 전제다).
                        off_slow = False
                        if off_tgt != 0.0 and 0 <= _k < len(_row["cs"]):
                            off_tgt = clamp_offset(_row, _row["cs"][_k])   # 차로 중심이 station 따라 움직인다
                    _ramp = max(abs(off_cmd), abs(off_tgt)) / OFF_SLOPE
                    _ja = _row["junc_ahead"]
                    _left = None if _ja is None else _ja - max(_ramp, OFF_RAMP_REAL) - OFF_RET_MARGIN
                    if off_tgt != 0.0 and _left is not None and _left <= 0.0 and PLAN_STATE.get("k_abs") is None:
                        # 마감 복귀. 원래 차로가 막혀 있어도 간다 - 오프셋을 든 채 교차로에
                        # 들어가는 것이 더 나쁘다 (옛 분기의 주석과 같은 근거).
                        # 예외: 경로가 교차로 전에 **내 차로로 옮겨 오면** 돌아갈 필요가 없다 (종료 차로
                        # 맞춤 구간. mixed 실측 2026-09-12: 종료 차로에 이미 있는데 막힌 경로 차로로
                        # 돌아가 관통했다). 그때는 절대 차로 추종으로 바꿔 경로가 오기를 기다린다.
                        _fr = lane_free(state["objects"], idx, station, _row, (x, y, h))
                        _row_j = lane_at(station + _ja - 1.0)
                        _k_abs = PLAN_STATE["r"] + int(_row["my_lane"]) - 1
                        _same_n = (_row_j is not None and _row_j["my_lane"] and _row_j["n_lanes"] == _row["n_lanes"])
                        if (_same_n and int(_row_j["my_lane"]) - 1 == _k_abs
                                and _fr is not None and 0 in _fr and _fr[0][0] < _ja
                                and _fr.get(PLAN_STATE["r"], [0])[0] >= _ja):
                            print("** 마감 복귀 생략(다차로): 경로가 교차로 전에 내 차로(우측부터 %d번째)로 온다, 경로 차로는 %.0f m 앞이 막힘"
                                  " (station %.0f, 오프셋 %+.2f)" % (_k_abs + 1, _fr[0][0], station, off_cmd))
                            PLAN_STATE["k_abs"] = _k_abs
                        else:
                            print("** 회피 복귀 시작(다차로): 교차로 %.0f m 앞 마감 (station %.0f, 오프셋 %+.2f) 빈 거리 %s"
                                  % (_ja, station, off_cmd, free_text(_fr) if _fr else "-"))
                            off_tgt, avoid_target_id, PLAN_STATE["r"] = 0.0, None, 0
                            off_slow = False
                            avoid_lock_until = station + OFF_LOCK
                    elif off_tgt != 0.0 and _settled and t - avoid_said_b > 0.5:
                        # 조기 복귀: 원래 차로가 관측 상한까지 비었고 지나갈 차로도 비었다.
                        # 옛 방식은 마감까지 옆 차로에 머물렀는데, 두 칸 밖에서 마감 복귀는
                        # 47 m 가 들어 그 사이 새 차가 끼면 갇힌다. 비었을 때 돌아온다.
                        avoid_said_b = t
                        _fr = lane_free(state["objects"], idx, station, _row, (x, y, h))
                        if _fr is not None and 0 in _fr and _fr[0][0] >= RETURN_FREE:
                            _pr, _pw = plan_lane(_fr, _row, station, PLAN_STATE["r"], OFF_SLOPE, v,
                                                 want_gain=False)
                            # 실선을 넘어야 돌아갈 수 있으면 마감이 급하지 않은 한 기다린다 -
                            # 실선은 보통 몇십 m 뒤에 점선으로 바뀐다 (road 429: 80~125 만 실선).
                            if (_pr is not None and _pr["r"] == 0 and _pr["solids"]
                                    and (_left is None or _left > RETURN_SOLID_WAIT)):
                                _pr = None
                            if _pr is not None and _pr["r"] == 0:
                                print("** 회피 복귀 시작(다차로): 원래 차로 %.0f m 비었다 (station %.0f,"
                                      " 오프셋 %+.2f, 실선 %d개) 빈 거리 %s"
                                      % (_fr[0][0], station, off_cmd, _pr["solids"], free_text(_fr)))
                                off_tgt, avoid_target_id, PLAN_STATE["r"] = 0.0, None, 0
                                PLAN_STATE["k_abs"] = None
                                off_slow = False
                                avoid_lock_until = station + OFF_LOCK
        elif off_tgt == 0.0 and off_cmd == 0.0 and _ok and avoid_ok_since is not None \
                and ram is None and ram_halt is None \
                and t - avoid_ok_since >= AVOID_OBS and station >= avoid_lock_until:
            _side = avoid_offset(station,
                                 OFF_SLOPE_SLOW if v < CREEP else OFF_SLOPE)
            if _side is None:
                if t - avoid_said_b > 5.0:
                    avoid_said_b = t
                    print("-- 회피 조건은 섰으나 나갈 차로가 없다 (station %.0f) - %s"
                          % (station, avoid_offset_why(
                              station, OFF_SLOPE_SLOW if v < CREEP else OFF_SLOPE)))
            else:
                avoid_sec_cur, avoid_side_sign, _mag = _side
                _nm = "좌" if avoid_side_sign > 0 else "우"
                off_tgt, avoid_target_id = avoid_side_sign * _mag, _tid
                # 서 있다가 나가는 기동이면 저속 게인으로 바꾼다. 순항 기울기(0.135)
                # 로는 크립 속도에서 램프가 88 m 라 standoff 안에 못 끝난다.
                off_slow = v < CREEP
                print("** 회피 시작: %s 로 %.2f m (station %.0f, v %.1f m/s, 대상 id=%s)%s"
                      % (_nm, abs(off_tgt), station, v, avoid_target_id,
                         " [정지 기동 - Ld %.1f 고정, 램프 %.2f]"
                         % (LD_FLOOR, OFF_SLOPE_SLOW) if off_slow else ""))
                print("**   구간 %.1f~%.1f, 복귀 %s"
                      % (avoid_sec_cur["start"], avoid_sec_cur["end"],
                         ("마감 %.1f" % avoid_sec_cur["return_by"])
                         if sec_needs_return(avoid_sec_cur) else "안 함"))
        elif off_tgt != 0.0 or off_cmd != 0.0:
            _row = lane_at(station)
            # 구간은 매 프레임 다시 본다. 발동 때 박아두면 구간을 벗어난 것을 모른다
            # (구간 ① 끝 76.11 과 구간 ② 시작 126.45 사이 50 m 가 어느 구간도 아니다).
            _sec_now = avoid_sec(station)
            if _sec_now is not None:
                avoid_sec_cur = _sec_now
            # 램프가 도는 동안에는 정의상 목표 차로 밖이고, 원래 차로의 물체도 아직
            # 통로 안이다. 그때 물으면 발동과 복귀가 매 프레임 뒤집힌다 (실측: station
            # 1047~1054 에서 8회 반복). 자리 잡은 뒤에만 묻는다.
            # '자리 잡았다' 는 지령이 목표에 닿은 것만으로는 부족하다 - 차가 실제로
            # 따라와 있어야 한다. 그래서 signed 까지 본다.
            _settled = (abs(off_cmd - off_tgt) <= OFF_SETTLED
                        and abs(off_cmd) > OFF_SETTLED
                        and abs(signed - off_cmd) <= OFF_ARRIVE)
            # 차로 폭이 변하면 목표도 따라간다 (road 418 에서 lane_w 2.07 -> 1.21).
            # **자리 잡은 뒤에만** 한다. 램프 중에 목표를 움직이면 차가 목표를 쫓는
            # 추격전이 되고, 목표가 줄어드는 방향이면 영영 도달하지 못한다.
            # (실측 2026-09-11, 순항 5.0: off_tgt 가 +3.09 -> 0.00 까지 되감겼다)
            if (_row is not None and avoid_sec_cur is not None and off_tgt != 0.0
                    and avoid_side_sign != 0 and _settled):
                _dt = side_ok(_row, avoid_side_sign)
                if _dt is not None:
                    off_tgt = avoid_side_sign * min(max(_dt, avoid_sec_cur["off_min"]),
                                                    avoid_sec_cur["off_max"], OFF_MAX)

            _lw = _row["lane_w"] if _row else None
            # 복귀를 시작해야 하는 마감. 근거가 둘이고, 필요 거리가 서로 다르다.
            #  (a) 구간의 return_by - 구간 끝 다음이 교차로일 때만.
            #  (b) 앞의 교차로 - 오프셋을 든 채 교차로에 들어가면 안 된다.
            # 예전에는 (a) 하나뿐인데다 _sec_now 에 매여 있어서, 구간을 벗어난 뒤
            # 경계가 broken 이면 위의 어느 가지에도 안 걸리고 오프셋을 든 채 교차로로
            # 들어갔다. junc_ahead 는 구간 밖에서도 행에 있으므로 (b) 는 소속과 무관하다.
            # 필요 거리: (a) 는 return_by 가 이미 end - 23.7 이라 램프 하나만큼 여유가
            # 안에 들어 있다. (b) 는 그런 여유가 없으므로 실측 램프(OFF_RAMP_REAL)를
            # 바닥으로 깐다.
            # 이 코스에서 (b) 는 정상 주행 중에는 한 번도 먼저 걸리지 않는다 - 복귀가
            # 필요한 구간 넷은 전부 end 가 교차로 입구라 (a) 가 30~50 m 먼저 걸린다.
            # 즉 관측 가능한 변화가 없다. (b) 는 앞 가지에서 복귀가 막혀 오프셋을 든 채
            # 구간을 벗어난 경우의 안전망이다. [확인됨](2026-09-11, lanes/avoid.csv 전수)
            _ramp = max(abs(off_cmd), abs(off_tgt)) / _slope_now
            _due = None                          # (사유, 마감까지 남은 m, 짧은 이름)
            if avoid_sec_cur is not None and sec_needs_return(avoid_sec_cur):
                _due = ("복귀 마감 %.1f" % avoid_sec_cur["return_by"],
                        avoid_sec_cur["return_by"] - station - _ramp - OFF_RET_MARGIN,
                        "구간 마감")
            _ja = _row["junc_ahead"] if _row is not None else None
            if _ja is not None:
                _left = _ja - max(_ramp, OFF_RAMP_REAL) - OFF_RET_MARGIN
                if _due is None or _left < _due[1]:
                    _due = ("교차로 %.0f m 앞" % _ja, _left, "교차로 마감")
            _in, _lo_b, _hi_b = (lane_span_ok(_row, signed, avoid_side_sign)
                                 if _settled else (None, None, None))
            _back_ok, _back_why, _back_blk = path_lane_ok(
                _row, idx, station, state["objects"], avoid_side_sign, signed)

            def _go_back(reason):
                """복귀는 확인된 경우에만. 못 하면 사유를 갈라 알리고 유지한다.

                세 갈래를 구분해 찍는다 - 예전에는 전부 '복귀 불가' 한 줄이라
                사후에 '머물러도 되는 상태' 와 '갇힌 상태' 가 구분되지 않았다."""
                global off_tgt, avoid_target_id, avoid_said_b, avoid_lock_until
                if off_tgt == 0.0:
                    return                                  # 이미 복귀 중이다
                if _back_ok:
                    _solid = side_ok(_row, avoid_side_sign) is None
                    print("%s 회피 복귀 시작: %s%s (station %.0f, 오프셋 %+.2f)"
                          % ("!!" if _solid else "**", reason,
                             " [실선을 넘어 복귀 - 항목 6 위험 감수]" if _solid else "",
                             station, off_cmd))
                    off_tgt, avoid_target_id = 0.0, None
                    avoid_lock_until = station + OFF_LOCK
                elif t - avoid_said_b > 3.0:
                    avoid_said_b = t
                    _stay = _back_why.startswith("머물러도 된다")
                    print("%s %s - %s (station %.0f, 오프셋 %+.2f)"
                          % ("--" if _stay else "!!", reason,
                             _back_why if _stay else ("복귀 불가: " + _back_why),
                             station, off_cmd))

            if _row is None or _row["junction"]:
                if t - avoid_said_b > 3.0:
                    avoid_said_b = t
                    print("!! 오프셋 유지 중 차로 확인 불가 (%s, station %.0f, 오프셋 %+.2f)"
                          % ("표 없음" if _row is None else "교차로", station, off_cmd))
            elif _in is False:
                _go_back("오프셋 위치가 주행 차로 밖 (횡 %+.2f, 허용 %.2f~%.2f)"
                         % (signed, _lo_b, _hi_b))
            elif _lw is not None and _lw < OFF_KEEP_W:
                # 자기 차로가 차폭보다 좁다 = 테이퍼로 소멸 중이다. 돌아갈 자리가 없다.
                if t - avoid_said_b > 5.0:
                    avoid_said_b = t
                    print("-- 복귀 보류: 자기 차로가 %.2f m (차폭 1.886) - 합류 구간 (station %.0f)"
                          % (_lw, station))
            elif _ok and _settled:
                # 오프셋을 든 채로 또 막혔다. 더 나갈 차로는 표에 없다(옆 이웃은 하나씩만).
                # 원래 차로를 막던 물체는 이미 지나쳤으므로 그쪽 앞은 비었을 수 있다.
                _go_back("옆 차로도 막혔다")
            elif side_ok(_row, avoid_side_sign) is None:
                _go_back("오프셋 유지 근거 없음 (경계 %s)"
                         % ((_row["left_mark"] if avoid_side_sign > 0
                             else _row["right_mark"]) or "없음"))
            elif _due is None:
                if t - avoid_said_b > 10.0:
                    avoid_said_b = t
                    print("-- 복귀 안 함(앞에 교차로가 없고 구간 끝 다음도 교차로가 아니다)"
                          " - 오프셋 유지 (station %.0f)" % station)
            elif off_tgt != 0.0 and _due[1] <= 0.0:
                # 마감 복귀는 _back_ok 가 False 여도 간다. 다만 '몰랐다' 와 '알고 갔다'
                # 를 로그로 가른다. 돌아갈 자리에 차가 있는 것과 오프셋을 든 채 교차로에
                # 들어가는 것을 비교하면 후자가 회복 불가다 - 교차로 안에서는 lane_at 이
                # junction=1 만 주어 복귀 가지가 통째로 막히고(위 첫 가지), 빠져나온 뒤에는
                # 차로 구성이 달라져 있어 오프셋의 근거가 사라진다. 앞차 쪽은 종방향
                # 로직이 그대로 살아 있다 - 통로 판정이 abs(d_o - off_cmd) 라 off_cmd 가
                # 줄어드는 동안 그 차가 통로에 들어오고 lead_min_gap() 앞에서 선다.
                # 서는 것은 회복 가능한 상태고, 교차로 이탈은 아니다.
                if _back_blk is not None:
                    print("!! %s으로 복귀하나 원래 차로 %.0f m 앞에 %s"
                          " (station %.0f, 오프셋 %+.2f)"
                          % (_due[2], _back_blk[0], _back_blk[1], station, off_cmd))
                print("** 회피 복귀 시작: %s (station %.0f, 오프셋 %+.2f)"
                      % (_due[0], station, off_cmd))
                off_tgt, avoid_target_id = 0.0, None
                avoid_lock_until = station + OFF_LOCK
        # (7) 회피 대상과의 실제 이격. 통로 판정은 경로 기준 횡거리라 '몇 m 스쳤나'
        # 를 못 준다. 설계 여유가 SIDE_MARGIN 0.30 뿐이므로 직접 재 둔다.
        if avoid_target_id is not None and (off_cmd != 0.0 or off_tgt != 0.0):
            for o in state["objects"]:
                if o["id"] != avoid_target_id:
                    continue
                _cl = rect_clear(x, y, h, o)
                if clear_min is None or _cl < clear_min:
                    clear_min, clear_min_at = _cl, station
                    if _cl < SIDE_MARGIN:
                        print("!! [이격] 대상 id=%d 와 %.3f m - 설계 여유 %.2f 미만"
                              " (station %.0f, 오프셋 %+.2f)"
                              % (o["id"], _cl, SIDE_MARGIN, station, off_cmd))
                break
        if off_cmd == 0.0 and off_tgt == 0.0:
            if clear_min is not None:
                # (8) 기동이 끝났다. 최소 이격과 끝난 자리를 남긴다 - '돌아왔는가' 는
                # 위 복귀 로그가 답하고, 여기서는 얼마나 스쳤는지만 확정한다.
                print("== [이격] 기동 최소 이격 %.3f m (station %.0f), 지금 station %.0f"
                      % (clear_min, clear_min_at, station))
                clear_min, clear_min_at = None, None
            off_slow = False            # 완전히 돌아왔으면 순항 게인으로 되돌린다
        else:
            avoid_note = " [오프셋 %+.2f->%+.2f m%s]" % (
                off_cmd, off_tgt, " 저속" if off_slow else "")

        # ---- 4단계 관통 실행과 감시 ----
        if ram is not None and ram_halt is None:
            v_t = min(v_t, RAM_V)
            if station - DIST_REAR >= ram["front"] + RAM_CLEAR:
                print("!! 4단계 완료 - 대상 통과, 정상 주행 복귀 (id=%d, %.1f s, station %.1f)"
                      % (ram["id"], t - ram["t0"], station))
                ram_done.add(ram["id"])
                ram = None
            else:
                if station > ram["prog_s"] + 0.5:
                    ram["prog_s"], ram["prog_t"] = station, t
                elif t - ram["prog_t"] > RAM_STALL:
                    ram_halt = "진전 없음 %.0f s (station %.1f)" % (RAM_STALL, station)
                if abs((signed - off_cmd) - ram["sg0"]) >= RAM_LAT_JUMP:
                    ram_halt = "경로 횡거리 급변 %+.2f -> %+.2f m" % (ram["sg0"], signed - off_cmd)
                if ram["log_off"] is not None and t - ram["log_t"] >= 1.0:
                    ram["log_t"] = t
                    _hit, ram["log_off"] = respawn_logged(ram["log_off"])
                    if _hit:
                        ram_halt = "[RESPAWN] 플러그인 로그"
        if ram_halt is not None:
            if ram is not None:
                ram_tries[ram["id"]] = ram_tries.get(ram["id"], 0) + 1
                _again = ram_tries[ram["id"]] < RAM_RETRY_MAX
                print("!! 4단계 중단 - %s. %s (대상 id=%d, 시도 %d/%d)"
                      % (ram_halt, ("%.0f초 서 있다가 사다리를 다시 돌린다" % RAM_RETRY_WAIT) if _again
                         else "그 자리에 선다", ram["id"], ram_tries[ram["id"]], RAM_RETRY_MAX))
                if not _again:
                    ram_done.add(ram["id"])
                ram, ram_halt_t = None, t
            v_t = 0.0
            # 중단은 영구가 아니다 - 예전에는 한 번 걸리면 영원히 서서 완주가 막혔다 (mixed 실측
            # 2026-09-12: 이미 지난 차 앞에서 정지). 잠깐 선 뒤 풀면 앞차 로직 -> 사다리가 다시 돈다.
            if ram_halt_t is not None and t - ram_halt_t >= RAM_RETRY_WAIT:
                print("-- 4단계 중단 해제 - 정상 로직으로 돌아간다 (station %.0f)" % station)
                ram_halt, ram_halt_t = None, None
        accel = KP_SPEED * (v_t - v)
        if v_t < v:                            # 감속이 필요하면 더 단호하게
            accel = 1.8 * (v_t - v)
        if v_t <= CREEP:
            # 이 아래는 정지로 본다. 0.05 로 잡았더니 앞차 6 m 뒤에서 목표속도가
            # 0.00 <-> 0.16 을 오가며 차가 조금씩 기어나갔다. CREEP(0.3) 로 올려 잡는다.
            accel = DEC_MAX                    # 정지 유지

        # ---- 방향지시등 ----
        # 미리 계산한 구간에 들어와 있으면 켠다. 겹치면 먼저 시작한 것을 쓴다.
        signal = 0
        for on_s, off_s, sg in turns:
            if on_s <= station <= off_s:
                signal = sg
                break
        # 차로 변경은 turn.csv 가 못 잡는다(45도 임계). 오프셋을 넣거나 되돌리는 동안
        # 강제로 켠다. 진입 자체가 순항 7.9 m/s 에서 23.7 m ≈ 3.0초라 규정(3초)을 채운다.
        # 회전 구간이면 회전 지시등이 우선이다. 오프셋 복귀는 회전과 반대 방향일 수
        # 있다 - 구간 ③ 은 우측 오프셋에서 복귀하면 좌(+)인데 회전 ① 은 우(2)다.
        # 겹치는 구간이 358.4~359.4 (1.0 m, 0.13초) 로 계산됐다. [확인됨 2026-09-11]
        if signal == 0 and off_cmd != off_tgt:
            signal = 1 if (off_tgt - off_cmd) > 0 else 2
        st, ac = send(steer, accel, signal)
        sig_txt = {0: "-", 1: "좌", 2: "우"}.get(signal, "?")
        if CTRL_LOG:
            CTRL_LOG.write("%.2f,%.4f,%.3f,%d\n" % (station, st, ac, signal))

        if t - last_log > 1.0:
            last_log = t
            # 슬롯 포화 - 이 너머는 안 보인다 (probe_obj 에는 있고 주행 코드엔 없었다)
            if len(state["objects"]) >= OBJ_COUNT:
                print("!! 슬롯 포화 %d/%d - 더 먼 물체는 배열에 없다"
                      % (len(state["objects"]), OBJ_COUNT))
            # 경로를 침범한 정적 물체. 감속하지 않는다 - 기록만 한다.
            # kind()=="장애물" 은 보행자/선행차 어느 분기에도 안 걸리므로
            # 지금 코드는 이걸 보고도 그냥 지나간다. 그 사실을 눈에 보이게 한다.
            for o in state["objects"]:
                if o["kind"] != "장애물" or is_static(o["id"]) is not True:
                    continue
                s_o, d_o = project_on_path(o["x"], o["y"], idx)
                if s_o is None or not (0.0 < s_o - station < 60.0):
                    continue
                if abs(d_o) <= corridor(o, LEAD_HALF_W):
                    print("!! 정적물 id=%d %.0fm 앞 통로 안 (횡 %.1fm, %.2fx%.2fx%.2f)"
                          " - 현재 감속하지 않는다"
                          % (o["id"], s_o - station, abs(d_o),
                             o["length"], o["width"], o["height"]))
            names = {0: "소등", 1: "적", 2: "황", 3: "녹", 4: "좌", 5: "녹살", 6: "점멸"}
            objs = state["objects"]
            near = ",".join("%s%.0fm" % (o["kind"], math.hypot(o["x"]-x, o["y"]-y))
                            for o in objs[:3]) or "-"
            print("  %6.0fm | v %5.2f→%5.2f | R %6s | Ld %4.1f | 조향 %+.3f | 횡오차 %4.2f m | 지시등 %s | 신호 %s(id=%d)%s | 주변 %d: %s"
                  % (path[idx][2], v, v_t,
                     ("%.0f" % R_here) if R_here is not None else "-",
                     Ld, st, lateral, sig_txt,
                     names.get(state["sig_state"], "?" ), state["sig_id"],
                     cam_note + tl_note + ped_note + lead_note + avoid_note,
                     len(objs), near))
        time.sleep(0.02)
except net.ConnectionLost as e:
    print("\n!! %s" % e)
    print("!!   VTD 가 살아 있는지 확인하고 같은 명령으로 다시 띄우면 이 지점에서 이어간다.")
    print("!!   시나리오는 리로드하지 말 것 - Ego 가 출발점으로 돌아간다.")
except KeyboardInterrupt:
    print("\n사용자 중단 - 제동")
    for _ in range(50):
        try: send(0.0, DEC_MAX)
        except OSError: break
        time.sleep(0.02)
finally:
    if cam is not None:
        cam.stop()
    s.close()
    if LOG_FILE:
        LOG_FILE.close()
        print("패킷 원본 %.1f MB 기록: %s" % (_os.path.getsize(LOG_PATH) / 1e6, LOG_PATH))
    if CTRL_LOG:
        CTRL_LOG.close()
        print("제어값 기록: %s.ctrl.csv" % LOG_PATH)
    print("종료 (총 %.0f초)" % (time.time()-t_start))

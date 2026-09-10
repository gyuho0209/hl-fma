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

def _pick(suffix, fallback, what):
    own = _base + suffix
    if _os.path.exists(own):
        return own
    fb = paths.data(fallback)
    print("!! %s 자료가 이 경로 전용이 아니다: %s 없음 -> %s 로 대체" % (what, _os.path.basename(own), fallback))
    print("!!   station 으로만 맞추므로 경로가 다르면 엉뚱한 지점을 가리킨다.")
    print("!!   만들려면: ./bin/vtd %s %s %s" % (
        "make_route_stops" if suffix == ".stops.csv" else "route_curvature",
        _os.path.basename(CSV_PATH), _os.path.basename(own)))
    return fb

STOPS_CSV = _pick(".stops.csv", "route_stops.csv", "정지선")
CURV_CSV  = _pick(".curv.csv",  "route_curvature.csv", "도로 곡률")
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
GOAL_TOL    = 6.0      # m, 종점 도달 판정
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
STOP_BEFORE = 3.0      # m, 정지선 앞 이만큼 여유를 두고 선다
                       #    (너무 가까이 가면 신호 관할 구간을 벗어나 id=0 이 된다)
PASSED_MARGIN = 3.0    # m, 정지선을 이만큼 지나면 '통과' 로 본다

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
PED_STOP_GAP = 4.0     # m, 보행자 앞 이만큼 남기고 선다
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
LEAD_MIN_GAP  = 6.0    # m, 정지 시 최소 차간 (중심 간 거리 기준. 앞뒤 반길이 합 약 4.6 m 포함)
LEAD_BRAKE    = 2.5    # m/s^2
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
AVOID_DECIDE   = AVOID_LANE_LON + LEAD_MIN_GAP   # m, 이보다 가까워지면 이미 늦다
AVOID_OBS      = 1.0    # s, 조건이 이만큼 연속 유지돼야 판정한다.
                        #    is_static() 은 이걸 대신하지 못한다 - 처음 본 순간
                        #    max_speed=0 이라 바로 True 를 돌려주므로, 방금 배열에
                        #    나타난 물체를 거르는 것은 이 조건뿐이다. 20 Hz 에서
                        #    20프레임이면 움직임 판별에 충분해 2.0 -> 1.0 으로 줄였다.
                        #    2.0 이면 발동 창이 좁아 재현성이 없었다 (실측: 같은 배치의
                        #    AvA1 을 한 주행에서는 잡고 다음 주행에서는 놓쳤다)
AVOID_CHAIN    = 12.0   # m, 정지 차량을 한 줄로 묶는 간격 (LEAD_MIN_GAP 의 2배)
AVOID_STOPLINE = 50.0   # m, 줄 맨 앞 차 앞 이 안에 신호 정지선이 있으면 금지.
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
GREEN_WAIT = 3.0       # s, 녹색이 된 뒤 이만큼 지나도 줄 머리가 안 움직이면 신호
                       #    대기가 아니라 장애물이다. 안내문 항목 8 이 '정지선 30 m
                       #    이내 이유 없는 정차 5초 이상' 이라 판정+기동이 5초 안에
                       #    시작돼야 한다.
OFF_RAMP_REAL = 36.0   # m, 오프셋 기동이 실제로 끝나는 거리 (실물 실측: v=3.0 에서
                       #    35 m, v=5.0 에서 36 m)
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
stops = [] if IGNORE_TL else load_stops(STOPS_CSV)
curv  = [] if NO_CURV else load_curv(CURV_CSV)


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
    out = [{"station": float(r["station"]),
            "junction": r.get("junction", "") == "1",
            "n_lanes": num(r.get("n_lanes")), "my_lane": num(r.get("my_lane")),
            "lane_w": num(r.get("lane_w")),
            "junc_ahead": num(r.get("junc_ahead")),
            "left_t": num(r.get("left_t")), "right_t": num(r.get("right_t")),
            "left_dt": num(r.get("left_dt")), "left_mark": r.get("left_mark", ""),
            "right_dt": num(r.get("right_dt")), "right_mark": r.get("right_mark", "")}
           for r in rows]
    out.sort(key=lambda z: z["station"])
    print("차로 표 %d점 로드 (횡오프셋 회피 사용 가능)" % len(out))
    return out


lanes = load_lanes(LANES_CSV)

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


def avoid_offset(st):
    """(구간, 부호, 크기) 또는 None. 방향은 구간표가 정한다.

    필요한 여유가 구간마다 다르다.
      복귀해야 하는 구간(end 다음이 교차로) -> 나가고(L) 지나고 돌아올(L) 여유
      복귀 안 하는 구간                      -> 나갈(L) 여유만
    """
    sec = avoid_sec(st)
    if sec is None:
        return None
    row = lane_at(st)
    if row is None or row["junction"]:
        return None
    dt = side_ok(row, sec["side"])
    if dt is None:
        return None
    mag = min(max(dt, sec["off_min"]), sec["off_max"], OFF_MAX)
    lane_change = mag / OFF_SLOPE
    if sec_needs_return(sec):
        if st + 2.0*lane_change + OFF_PASS > sec["return_by"]:
            return None
    else:
        if st + lane_change + OFF_PASS > sec["end"]:
            return None
    return sec, sec["side"], mag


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
      % (len(path), path[0][0], path[0][1], path[-1][0], path[-1][1]))
print("정지선 %d곳 로드  (신호 처리 %s)" % (len(stops), "끔" if IGNORE_TL else "켬"))
print("방향지시등 %d곳 로드 (좌 %d / 우 %d)"
      % (len(turns), sum(1 for t in turns if t[2] == 1),
         sum(1 for t in turns if t[2] == 2)))
print("도로 곡률 %d점 로드  (%s)" % (len(curv), "경로 폴리라인 곡률 사용" if NO_CURV else "xodr 도로 곡률 참고"))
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


def avoid_probe(objs, x, y, h, v, idx, station, sig_id, sig_st, now, off=0.0):
    """단계 A - '지금 회피를 시작할 수 있는 상황인가'. 제어에 안 쓴다.

    (가능?, 사유) 를 돌려준다. 사유는 왜 되는지/안 되는지를 사람이 읽을 문장이다.
    후보 자체가 없으면 사유를 비워서 조용히 있는다."""
    # 1) 통로 안에 서 있는 차들을 경로상 거리 순으로 모은다
    stalled = []
    for o in objs:
        if o["kind"] != "차량":
            continue
        s_o, d_o = project_on_path(o["x"], o["y"], idx)
        if s_o is None:
            continue
        # 복귀 판정용. project_on_path 는 앞쪽 70점만 보므로 지나친 뒤에는 못 찾는다.
        # 마지막으로 본 station 을 남겨 두면 그 값으로 '지나쳤는가' 를 셀 수 있다.
        # 자차 좌표계로 앞에 있을 때만 갱신한다. project_on_path 는 앞쪽 70점만 보므로
        # 지나친 차도 앞쪽 어딘가에 투영돼 station 이 계속 커진다. 그러면 '지나쳤는가'
        # 판정이 영원히 성립하지 않는다 (2026-09-11 시험에서 복귀 실패로 드러남).
        _r = OBJ_HIST.get(o["id"])
        if _r is not None and ego_frame(o, x, y, h)[0] > 0.0:
            _r["last_station"], _r["length"] = s_o, o["length"]
        if abs(d_o - off) > corridor(o, LEAD_HALF_W) or is_static(o["id"]) is not True:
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
        _sl = [t_ for t_ in stops if t_ > station]
        if _sl and _sl[0] - station < OFF_RAMP_REAL + OFF_STOPLINE_MARGIN:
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
    # 결정 시점을 이미 지났다
    if near_gap < AVOID_DECIDE:
        return False, "이미 %.0fm - 결정 시점(%.0fm) 지남" % (near_gap, AVOID_DECIDE), None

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
    t_lane = AVOID_LANE_LON / max(v, 1.0)
    need = AVOID_REAR_V * (t_lane + AVOID_REAR_HEAD)
    if need > AVOID_WATCH:
        return False, "필요 %.0fm > 관측 %.0fm (v %.1f m/s 로는 확인 불가)" % (
            need, AVOID_WATCH, v), None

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
stuck_since, stuck_last = None, 0.0     # 교착 감지
# 선행차 상태. '앞차가 안 보인다' 를 '비켜 줬다' 로 바로 번역하지 않기 위한 전부다.
lead_seen = None        # 마지막으로 통로 안에서 본 앞차 {"id", "gap"}
lead_lost_at = None     # 그 앞차가 배열에서 사라지기 시작한 시각
go_since = None         # 재출발 램프 시작 시각
blocked_static = False  # 앞차가 영구 정지로 확정됨 (횡방향 회피가 붙을 자리)
avoid_ok_since = None   # 단계 A 조건이 연속으로 성립하기 시작한 시각
avoid_ok_said = 0.0     # '가능' 출력 throttle
avoid_said = 0.0        # '불가' 출력 throttle
avoid_note = ""         # 1초 로그에 붙일 짧은 표시
off_cmd = 0.0           # 현재 지령 횡오프셋 [m] (+ 좌)
off_tgt = 0.0           # 목표 횡오프셋
off_last_t = None       # 램프 적분용
avoid_side_sign = 0     # +1 좌 / -1 우
avoid_target_id = None  # 지금 피하고 있는 물체
avoid_sec_cur = None    # 지금 들어가 있는 회피 구간
avoid_said_b = 0.0
avoid_lock_until = -1e9  # 이 station 을 넘어야 재발동한다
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

        dt = t - prev[2]
        if dt > 0.01:
            v = 0.7*v + 0.3*(math.hypot(x-prev[0], y-prev[1]) / dt)   # 위치 미분 + 평활
            prev = (x, y, t)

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
        if off_cmd != off_tgt:
            _step = OFF_SLOPE * v * _dt_off            # 시간이 아니라 주행거리 기준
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

        # 종점 도달?
        if math.hypot(path[-1][0]-x, path[-1][1]-y) < GOAL_TOL and idx > len(path)-5:
            print("종점 도달. 감속 정지."); 
            for _ in range(120):
                read_pose(); send(0.0, DEC_MAX); time.sleep(0.02)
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
        tgt = len(path)-1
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
                if sig_st in TL_RED or sig_st in TL_YELLOW:
                    if dist <= 0.8:
                        v_t = 0.0
                        tl_note = " [정지선 대기]"
                    else:
                        # 황색인데 이미 너무 가까우면 급제동 대신 통과 (딜레마 존)
                        need = v*v / (2.0*abs(DEC_MAX))
                        if sig_st in TL_YELLOW and dist < need:
                            commit_pass = ahead[0]      # 한 번 통과 결정하면 번복하지 않는다
                            tl_note = " [황색 통과]"
                        else:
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
        #   앞차가 서 있으면      -> 0 으로 수렴 (LEAD_MIN_GAP 뒤에 정지)
        # 앞차가 움직이면 v_t 는 매 프레임 vplan 에서 새로 시작하므로 저절로 풀린다
        # (계산: 앞차가 1.0 m/s 로 출발하면 0.26초 만에 자차가 움직인다). 그래서
        # 여기서 상태를 드는 이유는 재출발이 아니라 '안 보임' 을 구분하기 위해서다.
        lead_note = ""
        lead = None
        for o in state["objects"]:
            if o["kind"] != "차량":
                continue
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
            want = LEAD_MIN_GAP + LEAD_TIME_GAP * v
            v_t = min(v_t, math.sqrt(max(0.0, o_lead["speed"]**2 + 2.0*LEAD_BRAKE*(gap - want))))
            lead_note = " [앞차 %.0fm %.1fm/s]" % (gap, o_lead["speed"])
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
        # 남는 폭이 1.2 m 라 자차 1.886 m 가 물리적으로 못 지나간다(실측).
        # 지나가려면 옆 차로로 나가야 하고, 그건 별도 기능이다(proposal/ 우회 계획).
        # 그래서 여기서는 '신호 때문에 선 것'과 구분해 크게 알리기만 한다.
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
                print("!!   비켜주지 않으면 못 지나간다. 횡방향 회피는 구현돼 있지 않다.")
                print("!!   15분 제한이면 Ctrl+C 로 끊고 상황을 눈으로 확인할 것.")
        else:
            stuck_since = None
            if v > CREEP:
                blocked_static = False             # 다시 움직이기 시작했으면 해제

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
        if off_tgt == 0.0 and off_cmd == 0.0 and _ok and avoid_ok_since is not None \
                and t - avoid_ok_since >= AVOID_OBS and station >= avoid_lock_until:
            _side = avoid_offset(station)
            if _side is None:
                if t - avoid_said_b > 5.0:
                    avoid_said_b = t
                    print("-- 회피 조건은 섰으나 나갈 차로가 없다 (station %.0f)" % station)
            else:
                avoid_sec_cur, avoid_side_sign, _mag = _side
                _nm = "좌" if avoid_side_sign > 0 else "우"
                off_tgt, avoid_target_id = avoid_side_sign * _mag, _tid
                print("** 회피 시작: %s 로 %.2f m (station %.0f, v %.1f m/s, 대상 id=%s)"
                      % (_nm, abs(off_tgt), station, v, avoid_target_id))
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
            _ramp = max(abs(off_cmd), abs(off_tgt)) / OFF_SLOPE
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
                # 줄어드는 동안 그 차가 통로에 들어오고 LEAD_MIN_GAP 앞에서 선다.
                # 서는 것은 회복 가능한 상태고, 교차로 이탈은 아니다.
                if _back_blk is not None:
                    print("!! %s으로 복귀하나 원래 차로 %.0f m 앞에 %s"
                          " (station %.0f, 오프셋 %+.2f)"
                          % (_due[2], _back_blk[0], _back_blk[1], station, off_cmd))
                print("** 회피 복귀 시작: %s (station %.0f, 오프셋 %+.2f)"
                      % (_due[0], station, off_cmd))
                off_tgt, avoid_target_id = 0.0, None
                avoid_lock_until = station + OFF_LOCK
        if off_cmd != 0.0 or off_tgt != 0.0:
            avoid_note = " [오프셋 %+.2f->%+.2f m]" % (off_cmd, off_tgt)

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

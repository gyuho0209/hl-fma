# VTD 도구 모음 (00_HL_VTD / LivingLab)

터미널에서 이 폴더로 이동한 뒤 실행한다. (2026-08-27 폴더 재정리:
스크립트는 scripts/, 데이터 csv는 data/, 이 문서는 docs/ 에 있다.)

    cd ~/vtd_ws_claude

## 0. VTD 자체를 켜고 끄기 (GUI)

| 하고 싶은 것 | 누를 것 |
|---|---|
| VTD 실행 | 터미널에서 `cd ~/VIRES/VTD.2025.2/bin && ./vtdStart.sh -select` |
| 모듈 기동 (Traffic/IG 창 띄우기) | VtGui 툴바의 **체크(✓)** 버튼 |
| 시뮬레이션 시작 | 그 오른쪽 **재생(▶)** 버튼 |
| 일시정지 / 정지 | **⏸** / **⏹** |
| VTD 종료 | `~/VIRES/VTD.2025.2/Data/Setups/Current/Bin/stopTasks` |

## 1. 시나리오를 고친 뒤 반영하기

    scripts/reload_scenario.sh

주의: 시나리오 XML을 고친 뒤 **GUI의 ✓/▶만 눌러서는 반영되지 않는다.**
TaskControl이 예전 사본을 메모리에 들고 있기 때문에, 반드시 이 스크립트로
`LoadScenario`를 태워야 디스크에서 다시 읽는다.
실행 끝에 나오는 `ALL_EXT_PLAYERS: 1 / ALL_INT_PLAYERS: 1`이 정상 상태다
(Ego = external, New Player = internal).

다른 시나리오를 쓰려면: `scripts/reload_scenario.sh 파일이름.xml`

## 2. 카메라 시점 바꾸기

    scripts/view_chase.sh "New Player"        # 뒤에서 따라가는 시점 (기본 25m)
    scripts/view_chase.sh "New Player" 40     # 더 멀리서
    scripts/view_chase.sh "Ego"               # Ego 따라가기
    scripts/view_bird.sh  "New Player"        # 위에서 내려다보기 (기본 80m)

보기 좋은 창은 **mainRS_Broadcast** 다. `mainRS`는 참가자용 전방 카메라라서
렌더서피스에 `offsetXYZ="0 8 -1"`(좌 8m, 아래 1m) 오프셋이 박혀 있어
범퍼 밑에서 보는 것처럼 나온다. 넓게 보려면 mainRS_Broadcast 창을 쓸 것.

## 3. 지금 차들이 어디 있는지 보기

    scripts/status.sh

각 차량의 좌표, 속도, 누적 주행거리를 출력한다.

## 4. Ego를 직접 몰기 (참가자 인터페이스, TCP 9910)

    bin/vtd drive_ego                # 가속 1.5 m/s^2 직진 20초
    bin/vtd drive_ego 0.05 2.0 30    # 조향 0.05rad, 가속 2.0, 30초
    bin/vtd drive_ego 0 -3.0 5       # 감속

프로토콜 (headerless, little-endian):

    서버 -> 클라 : 1109 B  선두 24B = ego float x, y, z, h, p, r (관성좌표)
    클라 -> 서버 :    9 B  float steeringTgt[rad] + float accelTgt[m/s^2] + uint8 turnSignal(0/1/2)

제어값은 **연결이 유지되는 동안에만** 적용된다. 끊으면 0으로 돌아간다.
50Hz 정도로 계속 보내야 한다. NaN/inf는 무시된다.

## 5. 임의의 SCP 명령 보내기

    scripts/_scp.sh '<SimCtrl><Start/></SimCtrl>'
    scripts/_scp.sh '<SimCtrl><Pause/></SimCtrl>'

---

# Ego 자동 주행 (C -> B)

Ego는 이 셋업에서 `Control="external"` 이다. 즉 **VTD가 자동으로 몰아주지 않고,
참가자 프로그램이 TCP 9910으로 몰아야 한다.** New Player처럼 `internal`로 바꾸면
HLVTD 동역학 플러그인과 충돌해서 모든 차가 얼어붙으므로 절대 바꾸지 말 것.

그래서 아래 3단계 구성으로 만들어 두었다.

## 1) 목표 경로 만들기 (이미 만들어져 있음)

`path03_raw.csv` — New Player가 Path03(C->B)을 달린 궤적, 2365점 / 2811.6 m.
다시 뽑고 싶으면:

    scripts/reload_scenario.sh HL_FMA_VTD_LivingLab_NewPlayer.xml   # New Player 있는 시나리오
    bin/vtd record_route "New Player" path03_raw.csv

(다른 차량 궤적도 같은 방법으로 기록 가능)

## 2) Ego 전용 시나리오 만들기 (이미 만들어져 있음)

`HL_FMA_VTD_LivingLab_EgoRoute.xml` — Ego를 Path03 출발점(C)에 놓고 New Player를 뺀 시나리오.
다시 만들려면:

    bin/vtd make_ego_scenario

## 3) 주행

    scripts/reload_scenario.sh HL_FMA_VTD_LivingLab_EgoRoute.xml
    scripts/view_chase.sh "Ego" 28
    bin/vtd drive_ego_route path03_raw.csv 12

세 번째 인자가 목표 속도[m/s]다. `12` = 약 43 km/h.
`--loop`를 붙이면 종점에서 처음으로 돌아가 반복한다.
Ctrl+C 로 중단하면 제동 후 종료한다.

### 제어기 구조 (drive_ego_route.py)

- **조향**: Pure Pursuit. 전방주시거리 `Ld = 1.1*v + 6`, 6~22 m로 제한.
  `steer = atan2(2*L*sin(alpha), dist)`, L=2.95 m(아이오닉6 축거).
  Ego 기준점이 `rear_axle_center` 라서 Pure Pursuit 공식을 그대로 쓸 수 있다.
- **속도**: 앞쪽 40점의 최대 곡률로 `v_target = sqrt(2.5/kappa)` 를 계산해 코너에서 감속,
  `accel = 0.9*(v_target - v)`, +2.0 ~ -3.5 m/s^2 로 제한.
- **속도 추정**: DataPacket에 속도 필드가 없어서 위치 미분 + 평활(0.7/0.3)으로 구한다.
- **안전**: 경로에서 25 m 이상 벗어나면 자동 제동 후 중단.

튜닝하려면 파일 상단의 상수(`LD_GAIN`, `A_LAT_MAX`, `STEER_LIMIT` 등)를 고치면 된다.

### 주의

RDB의 `speed.x` 는 스칼라 속도가 아니라 **관성 X축 성분**이다.
차가 -X 방향으로 달리면 음수가 되므로, 속도는 반드시 `hypot(speed.x, speed.y)` 로 구할 것.

---

# 신호등 대응 (2026-08-22 추가)

## 참가자 패킷의 신호등 필드

9910 DataPacket 1109 B 의 마지막 5 바이트가 신호등이다. 바이너리 역공학 + 한 주기 실측으로 확정했다.

    offset 1104 : uint32  내 차선을 관할하는 신호등 id (0 이면 관할 신호 없음)
    offset 1108 : uint8   신호 상태

| 값 | 뜻 | 실측 지속시간 | VTD RDB_TRLIGHT_PHASE |
|---|---|---|---|
| 1 | 적색 | 18.0초 | 1 STOP |
| 2 | 황색 / 적황 | 3.0초 | 5 ATTN, 2 STOP_ATTN |
| 3 또는 5 | 녹색 / 녹색화살표 | 15.0초 | 3 GO, 4 GO_EXCL |
| 0 | 소등 | - | 0 OFF |
| 6 | 점멸 | - | 6 BLINK |

녹색은 조건에 따라 3 또는 5 로 나오므로 **둘 다 녹색으로 취급**해야 한다.
JSON 덤프(`Data/Setups/Current/logs/traffic_light_raw_*.jsonl`)의 위상 정의와 초 단위까지 일치함을 확인했다.

## 정지선 위치

xodr 의 `<object name="Rm_StopLine_300cm_JPN_01.flt">` 710개가 정지선이다. 신호등과 같은
`(road, s, t)` 표기라 같은 기하 전개로 월드 좌표를 얻는다.

    bin/vtd xodr_stoplines          # -> stoplines_world.csv (710개)
    bin/vtd make_route_stops        # -> route_stops.csv (경로 위 29곳)

주의: 신호등과 정지선의 간격은 교차로마다 다르다. 대부분은 0.15 m 이내로 붙어 있지만,
첫 교차로처럼 **21.9 m 떨어진 곳도 있다**(신호가 교차로 건너편에 있는 배치).
그래서 신호 위치가 아니라 **정지선 위치**를 기준으로 서야 한다.

## 컨트롤러 동작

    bin/vtd drive_ego_route path03_raw.csv 12                  # 신호 지킴 (기본)
    bin/vtd drive_ego_route path03_raw.csv 12 --ignore-lights  # 신호 무시 (예전 동작)

규칙: **패킷이 신호를 보고하면(id≠0) 앞쪽 정지선에서 선다.** 우리가 만든 신호↔정지선
연관표에 의존하지 않는다 (연관이 빠진 교차로에서도 정상 동작함을 확인).

- 적색/황색 → `v = sqrt(2·1.8·거리)` 로 감속, 10 m 이내에서는 선형 테이퍼
- 정지선 3 m 앞에서 정지 (더 가까이 가면 신호 관할 구간을 벗어나 id=0 이 된다)
- 황색인데 안전제동거리보다 가까우면 통과. 한 번 통과 결정하면 번복하지 않는다
- 녹색으로 바뀌면 재출발

## 검증 기록

- xodr 기하 전개: 주행 2,749 프레임 대조, 중앙값 오차 0.4 mm (line/arc/spiral/poly3 전부)
- 신호 좌표: RDB pkg 20 과 18건 대조, 최대 오차 0.1 mm
- 전 구간 주행: 신호 정지 7회, 2,811 m 완주

---

# 코너 차선이탈 수정 (C안, 2026-08-22)

## 문제

코너에서 차량 기준점이 `border`(연석) 차선으로 넘어갔다. xodr 차선 타입 기준으로
전 구간 측정하니 **745 프레임 / 7.45% / 6구간**이었다.

## 원인 규명 중 틀렸던 것 (기록해 둠)

- 조향각에서 코너 반경을 역산해 `Ld²/(8R)` 로 설명했는데, 이는 컨트롤러 출력으로
  컨트롤러 오차를 설명한 자기참조였고 근사의 적용 범위(`Ld ≪ R`)도 벗어났다. 폐기.
- "경로 폴리라인의 3점 곡률 추정이 기선이 짧아 부정확하다" 가설도 틀렸다.
  기선을 1→20 m 로 바꿔봐도 반경 과대평가가 2.40→3.78배로 오히려 악화됐다.
  **원인은 추정기가 아니라 녹화 경로 자체가 도로보다 2.3~2.7배 완만한 것.**

## 실제로 한 것

곡률을 경로에서 추정하지 않고 **xodr 도로 기준선에서 직접 계산**한다.

    bin/vtd route_curvature        # -> route_curvature.csv (경로 각 지점의 도로 반경)

기준선 32,024점을 샘플링해 공간 해시로 최근접 매칭하고, 경로가 기준선에서 t 만큼
떨어진 것을 `k_lane = k_ref / (1 - t·k_ref)` 로 보정한다. 기준선에서 3 m 넘게 떨어진
매칭은 신뢰하지 않고 버린다. 검증: RDB `LANE_INFO.curvHor` 와 0.95~1.22배 일치.

컨트롤러 변경 (`drive_ego_route.py`):

- 속도: `v = sqrt(A_LAT_MAX × R_전방25m최소)`, 하한 2.5 m/s
- 전방주시거리: `Ld ≤ 0.5 × R_현재`, 하한 4 m
- `--no-road-curv` 로 예전 동작 복귀 가능

## A/B 결과 (같은 경로, 같은 측정)

| | BEFORE | AFTER |
|---|---|---|
| 주행차선 이탈 프레임 | 745 (7.45%) | **705 (6.47%)** |
| 이탈 구간 수 | 6 | **3** |
| 코너 구간 (309~319 / 2102~2108 / 2328~2330 m) | 있음 | **전부 사라짐** |
| 긴 구간 (472~565 / 2125~2152 / 2232~2312 m) | 있음 | 그대로 남음 |
| 횡오차 90 백분위 | 1.10 m | 0.80 m |
| 소요시간 | 354초 | 406초 (+15%) |

코너 3곳은 컨트롤러 원인이었고 해결됐다. 남은 3곳(총 200 m)은 **기준 경로 자체가
border 위를 지나는 것**이라 컨트롤러로는 못 고친다. 차선 중심선 경로 생성이 필요하다.

## 알아둘 것 — 차가 안 움직일 때

시뮬레이션 시계는 도는데 모든 차가 얼어붙어 있으면, 경로(Path)나 라이센스가 아니라
**시나리오의 Ego가 `Control="internal"`로 바뀐 것**을 먼저 의심할 것.
이 셋업에서 Ego는 반드시 `Control="external"` 이어야 한다.
Scenario Editor로 시나리오를 편집하면 이 값이 `internal`로 바뀌는 일이 있다.

    grep -o '<Description[^>]*Name="Ego"[^>]*>' \
      ~/VIRES/VTD.2025.2/Data/Projects/SampleProject/Scenarios/HL_FMA_VTD_LivingLab_NewPlayer.xml

고친 뒤에는 반드시 `scripts/reload_scenario.sh` 로 다시 읽힐 것.

---

# 배경 차량 추가 (Lead Vehicle, 2026-08-31)

Ego 앞에서 같은 차로를 달리는 배경 차량 1대를 시나리오에 넣었다.

## 시나리오 파일은 워크스페이스에 없다

`~/vtd_ws_claude` 안에는 `.xml` / `.xosc` 가 하나도 없다. 시나리오는 VTD 설치 폴더에만 있다.

    ~/VIRES/VTD.2025.2/Data/Projects/SampleProject/Scenarios/

`Data/Projects/Current` 는 `SampleProject` 로 가는 심볼릭 링크다.

## 포맷은 OpenSCENARIO 가 아니다

    <!DOCTYPE Scenario>
    <Scenario RevMajor="2025" RevMinor="2">

VTD 네이티브 포맷이라 `Entity` / `Story` / `Act` / `Condition` 같은 태그는 없다.
대응 관계는 이렇다.

| OpenSCENARIO 개념 | 이 파일의 태그 |
|---|---|
| Entity / Vehicle | `<Player>` (차량) · `<Character>` (보행자) |
| Controller | `<Description Control="external\|internal" Driver="...">` |
| Story / Maneuver | `<PlayerActions>` · `<CharacterActions>` 안의 `<Action>` |
| Condition | `<Action>` 의 첫 자식 (`PosAbsolute`, `PosTrack`, `ExternalTrigger` …) |

스키마 원본: `~/VIRES/VTD.2025.2/Doc/Manuals/Scenario.xsd`
(주의: XSD 와 실제 파일이 어긋나는 곳이 있다. 예를 들어 XSD 는 `<Signal><Lights LightMask=>`
인데 실제 파일은 `<Signal><LightState><Light state=>` 다. **최종 근거는 실제 파일**로 삼을 것.)

## ★ 반드시 NewPlayer.xml 을 고칠 것

`make_ego_scenario.py` 는 **NewPlayer.xml 에서 EgoRoute.xml 을 재생성**한다.
EgoRoute.xml 을 직접 고치면 이 스크립트를 돌리는 순간 사라진다.

스크립트는 **블랙리스트** 방식이라(원본 전체를 문자열로 읽어 아래 3개만 손댄다),
새로 추가한 요소는 그대로 통과한다.

1. `Name="New Player"` 인 `<Player>` 블록 제거
2. `<PlayerActions Player="New Player"/>` 와 `Player="Ego"` 것 제거
3. Ego 의 `<Init>` 을 Path03 시작점으로 **무조건 교체**

따라서 이런 제약이 있다.

- 배경 차량 이름에 `New Player` 문자열이 들어가면 안 된다 (52행 assert 에 걸려 중단)
- Ego 용 `<PlayerActions>` 는 넣어도 지워진다
- NewPlayer.xml 에 New Player 블록이 없으면 스크립트가 중단된다 (23~24행)
- `<Character>` / `<MovingObjectsControl>` / `<LightSigns>` 는 건드리지 않으므로 안전하다

미리보기로 안전하게 확인할 수 있다 (DST 를 /tmp 로 주면 실제 파일을 안 건드린다).

    ./bin/vtd make_ego_scenario <NewPlayer.xml> /tmp/preview.xml
    diff /tmp/preview.xml <EgoRoute.xml>

## 추가한 블록

`<TrafficControl>` 안, New Player 의 `</Player>` 바로 뒤.

    <Player>
        <Description Driver="InsecureDriver" Control="internal" AdaptDriverToVehicleType="true" Type="AlfaRomeo_Brera_10_BiancoSpino" Name="Lead Vehicle"/>
        <Init>
            <Speed Value="8.3333333333333330e+00"/>
            <PosRoute/>
            <PathRef StartS="6.0000000000000000e+01" EndAction="stop" TargetS="5.0000000000000000e+03" StartLane="-1" PathId="3"/>
        </Init>
    </Player>

`Control="internal"` 이 곧 VTD Internal Driver 다. `playerControl_t` 는 external / internal 둘뿐이다.

## StartS 는 경로상 거리[m] 다 — 실측 확인

Start 직후 첫 프레임(simTime=0.000)에서 잰 값.

| | 경로상 위치 | 경로 이탈 |
|---|---|---|
| Ego | 0.00 m | 0.00 m |
| Lead Vehicle | 55.59 m | 0.47 m |

설정값 60 m 대비 −4.41 m. 기준으로 쓴 `path03_raw.csv` 가 녹화 궤적이라 생기는 차이다.
(주행거리로도 교차 확인: 2811.6 − 60 = 2751.6 m 예상, 실측 2755.9 m)

## ★ Init 의 Speed 는 순항 속도가 아니다

`<Speed Value="8.33">`(30 km/h)을 줬는데 실제로는 이렇게 나왔다.

- simTime 0.000 에서 **0.00 m/s** — 초기 속도로도 적용되지 않았다
- 4.84 초 만에 **13.05 m/s (47 km/h)** 까지 가속, 계속 상승 중

순항 속도는 드라이버 프로필의 `DesiredVelocity` 가 정한다. 그런데 이 값은 m/s 가 아니라
**0.0 ~ 1.0 정규화 값**이다 (XSD `zeroToOne_t`). 매뉴얼:
"uninfluenced highest speed a driver will aim to go if there are no other limits."

→ **드라이버 프로필로는 절대 속도를 못 준다.**

## 드라이버 프로필 (driverCfg.xml)

`~/VIRES/VTD.2025.2/Data/Distros/Current/Config/Players/driverCfg.xml`
**설치 전역 공유** — Scenarios 폴더의 20개 시나리오 전부가 이 파일을 참조한다. 고치면 데모까지 다 영향받는다.

| 프로필 | DesiredVelocity | 제한준수 | 차선유지 | 속도유지 | 차간 | 신호준수 |
|---|---|---|---|---|---|---|
| InsecureDriver | 0.40 | 0.90 | 0.30 | 0.30 | 0.65 | 1 |
| ComfortableDriver | 0.45 | 0.60 | 0.50 | 0.50 | 0.55 | 1 |
| DefaultDriver | 0.50 | 0.50 | 0.50 | 0.50 | 0.50 | 1 |
| BriskDriver | 0.70 | 0.45 | 0.50 | 0.50 | 0.40 | 1 |
| HastyDriver | 0.85 | 0.35 | 0.70 | 0.70 | 0.35 | 1 |

- **5개가 전부고 InsecureDriver 가 가장 느리다.** 더 느리게 하려면 프로필을 새로 추가해야 한다
- **전부 `ObeyTrafficLights="1"`** — 배경 차량은 신호를 지킨다
- 차량마다 다른 프로필을 줄 수 있다: `<Description Driver="InsecureDriver" ...>`
  → **driverCfg.xml 을 고치지 않고** Lead Vehicle 만 느리게 할 수 있다. Ego 는 DefaultDriver 그대로

속도 실측: DefaultDriver(0.50) = 47 km/h.

절대 속도가 꼭 필요하면 `<SpeedChange Target= Rate= Force=>` 액션을 써야 한다.
단 `<PlayerActions>` 와 트리거가 필요하고, Target 의 단위는 문서에 명시돼 있지 않다(m/s 로 추정).

## ★ 신호등 상태를 조건으로 거는 트리거는 없다

`Action_t` 가 받는 트리거는 이게 전부다 (XSD 와 Scenario Editor 매뉴얼 두 곳에서 확인).

    PosAbsolute · PosRelative · PosTrack · ExternalTrigger
    TTCInertial · TTCRelative · THRelative · Speed   (+ Counter 조건)

신호 위상을 조건으로 하는 트리거는 **없다.** 보행자를 신호에 맞춰 건너게 하려면
External 트리거를 쓰고 참가자 프로그램이 SCP 로 쏘는 수밖에 없다.
(`drive_ego_route.py` 가 이미 offset 1104/1108 에서 신호 상태를 읽고 있다)

    scripts/_scp.sh '<Traffic><Trigger id="pedGo" active="true"/></Traffic>'

## 리로드는 참가자 TCP 연결을 끊지 않는다 — 실측

주행 중 `reload_scenario.sh` 를 걸어도 9910 연결은 유지된다. moduleManager 가
Stop/LoadScenario/Init/Start 내내 소켓을 붙들고 있다. 대신 **Ego 가 시작점으로 순간이동**하는데
컨트롤러는 경로 인덱스를 유지하므로 `경로에서 N m 이탈 -> 정지` 로 끝난다.
→ **리로드한 뒤에는 주행 프로그램을 다시 띄워야 한다.**

## Scenario Editor 를 열어 둔 채 파일을 고치지 말 것

에디터는 파일을 메모리에 들고 있다(`lsof` 에는 안 잡힌다). 그 상태에서 EgoRoute.xml 을
재생성하면, 나중에 에디터에서 저장하는 순간 결과물이 조용히 덮어써진다.

    ps -eo pid,cmd | grep HL_FMA_VTD_LivingLab_EgoRoute.xml

## 복구 지점

| 파일 | 상태 |
|---|---|
| `HL_FMA_VTD_LivingLab_EgoRoute.xml.original_0824` | **Lead Vehicle 추가 이전** (유일한 사본) |
| `HL_FMA_VTD_LivingLab_NewPlayer.xml.bak_before_leadvehicle` | Lead Vehicle 추가 이전 |
| `HL_FMA_VTD_LivingLab_NewPlayer.xml.bak_before_insecuredriver` | Lead Vehicle + DefaultDriver |

`make_ego_scenario.py` 가 만드는 `.bak` 은 1단계만 유지되고 매 실행마다 덮어써진다.
남겨야 할 판은 별도 이름으로 보관할 것.

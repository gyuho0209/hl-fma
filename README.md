# vtd_ws_claude

VTD(Virtual Test Drive) LivingLab 시나리오의 경로 생성·자동주행·검증 도구 모음.
외부 의존성 없이 **파이썬 표준 라이브러리만** 쓴다.

## 폴더 구조

| 폴더 | 내용 |
|---|---|
| `src/vtd_tools/` | 파이썬 도구 (import 가능한 패키지) |
| `data/` | 경로·정지선·신호등 CSV (입출력 기본 위치) |
| `scripts/` | VTD를 조작하는 셸 스크립트 (SCP 전송, 시점 변경, 상태 확인) |
| `race/` | **대회 당일에 손이 닿는 것 전부** — 바탕화면 바로가기·망 전환 스크립트·VTD PC 꾸러미 |
| `docs/` | 문서. 어느 것을 언제 보는지는 아래 색인 |
| `survey/` | xodr 조사 자료 (phase1 TSV), 캡처·로그 보관 |
| `tests/` | VTD 없이 돌아가는 기본 점검 |
| `bin/vtd` | pip 설치 없이 도구를 실행하는 런처 |
| `archive/` | 예전 버전 백업 (`drive_ego_route.py.bak_*`) |

## 대회 현장에서는 이것만 보면 된다

받은 waypoint CSV 하나로 주행 준비가 끝난다 (약 60초, 코스 길이와 무관).

    scripts/check_link.sh                            # 랜선 연결 직후, 3초. 6번만 본다
    scripts/run_course.sh <받은waypoint.csv> 7.9     # 경로+정지선+곡률 생성 후 점검
    ./bin/vtd drive_ego_route <이름>.route.csv 7.9   # 위 스크립트가 이 명령을 찍어준다

**당일에는 `reload_scenario.sh` / `race_day.sh` / `view_*.sh` 를 쓰지 않는다.**
시나리오 로드와 Ego 배치는 운영측 몫이고, 우리가 쓰는 포트는 9910 하나다.
이 셋은 연습(1대 구성) 전용이다.

랜선을 꽂고 바로 누르는 바탕화면 바로가기 ①~④ 는 `race/` 에 있다.
아이콘이 사라졌으면 `race/launchers/install.sh`.

## 문서 색인 — 어느 것을 언제 보나

| 언제 | 문서 |
|---|---|
| **당일, 손으로 치는 것** | `docs/race_day_cheatsheet.md` (= 바탕화면 `대회용치트키.md`) |
| 당일, 인쇄해서 옆에 두는 것 | `docs/race_day_card.md` (A4 1장) |
| 증상이 떴을 때 근거·대응, 시간 예산, 폴백 플래그 | `docs/field_card.md` |
| 연습에서 VTD 를 직접 켤 때 | `docs/local_test.md` |
| 터미널에서 직접 돌리는 명령 모음 | `docs/runbook.md` |
| 원리·실측 근거 | `docs/system_report.md` |
| 아직 못 푼 위험 | `docs/open_risks.md` |
| VTD 운용법과 개발 기록 | `docs/vtd_usage.md` |
| 연습용 코스 생성기 (당일 금지) | `docs/gen_course.md` |
| 바탕화면 바로가기·망 전환 | `race/README.md` |

## 실행

파이썬 도구는 전부 하나의 진입점으로 실행한다.

    ./bin/vtd --help                 # 도구 목록
    ./bin/vtd xodr_signals           # 신호등 월드 좌표 -> data/signals_world.csv
    ./bin/vtd make_route_seq route_example.csv out.csv   # 대회 waypoint -> 차선중심 경로
    ./bin/vtd make_route_stops path_alt.csv path_alt.stops.csv
    ./bin/vtd route_curvature path_alt.csv path_alt.curv.csv
    ./bin/vtd drive_ego_route path_alt.csv 12

`make_route_seq` / `make_route_stops` / `route_curvature` 셋은 `scripts/run_course.sh`
가 순서대로 묶어 돌려주므로, 현장에서는 따로 칠 일이 없다.

**정지선·곡률 파일은 경로마다 따로 있어야 한다.** `<경로>.stops.csv` / `<경로>.curv.csv`
가 없으면 path03 용 기본 파일로 대체되는데, 경로상 거리로만 맞추므로 다른 경로에 쓰면
엉뚱한 지점에서 제동한다. 대체될 때 주행 시작 로그에 크게 경고가 뜬다.

셸 스크립트는 `scripts/` 에 있다.

    scripts/start_pretest.sh                # 2대 구성 사전테스트: 랜 IP 설정 + 접속/경로 점검 + 주행
    scripts/reload_scenario.sh HL_FMA_VTD_LivingLab_EgoRoute.xml
    scripts/view_chase.sh "Ego" 28
    scripts/status.sh

**어느 폴더에서 실행해도 된다.** 파일 이름만 주면 `data/` 안에서 찾고,
`./foo.csv` 나 절대경로를 주면 그대로 쓴다. 출력도 이름만 주면 `data/` 에 쓴다.

## 연습용 코스 만들기 — 대회 당일에는 쓰지 않는다

당일 경로는 평가팀이 USB 로 준다. 그전까지 주행 코드를 시험할 코스는 고정 맵에서 뽑는다.
VTD 는 안 켜져 있어도 된다.

    ./bin/vtd gen_course --seed 100 --n 8            # data/gen_100.csv ~ gen_107.csv (+ .json)
    scripts/run_course.sh data/gen_100.csv 7.9       # 그다음은 대회 때와 똑같다
    ./bin/vtd map_block --start 30 --hops 12         # 프롬프트에 붙일 [고정 맵] 블록

같은 seed 면 같은 파일이 나온다(난수를 안 쓴다). waypoint 좌표는 계산하지 않고 노드
테이블에서 조회만 한다. 조건을 못 맞추거나 자체 검증에 걸리면 **CSV 를 안 만들고**
왜 못 만들었는지와 무엇을 바꾸면 되는지를 JSON 으로 낸다. 실패 코드표와 자세한 설명은
**`docs/gen_course.md`**.

대회 코스는 좌회전이 0곳이라 그 구간을 한 번도 못 본다. `gen_100` 은 좌 4 / 우 3 이다.

## 설정 (IP / 포트 / 경로)

접속 정보와 경로는 소스에 박혀 있지 않다. `src/vtd_tools/config.py` 한 곳에서
결정하고, 파이썬 도구와 셸 스크립트(`scripts/_env.sh`)가 같은 값을 본다.

**우선순위: 환경변수 > `config.toml` > 기본값**

    cp config.toml.example config.toml     # 이 PC 전용 설정
    PYTHONPATH=src python3 -m vtd_tools.config    # 지금 적용된 값 확인

| 변수 | config.toml | 기본값 |
|---|---|---|
| `VTD_HOST` | `net.host` | `127.0.0.1` |
| `VTD_RDB_PORT` | `net.rdb_port` | `48190` |
| `VTD_SCP_PORT` | `net.scp_port` | `48179` |
| `VTD_TASK_PORT` | `net.task_port` | `9910` |
| `VTD_RECONNECT_DELAY` | `net.reconnect_delay` | `1.0` 초 |
| `VTD_RECONNECT_ATTEMPTS` | `net.reconnect_attempts` | `10` (0 = 무한) |
| `VTD_ROOT` | `vtd.root` | `/home/auto/VIRES/VTD.2025.2` |
| `VTD_XODR` | `vtd.xodr` | `$VTD_ROOT/...ROD/DefaultProject/Odr/HL_FMA_VTD_LivingLab.xodr` |
| `VTD_DATA` | `paths.data` | `<워크스페이스>/data` |

VTD가 다른 PC에서 돌면 IP만 바꾸면 된다.

    VTD_HOST=192.168.0.42 ./bin/vtd record_route "Ego" run1.csv

## 재연결

연결이 끊기면 예전에는 도구가 그냥 죽었다. 이제 소켓을 쓰는 도구
(`drive_ego`, `drive_ego_route`, `record_route`, `probe_tl`)는 스스로 다시 붙는다.

- 포트가 아예 닫혀 있어도 `reconnect_attempts` 만큼 기다렸다 재시도한다
  (VTD를 나중에 켜도 된다)
- 재연결하면 반쯤 읽은 패킷 버퍼를 버려 스트림 경계를 다시 맞춘다
- `drive_ego_route` 는 끊긴 동안 차가 움직였으므로 속도 추정을 그 지점의
  계획 속도로 다시 시작한다 (0에서 시작하면 불필요한 가속이 나간다)

### 리로드는 연결을 끊지 않는다 (2026-08-31 실측)

`reload_scenario.sh` 를 주행 중에 걸어 봤더니 **9910 연결은 그대로 유지됐다.**
moduleManager 가 Stop/LoadScenario/Init/Start 내내 참가자 소켓을 붙들고 있다.
대신 Ego 가 시작점으로 순간이동하는데, 컨트롤러는 경로 인덱스를 유지하므로
`경로에서 N m 이탈 -> 정지` 로 끝난다. **리로드한 뒤에는 주행 프로그램을 다시 띄워야 한다.**

재연결이 실제로 쓰이는 경우는 VTD/모듈 재기동, 원격 PC 와의 네트워크 단절 같은
'소켓이 진짜 끊기는' 상황이다.

## 점검

    python3 -m unittest discover -s tests -v

VTD 없이 전부 돌아간다 (약 4분). 실제 소켓을 띄웠다 끊는 재연결 시험이 대부분을 쓴다.
`config.toml` 의 `host` 가 무엇이든 결과가 같아야 한다 — 가짜 서버는 항상 루프백에 뜬다.

- xodr 파싱 결과가 `data/` 의 CSV 와 바이트 단위로 같은지 (VTD가 없으면 건너뜀)
- 설정 우선순위(환경변수 > toml > 기본값), 셸과 파이썬이 같은 값을 보는지
- **재연결**: `tests/fake_vtd.py` 가 127.0.0.1 에 가짜 VTD를 띄우고 일부러 연결을
  끊거나 포트를 닫는다. 실제 도구를 그 위에서 돌려 끊긴 뒤에도 계속 동작하는지 본다

가짜 서버는 손으로도 띄울 수 있다.

    python3 tests/fake_vtd.py task --port 19910 --drop-after 5 --outage 2
    VTD_TASK_PORT=19910 ./bin/vtd probe_tl 30

**실제 VTD 를 켜 둔 채로** 재연결을 보려면 `tests/tcp_cutter.py` 를 중간에 끼운다.
VTD 는 건드리지 않고 TCP 연결만 자른다.

    python3 tests/tcp_cutter.py --listen 19910 --to 9910 --cut-after 8 --cuts 1 &
    VTD_TASK_PORT=19910 ./bin/vtd drive_ego_route path_alt.csv 12

## 패키지로 설치 (선택)

`pip` 이 있으면 런처 없이 `vtd` 명령으로 쓸 수 있다.
지금 이 PC에는 `python3.12-venv` 가 없어서 가상환경을 만들지 못한다.

    sudo apt install python3.12-venv
    python3 -m venv .venv && . .venv/bin/activate
    pip install -e .
    vtd --help

설치하지 않아도 `./bin/vtd` 로 동일하게 동작한다.

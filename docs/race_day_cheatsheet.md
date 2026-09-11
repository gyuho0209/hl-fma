# 대회용 치트키 — 복사·붙여넣기용

**당일 이 문서 하나만 편다.** 바탕화면 `대회용치트키.md` 는 이 파일로 가는 바로가기다.

| 언제 볼 것 | 문서 |
|---|---|
| 당일, 손으로 치는 것 | **이 문서** (1부) |
| 당일, 인쇄해서 옆에 두는 것 | `docs/race_day_card.md` (A4 1장) |
| 증상이 떴을 때 근거·대응 | `docs/field_card.md` |
| 당일 전에 스스로 점검 | `docs/race_day_quiz.md` (판단 시험 5문제) |
| 연습에서 VTD 를 직접 켤 때 | `docs/local_test.md` (= 이 문서 2부의 상세판) |
| 원리·실측 근거 | `docs/system_report.md` |
| 아직 못 푼 위험 | `docs/open_risks.md` |

바탕화면 바로가기 ①~④ 는 `race/launchers/` 에 원본이 있다. 아이콘이 사라졌으면
`race/launchers/install.sh` 로 다시 깐다.

---

# 1부. 대회 당일 — VTD 는 운영측 PC 에서 돌고, 우리는 제어기 PC 만 만진다

15분은 **랜선 연결 시점부터** 시작한다. 준비는 아래 0)~4), 약 **135초**다
(링크 점검 3초 + 경로 생성 113초 + 종료선 점검 18초. 2026-09-12 종료 차로 맞춤이 붙어 77 -> 94초, 같은 날 새벽 회전 차로 맞춤이 붙어 94 -> 113초).

## 전제 (확정 사실)

- **맵은 고정.** 사전 배포본과 같은 `HL_FMA_VTD_LivingLab` 이다.
  → `stops` / `curv` 는 우리 맵에서 뽑아도 맞는다.
- **경로와 오브젝트만 당일에 알 수 있다.**
- **VTD PC 는 못 만진다.** 시나리오 로드·Ego 배치는 운영측 몫이다.
  CSV 첫 점이 출발 지점이고 운영측이 거기에 Ego 를 놓는다.
- 우리가 쓰는 포트는 **9910 하나**다 (안내문 포트표에 있음).
- **1부는 2대 구성 전용이다.** 이 PC 한 대로 예행연습을 할 때는 2부를 본다
  (1부의 주행 명령에는 `VTD_HOST` 가 없어서 로컬에서는 안 돈다).

---
## 0-0) 2026-09-11 변경 — 랜선만 꽂으면 대회망이 자동으로 붙는다

`vtd-race` 를 `autoconnect=yes` / 우선순위 100 으로 바꾸고, 학교망 `유선 연결 1` 은
`autoconnect=no` 로 껐다. 랜선을 꽂는 순간 `enp4s0` 에 192.168.50.10 이 자동으로 붙는다.
**당일 네트워크 명령은 없다. 랜선만 꽂는다.**

- `setup_vtd_net.sh` 를 **실행하지 말 것.** 그 스크립트가 `connection.autoconnect no` 를
  다시 박아 이 설정을 되돌린다. check_link 1·2·3·5 번이 FAIL 일 때만 쓴다.
- 대회 후 학교망 복귀:
  `sudo nmcli connection modify "유선 연결 1" connection.autoconnect yes`
  `sudo nmcli connection modify vtd-race connection.autoconnect no`

### 2026-09-11 밤 2대 실측 (wego ↔ auto 랜선 직결)

콜드부팅(랜선 뽑고 재부팅) 후 랜선을 꽂아 확인했다.

| 항목 | 결과 |
|---|---|
| 부팅 후 케이블 삽입 | `enp4s0 UP 192.168.50.10/24` 자동 |
| check_link 1·2·3·5 | 전부 PASS (3번 "게이트웨이 경유 아님" 포함) |
| check_link 6 (TCP 9910) | **PASS** |
| check_link 7 (UDP 9912) | FAIL — 문서대로 정상, 무시 |
| `bin/vtd probe_obj 5` | `접속: 192.168.50.11:9910`, 101 프레임 수신 |
| ping | 4/4, 0.35 ms |
| `env \| grep '^VTD_'` | 출력 없음 |

## 0) 랜선 연결 직후 — 링크 점검 (통과 3초 / 전단계 실패 6초)



```bash
cd ~/vtd_ws_claude
scripts/check_link.sh
```

**6번만 보면 된다. `6. TCP 192.168.50.11:9910 핸드셰이크` 가 [PASS] 면 주행 가능하다.**

- `-> 상대 PC 에서 VTD 기동 + 시나리오 Init/Start 가 끝나야 열린다` ← 6번 실패.
  VTD 가 아직 준비 안 된 것이다. 기다린다.
- `-> setup_vtd_net.sh 실행` ← 1·2·3·5번 실패. **우리 쪽 네트워크 설정**이다. 먼저 고친다.
- `9912 수신부는 없다(정상)` ← 7번. 무시한다. 우리 코드는 9912 를 안 쓴다.
- 4번 ping 실패도 그 자체로는 막지 않는다. ICMP 는 포트표에 없다.

이 스크립트는 읽기 전용이고 소켓을 남기지 않는다 (`nc -z` 라 열자마자 닫힌다).
직후에 주행을 붙여도 재연결 없이 1회에 붙는다.

**재현 절차와 수치 (2026-09-09, `tests/fake_vtd.py` 단일접속 TaskServer 기준):**

| 본 것 | 값 |
|---|---|
| 6번이 만든 접속 | 1회 (`nc -z` 가 곧바로 닫는다) |
| 스크립트 종료 직후 남은 ESTABLISHED 소켓 | **0개** |
| 이어서 붙인 주행 클라이언트 | **0.00초에 1회로 접속, 재연결 0회** |
| 붙은 뒤 1초간 수신 | 23,289 B (끊김 없음) |

9910 은 단일 접속이라 소켓을 안 닫으면 직후 주행이 밀려난다. 그 조건을 실제로
재현해 확인했으므로 **이 스크립트 직후에 주행을 붙여도 된다.**
[미확인] 실물 VTD TaskServer 가 아니라 가짜 서버로 잰 값이다. 접속을 끊고 다시
받아주기까지의 지연이 실물에서 더 길 가능성은 남는다.

**소요 시간 (3회 측정):**

| 경우 | 시간 |
|---|---|
| 6번 PASS (당일 정상) | **3.12초** |
| 전 단계 FAIL | **6.13~6.17초** |

FAIL 쪽이 두 배인 이유는 기다림이 세 군데라서다 — ping 1.0초 + `nc -w2` 2.0초
+ UDP 대기 2.0초. **다시 돌려볼 때는 3초가 아니라 6초로 잡는다.**

## 1) 경로 CSV 받기

```bash
cd ~/vtd_ws_claude
ls /media/$USER/
cp "/media/$USER/<USB이름>/<받은파일명>.csv" data/course.csv
head -3 data/course.csv          # seq,x,y 인지
```

## 2) 경로 생성 — 약 113초, VTD 안 켜져 있어도 된다

```bash
scripts/run_course.sh data/course.csv 7.9
```

`이상 없음` 이면 3)으로. 걸린 항목이 있으면 아래를 본다.

| 출력 | 대응 |
|---|---|
| `seq N 이 생성 경로에서 X m 떨어져 있다` | 5~10 m 는 그냥 진행 (경유지는 대략적 위치다). 20 m 넘으면 그 waypoint 를 도로 쪽으로 옮겨 재생성 |
| `곡률 매칭 실패가 X%` | 30~50% 면 속도를 낮춤. 50% 넘으면 주행 때 `--no-road-curv` |
| `seq N -> M 경로를 찾지 못했습니다` | 두 waypoint 사이에 도로가 없다. 그 waypoint 를 옮기거나 뺀다 |
| **`되돌아오는 구간 N곳`** | 유턴·회차로다. 그 구간에서 없는 물체에 설 수 있다. **막지는 않는다** — 주행 중 그 station 에서 `주변 N: 보행자Xm` 가 뜨는지만 본다 |


### 파일 5개가 다 생겼는지 본다 — 빼먹으면 조용히 엉뚱한 곳에서 서거나 회피가 꺼진다

```bash
ls -1 data/course.route.{stops,curv,turn,lanes,avoid}.csv
```

다섯 줄이 다 나와야 진행한다. 빠졌을 때 벌어지는 일이 파일마다 다르다.

| 빠진 파일 | 주행이 하는 일 |
|---|---|
| `stops` | `!` 72개짜리 띠 사이에 `!! stops 표 없음 - 적색 정지 비활성 (항목 7 위험)` 을 찍고 **신호 정지를 끈다.** 적색 무정차(중대 -6)가 신호 정지선마다 붙는다 |
| `curv` | 같은 띠에 `!! curv 표 없음 - 도로 곡률 없이 폴리라인만 사용` 을 찍는다. 급커브에 순항 속도로 들어갈 수 있다 |
| `turn` | 지시등이 항상 꺼진다 (회전마다 -3) |
| `lanes` / `avoid` | `경고: … 없음 -> 횡오프셋 회피 비활성` 을 찍고 달린다. 막히면 탈출 사다리 **2단계(순항 회피)를 건너뛰고** 3단계 정지 탈출 / 4단계 관통(-6 감수)으로 간다 |

`lanes` / `avoid` 는 2026-09-11 에 `run_course.sh` 에 들어갔다 (3.6 / 3.7 단계).
그 전에는 이 스크립트가 둘을 안 만들어서 **당일 경로로는 회피가 늘 꺼져 있었다.**

`4/4 점검` 이 `stops` 와 `curv` 는 읽어보지만 **`turn` / `lanes` / `avoid` 는 안 본다.**
그래서 이 한 줄을 따로 친다.

### 바로 이어서 — 종료선 차로 확인 (약 18초, 읽기 전용)

```bash
./bin/vtd check_finish data/course.csv
```

대회측 확정: **후륜축이 정지선 위 두 라바콘 사이의 종료선을 지나야 완주.** 콘 간격은
'1개 차로 폭보다 조금 넓다' 로 가정한다. **틀려도 주행은 정상으로 끝나고 `종점 도달` 까지
찍힌다** - 콘 밖으로 지나가도 주행 코드는 모른다. 이 명령만 그걸 잡는다.

2026-09-12 부터 `run_course.sh`(2단계) 가 **끝 차로를 마지막 seq 의 차로에 자동으로 맞춘다**
(`make_route_seq.py` 의 종료 차로 맞춤). 2단계 출력에 이 줄이 찍힌다.

| 2단계 출력 | 뜻 |
|---|---|
| `종료 차로 맞춤: 이미 같은 차로 (…) - 경로 그대로` | 원래 같은 차로. 경로는 한 점도 안 바뀌었다 |
| `종료 차로 맞춤: road R xodr A -> B, 횡 X m` + `차로 옮김 station …` | 끝 도로에서 차로를 옮겼다. 옮기는 동안 실선을 넘으면 감점은 감수한다 (완주 우선) |
| `!! 종료 차로 맞춤: … - 안 맞춤` | 맞추지 못했다 (끝 도로가 짧다 등). 아래 check_finish 가 경고를 낸다 |
| `회전 차로 맞춤(station N): road R xodr A -> B, 횡 X m` / `이미 맞는 차로` | (2026-09-12 새벽 추가) 교차로 회전 앞에서 연결도로가 시작하는 차로(좌회전 = 안쪽, 우회전 = 바깥쪽)로 미리 옮긴다. `!! … 도로가 짧아 … 못 닿는다` 면 그 교차로는 옛 차로 그대로 들어간다 (감점 감수, 완주 무관) |

| check_finish 끝줄 | 뜻 | 할 일 |
|---|---|---|
| `== OK - 종료선을 넘고, 끝 차로가 마지막 seq 와 같은 차로다.` | 끝 차로 = seq 차로 | 3)으로 |
| `!` 띠 + `종료선 차로 불일치: 우리 xodr A / seq xodr B` | 자동 맞춤이 안 됐다. 다른 차로로 종료선을 지난다 | **운영측에 종료 콘이 어느 차로에 서는지 묻는다.** 정지선 전체 폭이면 그대로 간다. 특정 차로면 미완주 위험을 알고 나간다 |
| `!` 띠 + `뒷축이 마지막 seq 를 … 밖에 못 넘는다` | 종료선 앞에서 설 수 있다 | 운영측에 종료선 위치 확인 |
| `!` 띠 + `옆 같은 방향 차로와의 경계 … 안이다` | seq 가 두 차로 경계에 걸쳐 콘 위치가 애매하다 | 운영측에 종료 콘이 어느 차로인지 확인 |

- 차로는 두 점을 **같은 도로의 같은 단면**에 투영해서 비교한다 (xodr lane id 는 laneSection 이 바뀌면 밀리므로).
  `우측부터 N번째` 가 운전석 기준 차로 순번이다. seq 가 중앙선·차도 끝 가까이 있어도 그 너머에 같은
  방향 차로가 없으면 애매하지 않은 것으로 본다.
- 2026-09-12 보유 경로 16개 회귀: 불일치 9개 중 7개가 자동 맞춤으로 OK (course 는 lane −4 → −1, 횡 10.2 m 이동).
  lefttest 는 끝 도로가 짧아 못 맞추고 경고가 남는다 (seq 가 반대 차로). 원래 OK 이던 7개는 경로가 한 점도 안 바뀌었다.
- 실측 (course, 새 경로, 장애물 없음): 완주 193초, 리스폰 0, 뒷축이 종료선을 lane −1 중심에서 0.02 m 옆(t +1.63)으로 통과.
  종료선 콘 시나리오(`HL_FMA_VTD_LivingLab_EgoRoute_cones.xml`, 콘 간격 3.8 m)에서 양쪽 콘까지 1.92 / 1.88 m.
- 종료 코드 0 = OK, 3 = 경고. 이 명령은 읽기만 한다.

## 3) 접속 확인 — 먼저 **어디로 붙는지**, 그다음 두 가지를 따로 본다

### 3-0) 대상 host 확인 — 셸 환경변수가 `config.toml` 을 이긴다

`config.toml` 의 `host` 는 `192.168.50.11` 이고 **되돌릴 것이 없다.** 조심할 것은
**셸 환경변수**다. 로컬 주행을 전부 `VTD_HOST=127.0.0.1` 로 덮어서 돌렸고
(2026-09-11), **환경변수가 `config.toml` 보다 우선한다.** 연습하던 셸을 그대로 쓰면
당일에도 127.0.0.1 로 붙으려다 실패한다.

```bash
echo "$VTD_HOST"                          # 1. 비어 있어야 한다. 값이 있으면:  unset VTD_HOST
PYTHONPATH=src python3 -m vtd_tools.config  # 2. 아래처럼 나와야 한다
timeout 3 bash -c '</dev/tcp/192.168.50.11/9910' && echo 9910 OK   # 3.
```

2번의 정상 출력 (환경변수 표시가 **없어야** 한다):
```
  net      host                 = 192.168.50.11
```
덮여 있으면 오른쪽에 이렇게 붙는다 — **이게 보이면 멈춘다:**
```
  net      host                 = 127.0.0.1                       <- 환경변수 VTD_HOST
```
포트도 같은 방식으로 덮인다 (`VTD_TASK_PORT` / `VTD_SCP_PORT` / `VTD_RDB_PORT`).
2번 출력 어느 줄에든 `<- 환경변수` 가 보이면 그 변수를 `unset` 한다.
한 번에 보려면 `env | grep '^VTD_'` — **아무것도 안 나와야 한다.**

3번이 `9910 OK` 를 못 찍으면 VTD 쪽이 아직 안 열렸거나 망 문제다. 0) 의
`check_link.sh` 로 되돌아간다.

### 3-1) 두 가지를 따로 본다

**우리 쪽에 이미 붙은 주행 프로그램이 있나** (이건 이 PC 의 소켓이라 `ss` 로 보인다):
```bash
ss -tnp 2>/dev/null | grep ':9910' | grep -v moduleManager
```
아무것도 안 나와야 한다. 나오면 주행 프로그램이 이미 붙어 있는 것이다.
두 개가 붙으면 서로 밀어내며 재연결만 반복한다 (2026-09-08 실측, 로그 630 m 분실).
`pgrep -af` 는 자기 명령줄을 잡으므로 쓰지 않는다.

**VTD 가 준비됐나** — 이건 위 명령으로 알 수 없다. 9910 은 VTD PC 에서 열리고
`ss` 는 이 PC 소켓만 보기 때문에, VTD 가 정상이어도 아무것도 안 나온다.
0)단계의 `check_link.sh` 6번으로 판단한다. 확신이 안 서면 한 번 더 돌린다
(통과하면 3초, 아직 안 열렸으면 6초 — 6번이 `nc -w2` 로 2초를 기다린다).

## 4) 주행

```bash
./bin/vtd drive_ego_route data/course.route.csv 7.9
```

시작 로그에 `회피 모드: 다차로 계획 (최대 2차로, 양쪽, 중앙선·보도 밖 금지)` 가 떠야 한다
(2026-09-12 새벽 추가. 정지 차량이 있으면 차로마다 빈 거리를 재서 최대 두 칸까지 옮겨 지나고,
원래 차로가 비면 바로 돌아온다). `!! 옛 방식 - 차로표에 lane_cs 없음` 이면 2)단계를 안 돌린
것이다. 계획기가 이상하면 `--avoid-classic` 을 붙여 옛 회피로 되돌린다 (`docs/field_card.md` 5).

`config.toml` 의 `host` 가 VTD PC IP(`192.168.50.11`)여야 한다. 확인만 할 때:
```bash
PYTHONPATH=src python3 -m vtd_tools.config
```

### 주행이 `지금 위치가 경로에서 N m 떨어져 있습니다` 로 거부하면

허용치는 25 m 다 (`drive_ego_route.py` 의 `OFFTRACK`, 2026-09-11 기준 :107). 우회 옵션은 **없다.**
먼저 화면의 **N 값**을 본다.

- **N 이 25~40 m** — `data/course.csv` 의 `seq 1` 좌표를 나머지 waypoint 가 그리는
  방향으로 도로 쪽 몇 m 안쪽으로 옮기고 2)단계를 다시 돌린다 (113초).
  첫 점이 도로에 붙으면 생성 경로의 시작도 ego 쪽으로 당겨진다.
- **N 이 수백 m** — 좌표 문제가 아니다. 경로 파일이 다른 코스이거나 운영측이 ego 를
  다른 곳에 놓은 것이다. 고치지 말고 운영측에 확인한다.
- **`seq 1` 을 지우면 안 된다.** 출발 지점이 통째로 바뀐다.

참고로 이 검사는 경로 전체에서 가장 가까운 점까지의 거리를 잰다. ego 가 경로 중간에
놓였다면 거부 대신 `경로 N m 지점에서 이어갑니다` 가 뜨고 그 지점부터 달린다
(앞 구간 미주행 = 감점이지만 완주는 가능하다).
보유 경로 4개 실측으로는 첫 waypoint 이탈이 최대 3.55 m 라 여유가 충분하다.

---

## 당일 이상 상황 판단표

| 증상 | 확인할 것 | 행동 |
|---|---|---|
| `check_link.sh` 에 FAIL 이 섞여 나온다 | **6번(TCP 9910) 한 줄만** 본다 | PASS 면 그대로 1)단계로 진행 |
| `seq N 이 생성 경로에서 X m 떨어져 있다` | N 이 1 인가만 본다 | 2 이후면 정상, 진행 |
| 주행이 `지금 위치가 경로에서 N m 떨어져 있습니다` 로 거부 | N 값을 본다 | 25~40 이면 `seq 1` 을 도로 쪽으로 옮겨 2)단계 재실행(**`seq 1` 삭제 금지**). 수백이면 운영측 호출 |
| 주행 중 `재연결 성공 (N회째)` 가 반복 | 아무것도 확인하지 않는다 | **아무것도 치지 않는다. 치면 실격.** 차가 완전히 멈춘 뒤 재평가 기회가 있을 때만, 재주행 전에 9910 점유를 확인한다 |
| `ls /media/$USER/` 가 비어 있다 | USB 물리 연결 → `lsblk -f` 로 장치 인식 여부 | 인식되면 `udisksctl mount -b /dev/sdX1` 로 수동 마운트. 안 보이면 운영측에 재삽입 요청 |
| 주행 시작 로그에 `!` 띠와 `!! stops 표 없음` / `!! curv 표 없음` | `stops`/`curv` 파일이 경로 이름대로 있는지 | **즉시 중단.** `run_course.sh` 재실행(113초). 그냥 달리면 신호 정지가 꺼진 채라 적색 무정차(중대 -6)가 정지선마다 붙는다 |
| `참가자 인터페이스에서 자세 데이터를 못 받았습니다 (Init/Start 상태 확인)` | 당일은 VTD 가 운영측 PC 라 **우리가 손댈 수 없다** → 운영측에 "Start 됐는지" 확인 요청 | (연습 1대 구성에서만) `pgrep -f Traffic/ghostdriver` 가 비어 있으면 Traffic 모듈이 죽은 것. 09-12 새벽 실측: Ego 리스폰 반복 뒤 죽었고 SCP 는 멀쩡히 먹어 `reload_scenario.sh` 가 "요청과 일치" 까지 찍는다. 살리는 법은 메모리 `vtd-traffic-module-restart` |

**6번이 PASS 인데도 FAIL 이 남는 단계** — 당일에 이래도 되는 것과 안 되는 것:

- **4번 ping** — ICMP 는 안내문 포트표에 없다. FAIL 이어도 무시하고 진행한다.
- **7번 UDP 9912** — 우리 코드에 수신부가 없다. 스크립트가 `9912 수신부는 없다(정상)` 이라고
  직접 적어준다. 무시한다.
- **1·2·3·5번** — 우리 PC 의 대회망 설정을 본다. 당일 FAIL 이면 **진짜 문제다.**
  안내가 전부 `-> setup_vtd_net.sh 실행` 으로 나온다. 먼저 고친다.

문구로 3초에 가른다. `상대 PC 에서 VTD 기동 + 시나리오 Init/Start 가 끝나야 열린다` 는
6번에만 나오고, 이것만이 "VTD 준비 안 됨" 신호다.

## 당일 쓰지 않는 명령 — 이유

| 명령 | 왜 안 쓰나 |
|---|---|
| `set_ego_start` | 제어기 PC 의 로컬 XML 을 고치는데 VTD 는 VTD PC 의 XML 을 읽는다. **효과가 없고 "설정했다"는 착각만 만든다** |
| `reload_scenario.sh` | SCP 48179 가 필요한데 안내문 포트표에 없다. 시나리오 로드는 운영측 몫이다 |
| `scripts/status.sh` | RDB 48190 이 필요한데 포트표에 없다 |
| `scripts/view_*.sh` | SCP 48179 가 필요하다. 게다가 카메라 이름이 겹쳐 되돌리려면 VTD 재기동이 필요하다 |
| `scripts/race_day.sh` | **로컬 1대 연습용이다.** 이 PC 에서 `vtdStop.sh` / `vtdStart.sh` 로 VTD 를 띄우고 `reload_scenario` 로 시나리오까지 올린 뒤 주행한다. 당일은 VTD 가 운영측 PC 에서 돌고 시나리오도 운영측이 올리므로 **절차 자체가 안 맞는다. 당일 사용 금지.** 스크립트 첫 줄 주석이 한때 "대회/사전테스트 당일" 이라고 적고 있었다 (2026-09-11 정정). 또 `TASK_HOST` 기본값이 `127.0.0.1` 이라 `config.toml` 의 host 도 안 따른다 |
| `drive_ego_route --camera` | 화면 캡처(x11grab)라 IG 창이 있는 VTD PC 에서만 된다. 없어도 신호등은 정상 동작한다 — 신호는 9910 패킷의 offset 1104/1108 에서 온다. 잃는 건 보호구역 감속뿐인데 순항 7.9 m/s(28.4 km/h)가 이미 30 km/h 아래다 |
| `make_ego_scenario` | 시나리오를 우리가 안 만든다 |

## 주행 시작 후 — 아무것도 치지 않는다

`4)` 를 친 뒤로는 **키보드에서 손을 뗀다.**
차가 끊겨도, 멈춰도, 안 움직여도 마찬가지다. **건드리면 실격이다 — 나를 포함해 전원.**
미완주로 끝나는 게 실격보다 낫다.

---
---

# 2부. 연습 전용 — VTD 를 직접 켠다 (당일 금지)

## 1. lmgrd
```bash
sudo bash -c 'B="/msc/MSC.Software/MSC Licensing/Beryllium"; nohup "$B/lmgrd" \
  -c "$B/license.dat" -l "/msc/MSC.Software/MSC Licensing/LOG/lmgrd.log" \
  -local -2 -p -x lmremove >/dev/null 2>&1 &'

ps -eo args --no-headers | grep -E 'lmgrd|MSC' | grep -v grep
ss -ltn | grep 27500
```

## 2. VTD 기동
```bash
echo $DISPLAY
cd ~/VIRES/VTD.2025.2/bin
DISPLAY=:1 nohup ./vtdStart.sh > /tmp/vtdStart.log 2>&1 &

grep -c 'success \[task running = true\]' /tmp/vtdStart.log     # 5 면 완료
```

## 3. ScenarioEditor 닫기
```bash
pgrep -af 'ScenarioEditor/scenarioEditor'
pkill -f 'xterm.*-title ScenarioEditor'; pkill -f 'ScenarioEditor/scenarioEditor'
```

## 4. 시나리오 로드 → Init → Start
```bash
cd ~/vtd_ws_claude
scripts/reload_scenario.sh HL_FMA_VTD_LivingLab_EgoRoute.xml
```
**시나리오 파일명을 반드시 적는다.** 생략하면 기본값이
`HL_FMA_VTD_LivingLab_NewPlayer.xml` 이라 엉뚱한 시나리오가 올라간다
(New Player 가 살아 있고 Ego 출발점도 다르다).
`./bin/vtd reload_scenario` 는 없는 명령이다 — 셸 스크립트를 직접 부른다.

## 5. 기동 확인
```bash
ss -ltn | grep -E '9910|48179|48190'
scripts/status.sh
```

## 1~5 를 스크립트로 (lmgrd 제외)
```bash
NO_DRIVE=1 scripts/race_day.sh
```

## 6. 로컬 주행

새 경로로 처음 달리기 전에는 Ego 출발점을 맞춘다 (연습 전용 — 1대 구성이라 효과가 있다):
```bash
./bin/vtd set_ego_start data/course.route.csv
```
**경로 CSV 하나만 준다. 두 번째 인자(시나리오)는 주지 말 것** — `paths.find()` 를 안 거쳐
파일명만 적으면 그대로 실패한다. 생략하면 기본값이 EgoRoute.xml 로 맞는다.
빼먹으면 `지금 위치가 경로에서 N m 떨어져 있습니다` 로 주행을 거부한다.
(고친 뒤에는 4장 리로드를 다시 해야 반영된다.)

```bash
VTD_HOST=127.0.0.1 ./bin/vtd drive_ego_route data/course.route.csv 7.9
```

## 7. 로그 남기며 주행
```bash
./bin/vtd drive_ego_route data/course.route.csv 7.9 --log /tmp/run1.bin > /tmp/run1.log 2>&1
```

## 8. 분석
```bash
./bin/vtd analyze_tl /tmp/run1.bin
./bin/vtd analyze_tl /tmp/run1.bin data/course.route.csv
./bin/vtd analyze_tl /tmp/run1.bin --csv > /tmp/tl.csv
sort -t, -k2 -g /tmp/run1.bin.ctrl.csv | tail -5
```

## 9. 종료
```bash
cd ~/VIRES/VTD.2025.2/bin && ./vtdStop.sh

ss -ltn | grep -E '9910|48179|48190'
ps -eo args --no-headers | grep 'VIRES/VTD' | grep -v grep

pkill -9 -f 'vtdStart.sh'
pkill -9 -f 'VIRES/VTD.2025.2/Runtime/Core/SimServer/simServer'
pkill -9 -f 'VIRES/VTD.2025.2/Runtime/Core/VtGui/Vtgui'
pkill -9 -f 'SimServer/startSlave.sh'
pkill -9 -f 'ParamServer/paramServer'
pkill -9 -f 'TaskControl/taskControl'
pkill -9 -f 'Traffic/ghostdriver'
pkill -9 -f 'ScenarioEditor/scenarioEditor'
pkill -9 -f 'Runtime/Tools/ViTee/viTee'
for t in ParamServer TaskControl Traffic hlvtdMediaMTX hlvtdLidarSender ScenarioEditor; do
    pkill -9 -f "xterm.*-title $t"
done
```

---

# 리로드 판단 한 줄 (2부 연습용. 당일에는 해당 없음)

| | 리로드 |
|---|---|
| 끊겼다 / 죽었다 | 하지 말 것 (이어받는다) |
| 완주해서 종점에 서 있다 | 해야 함 |
| 시나리오 XML 고쳤다 | 해야 함 |

리로드 후에는 주행 프로그램을 반드시 다시 띄운다.

---

# 부록. 왜 이렇게 하나 (구 해설판에서 옮김)

- **받은 CSV 를 항상 `course.csv` 로 복사하는 이유** — 뒤 단계가 전부 이 고정 이름을
  전제로 돌아간다. 그날 받은 파일명을 매번 타이핑할 일이 없어진다.
- **경로 생성을 접속 확인보다 먼저 하는 이유** — 경로 생성이 실패하는 CSV 가 실제로 있다.
  VTD 가 준비되기를 기다렸다가 발견하면 15분 중 1~2분을 그냥 날린다.
  이 단계는 VTD 가 안 켜져 있어도 돌아간다.
- **복구 명령을 당일 문서에 적어두지 않는 이유** — 급할 때 눈에 보이면 친다.
  기술적으로는 주행 프로그램을 다시 띄우면 경로 중간부터 이어받지만(2부 7장),
  **당일에는 그 선택지가 없다.** 미완주가 실격보다 낫다.
- **`Scenario Editor` 를 열어두면 안 되는 이유** — 시나리오 파일을 메모리에 들고 있다가
  나중에 조용히 덮어쓴다. 연습(2부)에서만 해당된다.

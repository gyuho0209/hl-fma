# 대회/사전테스트 당일 치트시트

그대로 복사-붙여넣기 하는 용도. 증상별 트러블슈팅은 `docs/field_card.md` 참고.

대회 절차 5단계 중 **3번(경로 전달)** 은 이 문서의 1~2장, **4번(시뮬레이션 시작) + 5번(제어기 작동 시작)** 은 3장의 스크립트 하나로 끝난다.

---

## 0. 시계 돌기 전에 확인

- **Scenario Editor 창이 열려 있으면 반드시 닫을 것.** 열려 있으면 시나리오 파일을 조용히 덮어쓴다.
- VTD가 이미 떠 있어도 상관없다. 3장 스크립트가 알아서 정리하고 새로 켠다.
- 접속 설정 확인 (VTD가 다른 PC면 IP부터 물어볼 것):

```bash
cd ~/vtd_ws_claude
PYTHONPATH=src python3 -m vtd_tools.config
```

---

## 1. USB에서 경로 CSV 받기 — 사람이 직접 하는 유일한 단계

USB 마운트 위치 확인:

```bash
ls /media/$USER/
```

받은 CSV를 **고정 이름 `course.csv`** 로 복사한다. `< >` 부분만 그날 값으로 바꾼다:

```bash
cp "/media/$USER/<USB이름>/<받은파일명>.csv" ~/vtd_ws_claude/data/course.csv
```

복사됐는지 확인:

```bash
ls -la ~/vtd_ws_claude/data/course.csv
head -3 ~/vtd_ws_claude/data/course.csv     # seq,x,y 형식인지
```

> 원본 파일명이 뭐가 되든 항상 `course.csv` 로 복사하는 이유: 뒤 단계가 전부 이 고정 이름을
> 전제로 돌아가서, 파일명을 매번 타이핑할 일이 없어진다.

---

## 2. 경로 생성 + 점검 (VTD 안 켜져 있어도 된다, 약 60초)

```bash
cd ~/vtd_ws_claude
scripts/run_course.sh data/course.csv 7.9
```

`data/course.route.csv`, `course.route.stops.csv`, `course.route.curv.csv` 세 개가 만들어진다.

| 결과 | 대응 |
|---|---|
| `이상 없음` | 3장으로 |
| `seq N 이 생성 경로에서 X m 떨어져 있다` | 5~10 m면 그냥 진행. 20 m 넘으면 waypoint 옮겨 재생성 |
| `곡률 매칭 실패가 X%` | 30~50%면 속도를 낮춤. 50% 넘으면 주행 때 `--no-road-curv` |
| `seq N -> M 경로를 찾지 못했습니다` | 두 waypoint 사이에 도로 연결이 없다. `field_card.md`의 "경로 생성이 실패한다" 항목대로 해당 waypoint를 도로 쪽으로 몇 m 옮기거나 빼고 재생성 |

**이 단계를 시뮬레이션 시작 전에 하는 이유**: 경로 생성이 실패하는 CSV가 실제로 있다.
VTD를 켜고 나서 발견하면 15분 중 1~2분을 그냥 날린다.

---

## 3. 시뮬레이션 시작 + 주행 — 스크립트 하나 (대회 절차 4번 + 5번)

```bash
cd ~/vtd_ws_claude
scripts/race_day.sh
```

순항속도를 바꾸려면 (기본 7.9 m/s, 실측 피크 29.6 km/h):

```bash
scripts/race_day.sh 10
```

스크립트가 하는 일 (각 단계마다 진행 상황을 출력한다):

| 단계 | 내용 |
|---|---|
| 0/5 | 기존 VTD 프로세스가 있으면 완전히 정리 |
| 1/5 | `vtdStart.sh` 를 백그라운드로 실행 (마지막 줄이 응답 대기라 종료를 기다리면 매달린다) |
| 2/5 | TaskControl/VtGui 기동 + SCP 포트(48179) 응답을 2초 간격 폴링 (최대 90초). 확인되면 자동으로 뜬 ScenarioEditor 를 닫는다 |
| 3/5 | `reload_scenario.sh HL_FMA_VTD_LivingLab_EgoRoute.xml` (Stop→Load→Init→Start) |
| 4/5 | 9910 포트가 실제로 열릴 때까지 2초 간격 폴링 (최대 60초). 안 열리면 리로드 1회 자동 재시도, 그래도 안 되면 명확한 에러 내고 종료 |
| 5/5 | `bin/vtd drive_ego_route data/course.route.csv <속도>` 실행 |

> **"5/5 주행 시작" 이 출력된 뒤로는 컨트롤러 PC를 조작하지 말 것.**
> 대회 규정상 제어기 작동 시작 후 조작하면 시험 즉시 종료 + 미완주 처리다.

---

## 4. 주행 중/후

차를 보고 싶으면 **주행 시작 전에** 별도 터미널에서:

```bash
scripts/view_chase.sh "Ego" 28
```

주행이 중간에 끊겼거나 Ctrl+C 했을 때 — **그냥 주행 명령만 다시 띄운다** (경로 중간부터 이어받는다):

```bash
./bin/vtd drive_ego_route data/course.route.csv 7.9
```

> 이때 `race_day.sh` 나 `reload_scenario.sh` 를 다시 돌리면 안 된다.
> 리로드하면 Ego가 출발점으로 순간이동해서 15분 슬롯이 날아간다.

막혔을 때는 `docs/field_card.md` 의 "4. 막혔을 때 — 증상별 대응" 을 볼 것.

# 혼자 실행하기 — 명령 모음

Claude Code 없이 터미널에서 직접 돌리는 방법. 전부 `cd ~/vtd_ws_claude` 에서 실행한다.

파이썬 표준 라이브러리만 쓰므로 설치할 것이 없다.

---

# 가장 빠른 시작

## IP 연결이라는 단계는 없다

VTD 가 **같은 PC** 에 있으면 아무것도 안 해도 된다. 도구들이 알아서 `127.0.0.1:9910` 으로 붙는다.

**다른 PC** 일 때만 명령 앞에 한 마디 붙인다.

```bash
VTD_HOST=192.168.50.11 ./bin/vtd drive_ego_route route_seq_test.csv 8.3
```

---

## 1. VTD 켜고 ✓ 버튼

```bash
cd ~/VIRES/VTD.2025.2/bin && ./vtdStart.sh -select
```

창이 뜨면 툴바의 **체크(✓)** 를 누른다. Traffic·IG 창들이 뜬다.
**▶(재생)은 안 눌러도 된다.** 다음 단계가 대신 한다.

## 2. 시나리오 올리기 (= 시뮬레이션 시작)

```bash
cd ~/vtd_ws_claude
scripts/reload_scenario.sh HL_FMA_VTD_LivingLab_EgoRoute.xml
```

이 한 줄이 **Stop → 시나리오 읽기 → Init → Start** 를 다 한다. 약 24초.

끝에 이게 나오면 정상이다.

```
"ALL_EXT_PLAYERS":	1 player
"ALL_INT_PLAYERS":	1 player
```

## 3. 도는지 확인

```bash
scripts/status.sh
```

```
simTime = 8.960 s
  Ego            x=     4.81 y=   -24.61    0.00 m/s
  Lead Vehicle   x=    85.11 y=    62.55   12.77 m/s
```

`simTime` 이 올라가면 도는 것이다. `RDB 데이터 없음` 이면 2번을 다시 한다.

## 4. 주행

```bash
./bin/vtd drive_ego_route route_seq_test.csv 8.3
```

`8.3` 이 순항속도[m/s]. 823 m 를 약 146초에 완주한다.
차를 보고 싶으면 **주행 전에** `scripts/view_chase.sh "Ego" 28`.

---

## 네 줄로 한 번에

```bash
cd ~/vtd_ws_claude
scripts/reload_scenario.sh HL_FMA_VTD_LivingLab_EgoRoute.xml
scripts/status.sh
./bin/vtd drive_ego_route route_seq_test.csv 8.3
```

---

## 자주 막히는 곳 넷

**명령을 보냈는데 VTD 가 반응이 없다 / 다른 지도가 올라와 있다**
→ **`config.toml` 의 `host` 를 먼저 본다.** SCP 가 그 IP 로 나간다.
  VTD 가 이 PC 에서 도는데 host 가 대회망 IP 면, 명령이 전부 허공으로 간다.
  **그런데 아무 오류도 안 뜬다** (아래 7b 참조).

**`자세 데이터를 못 받았습니다`**
→ 2번을 안 했거나 실패했다. `scripts/reload_scenario.sh` 를 다시 한다.

**차가 안 움직인다 (simTime 은 도는데)**
→ 시나리오의 Ego 가 `Control="internal"` 로 바뀌었다. 반드시 `external` 이어야 한다.

**Ctrl+C 로 끊었다 / 프로그램이 죽었다**
→ **그냥 4번을 다시 실행한다.** 경로 중간이어도 이어받는다
  (`경로 644 m 지점에서 이어갑니다` 가 뜬다).
→ **이때 2번(리로드)을 하면 안 된다.** 차가 출발점으로 순간이동한다.

---

아래는 상황별 자세한 명령이다.

---

## 0. 지금 상태 확인

```bash
./bin/vtd --help                      # 도구 목록
PYTHONPATH=src python3 -m vtd_tools.config   # 접속 설정(IP/포트) 확인
ss -lnt 'sport = :9910'               # VTD 참가자 포트가 열렸나
scripts/status.sh                     # 차량들이 어디 있나 (RDB 기준)
```

`status.sh` 가 `RDB 데이터 없음` 이면 시뮬레이션이 안 돌고 있다.

---

## 1. VTD 켜고 시나리오 올리기

```bash
cd ~/VIRES/VTD.2025.2/bin && ./vtdStart.sh -select     # VTD 실행 (GUI)
cd ~/vtd_ws_claude
scripts/reload_scenario.sh HL_FMA_VTD_LivingLab_EgoRoute.xml
```

끝에 `ALL_EXT_PLAYERS: 1 / ALL_INT_PLAYERS: 1` 이 나오면 정상이다.

**GUI 의 ✓/▶ 만 눌러서는 시나리오 수정이 반영되지 않는다.** 반드시 이 스크립트를 쓸 것.

카메라를 옮기고 싶으면:

```bash
scripts/view_chase.sh "Ego" 28        # 뒤에서 따라가기
scripts/view_bird.sh "Ego" 80         # 위에서 내려다보기
```

---

## 2. 주행

### 대회 형식 (waypoint CSV 를 받았을 때)

```bash
scripts/run_course.sh <받은waypoint.csv> 8.3
```

경로·정지선·곡률 세 파일을 만들고 점검까지 한다. 약 60초, **코스 길이와 무관**.
끝에 주행 명령을 찍어주므로 복사해서 쓰면 된다.

### 이미 만들어 둔 경로로

```bash
./bin/vtd drive_ego_route route_seq_test.csv 8.3        # 823 m, 약 146초
./bin/vtd drive_ego_route path_alt.csv 8.3              # 2202 m
./bin/vtd drive_ego_route path03_raw.csv 8.3            # 2812 m
```

두 번째 인자가 순항속도[m/s]다. **8.3 = 30 km/h** 를 기본으로 쓴다
(제한속도를 알 방법이 없어서. `docs/field_card.md` 2장 참고).

폴백 플래그:

| 플래그 | 언제 |
|---|---|
| `--ignore-lights` | 신호 판정이 이상할 때. 신호 무시 |
| `--no-road-curv` | 곡률 매칭이 나쁠 때. 폴리라인 곡률로 |
| `--loop` | 종점에서 처음으로 돌아가 반복 |

**중간에 죽어도 그냥 다시 띄우면 이어받는다.** 시나리오를 리로드하지 말 것
(리로드하면 Ego 가 출발점으로 순간이동한다).

---

## 3. 패킷 들여다보기

주행 프로그램과 **동시에 못 쓴다.** 9910 은 클라이언트 하나만 받는다.

```bash
./bin/vtd probe_obj 20            # 오브젝트 배열 슬롯별로 표로 (읽기 전용)
./bin/vtd probe_obj 20 --hex      # 원본 바이트도 같이
./bin/vtd probe_tl 120            # 신호등 id/상태가 바뀔 때만 출력
./bin/vtd probe_pkt               # 패킷 크기/슬롯 수를 가정 없이 실측
```

`probe_obj` 로 알 수 있는 것: 지금 몇 개가 들어와 있나(상한 30), 거리순 정렬인가,
치수로 종류가 갈리나.

`probe_pkt` 는 **다른 PC 의 VTD 에 붙일 때** 쓴다. 스펙이 같은지 확인한다.

```bash
VTD_HOST=192.168.50.11 ./bin/vtd probe_pkt
```

> `probe_pkt` 는 제어를 보내므로 차가 조금 움직인다. 주행 전에 쓰거나 쓴 뒤 리로드할 것.
> `probe_obj` / `probe_tl` 은 수신만 한다.

---

## 4. 다른 PC 의 VTD 에 붙기

우선순위는 **환경변수 > config.toml > 기본값** 이다.

```bash
# 한 번만
VTD_HOST=192.168.50.11 ./bin/vtd drive_ego_route route_seq_test.csv 8.3

# 계속 쓸 거면
cp config.toml.example config.toml
# config.toml 의 host 를 고친다
PYTHONPATH=src python3 -m vtd_tools.config     # 반영됐는지 확인
```

셸 스크립트(`scripts/*.sh`)도 같은 값을 본다.

---

## 5. 주행 로그 읽기

로그를 파일로 받아두면 나중에 뜯어볼 수 있다.

```bash
./bin/vtd drive_ego_route route_seq_test.csv 8.3 > run.log 2>&1
```

> **`| head` 나 `| tail` 로 파이프하지 말 것.** 파이프가 닫히면 주행 프로그램까지 죽는다.
> 파일로 받고 나서 보는 게 안전하다.

```bash
tail -2 run.log                                       # 완주했나

# 최대 횡오차
grep -o '횡오차 *[0-9.]* m' run.log | grep -o '[0-9.]*' | sort -g | tail -1

# 1.0 m 초과 프레임 수 (차선을 물기 시작하는 값)
grep -o '횡오차 *[0-9.]* m' run.log | grep -o '[0-9.]*' | awk '$1>1.0' | wc -l

# 오차가 어디서 나는지 상위 6곳
grep -o '^ *[0-9]*m .*횡오차 *[0-9.]* m' run.log \
  | sed 's/^ *\([0-9]*\)m .*조향 \([+-][0-9.]*\) .*횡오차 *\([0-9.]*\) m/\3 \1 \2/' \
  | sort -rg | head -6

grep -c '정지선 대기' run.log      # 신호에 선 프레임 수
grep -c '\[보행자' run.log         # 보행자 제동 프레임 수
grep -c '이탈' run.log             # 경로이탈 (0 이어야 정상)
grep '막혀 있다' run.log           # 교착 경고
```

### 기준선 (2026-09-02 실측, 깨끗한 시나리오 / 8.3 m/s)

| 코스 | 시간 | 최대 횡오차 | >1.0 m |
|---|---|---|---|
| `route_seq_test.csv` 823 m | 146초 | 0.75 ~ 0.88 m | 0 |
| 2816 m | 491초 | 0.91 m | 0 |

같은 조건에서 이보다 나빠지면 뭔가 바뀐 것이다.

---

## 6. 시험용 시나리오

보관해 둔 것들이 있다. 경로는
`~/VIRES/VTD.2025.2/Data/Projects/SampleProject/Scenarios/` 다.

| 파일 | 내용 |
|---|---|
| `...NewPlayer.xml.bak_before_pedestrian_0902_0127` | **깨끗한 원본** (복원용) |
| `...NewPlayer.xml.with_testfixtures_0902` | 보행자 3 + 무단횡단자 + 라바콘 |
| `...NewPlayer.xml.with_30slot_test_0902` | 라바콘 35 + 가려진 보행자 |

### 바꾸는 법

```bash
S=~/VIRES/VTD.2025.2/Data/Projects/SampleProject/Scenarios
cp $S/HL_FMA_VTD_LivingLab_NewPlayer.xml.with_testfixtures_0902 \
   $S/HL_FMA_VTD_LivingLab_NewPlayer.xml
./bin/vtd make_ego_scenario $S/HL_FMA_VTD_LivingLab_NewPlayer.xml \
                            $S/HL_FMA_VTD_LivingLab_EgoRoute.xml
scripts/reload_scenario.sh HL_FMA_VTD_LivingLab_EgoRoute.xml
```

**규칙 셋**

1. **반드시 `NewPlayer.xml` 을 고친다.** `EgoRoute.xml` 은 `make_ego_scenario` 가
   재생성하므로 직접 고치면 사라진다.
2. **Scenario Editor 를 닫아 둔다.** 열려 있으면 파일을 메모리에 들고 있다가
   나중에 저장하는 순간 조용히 덮어쓴다.
3. **고치기 전에 백업**한다. 되돌릴 곳이 없으면 곤란해진다.

미리보기로 안전하게 확인할 수 있다.

```bash
./bin/vtd make_ego_scenario $S/HL_FMA_VTD_LivingLab_NewPlayer.xml /tmp/preview.xml
diff $S/HL_FMA_VTD_LivingLab_EgoRoute.xml /tmp/preview.xml
```

---

## 7. 점검

```bash
python3 -m unittest discover -s tests -v     # VTD 없이 돈다, 약 33초
```

재연결을 실제 VTD 로 보려면 중계기를 끼운다.

```bash
python3 tests/tcp_cutter.py --listen 19910 --to 9910 --cut-after 12 --cuts 3 &
VTD_TASK_PORT=19910 ./bin/vtd drive_ego_route route_seq_test.csv 8.3
```

---

## 7b. SCP 가 조용히 실패한다 — 지도가 다르게 올라오는 원인

**증상.** 시나리오를 올렸는데 다른 지도가 보인다. Scenario Editor 에 우리 맵이
아닌 것이 떠 있다. `reload_scenario.sh` 는 `[1/4]`~`[4/4]` 를 다 찍고 정상 종료한다.

**원인은 `<Layout>` 이 아니다.** 이걸 먼저 못 박아 둔다 —
`HL_FMA_VTD_LivingLab_*.xml` 5개 사본(VTD 현재본·백업 2개·저장소 2개) **전부**
`<Layout Database="…LivingLAB…opt.osgb" File="…/HL_FMA_VTD_LivingLab.xodr"/>` 를
갖고 있다. 누락이 없다. [확인됨, 2026-09-10 전수 확인]

**진짜 원인: SCP 가 `config.toml` 의 `host` 로 나가고, 실패해도 아무 말이 없다.**

`scripts/_scp.sh` 는 `_env.sh` 를 통해 `VTD_HOST` 를 읽는다. 그 값은
`config.toml` 의 `[net] host` 다. 지금 값은 대회망 IP (`192.168.50.11`) 다.
VTD 가 **이 PC** 에서 돌고 있으면 `127.0.0.1` 에 열려 있는데, 명령은 대회망 IP
로 나가서 아무 데도 닿지 않는다.

그리고 예전 `_scp.sh` 의 마지막 줄이 `... | grep -E "sendTestMessage|error|ERROR" || true`
라서 **실패해도 출력 0줄 / 종료코드 0** 이었다. 두 겹으로 삼켰다 — `|| true` 가
종료코드를 덮었고, grep 패턴이 실제 실패 문구를 안 잡았다. 닿지 않는 호스트에서
나오는 것은 `FATAL (PortTCPClient): "…select failed"` 와 `could not open client
port` 인데 둘 다 error/ERROR 가 아니다. 실측:

```
$ ./scripts/_scp.sh '<SimCtrl><Stop/></SimCtrl>'      # host 가 안 닿는 상태
[종료코드 0]                                           # 출력이 한 줄도 없다
```

`reload_scenario.sh` 는 이 종료코드를 안 보므로 `[1/4] Stop … [4/4] Start` 를
그대로 다 찍었다. **성공한 것과 화면이 똑같았다.**

**2026-09-11 에 고쳤다** (세션 A 가 두 번 더 걸린 뒤).

- `_scp.sh` 가 **실패하면 0이 아닌 값으로 끝난다.** 판정 셋: `timeout`(124),
  scpGenerator 종료코드, 출력의 `FATAL` / `could not open client port`.
  실패하면 보낸 호스트와 명령을 같이 찍는다.
- `reload_scenario.sh` 가 **단계마다 실패를 보고 거기서 멈춘다.**
- 로드 뒤 **정말 그 시나리오가 올라갔는지 확인한다** (아래 3번).
- 기본 시나리오를 `NewPlayer.xml` -> **`EgoRoute.xml`** 로 바꿨다
  (`race_day.sh` 와 같은 것). 인자 없이 부르면 경고를 찍는다. [확인됨, 2026-09-10 실측]

그래서 `LoadScenario` 가 도착하지 않고, VTD 는 **직전에 올라와 있던 시나리오를
그대로 들고 있는다.** 데모 시나리오가 먼저 올라와 있었다면 그 지도가 보인다.

**지도 지문 (도로 수로 한 번에 가른다)**

| 지도 | 도로 수 | 어디서 오나 |
|---|---|---|
| `HL_FMA_VTD_LivingLab.xodr` | **651** | 우리 것 |
| `Germany_2018.xodr` | **135** | `TrafficDemo.xml` 등 배포 데모 |

**당일 절차에 넣을 것**

1. 명령을 보내기 전에 **어디로 보내는지 먼저 확인한다.**

   ```bash
   . scripts/_env.sh && echo "$VTD_HOST:$VTD_SCP_PORT"
   ```

2. VTD 가 같은 PC 에서 돌면 `config.toml` 의 `host` 를 `127.0.0.1` 로 두거나
   `VTD_HOST=127.0.0.1` 을 앞에 붙인다. 환경변수가 `config.toml` 을 이긴다.

3. 올린 뒤 **정말 그게 올라갔는지 확인한다.** 화면만 보고 넘기지 않는다.
   `reload_scenario.sh` 가 자동으로 하지만, 손으로 보려면 VTD 가 도는 PC 에서:

   ```bash
   grep -a "scenario file is" /tmp/taskRec_TaskControl.txt | tail -1
   grep -a -A5 "Player selections:" /tmp/taskRec_Traffic.txt | tail -6
   ```

   첫 줄이 **TaskControl 이 실제로 읽은 파일**이다. 요청한 것과 다르면 안 바뀐 것이다.
   둘째가 플레이어 수다 (EgoRoute 는 Ego 1 EXT + 4 INT = 5).
   지도까지 가르려면 도로 수를 본다 (우리 맵 651 / Germany_2018 데모 135).

   **VTD 가 다른 PC 면 이 파일들이 여기 없다.** 그때는 확인이 안 되므로 VTD PC 에서
   직접 봐야 한다. `reload_scenario.sh` 가 그렇게 안내하고 종료코드 0 으로 끝낸다.

4. **당일에는 시나리오 파일명을 반드시 인자로 준다.** 기본값은 이제
   `EgoRoute.xml` 로 `race_day.sh` 와 같지만, 인자 없이 부르면 경고가 찍힌다.
   (2026-09-11 이전 기본값은 `NewPlayer.xml` 이라 조용히 다른 시나리오가 올라갔다.)

   ```bash
   scripts/reload_scenario.sh HL_FMA_VTD_LivingLab_EgoRoute.xml
   ```

5. `<SimCtrl><Start/></SimCtrl>` 을 **두 번** 보내야 도는 경우가 있다.
   [세션 A 보고, 2026-09-10] — 재현 조건은 아직 안 정해졌다. [미확인]
   `simTime` 이 안 올라가면 Start 를 한 번 더 보낸다.

**교훈: 실패해도 종료코드 0 인 명령은 "보냈다"를 "닿았다"로 착각하게 만든다.**
보낸 쪽이 아니라 **받은 쪽 상태**로 확인한다 (도로 수, `simTime`).

---

## 8. 문제가 생기면

증상별 대응은 **`docs/field_card.md`** 에 있다. 현장에서는 그걸 본다.

배경 지식과 그동안의 조사 기록은:

| 문서 | 내용 |
|---|---|
| `docs/vtd_usage.md` | VTD 운용법, 신호 대응, 차선이탈 수정 이력 |
| `docs/field_card.md` | 현장 절차 카드 (시간 예산, 증상별 대응) |
| `proposal/*.md` | 조사·판단 기록 (우회 계획, 교착, 재연결, 횡오차, 30슬롯) |

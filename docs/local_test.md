# 로컬 테스트 — VTD 를 직접 켜서 주행까지

> ## ★ 대회 당일에는 쓰지 않는다
> 대회에서는 **운영측이 VTD 를 켠다.** 우리가 켜면 안 된다.
> 당일 절차는 `docs/race_day_cheatsheet.md` 하나만 본다.
> 이 문서는 **연습과 2대 테스트 전용**이다.

VTD 를 GUI 로 켜 오던 것을 명령으로 정리한 것이다. 다른 PC 를 VTD 로 쓸 때
그 PC 에서 그대로 따라 치면 된다.

주행 명령 자체와 로그 읽는 법은 `docs/runbook.md` 에 더 자세히 있다.
증상별 대응은 `docs/field_card.md`.

---

## 0. 한눈에

```bash
# VTD PC 에서
sudo bash -c 'B="/msc/MSC.Software/MSC Licensing/Beryllium"; nohup "$B/lmgrd" \
  -c "$B/license.dat" -l "/msc/MSC.Software/MSC Licensing/LOG/lmgrd.log" \
  -local -2 -p -x lmremove >/dev/null 2>&1 &'      # 재부팅 후 한 번만
cd ~/VIRES/VTD.2025.2/bin && DISPLAY=:1 nohup ./vtdStart.sh > /tmp/vtdStart.log 2>&1 &
cd ~/vtd_ws_claude && scripts/reload_scenario.sh HL_FMA_VTD_LivingLab_EgoRoute.xml
ss -ltn | grep -E '9910|48179'                     # 두 줄 다 나와야 한다
VTD_HOST=127.0.0.1 ./bin/vtd drive_ego_route data/course.route.csv 7.9
```

스크립트로 묶고 싶으면 1~4단계는 이미 있다:

```bash
NO_DRIVE=1 scripts/race_day.sh     # lmgrd 는 제외. VTD 기동 + 시나리오 로드까지
```

**VTD 를 다른 PC 에 두는 2대 구성**이면 컨트롤러 PC 에서는 이것 하나로 끝난다.
랜 IP(`192.168.50.10/24`) 설정 -> 상대 PC ping/포트 확인 -> 경로 파일 점검 -> 주행까지 한다.

```bash
scripts/start_pretest.sh           # 순항속도 7.9 m/s. --no-drive 면 점검까지만
```

- IP 가 이미 맞으면 `sudo` 를 아예 안 부른다. 랜선을 옮겨 꽂아 주소가 날아갔을 때만 붙인다.
- 학교망 주소(`203.253.x.x`)가 같은 포트에 같이 붙어 있으면 경고만 한다.
  통신이 꼬이면 `--flush` 로 그 포트 주소를 전부 지우고 `192.168.50.10` 만 남긴다.
- `VTD_HOST` 가 이 PC 를 가리키면(로컬 실행) lmgrd 를 확인·기동한 뒤 `race_day.sh` 로 넘어간다.

아래는 그 스크립트가 뭘 하는지, 그리고 **깨졌을 때 어디를 보는지**다.

---

## 1. 라이선스 서버 (lmgrd)

재부팅했으면 반드시 먼저 한다. 안 띄우면 VTD 가 아예 안 뜬다.

```bash
sudo bash -c 'B="/msc/MSC.Software/MSC Licensing/Beryllium"; nohup "$B/lmgrd" \
  -c "$B/license.dat" -l "/msc/MSC.Software/MSC Licensing/LOG/lmgrd.log" \
  -local -2 -p -x lmremove >/dev/null 2>&1 &'
```

확인 (`grep -v grep` 을 빼면 자기 자신을 잡아 항상 "떠있음" 이 나온다):

```bash
ps -eo args --no-headers | grep -E 'lmgrd|MSC' | grep -v grep
ss -ltn | grep 27500
```

**실패하면 이렇게 보인다**

| 증상 | 원인 / 조치 |
|---|---|
| VTD 로그에 `licenseState != LICENSING_STATE_OK` | lmgrd 가 안 떠 있다. 위 명령 실행 |
| `Cannot create lock file. Old lockfile exists. errno=13 (/var/tmp/lockMSC)` | **sudo 없이 띄웠다.** lmgrd 는 뜨지만 벤더데몬 MSC 가 죽는다. `sudo rm -f /var/tmp/lockMSC` 후 sudo 로 재시도 |
| 27500 은 열렸는데 VTD 가 여전히 라이선스 거부 | 이 PC 전용 라이선스다. `license.dat` 의 `SERVER wego 10FFE062380C 27500` 이 hostname `wego` + enp4s0 MAC 과 일치해야 한다. **다른 PC 에서는 이 라이선스가 안 먹는다** |

> `vtdStart.sh` 는 `LM_LICENSE_FILE="27500@localhost"` 로 박혀 있다.
> 라이선스 서버를 다른 PC 에 둘 거면 이 값을 고쳐야 한다.

---

## 2. VTD 기동

```bash
cd ~/VIRES/VTD.2025.2/bin
DISPLAY=:1 nohup ./vtdStart.sh > /tmp/vtdStart.log 2>&1 &
```

- **포그라운드로 돌리지 말 것.** `vtdStart.sh` 의 마지막 줄이 `scpGenerator -w` (응답 대기)라
  SCP 가 안 붙으면 거기서 그대로 매달린다.
- `DISPLAY` 값은 PC 마다 다르다. `echo $DISPLAY` 로 먼저 확인할 것 (`:0` 인 PC 도 있다).
- 셋업은 `Data/Setups/Current -> 00_HL_VTD` 링크로 이미 정해져 있어 옵션이 필요 없다.
  바꿔야 할 때만:
  - `./vtdStart.sh -select` — 창에서 고른다 (GUI)
  - `./vtdStart.sh --setup=00_HL_VTD` — 비대화식. 원격 PC 에서 이쪽이 낫다

기동 완료 판정은 **프로세스 존재로 하면 안 된다.** TaskControl/VtGui 는 2초 만에 뜨고
VtGui 가 48179 를 바로 잡는데, 그때 SCP 를 보내면 TaskControl 이
`No handling STOP/START` 로 거부한다 (2026-09-04 실측). 로그의 성공 줄을 센다:

```bash
grep -c 'success \[task running = true\]' /tmp/vtdStart.log     # 5 가 되면 완료
```

5개는 `simServer.xml` 에서 `auto="true"` 인
ParamServer / TaskControl / Traffic / VtGui / hlvtdMediaMTX 다.

**실패하면 이렇게 보인다**

| 증상 | 조치 |
|---|---|
| 로그가 `success` 줄 없이 멈춤 | 1장(lmgrd) 부터 다시. 로그에서 `licens` 를 grep |
| xterm 창이 안 뜬다 | `DISPLAY` 가 틀렸다. `echo $DISPLAY` 로 확인 |
| 2분 넘게 5개가 안 참 | 이전 VTD 잔재. 9장(종료)으로 완전히 정리한 뒤 재시도 |

---

## 3. Scenario Editor 가 떠 있으면 닫는다

열려 있으면 **시나리오 파일을 메모리에 들고 있다가 나중에 조용히 덮어쓴다.**
셋업상 자동 기동은 아니지만(`auto="false"`), GUI 를 만지다 열리는 경우가 있다.

```bash
pgrep -af 'ScenarioEditor/scenarioEditor'          # 아무것도 안 나오면 정상
pkill -f 'xterm.*-title ScenarioEditor'; pkill -f 'ScenarioEditor/scenarioEditor'
```

---

## 4. 시나리오 로드 → Init → Start

```bash
cd ~/vtd_ws_claude
scripts/reload_scenario.sh HL_FMA_VTD_LivingLab_EgoRoute.xml
```

Stop → LoadScenario → Init → Start 를 SCP 로 순서대로 보낸다. 약 24초.
**GUI 의 ✓/▶ 만 눌러서는 시나리오 수정이 반영되지 않는다** (TaskControl 이 옛 사본을 캐싱).

끝에 이게 나오면 정상이다:

```
"ALL_EXT_PLAYERS":	1 player
"ALL_INT_PLAYERS":	1 player
```

**실패하면 이렇게 보인다**

| 증상 | 조치 |
|---|---|
| `No handling STOP/START` | 2장 기동이 덜 끝났다. `success` 5줄을 다시 세고 5초 더 기다린 뒤 재실행 |
| EXT/INT 가 `0 player` | 시나리오의 Ego 가 `Control="internal"` 로 바뀌었다. `external` 이어야 한다 |
| `not existent` / `Config-Error` | `grep -n 'not existent\|Config-Error' /tmp/taskRec_Traffic.txt` 로 어느 항목인지 본다 |

---

## 5. 기동 확인

```bash
ss -ltn | grep -E '9910|48179|48190'
```

| 포트 | 뜻 | 안 열렸으면 |
|---|---|---|
| 48179 | SCP 명령 | VTD 자체가 안 떴다 → 2장 |
| 9910 | 참가자 인터페이스 (Ego 조종) | 시나리오가 Start 안 됐다 → 4장 다시 |
| 48190 | RDB 스트림 (상태 읽기) | 위와 같음 |

시뮬레이션이 실제로 도는지:

```bash
scripts/status.sh        # simTime 이 올라가면 도는 것
```

`RDB 데이터 없음` 이면 4장을 다시 한다.

---

## 6. 로컬 주행

`config.toml` 의 `host` 가 다른 PC 를 가리키고 있으면 로컬 주행이 안 된다.
지금 값부터 본다:

```bash
PYTHONPATH=src python3 -m vtd_tools.config
```

한 번만 로컬로 돌릴 거면 앞에 붙인다 (우선순위: 환경변수 > config.toml > 기본값):

```bash
VTD_HOST=127.0.0.1 ./bin/vtd drive_ego_route data/course.route.csv 7.9
```

계속 로컬로 쓸 거면 `config.toml` 의 `host = "127.0.0.1"` 로 고친다.
현장에서 VTD 가 다른 PC 면 그 IP 로 되돌린다.

차를 보고 싶으면 **주행 시작 전에** 다른 터미널에서:

```bash
scripts/view_chase.sh "Ego" 28
```

---

## 7. 재주행 — 언제 리로드하고 언제 하지 말아야 하나

여기서 헷갈리면 시간을 통째로 날린다. **끊긴 경우와 완주한 경우가 정반대다.**

| 상황 | 리로드 | 이유 |
|---|---|---|
| Ctrl+C 로 끊었다 / 프로그램이 죽었다 | **하지 말 것** | 주행 프로그램은 현재 위치에서 가장 가까운 경로점을 찾아 이어받는다 (`경로 644 m 지점에서 이어갑니다`). 리로드하면 Ego 가 출발점으로 순간이동한다 |
| 완주해서 차가 종점에 서 있다 | **해야 함** | 그대로 다시 띄우면 종점 근처 인덱스를 잡는다. 종점까지 남은 거리가 판정값(`GOAL_TOL = 6.0 m`) 안이라 **몇 미터 가다 `종점 도달. 감속 정지.` 로 즉시 끝난다** |
| 시나리오 XML 을 고쳤다 | **해야 함** | TaskControl 이 옛 사본을 캐싱한다. GUI ✓/▶ 로는 반영 안 된다 |

리로드는 9910 연결을 끊지 않는다 (2026-08-31 실측). 하지만 차가 순간이동하므로
주행 프로그램은 `경로에서 N m 이탈 -> 정지` 로 끝난다.
→ **리로드한 뒤에는 주행 프로그램을 반드시 다시 띄운다.**

---

## 8. 로그 저장과 분석

`--log` 를 붙이면 9910 패킷 원본과 제어값이 같이 남는다. 사전테스트 자료 수집용이다.

```bash
./bin/vtd drive_ego_route data/course.route.csv 7.9 \
    --log /tmp/run1.bin > /tmp/run1.log 2>&1
```

| 파일 | 내용 |
|---|---|
| `/tmp/run1.bin` | 9910 수신 패킷 원본 (전 프레임) |
| `/tmp/run1.bin.ctrl.csv` | 우리가 보낸 제어값 — `station,steer,accel,signal` |
| `/tmp/run1.log` | 사람이 읽는 주행 로그 |

> **`| head` / `| tail` 로 파이프하지 말 것.** 파이프가 닫히면 주행 프로그램까지 죽는다.
> 파일로 받고 나서 본다.

신호등 검증 (오프라인, VTD 없어도 된다):

```bash
./bin/vtd analyze_tl /tmp/run1.bin                            # 상태 전이표 + id 대조
./bin/vtd analyze_tl /tmp/run1.bin data/course.route.csv      # 경로상 위치(station)까지
./bin/vtd analyze_tl /tmp/run1.bin --csv > /tmp/tl.csv        # 전 프레임 덤프
```

제어값이 튀는 구간 찾기:

```bash
sort -t, -k2 -g /tmp/run1.bin.ctrl.csv | tail -5     # 조향이 큰 곳
```

주행 로그에서 뽑는 지표(최대 횡오차, 이탈, 교착 등)는 `docs/runbook.md` 5장에 정리돼 있다.

---

## 9. 종료

```bash
cd ~/VIRES/VTD.2025.2/bin && ./vtdStop.sh
```

`vtdStop.sh` 는 taskControl / moduleManager / paramServer / vigcar / ghostdriver /
scpGenerator 를 killall 한다. **남는 것이 있다.** 확인:

```bash
ss -ltn | grep -E '9910|48179|48190'                            # 아무것도 안 나와야 한다
ps -eo args --no-headers | grep 'VIRES/VTD' | grep -v grep
```

남아 있으면 (`race_day.sh` 0/5 와 같은 목록):

```bash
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

**lmgrd 는 끄지 않는다.** 다음 VTD 기동에 그대로 쓴다.

---

## 10. 다른 PC 를 VTD 로 쓸 때 바뀌는 것

| 항목 | 확인 |
|---|---|
| 라이선스 | **`license.dat` 가 hostname+MAC 에 묶여 있다.** 다른 PC 에서는 그 PC 용 라이선스가 따로 있어야 한다. 없으면 VTD 가 안 뜬다 |
| `DISPLAY` | PC 마다 다르다. `echo $DISPLAY` |
| 셋업 | `Data/Setups/Current` 링크 확인. 없으면 `--setup=00_HL_VTD` |
| 제어기 PC 쪽 | `config.toml` 의 `host` 를 VTD PC IP 로. `PYTHONPATH=src python3 -m vtd_tools.config` 로 반영 확인 |
| 패킷 스펙 | `VTD_HOST=<IP> ./bin/vtd probe_pkt` 로 9910 패킷 크기·슬롯 수가 같은지 먼저 본다 (제어를 보내므로 차가 조금 움직인다 — 주행 전에 쓸 것) |

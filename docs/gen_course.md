# 연습용 코스 생성기 (`vtd gen_course`, `vtd map_block`)

**대회 당일에는 쓰지 않는다.** 당일 경로는 평가팀이 USB 로 준다.
이건 그전까지 주행 코드를 시험할 코스를 고정 맵에서 뽑아 쓰는 도구다.

```bash
cd ~/vtd_ws_claude
./bin/vtd gen_course --seed 100                          # data/gen_100.csv + gen_100.json
./bin/vtd gen_course --seed 100 --n 8                    # gen_100 ~ gen_107
./bin/vtd gen_course --seed 7 --min-m 2000 --max-m 2600  # 긴 코스
./bin/vtd gen_course --seed 7 --min-junctions 6          # 교차로를 6번 이상 지나는 코스
scripts/run_course.sh data/gen_100.csv 7.9               # 그다음은 대회 때와 똑같다
```

출력은 대회 CSV 와 같은 `seq,x,y` 형식이다. VTD 는 안 켜져 있어도 된다.

| 옵션 | 기본 | 뜻 |
|---|---|---|
| `--seed <정수>` | **필수** | 이 값이 코스를 정한다. `--n` 이면 seed, seed+1, ... 로 늘어난다 |
| `--min-m` / `--max-m` | 800 / 1400 | 코스 길이(m) 범위. 여기 못 들어가면 CSV 를 안 만든다 |
| `--n` | 1 | 몇 개 |
| `--min-junctions` | 0 | 교차로 최소 통과 수 |
| `--start-road` | 자동 | 출발 도로 id (`.xodr` 의 road id) |
| `--max-backtracks` | 10 | 막혔을 때 되돌아가는 횟수 한도 |
| `--allow-revisit` | 끔 | 같은 도로 재방문 허용 (순환으로 길이를 벌 때) |
| `--sparse` | 끔 | waypoint 를 교차로 진입/진출 쌍만 찍는다 (아래 참고) |
| `--out <이름>` | `gen` | 출력 파일 이름 앞부분 |

## 좌표는 계산하지 않는다 — 조회만 한다

waypoint 좌표는 전부 `map_block.nodes()` 가 만든 **노드 테이블에서 가져온다.**
보간·추정을 하지 않고, 표에 적힌 문자열을 그대로 CSV/JSON 에 쓴다.
그래서 `vtd map_block` 이 낸 표와 `gen_course` 가 낸 좌표가 문자 단위로 같다
(테스트 `test_coords_come_from_the_node_table_verbatim` 이 이걸 지킨다).

노드는 도로마다 **진입(a) / 중간(m) / 진출(b)** 세 지점을 주행 차선마다 하나씩 둔다.
지금 맵(`HL_FMA_VTD_LivingLab.xodr`, 도로 651 · 교차로 94)에서 노드 3713개가 나온다.

## 결정론 — 난수를 안 쓴다

후보를 정렬한 뒤 인덱스를 이 식으로 고른다.

```
index = (seed + step_index + backtrack_count) mod 후보수
```

`backtrack_count` 는 되돌아간 뒤 같은 선택을 반복하지 않으려고 더한다. 백트래킹이
없으면 0 이라 `(seed + step_index) mod 후보수` 와 같다.
같은 seed + 같은 맵이면 **파일이 바이트 단위로 같다.** 실패도 똑같이 재현된다.

## 종료 조건

누적 길이가 `[min_m, max_m]` 에 **진입하는 즉시** 도로 끝에서 끝낸다. 도로 중간에서
자르지 않으므로 모든 waypoint 가 노드 테이블의 한 행이다. 교차로 내부 연결도로에서는
시작하지도 끝내지도 않는다.

종점이 도로 끝(b)이면 교차로 바로 앞이라 좌표가 제 도로에 안 붙는 경우가 있다.
그때는 `m` → `a` 로 물러나고, **물러난 만큼 길이를 다시 계산한다** (줄어든 길이가
범위를 벗어나면 그대로 F8 이다). 실측 seed 101/105 가 이 경우였다.

## 출력

| | 어디에 |
|---|---|
| waypoint CSV (`seq,x,y`) | `data/<이름>_<seed>.csv` — `run_course.sh` 에 넣는 것 |
| [A] 경로 JSON | `data/<이름>_<seed>.json` 의 `route` (route_id / road_sequence / waypoints) |
| [B] 선택 로그 | stderr + 같은 파일의 `selection_log` |
| [C] 검증 결과 | stderr + 같은 파일의 `checks` |
| 상태 요약 | stdout 의 JSON 하나 (OK / PARTIAL / FAILED / INVALID_INPUT) |

[B] 는 분기마다 이렇게 남는다.

```
step 0 (시작 road): 후보 122개 중 index=(seed 100) mod 122 = 100 -> 2805-
step 7: road=2809+ 후보 ['2969+', '2972+', '2975+']  index=(seed 100 + step 7 + bt 0) mod 3 = 2 -> 2975+
step 15: 누적 1136 m 가 [800, 1400] 에 들었다 (교차로 7회) - 종료
BT#1: step 14 에서 후퇴, 제외=['1776+'], 남은 후보=없음
```

[C] 는 출력 직전에 돌고, **하나라도 걸리면 CSV 를 만들지 않는다.**

```
[O] 모든 node_id / road_id 가 맵에 있는가 - 노드 8개 전부 확인
[O] x, y 가 노드 테이블 값과 문자 그대로 같은가 - 계산값 혼입 없음
[O] road_sequence 의 인접 쌍이 전부 인접 리스트에 있는가 - 14 개 쌍 전부 확인
[O] 총 길이가 [min_m, max_m] 안인가 - 워크 1136 m / 재현 1128 m (범위 800~1400)
[O] waypoint 가 재현 경로에서 5 m 안인가 - 최대 이탈 3.33 m
```

## 실패는 숨기지 않는다

**실패하면 CSV 를 아예 만들지 않는다.** 조건을 몰래 완화하지 않는다.

| 코드 | 뜻 | 처리 |
|---|---|---|
| F1 | 막다른 도로 — 후속 도로가 없다 | 백트래킹 |
| F2 | 후보 소진 — 후속이 전부 이미 지났거나 이미 골라본 것 | 백트래킹 |
| F4 | 길이 초과 — 이 도로를 다 타면 `max_m` 을 넘는데 여기서 끝낼 수도 없다 | 백트래킹 |
| F3 | 중복 코스 — `--n` 배치 안에서 앞 코스와 도로열이 같다 | 하드 실패 |
| F5 | 탐색 소진 — 백트래킹 한도 초과 또는 시작점까지 후퇴 | 하드 실패 |
| F6 | 입력 결함 — 생성 **전** 선검사에서 걸림 | 하드 실패 |
| F7 | 맵 결함 — 맵을 못 읽음 / 쓸 수 있는 노드가 없음 | 하드 실패 |
| F8 | 재현·검증 실패 — 다시 이어보니 조건을 벗어나거나 [C] 에서 걸림 | 하드 실패 |

> F1/F2/F4/F5/F6 은 규약 원문에 있는 코드다.
> **F3/F7/F8 은 원문에 번호만 있고 뜻이 없어서 이 도구를 만들며 붙였다.**
> 뜻을 바꾸려면 `src/vtd_tools/gen_course.py` 맨 위 표와 코드만 고치면 된다.

```
{"status":"OK",           "requested":8,"succeeded":8,"routes":[...]}                     # 종료코드 0
{"status":"PARTIAL",      "requested":8,"succeeded":5,"routes":[...],"failures":[...]}    # 3
{"status":"FAILED",       "failure_code":"F5","seed":5,"reason":"...",
 "explored":{"steps_attempted":56,"backtracks":10,"roads_visited":[...],"dead_ends":[...]},
 "suggestions":["..."]}                                                                   # 1
{"status":"INVALID_INPUT","failure_code":"F6","missing":["..."]}                          # 2
```

`suggestions` 는 **그 탐색에서 실제로 센 것만** 적는다. 예:

```
이 탐색이 실제로 도달한 최대 길이는 3011 m 다. --min-m 을 20000 -> 3011 이하로 낮추면
  이 가지에서 코스가 나온다
후보 소진이 2 번 났다. --allow-revisit 로 같은 도로 재방문을 허용하면 순환으로 길이를 확보할 수 있다
백트래킹 10 회를 다 썼다. --max-backtracks 30 로 늘리면 더 파본다
```

제안은 제안일 뿐이다. **도구가 스스로 적용하지 않는다.**

## 재현 검증(F8)이 왜 있나

이 도구가 만드는 건 waypoint 몇 개뿐이고, 실제 주행 경로는 `make_route_seq` 가
waypoint 사이를 **최단경로**로 이어서 만든다. 그래서 워크가 3011 m 를 돌아왔어도
재현 경로는 지름길로 질러가 짧아지거나, waypoint 가 엉뚱한 도로에 붙어 8093 m 가 되기도
한다(실측). 그래서 CSV 를 쓰기 전에 `make_route_seq` 와 **같은 절차로 다시 이어보고**
그 결과를 [C] 의 합격 기준으로 쓴다.

> `gen_course.py` 의 `reproduce()` 는 `make_route_seq.py` 본문을 그대로 옮긴 것이다
> (그쪽은 모듈 최상단에서 실행되는 스크립트라 import 가 안 된다).
> **둘 중 하나를 고치면 다른 하나도 같이 고쳐야 한다.**

## waypoint 를 어디에 찍나

기본은 **교차로가 아닌 도로마다 그 한가운데(pos=m)** 다. 교차로 내부에는 절대 안 찍는다 —
그 안은 도로 여러 개가 겹쳐 있어 `snap()` 이 어느 도로에 붙일지 정해지지 않는다.

차선은 두 번에 걸쳐 고른다. 1차는 안쪽 차선으로 찍어 한 번 재현해 보고, 2차에서
**재현 경로에 가장 가까운 차선의 노드**로 바꾼다. 3차선 도로에서 우리가 안쪽을 찍고
`make_route_seq` 가 바깥 차선을 고르면 waypoint 가 12 m 넘게 뜬 것으로 잡히기 때문이다
(허용 5 m). 바꾸는 것도 어디까지나 노드 테이블의 다른 행이다.

| | 실측 (seed 100~107, 800~1400 m) |
|---|---|
| 기본 | **8개 중 8개 성공**, waypoint 4~8개 |
| `--sparse` | 8개 중 4개 성공 (4개가 이탈 5.8~9.7 m 로 F8) |

대회가 준 `course.csv` 가 1152 m 에 waypoint 10개니, 기본 모드의 밀도가 더 가깝다.

## `vtd map_block` — 프롬프트에 붙일 [고정 맵] 블록

```bash
./bin/vtd map_block --start 30 --hops 12 > /tmp/map_block.md   # 잘라서
./bin/vtd map_block --roads 12,16,30                            # 지정한 도로만
./bin/vtd map_block                                             # 전체 (크다)
```

인접 리스트 / 노드 테이블 / road 길이 세 블록을 낸다. `node_id` 는 **맵 전체를 기준으로**
매기므로, 잘라 뽑은 블록과 전체 블록의 번호가 서로 맞는다.

### 템플릿과 다른 점 — 방향

템플릿의 인접 리스트는 `road_id -> road_id` 지만, OpenDRIVE 의 연결은 **진행 방향에 따라
다르다.** 같은 road 라도 s 증가 방향으로 갈 때와 감소 방향으로 갈 때 갈 수 있는 곳이 다르다.
그래서 방향을 id 에 붙였다.

```
30+ -> 550+, 553+      # road 30 을 s 증가 방향으로 주행할 때
30- -> (없음)          # 감소 방향으로는 갈 곳이 없다
```

`--undirected` 로 템플릿 그대로 낼 수는 있지만, 그렇게 만든 경로는 역주행 연결을 포함할
수 있다. **기본은 방향을 붙인 쪽이다.**

## 만든 코스로 뭘 보나

`run_course.sh` 가 코스마다 회전·정지선 개수를 찍어준다. 대회 코스(`course.csv`)는
좌 0 / 우 5 라 **좌회전을 한 번도 못 보고 갔다.** seed 를 몇 개 돌려 좌회전이 많은
코스를 골라 쓰면 그 구간을 시험할 수 있다.

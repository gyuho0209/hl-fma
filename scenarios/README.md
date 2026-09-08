# 시나리오 XML

VTD 설치 폴더에만 있고 워크스페이스에는 없던 파일이다. 보관용으로 여기 복사해 둔다.
원래 위치는 이곳이다.

    ~/VIRES/VTD.2025.2/Data/Projects/SampleProject/Scenarios/

**출처**: 대회 운영측이 배포한 시나리오를 우리가 고친 것이다. 처음부터 만든 것이 아니다.

## 두 파일의 관계

`HL_FMA_VTD_LivingLab_NewPlayer.xml` 이 원본이고, 여기서 `New Player` 를 빼서
`HL_FMA_VTD_LivingLab_EgoRoute.xml` 을 만든다.

    ./bin/vtd make_ego_scenario

`make_ego_scenario` 는 이름이 정확히 `New Player` 인 `<Player>` 하나와 그 `PlayerActions`,
그리고 Ego 의 `PlayerActions` 만 지운다. `<Character>` / `<CharacterActions>` /
`<PathShape>` 는 건드리지 않는다. 그래서 아래 시험용 객체가 EgoRoute 로 그대로 넘어간다.

주행할 때 로드하는 것은 `EgoRoute.xml` 쪽이다.

## 우리가 넣은 시험용 객체 — 대회용이 아니다

| 이름 | 무엇 | 위치 |
|---|---|---|
| `TestPedB` | 보행자. Ego 가 40 m 안에 들면 1.3 m/s 로 횡단 시작 | course 경로 station 820 |
| `TestCarA1` | 정지 차량. 경로 위 | course 경로 station 1100, road 418 lane -4 |
| `TestCarA2` | 정지 차량. 옆 차로 | 같은 station, lane -3 |
| `Lead Vehicle` | 배경 차량. Path03 을 달리다 멈춘다 | course 경로에서 262 m 밖 |

`Lead Vehicle` 은 2026-08-31 에 우리가 넣은 것이다. 운영측 원본이 아니다.
(`docs/vtd_usage.md:234` 에 추가 기록이 있다.)

**대회 당일에는 이 파일들을 쓰지 않는다.** VTD 는 운영측 PC 에서 돌고 시나리오도 운영측이
로드한다. 자세한 것은 `docs/race_day_card.md` 를 볼 것.

## 되돌리는 법

`Lead Vehicle` 추가 이전 원본(`*.original_0824`, `*.bak_before_leadvehicle`)은 이 PC 에
남아 있지 않다. USB 복원 때 안 따라온 것으로 보인다. 지우려면 편집해서 빼는 수밖에 없다.

시험용 객체를 빼려면 `NewPlayer.xml` 에서 아래를 지우고 `make_ego_scenario` 를 다시 돌린다.

- `<PathShape ShapeId="2" ... Name="PathShapeB">` 블록
- `<Character ... Name="TestPedB">` 와 `<CharacterActions Character="TestPedB">`
- `<Player>` 중 `Name="TestCarA1"` / `Name="TestCarA2"` 와 각각의 `<PlayerActions>`
- `<Player>` 중 `Name="Lead Vehicle"`

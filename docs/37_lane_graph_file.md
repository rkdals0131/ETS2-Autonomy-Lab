# 37. 계약 C1: 차로 그래프 파일

2026-11-30에 정한 형식입니다. [35](35_remaining_work_plan.md)의 계약 C1입니다. 지도 provider가 실제 지도의 한 구간을 이 파일로 내보내고(P3-2), 시뮬레이터가 이 파일을 읽어 그 도로에서 돕니다(P3-3). 두 쪽이 병렬로 일할 수 있도록 형식을 먼저 고정합니다.

- 형식을 바꿔야 하면 이 문서를 먼저 고치고 `version`을 올립니다.
- 읽는 쪽은 모르는 칸을 무시합니다. 쓰는 쪽은 여기 없는 칸을 더할 수 있지만, 여기 적힌 칸의 뜻은 바꾸지 않습니다.

## 범위

- 첫 판은 **경로 하나를 따라가는 띠**입니다: 경로 위의 도로와 prefab, 그 도로의 같은 방향 차로 전부, 그리고 경로에 드나드는 곁가지의 앞부분.
- 고속도로와 중앙분리 도로가 대상입니다([01 G4](01_requirements_and_decisions.md)). 반대 방향 차로는 넣지 않습니다.
- 지도 전체의 그래프가 아닙니다. 필요하면 띠를 여러 개 만듭니다.

## 파일

JSON 하나입니다. 좌표는 다른 provider 출력과 같은 ROS world(`x` = SCS X, `y` = −SCS Z, `z` = SCS Y, 미터)입니다.

```json
{
  "format": "ets2-lane-graph",
  "version": 1,
  "frame_id": "world",
  "created": "ISO 시각",
  "game_version": "1.62.3.3",
  "route": {"source": "sdmap" | "game" | "none", "length_m": 31250.0, "start": [x, y], "goal": [x, y]},
  "lanes": [ ... ],
  "entries": ["차로 id", ...],
  "exits": ["차로 id", ...]
}
```

### 차로 하나

```json
{
  "id": "r:2f99e81849c71c9d:f:1",
  "kind": "road" | "junction",
  "item": "2f99e81849c71c9d",
  "rank": 1,
  "lanes_in_group": 3,
  "on_route": true,
  "width_m": 4.5,
  "class": "motorway",
  "speed_mps": 23.6,
  "small_vehicles_only": false,
  "length_m": 412.7,
  "points": [[x, y, z], ...],
  "next": ["차로 id", ...],
  "prev": ["차로 id", ...],
  "left": "차로 id" | null,
  "right": "차로 id" | null,
  "semaphores": [
    {"s": 12.3, "s_locator": 13.1, "type": "traffic_light" | "toll_gate", "prefab": "57be2c3c76b0001", "semaphore": 0, "semaphore_type": "TrafficLightMinor"}
  ]
}
```

| 칸 | 뜻 |
|---|---|
| `id` | 파일 안에서 하나뿐인 문자열. 형식은 쓰는 쪽이 정하고 읽는 쪽은 뜻을 풀지 않음. 같은 지도에서 다시 내보내면 같은 값 |
| `kind` | `road`는 도로 item의 차로, `junction`은 prefab 안의 내비 곡선 하나 |
| `item` | 지도 item의 uid(16진, 앞의 0 없음). 차로 파일의 event·경로 파일과 같은 표기 |
| `rank` | `road`: 같은 방향 차로 중 왼쪽부터 센 순위(0이 가장 왼쪽). `junction`: 서술자의 곡선 번호. 곡선이 없는 prefab(건널목, 다리 조각)을 건너는 차로는 −1이고 `curveless`가 참 |
| `lanes_in_group` | `road`: 그 도로의 같은 방향 주행 차로 수. `junction`: 1 |
| `on_route` | 다음 경로 출구까지 차로 변경 없이 갈 수 있는 차로면 참(경로 파일의 `lanes_ok`와 같은 뜻). 차선 변경을 계획하는 데 씁니다. 경로가 없으면 띠의 차로는 모두 참, 곁가지는 거짓 |
| `route_item` | 띠 자체의 차로면 참: 띠에 든 도로의 모든 같은 방향 차로와, 진입 node에서 띠의 출구로 가는 곡선. 곁가지는 거짓(2026-12-01 추가) |
| `width_m` | 차로 폭 |
| `class` | provider가 아는 차로 종류: `motorway`, `expressway`, `local`, `slow_road`, `no_vehicles` 등 |
| `speed_mps` | 그 종류에 provider가 쓰는 주행 속도(SD 지도의 값). 표지판의 제한속도가 아님. 제한속도는 지도에서 읽지 않으므로 이 파일에 없음 |
| `small_vehicles_only` | 소형차 전용 곡선이면 참. 첫 판은 이런 차로를 넣지 않아도 됨 |
| `length_m` | `points`를 이은 길이(3D). `semaphores`의 `s`·`s_locator`는 차로 파일처럼 지면(2D)에서 잰 거리 |
| `points` | 차로 중심선, 진행 방향 순서. 간격 5 m 이하(곡선은 더 촘촘하게), 첫 점과 끝 점은 차로의 양 끝. 2개 이상 |
| `next`, `prev` | 이 차로의 끝에서 이어지는 차로, 이 차로의 시작으로 들어오는 차로. 파일 안의 id만. 서로 대칭(A의 `next`에 B가 있으면 B의 `prev`에 A가 있음) |
| `left`, `right` | 차로 전체 길이에 걸쳐 나란한 같은 방향 옆 차로. 없으면 `null`. 서로 대칭. `junction`은 `null` |
| `player_blocked` | (2026-12-01 추가, P1-7) 플레이어 트럭만 막는 건물(scheme18 "dead end", scheme29 "invisible wall", scheme30 "direction blocker")이 이 차로를 가로지르면 `{"s": 차로 시작부터의 거리, "scheme": …, "wall": building uid}`, 없으면 칸 없음. AI는 이 길을 쓰므로 `next`·`prev`는 그대로 둡니다. 자차의 경로 탐색은 이 차로를 지나지 말아야 하고, 교통 시뮬레이션은 지나가도 됩니다. direction blocker는 막는 방향을 모르므로 양방향으로 봅니다 |
| `semaphores` | 이 차로 위에 걸린 신호·차단기. `s`는 이 차로의 시작부터 잰 거리(정지선 부근), `s_locator`는 신호 기둥이나 차단기의 위치. 나머지는 차로 파일 event와 같은 칸([34](34_game_traffic_state.md#신호등차단기-지도와-메모리-잇기)) |

### 이어짐의 규칙

- `next`로 이어진 두 차로는 끝 점과 시작 점이 0.5 m 안에서 만납니다. 차로 폭이 바뀌어 중심이 어긋나는 곳(provider가 차로 추종에서 S자로 흡수하는 곳)은 6 m까지 허용하고, 그 이음에는 `next_offset_m`을 적습니다(`next`와 같은 순서의 배열, 값은 어긋난 거리).
  - 적는 기준은 walker가 흡수하는 기준과 같습니다: 도로 사이 이음은 0.5 m 초과, prefab 진입은 0.1 m 초과입니다. 배열은 어긋난 이음이 하나라도 있는 차로에만 있고, 어긋나지 않은 이음의 값은 0입니다.
  - 읽는 쪽이 차로 파일과 cm 수준으로 같은 선을 만들려면 walker와 같은 방식으로 잇습니다: 어긋남 1 m당 25 m(15–150 m로 자름)에 걸친 smoothstep이고, prefab에서는 이어진 곡선 전체에 걸칩니다.
- 차로가 줄거나 느는 곳은 `next`·`prev`의 개수로 나타납니다: 끝나는 차로는 `next`가 비고, 두 차로가 하나로 합쳐지면 그 차로의 `prev`가 둘입니다.
- `junction` 차로는 내비 곡선 하나입니다. 진입 도로의 차로에서 출구 도로의 차로까지는 `junction` 차로 하나 이상이 `next`로 이어진 사슬입니다.
- 같은 `SemaphoreId`가 이어진 곡선에서는 첫 곡선에만 `semaphores` 항목을 둡니다(`s` 0). `s_locator`는 같은 prefab 안의 뒤 곡선에 투영한 값일 수 있습니다.

### `entries`와 `exits`

- `entries`: 교통이 이 띠로 들어오는 차로들(띠의 시작, 합류로의 시작). `prev`가 없고, 그 앞 item이 파일에 없는 차로입니다.
- `exits`: 교통이 이 띠에서 나가는 차로들(띠의 끝, 분기로의 끝). `next`가 없고, 그 뒤 item이 파일에 없는 차로입니다.
- 띠 안에서 생기거나 끝나는 차로(차로 증가·감소)는 둘 다 아닙니다.
- 시뮬레이터는 `entries`에서 차를 만들고 `exits`에서 없앱니다.
- 띠의 첫 도로와 끝 도로는 통째로 들어갑니다. 그래서 파일은 시작 위치보다 조금 뒤에서 시작하고 목적지보다 조금 지나서 끝납니다.

### 곁가지

- 경로 위 prefab에서 경로 밖으로 나가거나 밖에서 들어오는 곡선과, 그 곡선에 이어진 도로 차로를 **300 m까지** 넣습니다. 합류하는 차와 빠져나가는 차를 만들기 위해서입니다.
- 곁가지 차로는 `on_route`와 `route_item`이 거짓입니다.
- 곁가지의 끝은 `entries` 또는 `exits`에 들어갑니다. 300 m에서 자른 차로는 item의 끝이 아닌 곳에서 끝납니다("첫 점과 끝 점은 차로의 양 끝"의 예외).
- 곁가지 안의 prefab은 가장 곧은 쪽으로 4개까지 건너갑니다. 고속도로 램프는 몇십 m 뒤에 차로를 나누는 prefab을 지나므로, prefab에서 멈추면 곁가지 51개 중 16개가 60 m보다 짧았습니다.
- 알려진 모양(고속도로 30.8 km 띠, 곁가지 47개):
  - 2곳은 나가는 곁가지와 들어오는 곁가지가 300 m 안의 같은 prefab에서 이어져 `entries`·`exits`가 없는 고리가 됩니다. 시뮬레이터는 여기서 차를 만들거나 없앨 수 없습니다.
  - 2곳은 도로 없이 곡선만 있습니다.

## 내보내는 쪽이 지킬 것 (P3-2)

- 한 파일의 모든 `next`·`prev`·`left`·`right`가 파일 안의 id를 가리키고 대칭입니다.
- `left`·`right`로 묶인 차로들은 길이가 5% 안, 또는 차로 간격 × 도로의 방향 변화(rad) + 0.5 m 안에서 같고 `lanes_in_group`과 개수가 맞습니다. 짧은 곡선 도로에서는 바깥 차로가 더 길어서(7.4 m 대 8.6 m) 5%만으로는 띠마다 0–7개 묶음이 걸렸습니다.
- 띠의 시작에서 끝까지 `route_item`인 차로만 `next`와 `left`·`right`로 갈 수 있습니다.
  - 처음에는 "`on_route`인 차로만 `next`로"였습니다. 경로에 차로 변경이 필요하면 지도 자료로 이 조건을 만들 수 없습니다. 고속도로 30.8 km 경로는 차로 변경이 4번 필요했습니다(예: 8.5 km에서 감속 차로가 본선 옆에 새로 생기고 그 차로만 `lanes_ok`).
  - 검사 스크립트는 먼저 처음 조건을 보고, 안 되면 이 조건으로 길을 찾아 필요한 차로 변경 수(`route_path_lane_changes`)를 냅니다. `--strict`는 처음 조건만 봅니다.
- 검사 스크립트 `research/lane_graph_check.py`를 같이 만듭니다. 위 조건과 이음의 거리, 점 간격을 검사하고 요약(차로 수, 길이, 차로 수 변화 지점, 곁가지 수, 신호 수)을 냅니다.
- 명령: provider에 `--export-lane-graph`를 더합니다. 시작(`--from x,y,heading_deg` 또는 `--snapshot`)과 길이(`--distance-m`) 또는 경로 파일(`--route`)을 받습니다.

## 읽는 쪽이 지킬 것 (P3-3)

- `points`에서 `LanePath`를 만듭니다. 따라가는 차로가 바뀔 때는 `next`로 잇고, 차선 변경은 `left`·`right`로 합니다.
- `route_item`이 거짓인 차로로 들어가면 경로를 벗어난 것입니다. `on_route`가 거짓인 `route_item` 차로는 경로 위지만 다음 출구 전에 차로를 바꿔야 하는 차로입니다.
- `speed_mps`는 교통의 희망 속도를 정하는 데만 씁니다. 자차의 제한속도로 쓰지 않습니다. 도시 구역의 제한(45 km/h)과 prefab 회전 제한은 들어 있지 않습니다. 곡선의 `class`는 그 곡선에 붙은 도로 중 가장 빠른 종류입니다.

## 구현과 확인 (2026-12-01, P3-2)

- 명령: `--export-lane-graph`에 `--snapshot` 또는 `--from x,y,heading_deg`, 그리고 `--route <경로 파일>` 또는 `--distance-m`. 쓰는 법은 [provider README](../bridge/map_lane_provider/README.md)에 있습니다.
- 추가 칸: `route.end_reason`, `branch_m`(300), 차로의 `route_item`·`curveless`, `semaphores` 항목의 `descriptor_type`·`profile`. `small_vehicles_only`는 늘 거짓입니다(그런 곡선은 넣지 않음). `game_version`은 실행 파일의 버전 숫자 넷입니다.
- ✔ 고속도로 30.84 km 경로: 차로 1,623개(도로 816, 곡선 807), 차로 수가 바뀌는 곳 71곳, 곁가지 47개, 2.55 MB, 7–9 s. 검사 통과.
- ✔ 도시 2.87 km 경로(2026-11-30 트럭 위치): 차로 395개, 곁가지 29개, 신호 22개. 같은 시작의 차로 파일과 신호 event 6개가 키·종류까지 같고 `s`는 0.01 m 안.
- ✔ 형상: 파일을 `next`로 따라간 선과 provider의 차로 점이 30 km에서 최대 0.69 cm 차이(소수 둘째 자리 반올림).
- ✔ 이 세션이 다시 돌린 것: 경로 없는 고속도로 8 km(차로 274개, 문제 0, `--strict` 통과), Python 시험 51개.
- △ 게임 GPS 경로(`source: game`)로 내보내기, prefab 안에서 시작하는 경우, 좌측통행 지역, 페리(`gap`)가 있는 경로는 돌려 보지 않았습니다.

## 정하지 않은 것

- 제한속도. 지도의 교통 규칙과 표지판을 읽게 되면 칸을 더합니다.
- 반대 방향 차로와 교차로의 양보 관계. 교차로를 다룰 때 `version` 2에서 정합니다.
- 큰 구역을 위한 이진 형식. 띠 하나(30 km, 3차로, 5 m 간격)는 JSON으로 수 MB라 지금은 필요 없습니다.

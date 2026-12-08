[문서](../README.md) › [게임에서 읽는 것](README.md)

# 37. 계약 C1: 차로 그래프 파일

[35](../project/35_remaining_work_plan.md)의 계약 C1입니다. provider가 실제 지도의 한 띠를 이 파일로 내보내고(`--export-lane-graph`, `LaneGraph.cs`), 시뮬레이터가 읽어 그 도로에서 돕니다. 형식을 바꾸려면 이 문서를 먼저 고치고 `version`을 올립니다. 읽는 쪽은 모르는 칸을 무시하고, 쓰는 쪽은 칸을 더할 수 있지만 적힌 칸의 뜻은 바꾸지 않습니다.

범위는 경로 하나를 따라가는 띠입니다: 경로 위 도로와 prefab, 그 도로의 같은 방향 차로 전부, 경로에 드나드는 곁가지의 앞부분. 반대 방향 차로는 없고, 지도 전체가 필요하면 띠를 여러 개 만듭니다. JSON 하나, 좌표는 ROS world(`x` = SCS X, `y` = −SCS Z, `z` = SCS Y, m). 30 km 띠가 수 MB라 이진 형식은 두지 않습니다.

## 파일

최상위: `format` = `"ets2-lane-graph"`, `version` = 1, `frame_id` = `"world"`, `created`(ISO 시각), `game_version`(실행 파일 버전 숫자 넷), `route` = `{source: "sdmap"|"game"|"none", length_m, start: [x, y], goal: [x, y], end_reason}`, `branch_m`(300), `lanes[]`, `entries[]`, `exits[]`(차로 id).

| 차로 칸 | 뜻 |
|---|---|
| `id` | 파일 안에서 하나뿐인 문자열. 읽는 쪽은 뜻을 풀지 않음. 같은 지도에서 다시 내보내면 같은 값 |
| `kind` | `road`(도로 item의 차로) 또는 `junction`(prefab 안 내비 곡선 하나) |
| `item` | 지도 item uid(16진, 앞의 0 없음). 차로 파일 event·경로 파일과 같은 표기 |
| `rank` | `road`: 같은 방향 차로 중 왼쪽부터 순위(0이 가장 왼쪽). `junction`: 서술자 곡선 번호. 곡선 없는 prefab(건널목, 다리 조각)을 건너는 차로는 −1이고 `curveless` 참 |
| `lanes_in_group` | `road`: 같은 방향 주행 차로 수. `junction`: 1 |
| `on_route` | 다음 경로 출구까지 차로 변경 없이 갈 수 있으면 참(경로 파일 `lanes_ok`와 같은 뜻). 경로가 없으면 띠 차로는 모두 참 |
| `route_item` | 띠 자체의 차로(띠 도로의 모든 같은 방향 차로, 진입 node에서 띠 출구로 가는 곡선)면 참. 곁가지는 거짓 |
| `width_m`, `class`, `speed_mps` | 차로 폭, provider의 차로 종류(`motorway`, `expressway`, `local`, `slow_road`, `no_vehicles` 등. 곡선은 붙은 도로 중 가장 빠른 종류), 그 종류의 SD 지도 주행 속도(표지판 제한속도가 아님) |
| `small_vehicles_only` | 늘 거짓(소형차 전용 곡선은 넣지 않음) |
| `length_m` | `points`를 이은 3D 길이. `semaphores`의 `s`·`s_locator`는 차로 파일처럼 2D 거리 |
| `points` | 차로 중심선, 진행 방향 순서, 간격 5 m 이하, 2개 이상. 첫·끝 점은 차로 양 끝(곁가지를 300 m에서 자른 곳은 예외) |
| `next`, `prev` | 끝에서 이어지는 차로, 시작으로 들어오는 차로. 파일 안 id만, 서로 대칭 |
| `next_offset_m` | `next`와 같은 순서의 어긋난 거리. 어긋난 이음이 있는 차로에만 있고 나머지 값은 0 |
| `left`, `right` | 전체 길이에 걸쳐 나란한 같은 방향 옆 차로 또는 `null`. 서로 대칭. `junction`은 `null` |
| `player_blocked` | 플레이어 트럭만 막는 건물(scheme18 dead end, 29 invisible wall, 30 direction blocker, 방향 모름 → 양방향)이 가로지르면 `{s, scheme, wall}`, 없으면 칸 없음. `next`·`prev`는 그대로. 자차 경로 탐색은 지나지 않고 교통은 지나감 |
| `semaphores[]` | `{s, s_locator, type, prefab, semaphore, semaphore_type, descriptor_type, profile}`. `s`는 차로 시작부터 정지선 부근, `s_locator`는 기둥·차단기 위치. 나머지는 차로 파일 event와 같음([34](34_game_traffic_state.md#신호등차단기-지도와-메모리-잇기)) |

## 이어짐의 규칙

- `next`로 이은 두 차로는 끝점과 시작점이 0.5 m 안에서 만납니다. 차로 폭이 바뀌어 중심이 어긋나는 곳은 6 m까지 허용하고 `next_offset_m`을 적습니다(walker와 같은 기준: 도로 사이 0.5 m 초과, prefab 진입 0.1 m 초과). 차로 파일과 cm 수준으로 같은 선을 만들려면 walker처럼 잇습니다: 어긋남 1 m당 25 m(15–150 m로 자름)에 걸친 smoothstep, prefab에서는 이어진 곡선 전체에 걸칩니다.
- 차로 증감은 `next`·`prev` 개수로 나타납니다(끝나는 차로는 `next`가 빔, 합류 차로는 `prev`가 둘). 진입 도로 차로에서 출구 도로 차로까지는 `junction` 차로의 `next` 사슬입니다.
- 같은 `SemaphoreId`가 이어진 곡선에서는 첫 곡선에만 `semaphores`를 둡니다(`s` 0).
- `entries`는 `prev`가 없고 앞 item이 파일에 없는 차로, `exits`는 `next`가 없고 뒤 item이 파일에 없는 차로입니다. 띠 안에서 생기거나 끝나는 차로는 둘 다 아닙니다. 시뮬레이터는 `entries`에서 차를 만들고 `exits`에서 없앱니다. 띠의 첫·끝 도로는 통째로 들어가 파일이 시작 위치보다 조금 뒤에서 시작하고 목적지를 조금 지나 끝납니다.
- 곁가지: 경로 위 prefab에서 나가거나 들어오는 곡선과 이어진 도로 차로를 300 m까지 넣고(`on_route`·`route_item` 거짓), 그 안 prefab은 가장 곧은 쪽으로 4개까지 건넙니다(고속도로 램프는 몇십 m 뒤에 분기 prefab이 있음). 나가는·들어오는 곁가지가 300 m 안에서 이어지면 `entries`·`exits` 없는 고리가 생기고, 시뮬레이터는 거기서 차를 만들거나 없앨 수 없습니다.

## 내보내는 쪽이 지킬 것

- 모든 `next`·`prev`·`left`·`right`는 파일 안 id를 가리키고 대칭입니다. `left`·`right` 묶음은 길이가 5 % 안 또는 차로 간격 × 도로 방향 변화(rad) + 0.5 m 안에서 같고 개수가 `lanes_in_group`과 맞습니다(짧은 곡선 도로는 바깥 차로가 더 김).
- 띠의 시작에서 끝까지 `route_item` 차로만 `next`와 `left`·`right`로 갈 수 있습니다. "`on_route` 차로만 `next`로"는 경로가 차로 변경을 요구하면 지도로 만들 수 없어 버렸습니다(`--strict`만 이 조건을 봄).
- 검사: `research/lane_graph_check.py`(위 조건, 이음 거리, 점 간격, 필요한 차로 변경 수 `route_path_lane_changes`, 요약). 명령은 [provider README](../../bridge/map_lane_provider/README.md)에 있습니다.

## 읽는 쪽이 지킬 것

- `points`로 `LanePath`를 만들고 차로 교체는 `next`, 차선 변경은 `left`·`right`로 합니다. `route_item`이 거짓인 차로로 가면 경로 이탈, `on_route`가 거짓인 `route_item` 차로는 출구 전에 차로를 바꿔야 하는 차로입니다. `speed_mps`는 교통의 희망 속도에만 씁니다. 도시 구역 제한과 prefab 회전 제한은 들어 있지 않습니다.
- 정하지 않은 것: 제한속도 칸, 반대 방향 차로와 교차로 양보 관계(`version` 2). △ 게임 GPS 경로(`source: game`), prefab 안 시작, 좌측통행 지역, 페리(`gap`) 경로는 돌려 보지 않았습니다.

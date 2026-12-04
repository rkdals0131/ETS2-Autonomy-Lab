# 42. 계약 C5–C7: 궤적, 야드 파일, 장면 표본

2026-12-03에 정한 형식입니다. [35](35_remaining_work_plan.md)의 "계약 먼저" 규칙대로, 묶음 6(S33–S37)이 병렬로 시작하기 전에 고정합니다. 배경은 외부 검토(Gemini) 검토 뒤의 두 트랙 계획입니다: 규칙 스택을 트레일러 연결부터 주차까지 끝내는 트랙과, 학습 플래너 B단계([40](40_learned_planner_study.md))를 코드로 먼저 준비하는 트랙.

| 계약 | 무엇 | 만드는 쪽 | 읽는 쪽 |
|---|---|---|---|
| C5 궤적 | 기준 궤적 하나(점, 방향 구간, 끝 조건). C++ 구조체와 ROS 메시지 | S34(C++ 헤더, 야드 계획의 출력), S35(ROS 메시지) | 다음 묶음의 drive_speed maneuver 모드와 궤적 추종기, 학습 플래너 |
| C6 야드 파일 | 회사 야드 하나의 자리·윤곽·장애물·입구 | S33(provider `--export-yard`) | 다음 묶음의 `yard_planner_node`. S34는 같은 뜻의 구조체를 씀 |
| C7 장면 표본 v2 | 학습 표본 한 줄(장면 + 자차의 앞 궤적) | S36(`sim_city`) | S37(`apps/learn`) |

공통 규칙(C1과 같음):
- 형식을 바꿔야 하면 이 문서를 먼저 고치고 `version`을 올립니다.
- 읽는 쪽은 모르는 칸을 무시합니다. 쓰는 쪽은 여기 없는 칸을 더할 수 있지만, 여기 적힌 칸의 뜻은 바꾸지 않습니다.
- 좌표는 ROS world(`x` = SCS X, `y` = −SCS Z, `z` = SCS Y, 미터, [04](04_sensors_and_data.md))입니다. 방향(yaw)은 world +x에서 반시계로 잰 라디안이고 (−π, π]로 둡니다.
- 자차 기준점은 `gt/base_link`(구동 후축 중심 아래 지면점, [04](04_sensors_and_data.md))입니다. 꺾임각 β는 견인차 방향 − 트레일러 방향이고 (−π, π]입니다(트레일러가 견인차의 오른쪽 뒤로 꺾이면, 즉 왼쪽으로 돌 때 +).

## C5 궤적

야드 계획(주차·연결)과 학습 플래너가 내는 기준 궤적을 drive_speed 한 곳이 따라가게 하는 형식입니다. `/ets2/drive/command`를 내는 곳이 하나여야 운전자 개입·stale hold 같은 지금의 안전 장치가 그대로 걸립니다([research/yard_parking](../research/yard_parking/README.md)의 "스택에 넣는 방법").

### 점 하나

| 칸 | 단위 | 뜻 |
|---|---|---|
| `t_s` | s | 궤적 stamp부터의 시각. 시각이 없는 경로(야드 계획)는 NaN |
| `s_m` | m | 첫 점부터 기준점이 지나온 거리의 누적. 방향과 상관없이 늘어남. 구간 안에서는 반드시 늘고, 방향이 바뀌는 곳에서 같은 점을 두 번 넣은 구간 경계에서만 같아도 됨(줄면 안 됨) |
| `x_m`, `y_m` | m | 기준점의 world 위치 |
| `yaw_rad` | rad | 견인차 코 방향(후진 중에도 코 방향) |
| `hitch_rad` | rad | 꺾임각 β. 트레일러가 없거나 계획이 모르면 NaN |
| `curvature_per_m` | 1/m | 기준점 경로의 곡률. 앞바퀴를 왼쪽으로 꺾은 쪽이 +(진행 방향과 상관없이 같은 부호) |
| `steer_wheel_rad` | rad | 앞먹임 앞바퀴각(왼쪽 +). 운동학 모형의 앞바퀴각 δ(조향 적용값 1당 0.698 rad, [29](29_reference_truck_dynamics.md)의 L1(δ) 맞춤에 쓴 값). SDK의 바퀴 조향각과 같은 값인지는 △. 없으면 NaN |
| `v_mps` | m/s | 목표 속도의 크기(≥ 0) |
| `a_mps2` | m/s² | 진행 방향 기준 목표 가속. 없으면 NaN |
| `direction` | — | +1 전진, −1 후진 |

### 궤적 하나

| 칸 | 뜻 |
|---|---|
| `header` | stamp는 계획한 순간의 시뮬레이션 시각(일시정지 시간, 다른 토픽과 같음), `frame_id` `world` |
| `source` | 1 `yard_park`(하차 자리 후진 주차), 2 `yard_couple`(트레일러 연결 후진, 견인차만), 3 `learned`(학습 플래너), 4 `rule`(규칙 스택의 기록용) |
| `plan_id` | 계획 번호. 새로 계획할 때마다 늘어남. 같은 계획을 다시 보내면 같은 번호 |
| `points` | 위의 점들. **비어 있으면 그 source의 궤적을 취소**합니다 |
| `stop_at_end` | 끝점에서 서야 함(야드는 true) |
| `goal_kind` | 0 없음, 1 `trailer_spot`(마지막 트레일러의 판정점을 자리에 맞춤), 2 `kingpin`(5륜을 킹핀에 맞춤) |
| `goal_x_m`, `goal_y_m`, `goal_yaw_rad` | 맞출 점과 방향(world). `trailer_spot`은 자리 node 위치와 트레일러 코 방향(C6의 자리와 같은 뜻), `kingpin`은 킹핀 위치와 트레일러 코 방향. 연결 계획은 5륜이 킹핀 위에 오는 것을 목표로 하지만 게임은 5륜이 킹핀 0.55–0.56 m 앞일 때 붙으므로([29](29_reference_truck_dynamics.md)), `attach`를 누르는 시점은 drive_speed의 maneuver 모드가 정함 |
| `tol_long_m`, `tol_lat_m`, `tol_yaw_rad` | 끝 판정의 허용(자리 축 기준 앞뒤·옆, 방향). 게임의 판정 후보는 수평 반경 1.2 m·10°([research/job_target](../research/job_target/README.md) 3절, 추정)이고, 야드 계획(S34)은 상자 1.2 m / 1.2 m / 10°로 냄 |
| `hitch_offset_m` | 계획이 쓴 c(견인차 무미끄럼점에서 5륜까지, [29](29_reference_truck_dynamics.md)). 트레일러 없으면 NaN |
| `trailer_wheelbase_m` | 계획이 쓴 L2(킹핀에서 트레일러 무미끄럼점까지). 없으면 NaN |

**규칙**
- 방향이 바뀌는 곳에서 구간이 나뉩니다. 각 구간의 마지막 점은 `v_mps` 0이고, 다음 구간의 첫 점은 같은 위치(차이 1 cm 안)입니다. 따라가는 쪽은 구간 끝에서 서고, 정차 중 다음 구간 첫 점의 `steer_wheel_rad`로 조향을 맞춘 뒤 출발합니다.
- 점 사이는 기준점 거리 1.0 m 이하, 시각이 있으면 0.5 s 이하입니다. 야드 계획은 0.1–0.5 m 간격을 권합니다.
- 학습 궤적(`learned`)은 앞 5–8 s, 0.1–0.5 s 간격이고 모두 전진입니다. 따라가는 쪽은 stamp가 0.5 s보다 오래된 학습 궤적을 없는 것으로 봅니다. 야드 궤적은 바뀌거나 취소될 때까지 유효합니다.
- `x_m`·`y_m`·`yaw_rad`·`s_m`·`v_mps`는 유한값이어야 합니다. 검사 함수(아래)가 어긋남을 문장으로 돌려줍니다.

### C++ (rclcpp 없음)

`ros2/src/ets2_autonomy/src/control/trajectory.hpp`, 이름공간 `control`:

```cpp
struct TrajectoryPoint {double t_s,s_m,x_m,y_m,yaw_rad,hitch_rad,curvature_per_m,steer_wheel_rad,v_mps,a_mps2;int direction;};
enum class TrajectorySource : std::uint8_t {YardPark=1,YardCouple=2,Learned=3,Rule=4};
enum class TrajectoryGoal : std::uint8_t {None=0,TrailerSpot=1,Kingpin=2};
struct Trajectory {
    double stamp_s;TrajectorySource source;std::uint64_t plan_id;std::vector<TrajectoryPoint> points;bool stop_at_end;
    TrajectoryGoal goal_kind;double goal_x_m,goal_y_m,goal_yaw_rad,tol_long_m,tol_lat_m,tol_yaw_rad,hitch_offset_m,trailer_wheelbase_m;
};
// 구간 나누기(방향이 바뀌는 곳), 위 규칙의 검사(빈 문자열이면 맞음), 가장 가까운 점 투영(구간 안에서).
std::vector<std::span<const TrajectoryPoint>> segments(const Trajectory&);
std::string validate(const Trajectory&);
```

칸 이름과 뜻은 위 표와 같습니다. 기본값(NaN 등)과 투영 함수의 모양은 S34가 정하고 헤더 주석에 적습니다.

### ROS

- `ets2_msgs/msg/TrajectoryPoint.msg`, `ets2_msgs/msg/Trajectory.msg`: 위 표의 칸 그대로(`header`는 `std_msgs/Header`, `source`·`goal_kind`는 `uint8` 상수, `direction`은 `int8`).
- 토픽: `/ets2/planning/yard_path`(`yard_planner_node`, reliable + transient_local), `/ets2/planning/trajectory`(학습 플래너, 10 Hz, volatile).
- 메시지와 구조체 사이의 변환은 노드를 붙이는 다음 묶음에서 L3가 만듭니다.

## C6 야드 파일

provider가 회사 야드 하나를 JSON 하나로 냅니다. 내용은 [research/yard_parking](../research/yard_parking/README.md)의 `extract`가 꺼낸 것과 같은 뜻이고, 좌표를 world 절대 좌표로 바꾸고 이름을 고정했습니다.

```json
{
  "format": "ets2-yard",
  "version": 1,
  "frame_id": "world",
  "created": "ISO 시각",
  "game_version": "1.62.3.3",
  "company": "kaarfor",
  "city": "lyon",
  "company_item_uid": "16진 문자열",
  "prefab_uid": "40c8c804fe4f1977",
  "descriptor": "/prefab2/supermarket/supermarket_01_fr.ppd",
  "model": "dlc_fr_38",
  "company_point": [x, y],
  "height_m": 51.77,
  "spots": [
    {"index": 0, "uid": "node uid", "depot": "load" | "unload", "difficulty": "easy" | "medium" | "hard" | "rigid" | null,
     "trailer_length_m": 25.0 | null, "trailer_type": "any" | "...", "x": 0.0, "y": 0.0, "z": 0.0, "yaw": 0.0}
  ],
  "outlines": [[[x, y], ...]],
  "obstacles": [[[x, y], ...]],
  "yard_roads": [[[x, y], ...]],
  "entrances": [
    {"x": 0.0, "y": 0.0, "yaw_in": 0.0, "how": "node_joins_road" | "node_joins_prefab" | "prefab_exit",
     "node_uid": "16진" | null, "joins_uid": "16진" | null}
  ],
  "gates": [{"uid": "16진", "x": 0.0, "y": 0.0, "yaw": 0.0, "type": "trigger_activated" | "always_open" | "always_closed"}],
  "triggers": [{"action": "문자열", "x": 0.0, "y": 0.0, "range_m": 0.0, "manual": true}],
  "nearby": {"radius_m": 160, "roads": [[[x, y], ...]], "curves": [[[x, y], ...]]}
}
```

- **자리**: 지도 `Company` item의 SpawnPoints. `x, y, z`는 자리 node 위치이고, 게임이 `player_job.target_placement*`에 복사하는 점과 같습니다(S23 정적 분석). 트레일러 뒤끝 쪽 기준점입니다. `yaw`는 트레일러의 뒤끝에서 코로 향하는 방향입니다. `difficulty`는 Load 자리에서 null, 지도 플래그 1·2·3이 easy·medium·hard, prefab의 `UnloadRigid`가 rigid입니다. `trailer_length_m`은 플래그의 길이(값 + 14 m), 제한 없음(15)은 null입니다.
- **윤곽**(`outlines`): 서술자 MapPoints 중 `Light` 색 다각형(색 값의 아래 3비트가 Light인 것. TruckLib.Models가 넷째 비트까지 읽어 `9`로 나오는 것도 포함; road_over가 꺼진 Light 다각형은 1.62.3.3 지도 전체에서 0개). 야드 바닥입니다. **장애물**(`obstacles`): 그 밖의 다각형(건물, 도크 칸막이, 녹지). 계획은 윤곽 밖과 장애물 안을 막힌 곳으로 봅니다. 울타리·기둥·장식 물체는 이 파일에 없습니다(형상 파서 없음, [41](41_gt_inventory.md) D9).
- **입구**: 도로나 다른 prefab에 이어진 제어 node, 또는 이웃 없는 UI 지도 출구점. 윤곽 위(3 m 안)이고 15 m 안에 주변 도로나 prefab 곡선이 있는 것. 3 m 안에 하나도 없는 야드만 10 m까지 넓혀 찾고, 그 거리를 `outline_gap_m`에 적습니다(따르는 쪽은 3 m보다 크면 후보와 윤곽 사이 길을 따로 다룸). 후보를 모두 보고 2 m 안에 겹치는 것은 하나로 칩니다. `x, y`는 윤곽 위에서 후보에 가장 가까운 점이고, 후보 자체는 `point`입니다. `yaw_in`은 야드 안으로 들어가는 방향입니다.
- **문과 trigger**: 야드 둘레(윤곽에서 30 m 안)의 지도 `Gate` item과 서술자 TriggerPoints. 지금 계획에는 쓰지 않고 기록합니다.
- **장애물 규칙**(2026-12-04, S40 → S45, 게임 확인 전): Light가 아닌 UI 지도 다각형 가운데 다음에 처음 맞는 것은 장애물이 아니고, `dropped_obstacles`의 `why`에 그 이름을 적습니다. `spot`(custom이 아닌 자리의 축 위 점 2, 6.8, 11.6 m 중 2개를 품음), `entrance`(입구 축 0.5–4.5 m), `custom_spot`(custom 자리에 같은 축 규칙), `spot_box`(자리점 뒤 0.3 m부터 앞 21.5 m, 폭 3.2 m 상자의 40% 이상을 덮음; 40%는 1.62.3.3 지도에서 정한 값), `marker`(표시점을 품음). 지도 전체 5,499개 중 326개가 빠지고(201곳), 연구 야드 7곳은 그대로입니다. 다각형을 통째로 빼므로 그 안의 실제 물체(예: light_factory 입구 축 위 경비 초소 모양 상자)도 사라집니다 △. 더하는 칸(`version` 1 그대로, 읽는 쪽은 모르는 칸을 무시): `obstacle_colors`(`obstacles`와 같은 순서의 UI 지도 색), `dropped_obstacles`(`{"points", "color", "why"}`), `marker`(`{"x", "y", "z", "source"}`, 늘 있음: `source`는 `comp_off`(회사 prefab 모델의 locator, 1.62.3.3에서는 `ika_01_fr` 9곳뿐) 또는 `company_point`(locator가 없으면 회사 item 위치; S41 정적 분석으로 읽은 대체 동작 △)), `entrances[].yaw_in_by`(`outline` 또는 `lanes`: node에 닿는 10 m 안 차로가 모두 반대 방향이면 `yaw_in`을 π 돌림; `quarry_sc_03` 입구 3곳).
- **선택 화면과는 관계없음**(S41 정적 분석): 난이도 선택 화면은 trigger나 `company_point`가 아니라, 회사 prefab 자세에 prefab 모델(.pmg)의 locator `comp_off`를 적용한 표시점이 트랙터 경계 상자(x, z) 안에 들고 속력이 1.5 m/s 아래일 때 활성이 걸리고 Enter를 누르면 열립니다. 그 점은 아직 뽑지 않았습니다(provider·TruckLib이 .pmg를 읽지 않음).
- **짝짓기**: 게임의 목표 자리(S35의 `/ets2/game/job_target`, `JobTarget.spots[i]`의 `x_m`, `y_m`, `yaw_rad`)와 이 파일의 자리는 거리 0.05 m·방향 0.5° 안이면 같은 자리로 봅니다. 두 쪽의 방향 식이 1e-5 rad 안에서 같은 것은 S35가 시험으로 확인했습니다(게임 값은 △).

- **provider가 더한 칸**(S33, 계약의 뜻은 그대로): `spots[].ppd_type`(서술자 spawn point 종류; 서술자에 spawn point가 없는 custom depot의 자리 59개는 null), `entrances[].point`·`outline`·`outline_gap_m`, `gates[].model`, `triggers[].id`·`sphere`·`neighbors`. 1.62.3.3 회사 서술자에는 `UnloadRigid`가 없어 `rigid`는 나오지 않습니다. `yard_roads`는 UI 지도 선 점들의 이웃을 이웃이 둘인 점에서 이어 붙인 선입니다.

**목록 파일**(`--export-yard-catalog`): 지도 전체의 회사 item마다 한 줄(CSV): `company, city, company_item_uid, prefab_uid, descriptor, x, y, load, easy, medium, hard, rigid, entrances, entrance_how, has_nav_curves`. 입구를 하나도 못 찾은 회사의 수를 따로 셉니다. provider는 열 `outlines, entrance_miss, entrance_gap_m`을 더 냅니다(`entrance_how`는 `;`로 잇고 `has_nav_curves`는 1/0).

## C7 장면 표본 v2

`sim_city`의 `samples.jsonl`(지금은 v1, [apps/sim](../apps/sim/README.md)의 "출력")을 학습 플래너 B단계에 맞게 넓힌 것입니다. 한 줄이 JSON 하나입니다. 나중에 게임 기록(MCAP)에서 같은 표본을 만드는 변환기도 이 형식을 씁니다.

- 각 줄에 `"v": 2`가 있습니다. `"v"`가 없는 줄은 v1이고, 읽는 쪽은 v1의 칸만 있는 것으로 읽습니다(없는 칸은 마스크).
- 자차 좌표계: 원점 `base_link`(구동축), x 앞, y 왼쪽. 방향은 자차 방향 기준(−π, π]. 단위 m, s, rad, m/s, m/s².
- 같은 폴더의 `samples.meta.json`: `{"format": "ets2-scene-samples", "version": 2, "map": "구역 이름", "seed": 1, "commit": "git sha", "sample_every_s": 0.5, "future_step_s": 0.1, "future_s": 8.0, "past_step_s": 0.5, "past_s": 1.0, "teacher": {"behavior_xml_sha256": "...", "options": {...}}, "lateral": "설명 문자열"}`.

| 칸 | 모양 | 뜻 |
|---|---|---|
| `v` | 2 | 판 |
| `t` | s | 에피소드 시각 |
| `ego` | 객체 | `v`, `a`, `yaw_rate`, `hitch`, `steer`(적용된 앞바퀴각), `set_speed`, `speed_limit`(−1 모름), `lever`(깜빡이 −1/0/1), `lane_change`: `{"state": "none" \| "signal" \| "wait_gap" \| "execute", "side": -1 \| 0 \| 1}`, `trailer`: `{"c_m", "l2_m", "length_m"}` 또는 null |
| `route` | `[[x, y], ...]` | v1과 같음: 자차가 따르는 경로 선, −20 m부터 +120 m까지 2 m마다 |
| `lanes` | 배열 | 자차 80 m 안 차로 중심선들: `{"id": C1 차로 id, "rel": 0 지금 차로 / −1 왼쪽 / +1 오른쪽 / null 그 밖, "on_route": bool, "kind": "road" \| "junction", "width_m", "speed_limit": m/s 또는 −1, "pts": [[x, y], ...] 2 m마다, 자차에서 80 m 안만}` |
| `objects` | `[[x, y, yaw, v, length, width, a, kind, id], ...]` | 앞 6칸은 v1과 같음. `kind`: 0 차, 1 트럭, 2 트레일러, 3 주차 차량, 4 주차 트레일러, 9 모름. `id`는 에피소드 안에서 고유한 정수 |
| `objects_past` | `{"id": [[dt, x, y, yaw, v], ...]}` | 그 물체의 과거(`dt` 음수, `past_step_s`마다 `past_s`까지), 지금 자차 좌표계 |
| `stop` | 객체 | v1과 같음: `{"reason", "distance_m"}` |
| `lights` | `[[d, state, remaining], ...]` | v1과 같음 |
| `junctions` | 배열 | 경로 앞 150 m 안 교차로: `{"d_m": 진입까지 경로 거리, "turn": "straight" \| "left" \| "right", "stop_sign": bool, "give_way_sign": bool, "conflicts": [[d_m, x, y, 우리 우선권, 상대 우선권], ...]}` |
| `goal` | 객체 또는 null | `{"d_m": 경로 거리, "x", "y"}` |
| `decision` | 문자열 | v1과 같음: planner 판단 문구 |
| `teacher` | 객체 | 선택: `{"want_side": -1/0/1, "yield_wait": bool}` 같은 규칙 스택의 판단 라벨 |
| `future` | `[[dt, x, y, yaw, v, hitch], ...]` | 자차가 실제로 달린 앞 궤적, `future_step_s`마다 `future_s`까지. v1은 다섯 칸(hitch 없음), 0.5 s 간격 |

- 표본 간격(`sample_every_s`)과 궤적 간격(`future_step_s`)은 meta에 적고, 읽는 쪽은 meta를 따릅니다. 기본값은 0.5 s와 0.1 s입니다.
- `sim_city`의 구현(S36)에서 정한 것: `lanes[].speed_limit`은 C1에 제한속도가 없어 늘 −1입니다(C1의 `speed_mps`는 provider의 주행 속도이고 제한속도가 아님). `junctions[].conflicts`의 상대 우선권은 그 충돌 지점의 상대 흐름 가운데 가장 높은 값이고, `turn`은 진입–진출 방향 차이 ±30°로 나눕니다. 시뮬레이터 AI에는 트레일러·주차 차량이 없어 `kind`는 0(승용·승합)과 1(버스·단차)만 나옵니다. meta에는 `commit_dirty`가 더 있습니다.
- `future`의 앞 궤적은 기준점 위치입니다. 학습 플래너의 출력(C5 `learned`)도 같은 기준점과 간격의 점들로 만듭니다.
- 학습 모델의 ONNX 입출력(텐서 이름·모양)은 이 계약에 넣지 않습니다. 모델을 플래너에 붙이는 묶음에서 C2처럼 따로 정합니다.

## C8 야드 라이브러리

provider가 지도 전체의 야드 파일(C6)을 한 폴더에 한 번에 내고, 주행 스택이 지금 일의 자리나 트럭 위치로 야드 파일을 찾습니다(2026-12-04 고정, 묶음 7의 S39가 쓰고 S38·S43이 읽음).

- **위치**: `bridge/recordings/yards/<game_version>/`(git 밖). `<game_version>`은 C6의 `game_version`과 같은 문자열입니다.
- **명령**: `map_lane_provider --game <게임 폴더> --export-yard-library <뿌리 폴더> [--force]`. 지도 전체를 한 번 읽어 `<뿌리>/<game_version>.tmp-<pid>/`에 모두 쓴 뒤 이름을 `<game_version>`으로 바꿉니다. `<뿌리>/<game_version>/index.json`이 있고 그 `version`이 같으면 아무것도 쓰지 않고 `up to date`를 찍고 0으로 끝냅니다. `--force`면 옛 폴더를 `<game_version>.old-<시각>`으로 옮긴 뒤 바꿉니다(지우지 않음).
- **내용**: C6 파일들(지금 이름 규칙 `<company>_<city>_<prefab uid>.json` 그대로), `companies.csv`(C6 목록 CSV), `index.json`.

```json
{
  "format": "ets2-yard-index",
  "version": 1,
  "game_version": "1.62.3.3",
  "created": "ISO 시각",
  "provider": "git 커밋 또는 빌드 표시",
  "yards": [
    {"file": "kaarfor_lyon_40c8c804fe4f1977.json", "company": "kaarfor", "city": "lyon",
     "company_item_uid": "16진", "prefab_uid": "16진", "company_point": [x, y],
     "bbox": [x_min, y_min, x_max, y_max],
     "spots": [{"index": 0, "depot": "load" | "unload", "difficulty": "easy" | "medium" | "hard" | "rigid" | null,
                "x": 0.0, "y": 0.0, "yaw": 0.0}],
     "entrances": 2, "outlines": 1}
  ]
}
```

- `bbox`는 그 파일의 윤곽·자리·입구 점을 모두 덮는 world 상자입니다(여유 없음). 윤곽이 없으면 자리·입구·회사 점으로 만듭니다. `spots`는 C6 파일의 칸을 그대로 옮긴 것입니다(짝짓기용).
- **찾는 규칙**(읽는 쪽):
  1. 일의 자리로: `JobTarget.spots[i]` 또는 `source_spot`의 (x, y, yaw)가 C6 짝짓기 규칙(0.05 m, 0.5°)으로 맞는 자리를 가진 야드. 둘 이상이면 `company`·`city`가 JobTarget의 회사 id와 맞는 것, 그래도 둘 이상이면 찾지 못한 것으로 봅니다.
  2. 트럭 위치로: (x, y)가 `bbox`를 20 m 넓힌 상자 안인 야드 가운데 `company_point`가 가장 가까운 것.
- **입구의 차로**(C6에 더하는 칸, C6 `version` 1 그대로, 못 찾으면 빈 배열): `entrances[].lanes_in`, `entrances[].lanes_out`. 원소는 `{"lane": "C1 차로 id", "width_m": 3.5, "pts": [[x, y], ...]}`입니다.
  - `lanes_in`: 이 입구로 들어오는 C1 차로. `pts`는 중심선을 2 m 간격으로, 입구에서 바깥쪽으로 40 m 길이, 진행 방향 순서(마지막 점이 입구 쪽)입니다.
  - `lanes_out`: 이 입구에서 나가는 C1 차로. 갈림이 있으면 갈래마다 하나이고, `pts`는 입구 쪽에서 시작해 40 m입니다.
  - 차로가 입구에 닿는다는 기준은 provider README의 "야드 라이브러리(S39)"에 있습니다(`node`, `way`, `dead_end`, `passes`). C1 id는 같은 provider·게임 판의 `--export-lane-graph` 띠(C1, [37](37_lane_graph_file.md))의 id와 같습니다(S39가 41개를 0.05 m 안에서 대조). `--follow`가 쓰는 차로 파일에는 C1 id가 없고 점만 있으므로, 주행 스택은 점으로 맞춥니다.
  - provider가 더한 칸(뜻은 그대로라 `version` 1): 원소마다 `lane_ids`, `touch`, `gap_m`(입구 점에서 차로까지), `way_m`(`way`일 때 차로 없는 길의 길이), `drawn`(그려지는 차로인지). `lanes_in`도 합류마다 갈래로 나눕니다. 연결이 떨어진 곳에서는 점이 틈을 곧게 건너고, 막다른 곳·고리에서는 40 m보다 짧습니다.
- **판**: 읽는 쪽은 `index.json`의 `game_version`이 SDK의 게임 판과 달라도 경고만 하고 씁니다(버전 게이트를 두지 않음, [01 S4](01_requirements_and_decisions.md)).

## 진행 기록

- **2026-12-03**: C5–C7을 정했습니다. 묶음 6(S33–S37)의 지시서가 이 문서를 가리킵니다.
- **2026-12-04**: C5를 헤더로 구현했습니다(S34, `control/trajectory.hpp`). 처음 문장의 `s_m` 규칙(같은 값 허용 안 함)은 "방향이 바뀌는 곳에서 같은 점을 두 번 넣는다"는 규칙과 맞지 않아 고쳤습니다(이 세션의 실수). `steer_wheel_rad`의 뜻, 야드 허용 오차, 연결 시점을 표에 적었습니다. 쓰는 쪽이 아직 S34뿐이라 `version`은 1 그대로입니다.
- **2026-12-04**: C5의 ROS 메시지 `Trajectory`·`TrajectoryPoint`가 ets2_msgs 0.9.0에 들어갔습니다(S35, 상수 `SOURCE_*`, `GOAL_*`, 실수는 float64). 발행하는 노드는 다음 묶음입니다.
- **2026-12-04**: C7 v2를 `sim_city`가 쓰고(S36) `apps/learn/traj`가 읽습니다(S37). 실제 배치 6,285줄이 빠진 칸 없이 읽혔습니다.
- **2026-12-04**: C6을 provider가 구현했습니다(S33, `bridge/map_lane_provider/YardExport.cs`). 구현에서 정한 윤곽 색 규칙, 입구를 10 m까지 넓히는 규칙, 더한 칸을 위 C6 절에 적었습니다. 형식의 뜻은 바뀌지 않아 `version`은 1 그대로입니다.
- **2026-12-04**: C8(야드 라이브러리)을 고정했습니다. 묶음 7에서 provider(S39)가 쓰고 주행 스택(S38 헤더, S43 노드)이 읽습니다. 입구의 들어오고 나가는 차로(`lanes_in`, `lanes_out`)를 C6에 더합니다.
- **2026-12-04**: S41의 정적 분석으로 주차 판정(마지막 트레일러 뒤 끝 수평 1.2 m, 모든 트레일러 10°, 같은 방향만, 난이도와 관계없음)과 연결 창(5륜–킹핀 수평 1.0 m)이 ✔가 됐습니다. C5의 허용치 칸(`tol_long_m`, `tol_lat_m`, `tol_yaw_rad`)은 스택이 이보다 좁게 씁니다. C6에 선택 화면 표시점이 trigger와 관계없다는 줄을 더했습니다.
- **2026-12-04**: provider가 C8을 구현했습니다(S39). `bridge/recordings/yards/1.62.3.3/`에 야드 807곳, 24.2 MB, 지도 읽기 포함 혼자 153 s. 입구 889개 가운데 879개에 차로가 있고, 없는 10개는 지도에 연결이 없어 얻을 수 없는 것입니다.
- **2026-12-04**: 야드 세션 헤더(S38)가 C5를 씁니다. 연결 궤적은 `yard_couple`/`kingpin`, 주차는 `yard_park`/`trailer_spot`이고, 나가기도 지금은 `yard_park`와 가상 자리 목표를 씁니다(새 source 상수는 메시지 변경이라 뒤로 미룸). 허용치 칸은 스택이 게임 판정보다 좁게 씁니다: 주차 계획 끝 0.5 m·3°(받아들임 0.9 m·7°, 게임 1.2 m·10°), 나가기 3 m·0.6 m·0.08 rad. 실행기는 activate를 내지 않습니다.
- **2026-12-04**: S43이 C8을 drive_speed에 연결했습니다. drive_speed는 `yard_library/<yard_game_version>`을 읽고, 그 폴더가 없으면 있는 폴더 중 가장 새 것을 경고와 함께 씁니다(`.tmp-`·`.old-`는 건너뜀, 거절하지 않음). 게임 판은 런처가 `eurotrucks2.exe`의 파일 판으로 읽어 넘깁니다(provider가 폴더 이름을 같은 방식으로 짓기 때문). 실제 라이브러리(1.62.3.3)에서 회사 점 807/807, 자리 5,447/5,447이 위치 규칙으로 자기 야드를 찾고 모호한 것은 0입니다(49.7 ms에 읽음). C5 나가기 궤적은 `SOURCE_YARD_EXIT`가 생길 때까지(S46) `SOURCE_YARD_PARK`로 나갑니다.
- **2026-12-04**: S45가 위 장애물 규칙·새 칸을 provider에 넣고 라이브러리를 다시 냈습니다(옛 폴더 `1.62.3.3.old-20261204-123410`). S40 `mass_yard` 측정 1,234개 성공 92.2% → 98.9%(규칙만의 몫 98.3%, 성공이 실패로 바뀐 것 0). 남은 실패 14개는 시간 끝 12, 길 없음 2.
- **2026-12-04**: `Trajectory.SOURCE_YARD_EXIT=5`(야드에서 연결한 차량을 차로로 내보냄)를 ets2_msgs 0.10.0에 더했습니다(S46, 커밋 전). drive_speed가 나가기 궤적에 쓰는 일은 S48입니다.
- **2026-12-04**: S48부터 drive_speed가 나가기 궤적을 `SOURCE_YARD_EXIT`로 냅니다. 스택 안의 킹핀–트레일러 뒤끝 길이는 12.111 m(5.066 + 7.045, 경계 상자 뒤끝 = 게임 주차 판정점)로 하나가 됐습니다(예전 11.87 m는 13.6 m 상자가 모형 원점 가운데에 있다는 가정). 야드 세션은 C6 `marker`를 읽어 도착 뒤 표시점까지 갑니다. `marker.source`가 `company_point`면 실제 표시점과 다를 수 있어, 서도 HUD 활성 14가 안 되면 사람에게 넘깁니다.
- **2026-12-04**: [43](43_prediction_aware_planning.md) "학습 planner에 미치는 것"이 C7에 칸 셋을 더하기로 했습니다(`v` 2 그대로, 쓰는 쪽이 칸을 더하는 규칙 안): `teacher.plan`·`teacher.deciding`·`teacher.wait_line_m`(교사의 예측 판단 라벨), `objects_future`(다른 차의 실제 앞길), `objects_intent`(AI의 계획). 예측한 점유는 모델 입력으로 넣지 않습니다. 시뮬레이터가 쓰는 것은 43-1s부터입니다.

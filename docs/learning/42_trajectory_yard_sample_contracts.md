[문서](../README.md) › [학습과 시뮬레이터](README.md)

# 42. 계약 C5–C7: 궤적, 야드 파일, 장면 표본 (+ C8 야드 라이브러리)

2026-12-03–04 고정. 야드 계획(주차·연결)과 학습 플래너([40](40_learned_planner_study.md))가 같은 궤적 형식으로 drive_speed 한 곳에 명령을 내게 하고(운전자 개입·stale hold 같은 안전 장치를 그대로 쓰려고), 학습 표본과 야드 지도의 형식을 고정합니다. C7 v3은 [44](44_semantic_bev_world_model.md), C9은 [43](../driving/43_prediction_aware_planning.md)입니다.

**공통 규칙**: 형식을 바꾸면 이 문서를 먼저 고치고 `version`을 올립니다. 읽는 쪽은 모르는 칸을 무시하고, 쓰는 쪽은 칸을 더할 수 있지만 적힌 칸의 뜻은 바꾸지 않습니다. 좌표는 ROS world(`x` = SCS X, `y` = −SCS Z, 미터, [04](../base/04_sensors_and_data.md)), yaw는 +x에서 반시계, (−π, π]. 자차 기준점은 `gt/base_link`(구동 후축 아래 지면점). 꺾임각 β = 견인차 방향 − 트레일러 방향(왼쪽으로 돌 때 +).

## C5 궤적

| 점 칸 | 단위 | 뜻 |
|---|---|---|
| `t_s` | s | stamp부터의 시각. 시각 없는 경로(야드)는 NaN |
| `s_m` | m | 기준점 누적 거리(방향 무관). 구간 안에서 반드시 늘고, 방향 전환 경계의 같은 점 두 번에서만 같아도 됨 |
| `x_m`, `y_m`, `yaw_rad` | m, rad | 기준점 world 위치, 견인차 코 방향(후진 중에도) |
| `hitch_rad` | rad | β. 트레일러가 없거나 모르면 NaN |
| `curvature_per_m` | 1/m | 기준점 경로 곡률, 앞바퀴 왼쪽 +(진행 방향 무관) |
| `steer_wheel_rad` | rad | 앞먹임 앞바퀴각 δ(조향 적용값 1당 0.698 rad, [29](../vehicle/29_reference_truck_dynamics.md)). 없으면 NaN |
| `v_mps`, `a_mps2`, `direction` | m/s, m/s², — | 목표 속도 크기(≥ 0), 진행 방향 기준 목표 가속(없으면 NaN), +1 전진·−1 후진 |

| 궤적 칸 | 뜻 |
|---|---|
| `header` | 계획한 순간의 시뮬레이션 시각, `frame_id` `world` |
| `source` | 1 `yard_park`, 2 `yard_couple`(견인차만), 3 `learned`, 4 `rule`(기록용), 5 `yard_exit`(연결한 차량을 차로로 내보냄) |
| `plan_id` | 새로 계획할 때마다 늘어남. 같은 계획 재전송은 같은 번호 |
| `points` | 점들. **비어 있으면 그 source의 궤적 취소** |
| `stop_at_end` | 끝점에서 섬(야드는 true) |
| `goal_kind`, `goal_x_m`, `goal_y_m`, `goal_yaw_rad` | 0 없음, 1 `trailer_spot`(마지막 트레일러 판정점을 자리 node 위치·트레일러 코 방향에), 2 `kingpin`(5륜을 킹핀에). 게임은 5륜이 킹핀 0.55–0.56 m 앞일 때 붙으므로 `attach` 시점은 maneuver가 정함 |
| `tol_long_m`, `tol_lat_m`, `tol_yaw_rad` | 끝 판정 허용(자리 축 기준). 게임 판정(1.2 m·10°)보다 좁게 씀 |
| `hitch_offset_m`, `trailer_wheelbase_m` | 계획이 쓴 c와 L2([29](../vehicle/29_reference_truck_dynamics.md)). 없으면 NaN |

- 방향이 바뀌면 구간이 나뉩니다. 구간 끝 점은 `v_mps` 0, 다음 구간 첫 점은 같은 위치(1 cm 안). 따르는 쪽은 서서 다음 첫 점의 조향을 맞춘 뒤 출발합니다.
- 점 간격은 1.0 m 이하(시각이 있으면 0.5 s 이하), 야드는 0.1–0.5 m 권장. `learned`는 앞 5–8 s 전진만, stamp가 0.5 s 넘게 묵으면 없는 것으로 봅니다. 야드 궤적은 바뀌거나 취소될 때까지 유효합니다.
- `x_m`·`y_m`·`yaw_rad`·`s_m`·`v_mps`는 유한값. 구현: C++ `control/trajectory.hpp`(같은 칸 이름, `segments()`, `validate()`가 위반을 문장으로), ROS `ets2_msgs/Trajectory`·`TrajectoryPoint`(`SOURCE_*`, `GOAL_*` 상수, float64). 토픽 `/ets2/planning/yard_path`(reliable + transient_local), `/ets2/planning/trajectory`(학습, 10 Hz, volatile). 지금 C5를 따르는 것은 야드 실행기(maneuver)뿐이고, 순항용 궤적 추종기는 다음 묶음입니다.

## C6 야드 파일

provider `--export-yard`가 회사 야드 하나를 JSON 하나로 냅니다(`format` `ets2-yard`, `version` 1, world 절대 좌표).

| 칸 | 뜻 |
|---|---|
| `frame_id`, `created`, `game_version`, `company`, `city`, `company_item_uid`, `prefab_uid`, `descriptor`, `model`, `company_point`, `height_m` | 식별과 위치 |
| `spots[]` | `index`, `uid`, `depot` load/unload, `difficulty` easy/medium/hard/rigid/null(Load), `trailer_length_m`(플래그 값 + 14 m, 무제한 null), `trailer_type`, `x, y, z`(자리 node = 게임 `target_placement*`, 트레일러 뒤끝 쪽 판정점), `yaw`(트레일러 뒤끝 → 코), provider 칸 `ppd_type` |
| `outlines`, `obstacles`, `obstacle_colors`, `dropped_obstacles` | MapPoints 다각형. `Light` 색(아래 3비트)이 야드 바닥, 나머지가 장애물. 계획은 윤곽 밖과 장애물 안을 막힌 곳으로 봄. 울타리·기둥은 없음([41](../game/41_gt_inventory.md) D9). 장애물 색, 뺀 다각형(`points`, `color`, `why`: `spot`, `entrance`, `custom_spot`, `spot_box`(자리 상자 40 % 이상), `marker`) |
| `entrances[]` | `x, y`(윤곽 위 점), `point`(후보), `yaw_in`(안으로), `yaw_in_by` outline/lanes, `how` node_joins_road/node_joins_prefab/prefab_exit, `node_uid`, `joins_uid`, `outline`, `outline_gap_m`(3 m 안에 없으면 10 m까지 넓힘), C8의 `lanes_in`·`lanes_out` |
| `gates[]`, `triggers[]` | 윤곽 30 m 안의 `Gate`(`uid`, `x`, `y`, `yaw`, `type`, `model`), TriggerPoints(`action`, `x`, `y`, `range_m`, `manual`, `id`, `sphere`, `neighbors`). 계획에 안 씀 |
| `marker` | 선택 화면 표시점 `{x, y, z, source}`: `comp_off`(prefab 모델 locator) 또는 `company_point`(대체, △). trigger와 무관 |
| `yard_roads`, `nearby` | UI 지도 선을 이은 선, `{radius_m: 160, roads, curves}` |
| `surfaces`, `surface_overhead`, `surface_source` | 선택 칸(없으면 노면 모름, `version` 1 그대로). `surfaces[]` `{kind, outer, holes, area_m2}`: `kind`는 asphalt/concrete/pavers/curb/grass/gravel/dirt/vegetation/other/structure. `outer`는 닫지 않은 반시계 링, `holes`는 시계 링, world m, 1 m² 미만 링은 뺌. `surface_overhead[]`는 3.5 m 넘는 지붕·캐노피(같은 형식, kind 없음, 밑으로 지나갈 수 있음). `surface_source` `{model, cell_m, rules, blend}`. 세 칸은 파일 끝에 붙고, 바닥 면이 없는 야드는 쓰지 않습니다. 물은 `other`입니다. 출처는 prefab 모델 재질과 지형 quad입니다. 바닥 면이 없는 건물은 지붕이 노면으로 읽히므로, 계획은 `obstacles`를 먼저 막고 남은 곳에만 노면을 씁니다 |

- **짝짓기**: 게임 목표 자리(`JobTarget.spots[i]`)와 파일 자리는 0.05 m·0.5° 안이면 같은 자리입니다.
- **목록 CSV**(`--export-yard-catalog`, 회사마다 한 줄): `company, city, company_item_uid, prefab_uid, descriptor, x, y, load, easy, medium, hard, rigid, entrances, entrance_how, has_nav_curves, outlines, entrance_miss, entrance_gap_m`.

## C7 장면 표본 v2

`sim_city`의 `samples.jsonl` 한 줄 = JSON 하나(게임 기록 변환기도 같은 형식). `"v"`가 없으면 v1(없는 칸은 마스크). 자차 좌표계: 원점 `base_link`, x 앞, y 왼쪽. `samples.meta.json`: `format` `ets2-scene-samples`, `version`, `map`, `seed`, `commit`(`commit_dirty`), `sample_every_s` 0.5, `future_step_s` 0.1, `future_s` 8.0, `past_step_s` 0.5, `past_s` 1.0, `teacher`, `lateral`. 읽는 쪽은 meta를 따릅니다. 학습 출력(C5 `learned`)은 `future`와 같은 기준점·간격으로 만들고, ONNX 입출력 텐서는 이 계약에 넣지 않습니다(플래너에 붙일 때 C2처럼 정함).

| 칸 | 모양 · 뜻 |
|---|---|
| `v`, `t`, `goal` | 판(2), 에피소드 시각, `{d_m, x, y}` 또는 null |
| `ego` | `v`, `a`, `yaw_rate`, `hitch`, `steer`, `set_speed`, `speed_limit`(−1 모름), `lever`(−1/0/1), `lane_change` `{state: none/signal/wait_gap/execute, side}`, `trailer` `{c_m, l2_m, length_m}` 또는 null |
| `route`, `stop`, `lights`, `decision` | v1과 같음: 경로 선(−20 → +120 m, 2 m), `{reason, distance_m}`, `[[d, state, remaining]]`, planner 판단 문구 |
| `lanes` | 80 m 안 중심선 `{id(C1), rel 0/−1/+1/null, on_route, kind road/junction, width_m, speed_limit(sim은 늘 −1), pts(2 m)}` |
| `objects` | `[[x, y, yaw, v, length, width, a, kind, id]]`, 앞 6칸은 v1. `kind` 0 차, 1 트럭, 2 트레일러, 3 주차 차, 4 주차 트레일러, 9 모름(sim은 0·1만) |
| `objects_past` | `{id: [[dt, x, y, yaw, v]]}`, 지금 자차 좌표계 |
| `junctions` | 150 m 안 `{d_m, turn straight/left/right(±30°), stop_sign, give_way_sign, conflicts: [[d_m, x, y, 우리 우선권, 상대 최고 우선권]]}` |
| `teacher` | 선택: 교사 라벨(`want_side`, `yield_wait`). C9 라벨 `plan`·`deciding`·`wait_line_m`과 `objects_intent`(AI 계획, 앞 60 m)는 정했으나 아직 쓰지 않음([43](../driving/43_prediction_aware_planning.md)) |
| `future` | `[[dt, x, y, yaw, v, hitch]]` 자차가 실제로 달린 기준점 궤적(v1은 hitch 없이 0.5 s) |
## C8 야드 라이브러리

- `map_lane_provider --game <폴더> --export-yard-library <뿌리> [--force]`가 지도 전체의 C6 파일(`<company>_<city>_<prefab uid>.json`), `companies.csv`, `index.json`을 `<뿌리>/<game_version>/`에 냅니다(`bridge/recordings/yards/`, git 밖). 임시 폴더에 쓴 뒤 이름을 바꾸고, 같은 판이면 `up to date`, `--force`면 옛 폴더를 `.old-<시각>`으로 옮깁니다.
- `index.json`: `format` `ets2-yard-index`, `version` 1, `game_version`, `created`, `provider`, `yards[]` `{file, company, city, company_item_uid, prefab_uid, company_point, bbox [x_min, y_min, x_max, y_max](여유 없음), spots[{index, depot, difficulty, x, y, yaw}], entrances(수), outlines(수), has_surfaces}`. `companies.csv`에도 `has_surfaces` 열을 둡니다.
- **찾는 규칙**: (1) 일의 자리(`JobTarget.spots[i]`·`source_spot`)가 짝짓기 규칙으로 맞는 야드, 둘 이상이면 회사 id로 거르고 그래도 모호하면 못 찾음. (2) 트럭 (x, y)가 `bbox` + 20 m 안인 야드 중 `company_point`가 가장 가까운 것.
- **입구의 차로**(C6 칸, `version` 1 그대로, 없으면 빈 배열): `entrances[].lanes_in`(들어오는 C1 차로, 바깥 40 m, 진행 순서로 마지막 점이 입구), `lanes_out`(나가는 차로, 갈래마다, 입구에서 40 m). 원소 `{lane, width_m, pts}`, provider 칸 `lane_ids`, `touch`, `gap_m`, `way_m`, `drawn`. C1 id는 같은 판의 `--export-lane-graph`([37](../game/37_lane_graph_file.md))와 같고, 차로 파일에는 id가 없어 주행 스택은 점으로 맞춥니다.
- **판**: `game_version`이 SDK 판과 달라도 경고만 하고 씁니다([01](../base/01_requirements_and_decisions.md) S4). drive_speed는 그 판 폴더가 없으면 가장 새 폴더를 경고와 함께 씁니다.

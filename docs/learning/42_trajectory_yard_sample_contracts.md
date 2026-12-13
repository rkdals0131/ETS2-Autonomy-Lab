[문서](../README.md) › [학습과 시뮬레이터](README.md)

# 궤적, 야드 지도와 학습 장면 형식

[차량 제어](../../ros2/src/ets2_autonomy/src/control)와 [시뮬레이터](../../apps/sim/README.md)가 사용하는 궤적, 야드 지도, 학습용 장면 형식이다. 장면에 추가되는 미래 정보는 채점과 학습 표적으로만 사용한다.

좌표는 [ROS world](../base/04_sensors_and_data.md)다. `x`는 SCS X, `y`는 −SCS Z이고 단위는 m다. yaw는 +x에서 반시계로 재며 범위는 (−π, π]다. 형식 변경 시 버전을 올린다. 기존 필드의 의미를 유지하고 모르는 선택 필드는 건너뛴다.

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

- 방향을 바꿀 때 구간 끝의 `v_mps`는 0이다. 다음 구간 첫 점은 그 위치에서 1 cm 안에 둔다. 점 간격은 최대 1 m, 시각이 있다면 최대 0.5초다. `x_m`·`y_m`·`yaw_rad`·`s_m`·`v_mps`는 유한해야 한다.
- [C++ 궤적](../../ros2/src/ets2_autonomy/src/control/trajectory.hpp)은 추가 관절각 `following_hitches`와 차량 모형을 유지한다. [ROS 점](../../ros2/src/ets2_msgs/msg/TrajectoryPoint.msg)에는 첫 번째 연결각만 있으므로 메시지 하나에서 B더블 전체를 복구할 수 없다.
- `drive_speed`가 야드 궤적을 추종하고 `/ets2/planning/yard_path`에 발행한다(reliable, transient_local). 교체하거나 취소할 때까지 유지한다. [메시지](../../ros2/src/ets2_msgs/msg/Trajectory.msg)의 `learned`와 `/ets2/planning/trajectory`는 예약된 계약이다. 현재 도로 MPPI는 이 토픽으로 제어하지 않는다.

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

## C7 장면 표본

`samples.jsonl` 한 줄이 한 장면이다. 원점은 관측 시각의 `base_link`이며 x는 앞, y는 왼쪽이다. `samples.meta.json`의 `version`, 기록 출처, 커밋, 시간 간격과 관측 길이를 확인한다.

- [도시 시뮬레이터](../../apps/sim/src/city/city_sim.cpp)는 v2를 쓴다. 기본 간격은 표본 0.5초, 과거 1초와 미래 8초는 각각 0.5초와 0.1초다. 지도·시드·교사 설정을 함께 저장한다.
- [게임 녹화 변환](../../apps/learn/bev/bag_scene.py)은 v3를 쓴다. 0.5초 격자에서 50 ms 안의 교통 메시지 시각이 기준이다. `converter_version` 7은 같은 게임 시각을 반복하는 일시정지 중 첫 프레임을 보존한다. 바퀴·신호와 같은 동기 상태는 같은 게임 프레임까지, 제어·경로와 같은 비동기 상태는 해당 시각까지 녹화에 도착한 것만 쓴다. `log_time`과 `clock`은 교통 메시지의 실제 수신 시각이다. 객체는 130 m 안에서 추적하며 별도의 6초 미래를 0.5초 간격으로 담는다.
- `v`가 없는 v1과 필드가 없는 과거 기록은 값의 유무를 구분한다. `teacher`·`future`·`objects_future`·`objects_future_info`는 정답과 평가용이다. 나중에 나타나는 객체의 종류나 크기도 모델 입력에 넣지 않는다.

| 칸 | 모양 · 뜻 |
|---|---|
| `v`, `t`, `goal` | 형식 버전, 주행 시작 후 경과 시간, 목적지 `{d_m, x, y}` 또는 null |
| `ego` | `v`, `a`, `yaw_rate`, `hitch`, `steer`, `set_speed`, `speed_limit`(−1 모름), `lever`(−1/0/1), `lane_change` `{state: none/signal/wait_gap/execute, side}`, `trailer` `{c_m, l2_m, length_m}` 또는 null. v3 B더블의 두 번째 차체와 연결각은 `ego.trailer.second`에 있다. |
| `route`, `stop`, `lights`, `decision` | 경로 선(−20~120 m, 2 m 간격), 정지 `{reason, distance_m}`, 신호 `[[d, state, remaining]]`, 판단 문구. [정지 사유](../../ros2/src/ets2_autonomy/src/control/stop_reason.hpp) 6은 경로 위의 장애물이다. |
| `lanes` | 80 m 안 중심선 `{id(C1), rel 0/−1/+1/null, on_route, kind road/junction, width_m, speed_limit(sim은 늘 −1), pts(2 m)}` |
| `objects` | `[[x, y, yaw, v, length, width, a, kind, id]]`, 앞 6칸은 v1. `kind` 0 차, 1 트럭, 2 트레일러, 3 주차 차, 4 주차 트레일러, 9 모름(sim은 0·1만) |
| `objects_past` | `{id: [[dt, x, y, yaw, v]]}`, 지금 자차 좌표계 |
| `junctions` | 150 m 안 `{d_m, turn straight/left/right(±30°), stop_sign, give_way_sign, conflicts: [[d_m, x, y, 우리 우선권, 상대 최고 우선권]]}` |
| `teacher` | 선택 항목. 교사 결정과 양보 정보는 평가·학습에 사용한다. |
| `future` | `[[dt, x, y, yaw, v, hitch]]` 자차가 실제로 달린 기준점 궤적(v1은 hitch 없이 0.5 s) |
| `objects_future`, `objects_future_info` | v3의 식별자별 `[[dt, x, y, yaw, v]]`와 `[length, width, kind]`. 가려지거나 추적이 끝난 구간은 손실에서 제외한다. |
| `semaphores`, `scene_lines`, `static` | v3의 주변 신호와 차단기, 지도 선분과 정적 환경. 자료별 포함 범위는 메타데이터의 `coverage`를 확인한다. |

## C8 야드 라이브러리

- `map_lane_provider --game <폴더> --export-yard-library <뿌리> [--force]`가 지도 전체의 C6 파일(`<company>_<city>_<prefab uid>.json`), `companies.csv`, `index.json`을 `<뿌리>/<game_version>/`에 냅니다(`bridge/recordings/yards/`, git 밖). 임시 폴더에 쓴 뒤 이름을 바꾸고, 같은 판이면 `up to date`, `--force`면 옛 폴더를 `.old-<시각>`으로 옮깁니다.
- `index.json`: `format` `ets2-yard-index`, `version` 1, `game_version`, `created`, `provider`, `yards[]` `{file, company, city, company_item_uid, prefab_uid, company_point, bbox [x_min, y_min, x_max, y_max] (여유 없음), spots[{index, depot, difficulty, x, y, yaw}], entrances(수), outlines(수), has_surfaces}`. `companies.csv`에도 `has_surfaces` 열을 둡니다.
- **찾는 규칙**: (1) 일의 자리(`JobTarget.spots[i]`·`source_spot`)가 짝짓기 규칙으로 맞는 야드, 둘 이상이면 회사 id로 거르고 그래도 모호하면 못 찾음. (2) 트럭 (x, y)가 `bbox` + 20 m 안인 야드 중 `company_point`가 가장 가까운 것.
- **입구의 차로**(C6 칸, `version` 1 그대로, 없으면 빈 배열): `entrances[].lanes_in`(들어오는 C1 차로, 바깥 40 m, 진행 순서로 마지막 점이 입구), `lanes_out`(나가는 차로, 갈래마다, 입구에서 40 m). 원소 `{lane, width_m, pts}`, provider 칸 `lane_ids`, `touch`, `gap_m`, `way_m`, `drawn`. C1 id는 같은 판의 `--export-lane-graph`([37](../game/37_lane_graph_file.md))와 같고, 차로 파일에는 id가 없어 주행 스택은 점으로 맞춥니다.
- **판**: `game_version`이 SDK 판과 달라도 경고만 하고 씁니다. drive_speed는 그 판 폴더가 없으면 가장 새 폴더를 경고와 함께 씁니다.

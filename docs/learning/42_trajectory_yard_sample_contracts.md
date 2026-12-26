# 궤적, 야드 지도와 학습 장면 형식

좌표는 [ROS world](../base/04_sensors_and_data.md)다. `x`는 SCS X, `y`는 −SCS Z이고 단위는 m다. yaw는 +x에서 반시계로 재며 범위는 (−π, π]다. 형식 변경 시 버전을 올린다. 기존 필드의 의미를 유지하고 모르는 선택 필드는 건너뛴다.

## C5 궤적

- `header`는 계획 시각과 `world` 좌표계, `plan_id`는 재계획마다 증가한다. 같은 계획의 재전송은 같은 번호다. 빈 `points`는 해당 `source`를 취소한다.
- `source`는 1 주차, 2 단독 체결, 3 학습, 4 규칙, 5 부지 출차다. 야드는 `stop_at_end=true`다.
- 점은 `t_s`(기준 시각 이후 초), `s_m`(누적 거리), `x_m,y_m,yaw_rad`(후진도 코 방향), `hitch_rad`, `curvature_per_m`(좌회전 양수), `steer_wheel_rad`, `v_mps`(속력), `a_mps2`(진행 방향), `direction`(전진 +1, 후진 −1)이다. 시각·굴절각·앞먹임·가속도 미상은 NaN이다. 누적 거리는 방향 전환 경계에서만 같을 수 있다.
- 방향을 바꿀 때 구간 끝의 `v_mps`는 0이다. 다음 구간 첫 점은 그 위치에서 1 cm 안에 둔다. 점 간격은 최대 1 m, 시각이 있다면 최대 0.5초다. `x_m`·`y_m`·`yaw_rad`·`s_m`·`v_mps`는 유한해야 한다.
- [C++ 궤적](../../ros2/src/ets2_autonomy/src/control/trajectory.hpp)은 추가 관절각 `following_hitches`와 차량 모형을 유지한다. [ROS 점](../../ros2/src/ets2_msgs/msg/TrajectoryPoint.msg)에는 첫 번째 연결각만 있으므로 메시지 하나에서 B더블 전체를 복구할 수 없다.
- `drive_speed`가 야드 궤적을 추종하고 `/ets2/planning/yard_path`에 발행한다(reliable, transient_local). 교체하거나 취소할 때까지 유지한다. [메시지](../../ros2/src/ets2_msgs/msg/Trajectory.msg)의 `learned`와 `/ets2/planning/trajectory`는 예약된 계약이다. 현재 도로 주행은 이 토픽으로 제어하지 않는다.

| 목표 필드 | 뜻 |
|---|---|
| `goal_kind`, `goal_x_m`, `goal_y_m`, `goal_yaw_rad` | 0 없음, 1 `trailer_spot`(마지막 트레일러 판정점을 자리 node 위치·트레일러 코 방향에), 2 `kingpin`(5륜을 킹핀에). 게임은 5륜이 킹핀 0.55–0.56 m 앞일 때 붙으므로 `attach` 시점은 maneuver가 정함 |
| `tol_long_m`, `tol_lat_m`, `tol_yaw_rad` | 끝 판정 허용(자리 축 기준). 게임 판정(1.2 m·10°)보다 좁게 씀 |
| `hitch_offset_m`, `trailer_wheelbase_m` | 계획이 쓴 c와 L2([29](../vehicle/29_reference_truck_dynamics.md)). 없으면 NaN |

## C6 야드 파일
provider `--export-yard`가 회사 야드 하나를 JSON 하나로 냅니다(`format` `ets2-yard`, `version` 1, world 절대 좌표).

| 칸 | 뜻 |
|---|---|
| `frame_id`, `created`, `game_version`, `company`, `city`, `company_item_uid`, `prefab_uid`, `descriptor`, `model`, `company_point`, `height_m` | 식별과 위치 |
| `spots[]` | `index`, `uid`, `depot` load/unload, `difficulty` easy/medium/hard/rigid/null(Load), `trailer_length_m`(플래그 값 + 14 m, 무제한 null), `trailer_type`, `x, y, z`(자리 node = 게임 `target_placement*`, 트레일러 뒤끝 쪽 판정점), `yaw`(트레일러 뒤끝 → 코), provider 칸 `ppd_type` |
| `outlines`, `obstacles`, `obstacle_colors`, `dropped_obstacles` | MapPoints 다각형. `Light` 색(아래 3비트)이 야드 바닥, 나머지가 장애물. 계획은 `outlines`만 쓰고 그 밖을 막힌 곳으로 봄. `obstacles`는 게임 UI 지도의 다각형이라 실제 물체와 다르며 계획에 쓰지 않음. 장애물 색, 뺀 다각형(`points`, `color`, `why`: `spot`, `entrance`, `custom_spot`, `spot_box`(자리 상자 40 % 이상), `marker`) |
| `solids`, `solids_movable` | 트럭이 부딪히는 고정 물체와 부딪히면 밀리는 물체의 칸을 합친 상자 `[x0, y0, x1, y1]`(0.25 m 격자). 바닥 위 0.4–4.0 m의 충돌 면이며 바닥은 자리·접속 node·입구 차로 높이에서 0.25 m 안으로 이어지는 수평 면. 게임이 움직이는 문과 차단기는 뺌. 계획은 둘 다 장애물로 보고, 트럭이 지금 서 있는 자리만 비움. 이 칸이 없는 옛 파일은 읽지 않음 |
| `entrances[]` | `x, y`(윤곽 위 점), `point`(후보), `yaw_in`(안으로), `yaw_in_by` outline/lanes, `how` node_joins_road/node_joins_prefab/prefab_exit, `node_uid`, `joins_uid`, `outline`, `outline_gap_m`(3 m 안에 없으면 10 m까지 넓힘), C8의 `lanes_in`·`lanes_out` |
| `gates[]`, `triggers[]` | 윤곽 30 m 안의 `Gate`(`uid`, `x`, `y`, `yaw`, `type`, `model`), TriggerPoints(`action`, `x`, `y`, `range_m`, `manual`, `id`, `sphere`, `neighbors`). 계획에 안 씀 |
| `marker` | 선택 화면 표시점 `{x, y, z, source}`: `comp_off`(prefab 모델 locator) 또는 `company_point`(대체, △). trigger와 무관 |
| `yard_roads`, `nearby` | UI 지도 선을 이은 선, `{radius_m: 160, roads, curves}` |
| `surfaces`, `surface_overhead`, `surface_source` | 선택적 노면·3.5 m 초과 상부 구조·출처. 없으면 미상이다. 외곽은 반시계, 구멍은 시계 방향이며 장애물을 우선한다. |

- **짝짓기**: 게임 목표 자리(`JobTarget.spots[i]`)와 파일 자리는 0.05 m·0.5° 안이면 같은 자리입니다.

## C7 장면 표본
`samples.jsonl` 한 줄이 한 장면이다. 원점은 관측 시각의 `base_link`이며 x는 앞, y는 왼쪽이다. `samples.meta.json`의 `version`, 기록 출처, 커밋, 시간 간격과 관측 길이를 확인한다.
- [도시 시뮬레이터](../../apps/sim/src/city/city_sim.cpp)는 확장 형식(`v`가 2)을 쓴다. 기본 간격은 표본 0.5초, 과거 1초와 미래 8초는 각각 0.5초와 0.1초다. 지도·시드·교사 설정을 함께 저장한다.
- [게임 녹화 변환](../../apps/learn/bev/bag_scene.py)은 녹화 형식(`v`가 3)을 쓴다. 0.5초 격자에서 50 ms 안의 교통 메시지 시각이 기준이다. `converter_version` 7은 같은 게임 시각을 반복하는 일시정지 중 첫 프레임을 보존한다. 바퀴·신호와 같은 동기 상태는 같은 게임 프레임까지, 제어·경로와 같은 비동기 상태는 해당 시각까지 녹화에 도착한 것만 쓴다. `log_time`과 `clock`은 교통 메시지의 실제 수신 시각이다. 객체는 130 m 안에서 추적하며 별도의 6초 미래를 0.5초 간격으로 담는다.
- `v`가 없는 기본 형식과 필드가 없는 과거 기록은 값의 유무를 구분한다. `teacher`·`future`·`objects_future`·`objects_future_info`는 정답과 평가용이다. 나중에 나타나는 객체의 종류나 크기도 모델 입력에 넣지 않는다.

| 칸 | 모양 · 뜻 |
|---|---|
| `v`, `t`, `goal` | 형식 버전, 주행 시작 후 경과 시간, 목적지 `{d_m, x, y}` 또는 null |
| `ego` | `v`, `a`, `yaw_rate`, `hitch`, `steer`, `set_speed`, `speed_limit`(−1 모름), `lever`(−1/0/1), `lane_change` `{state: none/signal/wait_gap/execute, side}`, `trailer` `{c_m, l2_m, length_m}` 또는 null. 녹화 형식에서 B더블의 두 번째 차체와 연결각은 `ego.trailer.second`에 있다. |
| `route`, `stop`, `lights`, `decision` | 경로 선(−20~120 m, 2 m 간격), 정지 `{reason, distance_m}`, 신호 `[[d, state, remaining]]`, 판단 문구. [정지 사유](../../ros2/src/ets2_autonomy/src/control/stop_reason.hpp) 6은 경로 위의 장애물이다. |
| `lanes` | 80 m 안 중심선 `{id(C1), rel 0/−1/+1/null, on_route, kind road/junction, width_m, speed_limit(sim은 늘 −1), pts(2 m)}` |
| `objects` | `[[x, y, yaw, v, length, width, a, kind, id]]`, 앞 6칸은 기본 형식. `kind` 0 차, 1 트럭, 2 트레일러, 3 주차 차, 4 주차 트레일러, 9 모름(sim은 0·1만) |
| `objects_past` | `{id: [[dt, x, y, yaw, v]]}`, 지금 자차 좌표계 |
| `junctions` | 150 m 안 `{d_m, turn straight/left/right(±30°), stop_sign, give_way_sign, conflicts: [[d_m, x, y, 우리 우선권, 상대 최고 우선권]]}` |
| `teacher` | 선택 항목. 교사 결정과 양보 정보는 평가·학습에 사용한다. |
| `future` | `[[dt, x, y, yaw, v, hitch]]` 자차가 실제로 달린 기준점 궤적(기본 형식은 hitch 없이 0.5 s) |
| `objects_future`, `objects_future_info` | 녹화 형식의 식별자별 `[[dt, x, y, yaw, v]]`와 `[length, width, kind]`. 가려지거나 추적이 끝난 구간은 손실에서 제외한다. |
| `semaphores`, `scene_lines`, `static` | 녹화 형식의 주변 신호와 차단기, 지도 선분과 정적 환경. 자료별 포함 범위는 메타데이터의 `coverage`를 확인한다. |

## C8 야드 라이브러리
- `map_lane_provider --game <폴더> --export-yard-library <뿌리> [--force]`가 지도 전체의 C6 파일(회사 `<company>_<city>_<prefab uid>.json`, 서비스 시설 `<kind>_<prefab uid>.json`), `companies.csv`, `index.json`을 `<뿌리>/<game_version>/`에 냅니다(`bridge/recordings/yards/`, git 밖). 임시 폴더에 쓴 뒤 이름을 바꾸고, 같은 판이면 `up to date`, `--force`면 옛 폴더를 `.old-<시각>`으로 옮깁니다.
- `index.json`(`ets2-yard-index` 형식 번호 3)의 `yards[]`에는 `kind`, 파일·회사·도시·UID, 위치와 경계 상자, 자리, 입구·윤곽 수와 노면 유무를 기록합니다. 기존 회사 파일은 `kind`가 없으면 `company`입니다. `companies.csv`에는 회사만 씁니다. 런처는 서비스 위치가 없는 확장 형식 인덱스를 다시 내보냅니다.
- 트럭 진입 곡선이 없는 정비소·딜러·차고·채용소·쉼터·주유소는 프리팹의 해당 SpawnPoint를 `depot=service`로 기록합니다. `index`는 원래 SpawnPoint 번호입니다. `company_point`는 이때 첫 자리를 가리킵니다. 위치는 world, 방향은 로컬 -Z를 월드 평면으로 돌린 yaw입니다. 입구에서 끝나는 차로의 `service_entry.prefab`은 16자리 16진수입니다. 같은 프리팹이 트럭 위치에도 맞을 때만 자동으로 진입합니다.
- 쉼터는 차량 뒤끝이 주차 지점에 오도록 트랙터 기준점을 옮깁니다. 다른 서비스는 트랙터 기준점이 목표입니다. 이는 경로 생성에 사용하는 기준이며 게임이 서비스를 허용하는 조건은 실차 화면으로 확인해야 합니다. 출차 목표는 `lanes_out`에서 고릅니다.
- **찾는 규칙**: (1) 일의 자리(`JobTarget.spots[i]`·`source_spot`)가 짝짓기 규칙으로 맞는 야드, 둘 이상이면 회사 id로 거르고 그래도 모호하면 못 찾음. (2) 트럭 (x, y)가 `bbox` + 20 m 안인 야드 중 `company_point`가 가장 가까운 것.
- **입구의 차로**(C6 칸, `version` 1 그대로, 없으면 빈 배열): `entrances[].lanes_in`(들어오는 C1 차로, 바깥 40 m, 진행 순서로 마지막 점이 입구), `lanes_out`(나가는 차로, 갈래마다, 입구에서 40 m). 원소 `{lane, width_m, pts}`, provider 칸 `lane_ids`, `touch`, `gap_m`, `way_m`, `drawn`. C1 id는 같은 판의 `--export-lane-graph`([37](../game/37_lane_graph_file.md))와 같고, 차로 파일에는 id가 없어 주행 스택은 점으로 맞춥니다.
- **판**: `game_version`이 SDK 판과 달라도 경고만 하고 씁니다. drive_speed는 그 판 폴더가 없으면 가장 새 폴더를 경고와 함께 씁니다.

### 도로와 야드 전환

주행 노드는 대기 중에도 10 Hz로 [야드 세션](../../ros2/src/ets2_autonomy/src/planning/yard_session.cpp)을 갱신합니다. 경로 계산은 별도 스레드에서 하고, 세션이 요청한 계획 번호에 맞는 결과를 추종기에 전달합니다. 주행 중 새 장애물을 확인하면 기존 궤적과 이을 수 있는 지점에서 다시 계획하고, 너무 가까우면 정차한 자세부터 풉니다. 차체 아래의 라이다 반사와 지도에 있는 고정 물체를 구분합니다. 서비스 자리에서는 목표 상자나 출발 차량 아래의 고정 물체를 지우지 않습니다.

- 회사에서는 일감의 트레일러를 연결하거나 사용자가 고른 주차면으로 후진합니다. 선택을 기다리는 동안 후보를 미리 계산할 수 있습니다. 트레일러 분리와 일감 완료는 별개입니다. 게임의 `job.delivered` 이벤트와 일감 상태를 확인하고, 개인 트레일러는 정차 후 운전자에게 넘깁니다.
- 일감이 없는 회사 주차와 서비스 진입은 `free_park`를 공유합니다. 정차 차량과 라이다 장애물이 차지하는 자리를 제외하고 가까운 자리부터 경로를 시도합니다. 서비스 시설에서는 트레일러 정렬과 트랙터의 위치·방향을 모두 확인합니다.
- 출차는 GPS 경로와 이어지는 차로를 먼저 시도합니다. 회사의 입구 축을 이용하는 대체 경로는 서비스 시설에는 적용하지 않습니다. 차로 추종이 가능한 상태로 돌아오면 `autopilot_ready`를 보냅니다.

[탐색기](../../ros2/src/ets2_autonomy/src/planning/hybrid_search.hpp)는 위치, 방향, 굴절각과 진행 방향으로 상태를 나눕니다. 경로 비용에는 후진 거리와 전후진 전환, 조향량과 변화량, 굴절각이 들어갑니다. 장애물을 반영한 평면 거리와 회전 반경을 반영한 자세별 거리 중 큰 값을 씁니다. 자세별 거리는 한 걸음의 길이가 같아 너비 우선으로 계산합니다. 같은 칸에 이미 더 저렴한 경로가 있으면 후보를 버리고, 남은 후보는 모든 검사 지점에서 트레일러까지 충돌을 확인합니다.

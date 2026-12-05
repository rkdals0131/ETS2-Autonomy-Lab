# 43. 예측을 보고 정하는 판단 (계약 C9와 설계)

2026-12-04에 쓴 설계입니다. 구현 전입니다. 사용자 결정을 규칙 스택(L3, `ros2/src/ets2_autonomy`)의 구조로 옮기고, 그 구조가 주고받는 자료의 형식(계약 C9)과 옮기는 순서를 정합니다.

> "크게 돌기라는것도, 그리고 그걸 포함해서 가능한 한 많은, 나아가 모든 행동에 대해서 '상황을 보고' '예측해서' 사람처럼 행동하게 하면 좋지 않을까 싶어. 차가 없으면 크게 돈다가 아니라, 부딪힐것같으면 여유를 두고 행동하는게 맞잖아, 근데 차랑 부딪히면 안되니까 차를 보는게 당연한거고. 순서가 다르단말이지." (2026-12-04, 설계 승인 "ㅇㅇ")

표시: ✔는 코드·기록·측정으로 확인한 것입니다. "추론"은 확인한 사실에서 이 문서가 끌어낸 것입니다. △는 게임에서 봐야 아는 것입니다. 줄 번호는 HEAD `0f73ecb` 기준입니다(작업 트리의 미커밋 변경은 보지 않음).

## 왜

지금은 행동마다 따로 문이 있습니다. "그 공간이 비었으면 그 동작을 하고, 아니면 기본 동작으로 돌아간다"는 순서입니다.

| 행동 | 지금 순서 | 막혔을 때 | 문제 |
|---|---|---|---|
| 크게 돌기(`junction_paths`, 시험, 런처 "교차로에서 크게 돌기(시험)") | 경로 계획 → 크게 돌 때 더 쓰는 자기 차로 밖 공간에 교통 GT가 들어오는지 봄(등속, 0.25 s 간격, 트레일러 뒤끝이 나갈 때까지 최대 30 s) → 비었으면 크게 돎([36](36_junction_turn_path.md) P2-4c "빈 공간 확인", `control/junction_turn.hpp:29-43`, `:578-596`) | 차로 그대로 돌고, 1 s 비면 다시 크게 돎(`:268`, `:596`). 옮김 시작 3 m 앞에서 고정(`:266`, `:632-639`) | 차로 그대로도 남의 차로를 씁니다. 그 사용은 계획에 없고 교통과 맞춰 보지 않습니다 |
| 교차로 진입(`planning/junction_yield.hpp`) | 충돌 구역에 우리와 상대가 드는·나는 시각이 여유를 두고 겹치는지 봄 | 정지 지점(StopPoint 이유 4). 2.5 m/s² 넘게 줄여야 하면 통과(`:835-838`) | 서거나 가거나 둘뿐입니다. 트럭 때문에 선 차를 "곧 출발"로 봐서 교착이 생깁니다 |
| 차선 변경(`control/lane_gap.hpp`) | 지금 한 순간의 앞·뒤 간격 규칙(`:79-80`) | 기다림. 여유가 20 s 미만이면 틈 만들기(`control/lane_change_request.hpp:232`, `:243-246`) | 합류 경로를 지나는 동안의 점유를 시간으로 보지 않습니다 |

**회전(S49, 2026-12-04, 시뮬레이터 ✔).** S49 보고는 저장소 밖에 있습니다. 실행 목록과 S47 값은 [apps/sim README](../apps/sim/README.md)의 "L3에 넘기는 것"에 있습니다.
- 차로 그대로 돌면 좁은 길 회전 6개에서 견인차가 맞은편 차로로 0.89–2.35 m 들어갑니다.
- 약 1 m인 4개는 반경 5–7 m 회전에서 앞 오버행이 바깥으로 도는 경우입니다. 도로 차로는 3 m(띠의 폭), 교차로 차로는 4.5 m입니다. LCC 추종 오차는 0.28–0.39 m로 작습니다.
- t30n0(2.07 m)과 t24n0(2.35 m)은 경로 반경 4.4–5.8 m가 트럭의 최소 반경(S49 보고 약 5.3 m)보다 작은 경우입니다. 추종 오차가 1.2–1.6 m(README의 최대 1.50·1.61 m)이고, 속도는 이미 2–4 m/s였습니다.
- `junction_paths`를 켜도 t30n0 2.07 → 1.04 m, t27n0 1.00 → 1.00 m, t24n0 2.35 → 2.54 m입니다. 지금의 대체 동작("차가 오면 차로 그대로")도 남의 차로를 계획 없이 씁니다.
- 6개 모두 AI가 다니지 않는 `no_vehicles` 길이라 충돌은 없었습니다. AI가 다니는 좁은 길이면 맞은편 차와 만납니다(README, 추론).
- 원인 둘(추론):
  - `junction_path`가 후보 경로의 반경을 트럭이 낼 수 있는 반경과 비교하지 않습니다. `min_radius_m`은 속도 상한에만 씁니다(`control/junction_path.hpp:119`, `:705-710`).
  - 차로 그대로의 자기 차로 밖 양은 숫자로만 계산되고(`baseline_own_lane`, `:144`, `:685`) 로그 문구에만 쓰입니다(`junction_turn.hpp:534`).

**교차로 진입(넷째 주행, ✔ [39](39_junction_conflicts.md) P1-13).**
- 회전교차로에서 기다린 대상 18건 가운데 8건이 우리 진입 전에 앞 출구로 나갔습니다.
- f9874f92의 41.5 s 교착: 원 위의 차 셋이 트럭 때문에 합류점 12 m 앞에서 4–5 s씩 섰습니다. planner는 15 m 안에 선 차를 "지금 1.5 m/s²로 출발한다"로 보고(`junction_yield.hpp:166`, `:685-687`) 계속 기다렸습니다. 상대가 우리에게 반응한다는 것을 예측에 넣지 않아서 생긴 일입니다.
- 교착을 푸는 규칙은 아직 없습니다([39](39_junction_conflicts.md) P1-13 "남은 것").

**순서.** 사람은 이렇게 합니다.
1. 이 일에 필요한 경로를 정합니다. 크게 돌기는 고를 수 있는 선택지가 아니라 기하가 요구하는 경로입니다.
2. 그 경로로 언제 어디를 차지하는지 압니다.
3. 다른 차가 그때 거기 올지 봅니다.
4. 여유를 두고 기다리거나, 늦추거나, 갑니다.

실제 자율주행 스택도 경로와 속도를 나눕니다(경로–속도 분해). 정한 경로 위에서 거리–시간 평면(ST 그래프)으로 속도를 정합니다. 적색 신호, 정지선, 우선권 규칙은 이 계산의 제약으로 그대로 지킵니다.

## 지금 있는 예측과 점유 계산

L3와 시뮬레이터 교사(L4)에서 남을 예측하거나 자차 점유를 계산하는 곳 전부입니다. 빈 곳의 종류는 프로젝트 규칙대로 셋으로 나눕니다: **얻을 수 없음**, **추출 안 함**(있을 수 있지만 꺼내지 않음), **연결 안 함**(자료는 있지만 쓰지 않음).

| 곳 | 자차 점유 | 남의 예측 | 시간 범위 | 여유 | 막히면 | 빈 곳 |
|---|---|---|---|---|---|---|
| 크게 돌기 빈 공간: `junction_turn.hpp:186-243`(`occupant`), `:247-257`(`passing_time`), `:578-596` | 고른 경로가 자기 차로 밖으로 나가는 구간 가운데 회전 바깥쪽과 견인차 구간(공간만) | 지금 방향으로 등속 직선. AI 트레일러는 견인차 속도. 다른 층은 뺌 | 0.25 s 간격, 트레일러 뒤끝(기준점 뒤 12.59 m, `:267`)이 마지막 구간을 나갈 때까지, 최대 30 s | 길이 방향 2 m, 옆 0.5 m(`:196`) | 차로 그대로. 1 s 비면 다시 | 자차 점유에 시각이 없습니다: 창 전체에서 한 번이라도 들어오면 막힘(연결 안 함, `passing_time`이 이미 속도 윤곽을 셈). 차로 그대로의 자기 차로 밖은 교통과 맞추지 않음(연결 안 함). 안쪽 트레일러 구간은 설계상 안 봄 |
| 회전 경로 기하: `junction_path.hpp:461-486`(`roll`), `:580-581`, `:641-685` | 견인차는 경로를 정확히 따른다고 보고 외곽 + 0.35 m(`:97`), 트레일러는 tractrix | — | — | 견인차 0.35 m | `clear=false`면 차체가 드는 덜 나쁜 후보, 아니면 차로 그대로 | 최소 반경 검사 없음(규칙 없음). 반경 6 m 아래에서 실제 추종 오차가 0.35 m 여유를 넘음(S49) |
| 교차로 양보: `junction_yield.hpp:36-114`, `:266-307`(`YieldProfile`), `:530`(`margin`), `:637-708`(`flow_overlaps`), `:755-860` | 충돌 구역(지점 ± r/2)에 앞범퍼가 드는 시각부터 뒤끝이 나가는 시각까지. 뒤끝은 기준점 뒤 15 m(`planner_node.cpp:382`). 출발 0.75 s 뒤 0.7 m/s², 통과 속도의 94 % | C3 흐름 선 위에서 지금 속도 그대로. 선 차는 구역 15 m 안이면 지금 1.5 m/s²로 출발, 밖이면 기다리는 차로 뺌. 합쳐짐에서는 상대가 1 m/s² 이하로 따라올 수 있으면 양보하지 않음(`:82-96`, 반응 모형). 출구 의도는 섀도(`:99-114`) | 150 m 안 교차로, 따라오기 검사 30 s | 1.0 s + 0.2 s × 상대 도착 시각 | StopPoint 4, 겹침이 사라지고 0.5 s 뒤 풂 | 선 차가 트럭 때문에 섰는지 모름(E7 칸 점유 추출 안 함). 의도 `on` 연결 안 함(게임 대조 전). 우리가 우선일 때의 방어 없음(규칙 없음). 천천히 다가가기 없음(속도 창구 없음). 뒤끝 15 m와 실제 12.59 m가 다름 |
| 차선 변경 간격: `lane_gap.hpp:68-84`, `planning/world.hpp:531-533`, `gt_drive_node.cpp:686` | 지금 위치의 앞범퍼–뒤끝(트레일러가 있으면 15 m, 없으면 3 m) | 암묵적 등속(3 s 동안의 접근 속도) | 한 순간 | 앞 5 m + 0.5 s × 속도 + 3 s × 접근 속도, 뒤 5 m + 3 s × 접근 속도 | 기다림. 여유 20 s 미만이고 막는 차가 옆·앞이면 그 차 속도 −4 m/s(순항의 절반 이상)로 늦춤 | 합류 경로(`LaneMerge`, 20 m 이상) 동안의 시간 점유 없음(연결 안 함). 목표 차로로 들어올 차를 안 봄. AI 앞길·깜빡이 의도(E4, E5) 연결 안 함([39](39_junction_conflicts.md) P1-17 "더 할 수 있는 판단" 3) |
| ACC 앞차: `control/lead_selection.hpp:1-13`, `:55`, `control/lead_tracker.hpp`, ACC MPC([acc README](../apps/control/matlab/acc/README.md) "MPC 예측 모델") | 지금 차로 띠(차로 밖이면 진행 방향 직선) | 앞차 가속도 일정(앞차가 2 s 안에 서는 만큼까지만 감속), 가속도는 속도의 저역 통과 | 4 s(80 스텝) | 시간 간격 1.3 s 기본 | ACC가 따름 | 끼어들기 예측 없음(E4·E5 있음, 연결 안 함). 교통 GT의 AI 가속도(`TrafficState.accel_mps2`, [34](34_game_traffic_state.md) 대조 △)는 `TrafficObject`(`lane_gap.hpp:30`)에 칸이 없어 안 씀(연결 안 함) |
| 비상 가지: `planning/behavior.hpp:283-300`, `:346`, `world.hpp:521-525` | — | 앞차 TTC(지금 속도), GT로 설명되지 않는 라이다 장애물 | — | TTC 2 s | 표시만(`EmergencyBrake`는 아무것도 하지 않음, `:346`). 실제 제동은 ACC의 EMERGENCY | 이 문서에서 바꾸지 않음 |
| 추월·오른쪽 복귀: `world.hpp:577-597`, `:660-672` | — | 느린 앞차 스냅숏 | 8 s / 6 s 이어짐 | 10 km/h | 제안 안 함 | 앞차가 다음 교차로에서 나가는지(의도) 연결 안 함 |
| 야드: `planning/yard_session.hpp:84-90`, `:846-853`, `control/maneuver.hpp` | 계획 때 야드 영역 | 주차 차와 0.3 m/s 아래 차를 정지 상자 + 0.3 m로 | 계획 순간 | 0.3 m | 길 없음, 재계획 | 움직이는 차는 계획에도 실행 중에도 안 봄(연결 안 함: 교통 GT가 세션 입력에 있음). AI가 야드 안에서 움직이는지 △ |
| 시뮬레이터 AI가 보는 자차: `apps/sim/src/city/city_traffic.hpp:18-25`, `:62-65`, `city_sim.cpp:821-855` | 자차 상자 + 3 s 예측(0.5 s마다, C1 계획 위 pure pursuit, 지금 가속도 유지, 최소 반경 3.8 m `:833`) | — | 3 s | 시각 ±1 s, 합류는 3 s 먼저 | AI가 진입선에서 섬, 차로 안에서 비킴, 길 위에서 섬 | 게임 AI와 맞추지 않음(△, [40](40_learned_planner_study.md) C단계) |
| 시뮬레이터 AI끼리의 양보: `city_traffic.hpp:6-15`, `:49` | — | 충돌 구역 시각(자차 포함) | — | 1.5 s | 기다림, 25 s 뒤 강제 진입(자차 대기는 강제 없음) | — |

**다른 빈 곳**
- 보행자: 교통 GT에 없고 읽을 근거를 아직 못 찾았습니다(추출 안 함, [34](34_game_traffic_state.md) "게임 메모리에 있는 것").
- AI 실제 깜빡이 점등·브레이크등(E6)과 교차 칸의 점유(E7, `intersection_slot` +0x58–+0x70): 추출 안 함([41](41_gt_inventory.md)).
- 맞은편 차로의 중심선: follow 모드의 scene 파일에는 경계선(`lane`, `centre`, `edge`)과 교차로 내비 곡선(`junction`)만 있습니다. 도로 차로 중심선은 C1 내보내기(오프라인 띠)에만 있습니다(follow에는 추출 안 함). scene의 `junction` 선에는 prefab uid와 곡선 번호가 없습니다(추출 안 함, [provider README](../bridge/map_lane_provider/README.md) "주변 지도(scene)").
- 트레일러 실제 길이: SDK 설정에 길이 칸이 없습니다(SDK로는 얻을 수 없음). 스택은 `rig_model.hpp`의 킹핀–뒤끝 12.111 m 하나를 씁니다. 게임 정의에서 읽는 것은 해 보지 않았습니다(추출 안 함).
- 교차로 안의 실제 연석·기둥: 서술자의 지도용 점으로 만들 수 있지만 하지 않았습니다(추출 안 함, [36](36_junction_turn_path.md)).

## 구조

### 네 단계와 부품

| 단계 | 하는 일 | 헤더 | 실행 위치·주기 | 기록 |
|---|---|---|---|---|
| 1 경로 | 일에 필요한 경로를 정합니다. 회전은 트럭 기하(최소 반경, 곡률 변화율, 트레일러 tractrix)가 정합니다. 서 있는 차는 이 단계의 장애물입니다. 움직이는 교통 때문에 경로를 바꾸지 않습니다 | 고침 `control/junction_path.hpp`. 차선 변경은 `lane_change_request.hpp`의 `plan_lane_change` 그대로, 야드는 C5 궤적 그대로 | drive_speed, 차로 파일이나 scene 파일의 판이 바뀔 때(지금처럼 4–7 ms) | 지금의 `junction …` 줄에 "path … needs …" |
| 2 점유 | 그 경로를 기준점이 0.5 m씩 갈 때의 견인차·트레일러 외곽, 자기 차로 밖으로 나간 양과 그곳의 종류, 처음 남의 공간에 드는 자리(`leave_s`)와 대기선을 구합니다. 시각은 4단계의 속도 윤곽이 붙입니다 | 새 `prediction/ego_sweep.hpp`(C9-1). `junction_path::detail::roll`(`junction_path.hpp:461`)을 씁니다 | 경로가 바뀔 때 | debug `prediction.leave_s`, `wait_line_s` |
| 3 예측 | 다른 차가 언제 어디 있을지를 가설 목록으로 냅니다. 예측기는 바꿔 끼웁니다: `velocity`(지금) → `line`(지도 선) → `intent`(게임 메모리의 AI 앞길) → `learned` | 새 `prediction/predict.hpp`(C9-2) | drive_speed 0.1 s, planner 10 Hz | 가설마다 `why` |
| 4 속도·시점 | 거리–시간 평면에서 충돌 칸을 여유를 두고 피하는 속도 윤곽을 고릅니다: 감, 늦춤, 대기, 조금 나가기, 막힘. 우선권과 상대의 반응은 상호작용 규칙이 붙입니다 | 새 `prediction/st_plan.hpp`(C9-3), `prediction/interaction.hpp`(C9-4) | drive_speed는 0.1 s마다 계산하고 매 프레임(50 Hz) 적용, planner는 10 Hz | 판단이 바뀔 때 drive.log·planner.log 한 줄, debug `prediction` |

- 새 헤더는 모두 ROS 없는 헤더입니다. `src/prediction/`에 둡니다. `apps/sim`은 `ros2/src/ets2_autonomy/src`를 포함 경로로 컴파일하므로(`apps/sim/CMakeLists.txt:17`, `:32`) 시뮬레이터 교사가 같은 코드를 씁니다.
- **지키는 규칙.** 적색·적색 뒤 황색, 정지 표지판의 완전 정지, 차단기, 목적지는 planner의 StopPoint로 오고, 4단계는 그 정지선을 넘는 윤곽을 만들지 않습니다. 우선권 값([39](39_junction_conflicts.md))은 충돌마다 "누가 먼저인가" 표시(`Right`)로 들어갑니다. 상대가 우선인데 움직이는 차 앞으로 가는 윤곽은 고르지 않습니다. 예외는 상호작용 절의 "서서 트럭을 기다리는 차"뿐입니다.
- **남의 공간 안에서 서지 않기.** 차체가 `leave_s`를 지나 남의 공간에 들어간 뒤(`back_s`까지)는 계획상 서지 않습니다. 그 안에서 위험해지면 ACC(앞차·EMERGENCY)에 맡깁니다. 그래서 4단계는 "들어가기 전의 대기선"에서 정합니다.
- **경로 고정과 시점.** 경로는 지금처럼 옮김 시작 3 m 앞에서 고정합니다. 시점(감, 늦춤, 대기)은 `leave_s`까지 계속 다시 정합니다.

### 어느 노드가 무엇을

| 판단 | 노드 | 입력 | 출력 |
|---|---|---|---|
| 회전(자기 차로 밖 공간) | drive_speed | 따르는 차로(splice 포함), scene, 교통 GT, planner의 정지선 | 내부 대기선(planner 정지선과 가까운 쪽), 상한 `conflict` |
| 교차로 진입(충돌 지점) | planner | World(conflict event, 신호, 의도, 교통) | StopPoint 4(대기선, 조금 나가기는 s를 앞으로 옮김), `/ets2/planning/speed_cap`(43-2부터) |
| 차선 변경·틈 | drive_speed(실행기). planner는 같은 함수로 섀도(지금의 `lane_gap` 공유와 같음) | 옆 차로 파일, 교통 GT | 시작 / 기다림 / 상한(지금의 `lane_change_gap`을 대신함) |
| 합류·차로 끝 | drive_speed | `lanes`·`lane_end` event, 옆 차로 파일 | 위와 같음 |
| 야드 | drive_speed(maneuver) | C5 궤적, 교통 GT | 구간 앞에서 세움 / 감 |

### 단계별로 정한 것

**1 경로**
- 최소 반경: 후보마다 기준점 경로의 최소 반경이 `R_min + 여유`보다 작으면 버립니다. `R_min`의 값은 아래 "정하지 않은 것" 1입니다. 남는 후보가 없으면 반경이 가장 큰 후보를 쓰고, 그 반경으로 속도 상한을 정하고(`junction_speed.hpp`의 규칙), 기록에 "the truck cannot follow this path"를 남깁니다.
- 차로 그대로는 대체 동작이 아닙니다. 기하가 옮김 0을 고를 때만 씁니다. 그때도 2–4단계를 똑같이 거칩니다. 그래서 `junction_paths`가 꺼져 있어도 차로 그대로의 남의 차로 사용이 시점 판단을 받습니다.
- 서 있는 차(주차 차, 또는 0.5 m/s 아래로 2 s 넘게 선 차)는 영역에서 뺍니다. 상자에 0.3 m를 더합니다(야드 계획과 같은 값, `yard_session.hpp:231`). 뺀 뒤 견인차를 넣을 경로가 없으면 `Blocked`입니다.
- 정지선이 옮김 구간 안에 있으면, 그 정지선에서 기다릴 때 차체가 자기 차로 띠 안에 남는 후보만 씁니다. 지금 규칙("정지가 걸린 동안 차로 그대로", `junction_turn.hpp:570-577`)을 대신합니다.
- 3 m 길에서는 옮김이 1.25 m로 막혀 있습니다(provider가 차로 폭 0.75배 밖에서 새 경로를 시작함, `junction_turn.hpp:24-28`, provider README "follow"). 기하가 더 필요하면 L2 변경이 필요할 수 있습니다("정하지 않은 것" 6).

**2 점유**
- 점유는 시각과 무관한 정거장 목록입니다. 트럭은 운동학 모형대로 경로를 따르고 트레일러는 tractrix로 굴립니다(P2-4a: 반경 6 m 이상에서 트레일러 자취는 속도에 거의 무관 ✔). 시각은 4단계가 속도 윤곽 s(t)로 붙입니다.
- 트레일러는 지금의 꺾임각에서 시작합니다(`/ets2/ground_truth/trailer/pose`). 지금 `roll`은 첫 점에서 곧게 시작합니다.
- 곳의 종류: 자기 차로 띠 밖의 점이 scene의 `centre` 선 너머면 맞은편 차로, 옆 차로 파일의 띠 안이면 같은 방향 차로, 다른 `junction` 곡선의 띠(반폭 2.25 m) 안이면 교차로 안 다른 곡선, 어디에도 없으면 차로 밖입니다. scene에는 차로 방향이 없고 `centre`만 방향이 바뀌는 곳을 알려 주므로 근사입니다(추론).
- 대기선: `leave_s` 앞에서 차체 전체가 자기 차로 띠 안에 0.5 m 남는 가장 먼 자리입니다. StopPoint와 같은 뜻(앞범퍼가 `stop_margin_m` 2 m 앞에 섬)의 provider s로 냅니다.

**3 예측**
- `velocity`: 지금 방향으로 등속 직선입니다(지금 `occupant`와 같음). AI 트레일러는 견인차 속도이고 다른 층은 뺍니다.
- `line`: 지도 선 위에서 지금 속도로 갑니다. 교차로 진입은 C3 흐름 선(지금 `flow_line`)을, 회전은 scene `junction` 곡선 가운데 위치와 방향(30° 안)이 맞는 것을 씁니다. 갈림길에서는 갈래마다 가설 하나입니다. 도로 위는 `velocity`와 같습니다(맞은편 차로 중심선이 없음).
- `intent`: E4의 AI 앞길로 갈래를 하나로 줄입니다. 교차로 진입은 지금의 `junction_intent.hpp` 판정을 가설 거르기로 씁니다. 회전에 쓰려면 scene `junction` 선에 prefab uid와 곡선 번호가 필요합니다(43-2p, L2).
- 선 차(0.5 m/s 아래)는 가설 둘입니다: 그대로 서 있음(`Standing`)과 지금 1.5 m/s²로 출발함. 적색 신호에서 기다리거나 구역에서 15 m 넘게 떨어진 차는 출발 가설을 만들지 않습니다(지금 규칙 그대로).
- 가설은 합집합으로 씁니다. 모든 가설에 대해 여유가 지켜져야 갑니다. 예외는 상호작용 규칙이 만든 `yields`(그 차가 트럭에게 양보함) 가설로, 그 차의 다른 가설을 대신합니다.
- 여유: 겹침 검사에서 상대 상자를 길이 방향 2 m, 옆 0.5 m 키웁니다(`junction_turn.hpp:196`). 시각 여유는 1.0 s + 0.2 s × t입니다(`junction_yield.hpp:530`. 근거는 등속 예측이 이르게 틀린 쪽의 5백분위, P1-13 ✔). 견인차에는 추종 오차 0.35 m를 더합니다.

**4 속도·시점**
- 충돌 칸: 가설의 상자마다, 그 시각에 그 상자와 겹치는 자차 정거장 범위 `[s_lo, s_hi]`를 구합니다. 같은 가설의 이어지는 시각을 묶어 `[t_in, t_out]`인 칸 하나로 만듭니다(거리–시간 평면의 사각형).
- 후보 윤곽(0.1 s로 적분):
  - `Go`: drive_speed가 그대로 달릴 윤곽입니다(곡선·교차로·제한속도 상한, 0.7 m/s² 가속).
  - `Slow`: 0.5 또는 1.0 m/s²로 줄여 v_k(지금의 75, 50, 25 %, 최저 조금 나가기 속도)로 갑니다. 결정한 칸의 `t_out + 여유`까지 유지한 뒤 다시 가속합니다.
  - `Wait`: 대기선에 섭니다(2.5 m/s² 넘게 필요하면 후보가 아님). 그 뒤 0.25 s 격자의 가장 이른 출발 시각에 `YieldProfile`(0.75 s 뒤 0.7 m/s², `junction_yield.hpp:266`)로 출발합니다.
- 고르는 순서: 모든 칸을 여유를 두고 피하는 첫 후보를 `Go`, `Slow`(빠른 것부터), `Wait`(이른 출발부터) 순으로 고릅니다. 30 s 안에 출발할 수 없으면 `Wait`이고 문구는 "no gap within 30 s"입니다.
- 상대가 우선(`Theirs`)인 칸은 "앞으로 지나가기"가 상대를 줄이게 하지 않을 때만 허용합니다. 즉 우리 뒤끝이 `t_in − 여유` 전에 칸을 나가야 합니다. 우리가 우선(`Ours`)인 칸은 상대가 설 수 있으면(정지 위치까지 2.5 m/s² 이하) 상대가 양보한다고 봅니다. 설 수 없으면 `Theirs`로 바꿉니다(방어, 상호작용 절).
- 풀기: 대기는 칸이 사라지고 0.5 s 뒤에 풉니다(`junction_yield`의 `release_s`). `junction_turn`의 `free_hold_s` 1 s는 없앱니다.
- 비용: drive_speed에서 한 번 계산이 p99 2 ms 아래여야 합니다. 시뮬레이터의 `cost_ms`에 `prediction`을 더해 잽니다.

### 기록이 스스로 설명하게

수동 표시 없이, 개입한 순간의 기록만 보고 트럭이 왜 서 있었는지 알 수 있어야 합니다.
- **drive.log**(drive_speed 표준 출력): 판단의 `key`(숫자를 뺀 판단)가 바뀔 때마다 한 줄입니다. 지금 `junction_turn`의 `said` 방식과 같습니다. 문구는 영어입니다(시험에서 한국어 문구를 비교하지 않는 규칙).
  ```
  turn 8a475262: path +1.25 m right needs the oncoming lane from s 812 to 836 (tractor 1.6 m over the centre line)
  turn 8a475262: wait at s 806 for vehicle 4711 (oncoming lane, velocity, in 3.1-6.4 s, margin 1.6 s; the truck there 2.0-9.5 s)
  turn 8a475262: slow to 2.5 m/s, vehicle 4711 passes first (in 0.0-2.4 s)
  turn 8a475262: go (vehicle 4711 clear by 2.3 s), waited 5.2 s
  turn 8a475262: vehicle 4711 standing 4.0 s 6 m before the space, nothing ahead of it: creeping to s 808 at 1.0 m/s
  turn 8a475262: vehicle 4711 moved during the creep: waiting again (creep 2 of 3)
  turn 8a475262: blocked by standing vehicle 4711 inside the space; no path around it
  ```
- **planner.log와 결정 문구**(BehaviorStatus.decision): 지금 양보 줄에 이렇게 더합니다: `yield: vehicle 4711 (flow 9, line, in 3.1-6.4 s); slowing to 4.2 m/s to arrive after it`, `yield: deadlock with vehicle 4711 (standing 6.0 s, waiting for the truck): creeping`.
- **debug JSON**: `/ets2/drive/debug`(50 ms마다)와 `/ets2/planning/debug`(틱마다)에 C9-5의 `prediction` 객체를 넣습니다.
- **해제 기록**: `disengage_log.hpp`의 표본에 `prediction.plan`, 결정한 차 id, 기다린 시간, 상호작용 단계를 넣습니다.
- HUD에는 이 문서에서 아무것도 더하지 않습니다(UI 필요성은 따로 따짐).

## 계약 C9

C9는 예측과 점유를 주고받는 헤더의 구조체와 기록 칸입니다. 쓰는 쪽은 `prediction/` 헤더이고, 읽는 쪽은 drive_speed, planner, 시뮬레이터, 학습 쪽 분석입니다.

공통 규칙(C1, C5와 같음):
- 형식을 바꿔야 하면 이 문서를 먼저 고치고 `c9_version`(지금 1)을 올립니다. 읽는 쪽은 모르는 칸을 무시합니다.
- 좌표는 ROS world, 단위는 m, s, rad, m/s입니다.
- 기준점은 그 경로를 따르는 점입니다. drive_speed는 기구학 뒤 기준점(`kinematic_axles.hpp`, 태그축 올림의 구동축)이고, `junction_path::Vehicle`과 같습니다.
- 경로 거리 `s`는 그 경로 자체의 호 길이이고, `path_s`는 provider 호 길이(차로 파일 event와 StopPoint의 축)입니다. 크게 돌기 splice 뒤에는 `junction_turn::Turns::provider_s`/`lane_s`로 바꿉니다.

### C9-1 자차 점유 (`prediction/ego_sweep.hpp`)

```cpp
namespace prediction {
using Xy=std::array<double,2>;
enum class Space : std::uint8_t {Own=0,SameWay=1,Oncoming=2,Junction=3,OffRoad=4,Unknown=9};
struct Station {
    double s=0;                  // 기준점의 경로 호 길이(0.5 m 간격)
    double path_s=NAN;           // 같은 자리의 provider s
    double x=0,y=0,yaw=0;        // 기준점 자세
    double hitch=NAN;            // 꺾임각 β(견인차 − 트레일러). 트레일러 없으면 NaN
    std::array<Xy,4> tractor{};  // 견인차 외곽 모서리(앞왼, 앞오, 뒤오, 뒤왼), 여유 없이
    std::array<Xy,4> trailer{};  // 트레일러 외곽. 없으면 모두 NaN
    float out_m=-INFINITY;       // 자기 차로 띠 밖으로 나간 최대 거리(음수: 안쪽)
    std::int8_t side=0;          // 나간 쪽 +1 왼, −1 오른, 0 안
    Space space=Space::Own;      // 나간 곳의 종류(구조 2단계의 규칙)
};
struct EgoSweep {
    std::uint64_t path_id=0;long long revision=-1;std::string splice;  // 어느 경로·판·splice의 것인지
    double step_m=.5,tractor_margin_m=.35;
    double front_m=0,rear_m=0;   // 기준점에서 앞범퍼, 트레일러 뒤끝까지(직선일 때)
    std::vector<Station> stations;
    double leave_s=NAN;          // 차체가 처음 SameWay·Oncoming·Junction에 드는 s. 없으면 NaN
    double back_s=NAN;           // 그 뒤 트레일러 뒤끝까지 다시 자기 차로 띠 안인 첫 s
    double wait_line_s=NAN;      // 대기선(provider s, StopPoint 뜻). leave_s가 없으면 NaN
};
// path: 따르는 차로(splice 포함), vehicle: junction_path::Vehicle(rig_model.hpp 값), hitch_now: 지금 꺾임각,
// own_width: 자기 차로 폭, scene: 곳 종류를 가를 선들(없으면 Unknown), from_s..to_s: 계산 범위.
EgoSweep ego_sweep(const LanePath& path,const junction_path::Vehicle& vehicle,double hitch_now,double own_width,
                   const SceneSpace* scene,double from_s,double to_s,double step_m=.5);
}
```

- 범위는 기준점에서 앞으로, 회전은 그 junction 구간 끝 + 트레일러 뒤끝까지, 차선 변경은 합류 길이 + 트레일러 뒤끝까지입니다.
- 야드는 C5 궤적의 점을 경로로 씁니다. 후진 구간도 같은 정거장 목록이고, `s`는 C5의 `s_m`입니다.

### C9-2 예측 (`prediction/predict.hpp`)

```cpp
enum class Source : std::uint8_t {Velocity=0,Line=1,Intent=2,Learned=3,Standing=4};
struct Actor {                   // TrafficObject에 가속도와 종류를 더한 것
    std::uint64_t id=0,front=0;  // front: 연결 차량의 맨 앞(combination_of)
    double x=0,y=0,z=NAN,yaw=0,speed=0,accel=NAN,length=0,width=0,height=NAN;
    std::uint8_t kind=0;         // TrafficState.kind(주차 차량은 Standing 가설 하나)
};
struct BoxAt {float t=0,x=0,y=0,yaw=0;};   // 상자 크기는 Actor의 것
struct Hypothesis {
    std::uint64_t actor=0;Source source=Source::Velocity;
    bool yields=false;           // "이 차가 트럭에게 양보한다"를 가정함(상호작용 규칙만 만듦)
    std::string why;             // "heading", "flow line of conflict 9 at 8a475262", "intent: leaves 8a475262 before curve 9", "standing 4.0 s"
    std::vector<BoxAt> boxes;    // t = 0, dt, ..., horizon
};
struct Prediction {
    double stamp_s=NAN,dt_s=.25,horizon_s=30;
    std::string predictor;       // "velocity" | "line" | "intent" | "learned:<모델 sha256 앞 12자>"
    std::vector<Actor> actors;
    std::vector<Hypothesis> hypotheses;   // 한 차에 여럿(갈래, 선 차의 그대로·출발)
};
struct PredictContext {          // 있는 것만 채움
    const std::vector<std::vector<Xy>>* lines=nullptr;     // C3 흐름 선, scene junction 곡선
    const std::vector<planning::AiIntent>* intents=nullptr; // E4(core 0.69.0 이상)
    double ego_z=NAN,grade=NAN;  // 다른 층 거르기(lane_gap.hpp의 other_level)
};
struct PredictSettings {
    std::string predictor="velocity";
    double dt_s=.25,horizon_s=30,stopped_mps=.5,standing_s=2,launch_mps2=1.5,waiting_m=15;
    double grow_along_m=2,grow_side_m=.5,margin_s=1,margin_per_s=.2;
};
Prediction predict(const std::vector<Actor>&,const PredictContext&,const PredictSettings&);
}
```

- 예측기를 바꿔도 다른 단계는 바뀌지 않습니다. 학습 예측기는 같은 `Prediction`을 ONNX 출력에서 만듭니다(입출력 텐서는 그 묶음에서 C2처럼 따로 정함).
- `horizon_s`는 상한입니다. 실제로는 자차 뒤끝이 마지막 칸 범위를 나가는 시각까지만 굴립니다.

### C9-3 거리–시간 판단 (`prediction/st_plan.hpp`)

```cpp
enum class Right : std::uint8_t {Ours=0,Theirs=1,Equal=2};
struct StConflict {
    std::uint64_t actor=0;int hypothesis=-1;Source source=Source::Velocity;Right right=Right::Theirs;
    Space space=Space::Unknown;  // 어디서 만나나
    double s_lo=0,s_hi=0;        // 그 상자와 겹치는 자차 기준점 s 범위(EgoSweep::s)
    double t_in=0,t_out=0;       // 그 범위가 막히는 처음과 끝(지금부터 s), 여유 전
    double margin_s=0;           // margin_s + margin_per_s × t_in
};
enum class Plan : std::uint8_t {Go=0,Slow=1,Wait=2,Creep=3,Blocked=4};
struct SpeedDecision {
    Plan plan=Plan::Go;
    double cap_mps=INFINITY;     // 지금 거는 상한(Slow, Creep)
    double wait_line_s=NAN;      // provider s, StopPoint 뜻(Wait, Creep: 조금 나가기의 끝, Blocked)
    double go_in_s=NAN;          // 계획상 대기에서 떠나는 시각(지금부터). 모르면 NaN
    std::vector<std::array<float,2>> profile;   // 고른 윤곽 (s, v), 1 m마다
    int deciding=-1;             // conflicts 안의 번호(판단을 정한 칸)
    double ego_in=NAN,ego_out=NAN;   // 고른 윤곽으로 그 칸의 s 범위에 들고 나는 시각
    std::vector<StConflict> conflicts;   // 본 칸 모두(기록용)
    std::string key,text;        // key: 숫자 뺀 판단, text: 로그 한 줄
};
struct SpeedInputs {
    double t=0,speed=0,accel=0;  // 자차
    double s_now=0;              // EgoSweep 위 기준점
    double stop_line_s=NAN;      // planner 정지선(provider s). 넘지 않음
    std::vector<std::array<float,2>> caps;   // (s, v) drive_speed의 상한(곡선·교차로·제한속도)
};
SpeedDecision plan_speed(const EgoSweep&,const Prediction&,const SpeedInputs&,const SpeedSettings&,Interaction&);
```

- `Right`는 부르는 쪽이 칸마다 붙입니다. 회전의 SameWay·Oncoming은 늘 `Theirs`입니다(우리가 차로를 벗어남). 교차로 진입은 C3의 `own_priority`와 상대 우선권으로 정합니다(지금 규칙).
- drive_speed에서 `Slow`·`Creep`의 `cap_mps`는 `drive_debug::Cap`에 새 이름 `conflict`로 겁니다. `Wait`·`Creep`·`Blocked`의 `wait_line_s`는 planner 정지선과 같은 길(`stop_line_lead`/`stop_line_speed`)로 넣고, 둘 중 가까운 것을 씁니다. 대기선이 없어지면 HOLD에서 떠나는 규칙은 정지 지점 취소와 같습니다(`acc_leads.hpp` `HoldRelease`).

### C9-4 상호작용 상태 (`prediction/interaction.hpp`)

```cpp
struct Interaction {
    enum Phase : std::uint8_t {None,Waiting,Creeping,Confirming,Going,Deadlock} phase=None;
    std::uint64_t other=0;       // 상대(연결 차량 맨 앞)
    double since=NAN;            // 이 단계에 든 시각
    double ego_waiting_since=NAN,other_standing_since=NAN;
    int creeps=0;                // 이 충돌에서 조금 나가기 횟수
    std::string why;
    void update(const SpeedDecision& last,const Prediction&,const InteractionInputs&,const InteractionSettings&);
};
```

규칙과 값은 아래 "상호작용"에 있습니다.

### C9-5 기록 칸

`/ets2/drive/debug`와 `/ets2/planning/debug`(planner는 교차로마다 하나)의 `prediction` 객체입니다.

```json
{"c9": 1, "predictor": "velocity", "plan": "go | slow | wait | creep | blocked",
 "what": "turn 8a475262 | junction 8a475262 | lane_change left | merge | yard",
 "leave_s": 812.0, "back_s": 851.5, "wait_line_s": 808.4, "cap_mps": 2.5, "go_in_s": 4.2,
 "deciding": {"actor": 4711, "source": "velocity", "right": "theirs", "space": "oncoming",
              "s": [812.0, 836.0], "t": [3.1, 6.4], "margin_s": 1.6, "ego": [2.0, 9.5], "why": "heading"},
 "conflicts": 3, "hypotheses": 14,
 "interaction": {"phase": "waiting", "other": 4711, "waited_s": 5.2, "other_standing_s": 0.0, "creeps": 0},
 "cost_ms": 0.8}
```

- 판단이 바뀌지 않으면 칸은 같은 값으로 다시 나갑니다(기록 50 ms마다). drive.log 줄은 `key`가 바뀔 때만입니다.

### C9-6 메시지

- `ets2_msgs`(L1)는 바꾸지 않습니다.
- 43-1, 43-3, 43-4, 43-5는 drive_speed 안에서 끝나므로 새 창구가 없습니다.
- 43-2부터 planner가 속도를 낮출 창구로 새 토픽 `/ets2/planning/speed_cap`(`std_msgs/Float64`)을 씁니다. 값은 planner가 지금 원하는 상한(m/s)이고, NaN은 없음입니다. drive_speed는 0.5 s 안에 온 값만 상한 `planner`로 걸고, 끊기면 한 번 적고 상한을 풉니다. `/ets2/planning/turn_signal`(Int8), `/ets2/planning/activate`(UInt32)와 같은 방식입니다. 계약 C2의 `policy_actions` `all`이 기다리는 "planner의 속도 창구"([38](38_policy_contract.md) "정하지 않은 것")도 이것을 씁니다.
- 대기와 조금 나가기는 지금의 StopPoint 이유 4(`REASON_YIELD`)로 냅니다. 조금 나가기는 s를 앞으로 옮기는 것입니다.
- 쓰지 않은 대안: StopPoint에 `approach_speed_mps`를 더하는 L1 변경. 형이 있는 칸이 필요해지면(기록 분석 등) 그때 바꿉니다.

## 상호작용

### 누가 먼저

| 상황 | 먼저 | 근거 |
|---|---|---|
| 신호가 있는 흐름 | 녹색인 쪽. 적색·적색 뒤 황색 흐름은 비었다고 봄(0.5 s 안의 상태) | 지금 규칙 ✔ |
| 우선권 값이 다름 | 큰 쪽. 우리가 작으면 겹칠 때 양보 | [39](39_junction_conflicts.md) ✔ |
| 우선권 값이 같음 | 먼저 도착하는 쪽. 양보 표지판이 우리를 보면 상대를 높게 봄 | ✔ |
| 회전으로 자기 차로를 벗어남(SameWay, Oncoming) | 그 차로에 있는 차 | 추론(교통 규칙: 차로를 벗어나는 쪽이 양보) |
| 우리가 우선인데 상대가 설 수 없음(정지 위치까지 2.5 m/s² 넘게 필요) | 상대로 보고 양보(방어) | 새 규칙. 시뮬레이터 충돌이 모두 이 종류(낮은 우선 AI가 우선인 트럭 앞으로, P1-13·P1-17) |
| 상대가 우선인데 서서 트럭을 기다림(아래 판정) | 조금 나가기로 확인한 뒤 우리 | 새 규칙 |

### 의도 보이기

- **깜빡이**: 회전 깜빡이는 지금처럼 구간 시작 max(30 m, 3 s × 속도) 전부터입니다(`junction_yield.hpp`의 `junction_blinker`). 크게 돌 때도 같습니다. AI가 플레이어 깜빡이를 보는지는 모릅니다(△).
- **조금 나가기(creep)**: 서서 기다리는 상대에게 "우리가 가려 한다"를 보이고, 상대가 정말 서 있는지 확인하는 동작입니다.
  - 시작 조건(모두): 우리가 대기선에 4 s(`creep_after_s`) 넘게 서 있음, 결정한 상대가 0.5 m/s 아래로 2 s(`standing_s`) 넘게 서 있음, 상대 앞 10 m 안에 선 다른 차가 없음, 상대 흐름이 적색이거나 상태를 모르는 신호가 아님, 우리 쪽에 지켜야 할 정지(적색, 정지 표지판 전 완전 정지 전, 차단기)가 없음.
  - 동작: 상한 1.0 m/s(`creep_mps`)로, 상대의 길(상자가 갈 선을 옆으로 0.5 m 넓힌 띠)에 앞범퍼가 1.0 m 남을 때까지, 한 번에 최대 3 m 나갑니다. 회전은 `leave_s` 0.5 m 앞까지입니다.
  - 확인: 끝에 서서 1.5 s(`creep_confirm_s`) 동안 상대가 계속 서 있으면 상대에게 `yields` 가설을 주고 `Go`로 출발합니다. 그 사이 상대가 움직이면(0.5 m/s 넘음 또는 가속 0.3 m/s² 넘음) 그 자리에서 서고 `Waiting`으로 돌아가며 `creeps`를 셉니다.
  - 출발한 뒤 앞범퍼가 상대의 길에 들기 전에 상대가 움직이면 섭니다. 든 뒤에는 서지 않고 ACC·EMERGENCY에 맡깁니다.
  - 3번(`max_creeps`) 실패하면 `Deadlock`으로 적고 계속 기다립니다. 운전자가 가속 페달로 출발시킬 수 있습니다(지금 HOLD 규칙).
- **저속 나가기의 제약 ✔**: ACC STOP 모드는 목표 간격 3 m 안에서 1 m/s 아래로 스로틀을 주지 않습니다(`control/acc_leads.hpp:24-27`, `:62`). 그래서 몇 m 앞의 대기선으로 조금씩 가는 것은 지금 ACC로 되지 않습니다. drive_speed는 `Creep`일 때 야드의 `CrawlSpeed`(`control/yard_follow.hpp:70`, 기준 자동변속기에 크리프가 없어 페달로 속도를 지킴)를 씁니다.

### 교착 알아보기와 풀기

- **판정**: 우리가 대기선에 6 s(`deadlock_s`) 넘게 서 있고, 결정한 상대도 충돌 구역(회전은 점유 범위) 15 m 안에서 6 s 넘게 서 있고, 상대가 선 이유(앞차, 적색, 모르는 신호)가 보이지 않으면 "서로 기다림"으로 봅니다(추론. 상대가 트럭을 기다리는지 직접 읽지는 못함). 조금 나가기의 시작 조건(4 s)이 보통 먼저 걸리므로, 이 판정은 기록에 `deadlock`을 남기고 조금 나가기가 아직 시작되지 않았으면 시작하게 합니다.
- **f9874f92에서 기대하는 것**(추론, 재생으로 확인할 것): 원 위의 선 차 셋은 6 s 안에 다시 갔으므로 판정 전입니다. 이 경우를 줄이는 것은 P1-13의 정지 위치(이미 들어감)와, 선 차의 출발 가설을 "앞이 비었고 트럭이 그 길에 없을 때만"으로 좁히는 것입니다. 트럭이 상대의 길을 덮고 있으면(정지 위치가 깊음) 상대가 트럭 때문에 섰다고 봅니다.
- **E7(교차 칸 점유)**: 읽을 수 있으면 "그 차가 우리 칸을 기다린다"를 직접 압니다. 자리만 알고 칸의 뜻은 모릅니다(추출 안 함, [41](41_gt_inventory.md) E7). 읽게 되면 판정의 근거를 그것으로 바꿉니다.

### 상대의 반응을 예측에 넣는 법

- 반응은 가설로 넣습니다. `yields=true`는 상호작용 규칙(조금 나가기 확인, 우리가 우선이고 상대가 설 수 있음)만 만듭니다. 그 밖에는 상대가 우리 때문에 바뀐다고 보지 않습니다(안전한 쪽).
- 합쳐짐의 지금 규칙("상대가 1 m/s² 이하로 따라올 수 있으면 양보하지 않음", `junction_yield.hpp:82-96`)은 `yields` 가설의 한 예로 옮깁니다. 값 1 m/s²는 넷째 주행에서 원 위 AI가 트럭 때문에 설 때 잰 감속(0.8–1.2)입니다 ✔.

**게임 AI가 트럭에게 하는 일**

| 항목 | 아는 것 | 표시 |
|---|---|---|
| 길 위의 트럭 때문에 섬·늦춤 | 넷째 주행 회전교차로에서 기다린 대상 18건 가운데 6건이 트럭 때문에 섰거나 늦춤. 설 때 0.8–1.2 m/s² | ✔ 기록([39](39_junction_conflicts.md) P1-13) |
| 트럭 때문에 선 뒤 다시 가는 때 | f9874f92: 4–5 s 서 있다 감 | ✔ 한 사례 |
| 진입로에서 기다리는 자리 | 충돌 지점 앞 r + 3.0–3.8 m(15번) | ✔ |
| 우선권대로 양보하는지 | **예.** 플레이어도 AI와 같은 교차 칸 목록에 들어가 같은 규칙(우선 등급 → 우선값 → 도착 시각, 상대 도착 ≤ 자기 통과 + 2.0 s면 겹침)으로 판정됨. 합류형(종류 4·5)만 플레이어 보정(뒤 +1.5 s, 앞 −0.5 s). AI가 보는 트럭 도착 시각: 제동(−1 m/s² 아래)이면 d/v, 서 있으면 무한대, 아니면 0.7 m/s²로 max(v, 25 m/s)까지 가속 가정. 0.01 m/s 아래로 서 있고 칸 시작에서 5 m 넘게 떨어진 차는 "오지 않는 차" | ✔ 정적 분석(S56, `0x12FB380`, `0x12BE100`) |
| 자기 차로로 들어오는 트럭(크게 돌기)에 서는지, 비키는지, 그냥 오는지 | 게임은 트럭을 한 차로에 맞추고(옆 2.7 m), AI는 상자가 아니라 차로 위 순서로 앞 장애물을 찾음. 그 차로에 맞춰진 트럭이면 차로 안에서 비키거나 섬; 다른 차로에 맞춰져 모서리만 들어오면 못 볼 수 있음(△). 기록: 8 m/s 아래로 도는 트럭을 만난 맞은편 AI 3대 중 2대는 줄였으나 서지 않음(−4.2, −4.8 m/s²), 뚜렷이 비킨 차 없음 | ✔ 구조, △ 모서리, 📼 3대 |
| 조금 나가는 트럭을 보고 서는지 가는지 | 제동하지 않고 움직이는 트럭은 "곧 온다"로 계산됨; 우선이 높은 AI는 우선대로 감. 기록: 기어가기 19번 근처 AI 21대 중 달리던 13대 가운데 11대는 그대로 감, 서 있던 8대는 8 s 안에 출발 안 함 | ✔ 계산, 📼 |
| 플레이어 깜빡이를 보는지 | **예.** 한쪽 깜빡이면 트럭 옆 ±4.5 m에 막는 물체와 위험 행위자 규칙(50 m)을 만들고, 트럭의 예상 경로를 다시 만듦(교차로에서 트럭의 칸을 깜빡이로 고르는 것으로 봄, 좌우·플래그 뜻 △). 깜빡이 없는 회전은 직진으로 보일 수 있음(△) | ✔ 생성, △ 뜻 |
| AI 앞길(E4)·깜빡이 의도(E5) | core 0.69.0이 냄. 양보에서 섀도로만 씀 | ✔ 자료, 연결은 일부 |
| AI 실제 깜빡이 점등·브레이크등(E6), 교차 칸 점유(E7) | E6 깜빡이(모델 객체 +0x1B8 bit 20/21), E7 칸 항목(기다리는 상대 +0x28 포함), [41](41_gt_inventory.md) | **core 0.72.0이 냄**(S57, `TrafficState.blinker_state`, `slot_entry_*`), 게임 값 △. 계획에는 아직 연결 안 함 |
| 오래 막혔을 때 | 경적(4–8 s 뒤, 되풀이)만, 강제로 지나가는 시간 초과 없음, 150 m 안 사라짐 없음. 작은 길의 "양보 이벤트": 칸 맨 앞에서 20–30 s 기다린 차(플레이어 포함)를 다가오는 AI가 35 m 안에 서서 들여보냄(전조등 깜빡, 3–5 s 안 안 들어오면 거둠) | ✔ 정적 분석, 📼 트럭 뒤 41.9 s 기다린 AI |

- 게임 기록으로 재는 법(읽기 전용, 교통 GT와 자차 자세): 트럭이 상대의 길 안에 있을 때 그 차의 감속과 정지 거리, 크게 도는 트럭을 만난 맞은편 차의 옆 이동과 감속, 조금 나가기 전후 상대의 출발 시각. 스크립트는 `research/`(L5)에 두고 43-1·43-2의 게임 확인 뒤 돌립니다.

## 옮기는 순서

| 번호 | 내용 | 구역 | 크기 | 선행 |
|---|---|---|---|---|
| 43-1 | 회전. 공통 헤더 첫 판(C9-1–C9-4: `velocity`·`line` 예측, 거리–시간 판단, 대기와 조금 나가기), `junction_path` 최소 반경과 서 있는 차, `junction_turn` 판단 교체, drive_speed의 대기선·상한·저속 나가기·기록 | L3 | L | — |
| 43-1s | 시뮬레이터: 맞은편 차가 오는 좁은 회전 장면, 새 지표, `--turn-conflicts`, 배치 | L4 | M | 43-1과 병렬. 최종 숫자는 43-1 HEAD 헤더로 |
| 43-2 | 교차로 진입: `junction_yield`를 C9 위로(흐름 선 예측, 늦추기, 조금 나가기, 교착, 우선일 때 방어), `/ets2/planning/speed_cap` | L3 | L | 43-1 |
| 43-2p | scene `junction` 선에 prefab uid와 곡선 번호를 더함(`intent` 예측의 기하) | L2 | S | — |
| 43-3 | 차선 변경·틈: `lane_gap` 자리에 합류 경로의 거리–시간 판단, 틈 고르기와 속도 맞추기(S49 틈 만들기를 일반화). planner 섀도도 같은 함수 | L3 | M | 43-1 |
| 43-4 | 합류·차로 끝: 가속 차로와 `lane_end`를 마감이 있는 차선 변경으로 | L3 | M | 43-3 |
| 43-5 | 야드 교통: 실행 중인 C5 궤적의 점유와 움직이는 차 | L3 | M | 43-1, 야드 안 AI 측정 |

- 런처 스위치(구역 공유 파일 `apps/launcher/`)는 43-1의 서브에이전트 하나가 고칩니다.
- 43-1과 43-1s를 같이 돌리면 시뮬레이터가 작업 트리의 L3 헤더를 컴파일합니다. 최종 숫자는 HEAD L3 헤더 빌드로 냅니다(`apps/sim/README.md`의 "L3 헤더").

### 43-1 회전

- **파일**:
  - 새 헤더: `src/prediction/ego_sweep.hpp`, `predict.hpp`, `st_plan.hpp`, `interaction.hpp`.
  - 고침: `control/junction_path.hpp`(최소 반경, 서 있는 차 빼기, 정지선 조건, 처음 꺾임각), `control/junction_turn.hpp`(`decide`의 빈 공간 확인과 "차로 그대로" 대체 동작을 C9 판단으로 바꿈. 옮김이 0이어도 점유를 봄), `control/drive_debug.hpp`(상한 `conflict`, `prediction` 객체), `control/disengage_log.hpp`, `gt_drive_node.cpp`(대기선과 정지선 합치기, `Creep`의 `CrawlSpeed`, 로그), 시험.
  - 매개변수: `turn_conflicts`(새, 기본 꺼짐). `junction_paths`는 그대로입니다. `turn_conflicts`를 켜면 따라가는 경로가 무엇이든(크게 돌기든 차로 그대로든) 점유와 시점 판단을 거칩니다.
- **시뮬레이터 전·후(43-1s)**:
  - 장면: 좁은 길 회전 6개(t27n0, t30n0, t8n0, t1n0, t34n0, t24n0; `plan-same.json` 인자)는 AI가 없는 길입니다. 그래서 (a) 장면마다 출구 길의 맞은편 차로에 AI를 정한 시각에 넣는 옵션, (b) `research/junction_turn/out/cases.csv`의 3 m 길 회전 가운데 AI가 다니는 길, (c) `apps/sim/tests/city_test.cpp`에 합성 시험(3 m 차로, 맞은편 차가 오는 우회전: 대기선에서 기다렸다 지나간 뒤 돔; 멀리 선 차는 그냥 돔; 점유 범위 안에 선 차는 Blocked)을 둡니다.
  - 새 지표(`metrics.json`): 회전마다 `encroach`(점유 범위에 든 동안 가장 가까운 AI 상자와의 시각 차와 거리, 계획한 나감과 실제 나감의 차), `ai_for_ego`(AI가 `why` "ego"로 서거나 늦춘 횟수와 최대 감속), `ego_waits`(이유, 길이), `deadlocks`(둘 다 10 s 넘게 섬), `cost_ms.prediction`.
  - 기준(전): 견인차 맞은편 나감 0.89–2.35 m, 추종 오차 최대 0.28–1.61 m, `junction_paths` 켬 t30n0 1.04 / t27n0 1.00 / t24n0 2.54 m. S47 같은 계획 114개: 충돌 0, 서 있음 0, 도착 17.
  - 볼 것(후): 반경 6 m 아래 회전의 추종 오차 0.4 m 아래(P2-4a 기준), 실제 나감이 계획한 나감 + 0.4 m 안, AI 상자가 여유 안에 있는 동안의 나감 0, 충돌 0, `ai_for_ego` 감속 2 m/s² 넘음 0, 교착 0, 회전당 기다림(중앙값·최대), 114개 계획에서 도착·충돌·서 있음이 나빠지지 않음.
  - 배치: 43-1 뒤 시뮬레이터 배치는 `--junction-paths --turn-conflicts`로 돌립니다.
- **게임에서 볼 것**(△):
  - 좁은 회전에서 맞은편 차가 올 때 차로를 벗어나기 전에 서는지(drive.log의 `wait at s … for vehicle …`).
  - 맞은편 AI가 크게 도는 트럭에 서는지, 비키는지, 그냥 오는지.
  - 지나간 뒤 출발 시각.
  - 크게 돌 때 연석·기둥(G5).
  - 3 m 길에서 provider가 새 경로를 시작하는지.
  - 계산 시간이 주행 루프를 흔드는지.

### 43-2 교차로 진입

- **파일**: `planning/junction_yield.hpp`(시각 겹침을 C9 칸으로. 자차 점유는 `EgoSweep`의 실제 뒤끝 12.59 m. 늦추기, 조금 나가기, 교착, 방어), `planning/behavior.hpp`(결정 문구), `planning/planner_debug.hpp`, `planner_node.cpp`(`speed_cap` 발행), `gt_drive_node.cpp`(`speed_cap` 받기), 시험. 의도 예측은 43-2p 뒤에 켭니다.
- **회귀 확인**: 늦추기·조금 나가기·방어가 걸리지 않는 틱은 지금 판단과 같아야 합니다. 넷째 주행 재생(`apps/replay`)으로 P1-17처럼 짝지어 봅니다.
- **시뮬레이터 전·후**:
  - 넷째 주행 21:21:30 지점부터 2 km(회전교차로 3개, 시드 12–24): 양보 시간, 교착, 충돌(낮은 우선 AI가 우선인 트럭 앞으로 들어온 종류, P1-17 off 4·on 5), `ai_for_ego`, 평균 도착(216.5 / 215.6 s).
  - 재생: 넷째 주행 둘째 구간의 양보 시간(35.8 s), 첫 구간(11.9 s), f9874f92 구간.
- **게임에서 볼 것**(△): 회전교차로 진입에서 늦춰 들어가는지, 조금 나가기에 원 위 AI가 서는지 가는지, 트럭 때문에 선 AI가 다시 가는 시각, `speed_cap`이 끊길 때.

### 43-3 차선 변경·틈

- **파일**: 새 `control/lane_gap.hpp` 함수(합류 경로 `plan_lane_change`의 `EgoSweep`과 목표 차로 위 `line` 예측의 거리–시간 판단). `lane_change_request.hpp`는 `gap()` 자리에 이것을 쓰고, `gap_speed`는 고른 틈의 속도 윤곽으로 바꿉니다(앞 틈·뒤 틈 가운데 고름, 마감은 `lane_room`). `planning/world.hpp`의 `gap_problem`은 같은 함수를 부릅니다. 시험도 고칩니다.
- **시뮬레이터 전·후**: S49 마지막 판의 142개(`Temp/s49/after/head-main`, `head-new`, [35](35_remaining_work_plan.md) 진행 기록), koln 출구, 여러 차로 도시 띠 4개. 볼 것: 출구 전 경로 차선 변경 성공, `no gap came in time` 수, WaitGap 시간, 뒤차가 트럭 때문에 2 m/s² 넘게 줄인 수, 합류 뒤 뒤차와의 최소 시간 간격.
- **게임에서 볼 것**(△): 고속도로 출구 앞 교통에서 틈을 골라 들어가는지, 뒤 AI의 감속.

### 43-4 합류·차로 끝

- **파일**: 가속 차로(지금 양보에서 거르는 `on_ramp_merge`, `junction_yield.hpp:16-24`)와 `lane_end` event를 43-3의 판단에 마감으로 넣습니다. 차로 끝 정지(`stop_point.hpp`의 `lane_end_lead`)는 마지막 수단으로 남깁니다.
- **시뮬레이터 전·후**: 가속 차로가 있는 고속도로 띠(새로 고름), `lane_end`로 끝난 실행 수(S47 같은 계획 23개. 띠 끝 때문인지 먼저 나눔), 합류 성공, 최소 간격.
- **게임에서 볼 것**(△): 고속도로 진입 합류.

### 43-5 야드 교통

- **먼저 잴 것**(게임, 읽기 전용): 야드 윤곽 안에서 움직이는 AI가 있는지. 없으면 이 꾸러미는 "계획 뒤 움직인 차가 남은 궤적의 점유에 드는지"만 봅니다.
- **파일**: `planning/yard_session.hpp`, `control/maneuver.hpp`(Follow 중에 남은 C5 궤적의 `EgoSweep`과 `velocity` 예측. 충돌 칸이 있으면 그 구간 앞 정지점에서 브레이크로 세우고, 풀리면 갑니다. 서 있는 차는 재계획).
- **시뮬레이터 전·후**: 야드 측정(S40 `mass_yard`)에 움직이는 상자를 넣은 장면. 성공률과 세운 횟수.

## 학습 planner에 미치는 것

- **교사가 바뀝니다.** 교사는 시뮬레이터 안의 규칙 스택입니다. 지금 배치는 `junction_paths`가 꺼져 있어(`apps/sim/python/city_batch.py`에 `--junction-paths` 없음 ✔) 시연에 크게 돌기가 없습니다. 차로 그대로의 맞은편 나감이 시연에 들어 있습니다. 본 수집([40](40_learned_planner_study.md) 2026-12-04의 688실행 계획)은 43-1 뒤(`--junction-paths --turn-conflicts`), 가능하면 43-2 뒤에 돌립니다.
- **예측한 점유를 모델 입력으로 넣지 않습니다.** B단계의 목표는 물체의 지금과 과거(`objects`, `objects_past`)에서 암묵적으로 예측하는 것입니다. 규칙 예측기의 상자를 입력으로 주면 모델이 그 예측기의 판(등속의 오차 포함)에 묶입니다(추론).
- **대신 C7 표본에 칸을 더합니다.** C7의 "쓰는 쪽은 여기 없는 칸을 더할 수 있음" 규칙 안이므로 `v` 2 그대로입니다. [42](42_trajectory_yard_sample_contracts.md)에 이 칸을 가리키는 줄이 필요합니다.
  - `teacher.plan`("go" | "slow" | "wait" | "creep" | "blocked"), `teacher.deciding`(`{"id", "source", "space", "t": [in, out], "right"}`), `teacher.wait_line_m`(경로 거리): 상황별 평가와 실패 분석용 라벨입니다.
  - `objects_future`(`{"id": [[dt, x, y, yaw, v], ...]}`, 자차 좌표계, `future_step_s`마다 `future_s`까지): 다른 차의 실제 앞길(시뮬레이터 GT)입니다. 보조 예측 머리와 예측기 비교에 씁니다.
  - `objects_intent`(`{"id": [[x, y], ...]}`, 앞 60 m를 2 m마다): AI의 계획(시뮬레이터는 C1 계획, 게임은 E4)입니다. C단계의 "의도 GT 대 추정" 비교용입니다.
- **예측기 고르기에 숫자를 씁니다.** `objects_future`로 `velocity`, `line`, `intent`, 학습 예측기의 ADE/FDE를 같은 표본에서 냅니다. 그 숫자로 L3의 예측기를 바꿀지 정합니다(3단계는 바꿔 끼우는 자리).
- **C단계 비교([40](40_learned_planner_study.md))**: 같은 충돌 장면(넷째 주행 회전교차로처럼 기다린 18건 가운데 8건이 앞 출구로 나간 곳)에서 넷을 비교합니다. 지표는 양보 시간, 교착, 충돌, `ai_for_ego`입니다.
  - (a) 규칙 판단 + 의도 GT(시뮬레이터 계획, 게임 E4)
  - (b) 규칙 판단 + `velocity`/`line`
  - (c) 규칙 판단 + 학습 예측기
  - (d) 궤적 신경망(암묵적 예측)
- **DAgger**: 학생이 간 상태에 교사가 다시 라벨을 붙입니다. 규칙 예측기는 결정적이라 같은 상태에 같은 라벨이 나옵니다.
- **강화학습 보상의 "AI를 세우거나 강하게 줄이게 한 것"**은 `ai_for_ego`로 셉니다. 시뮬레이터 AI의 반응(비키기, 진입선에서 서기)은 가정이므로, 상호작용 숫자를 믿기 전에 게임 기록과 맞춥니다(위 "게임 AI가 트럭에게 하는 일").

## 정하지 않은 것

1. **트럭의 최소 회전 반경.** 값이 셋입니다: S49 보고 약 5.3 m, [36](36_junction_turn_path.md)의 계산 4.1 m(태그 올림) / 4.8 m(내림)(10 km/h 아래), 시뮬레이터 예측 모형 3.8 m(`city_sim.cpp:833`의 `tan(0.707)/3.26`). LCC MPC의 각 제약에서 오는 값인지 확인한 뒤 하나로 정합니다(43-1의 첫 일). → **5.3 m로 정함(S50, `2533408`)**: MPC 조향 한계 `C.delta_max=0.63`(`apps/control/matlab/lcc/lcc_controller_params.m:22`)에 휠베이스 3.158 m면 4.33 m, 측정 휠베이스 식(3.126+0.276δ²)으로 약 4.44 m이고, 여기에 0.9 m 여유를 더함(한계의 0.85배 조향각과 같음). `research/junction_turn`에서 6 m 아래는 조향이 한계(0.78–0.90)에 닿고 추종 오차가 커짐. `turn_conflicts`를 켰을 때만 후보를 거릅니다. 3.8 m(시뮬레이터 예측 모형)는 그대로입니다.
2. 게임 AI가 자기 차로로 들어오는 트럭과 조금 나가는 트럭에 어떻게 하는지(△). 43-1·43-2의 게임 확인에서 봅니다.
3. E7(교차 칸 점유)을 읽을 수 있는지. 읽으면 교착 판정의 근거가 됩니다(L1·L5 조사).
4. 기본값: `turn_conflicts`, `junction_paths`, planner `speed_cap` 사용. 시뮬레이터 배치는 43-1부터 켭니다. 게임의 기본은 G5와 43-1 게임 확인 뒤 사용자가 정합니다.
5. 초기값(`creep_after_s` 4, `standing_s` 2, `creep_mps` 1.0, `creep_confirm_s` 1.5, `max_creeps` 3, `deadlock_s` 6)은 시뮬레이터에서 정합니다. 게임 AI의 반응을 안 뒤 다시 봅니다.
6. 3 m 길에서 기하가 1.25 m보다 큰 옮김을 요구할 때 provider의 새 경로 시작 거리(차로 폭 0.75배)를 교차로 구간에서 넓힐지(L2).
7. 가설을 합집합으로 둘지 확률로 둘지. 지금은 합집합이고, 학습 예측기가 들어올 때 다시 봅니다.
8. 좁은 회전에서 트레일러 안쪽 깎기(연석)를 비용으로 넣을지. G5 전에는 넣지 않습니다.
9. 야드 안 AI의 움직임(△, 43-5 전에 잼).
10. 상황판에 drive_speed의 대기 이유를 보일지. UI 필요성부터 따집니다.
11. 보행자: GT가 없습니다(추출 안 함).
12. 다른 길이의 트레일러: 스택은 12.111 m 하나만 씁니다.

## 진행 기록

- **2026-12-04**: 사용자 결정("상황을 보고 예측해서 여유를 두고", 순서를 경로 → 점유 → 예측 → 속도·시점으로)을 받아 이 문서를 썼습니다. 계약 C9(`c9_version` 1)를 정했고, 옮기는 순서는 43-1(회전)부터 43-5(야드)입니다. 쓰면서 확인한 것:
  - 회전 후보의 최소 반경을 검사하지 않음(`junction_path.hpp:119`, `:705-710`).
  - 차로 그대로의 자기 차로 밖 양은 로그에만 쓰임(`junction_path.hpp:685`, `junction_turn.hpp:534`).
  - planner의 트럭 뒤끝은 15 m이고 회전은 12.59 m임.
  - ACC STOP 모드는 3 m 안에서 저속 스로틀을 주지 않음(`acc_leads.hpp:24-27`).
  - planner가 drive_speed에 내는 것은 StopPoint와 깜빡이 말고 `activate`(UInt32)도 있음. 속도 창구는 없음.
  - 좁은 회전 6개는 모두 AI가 없는 길이라 맞은편 교통 장면을 새로 만들어야 함.
  - 최소 반경 값이 문서·코드마다 다름("정하지 않은 것" 1).
- **2026-12-05, 43-1 끝(S50, 커밋 `2533408` 주행 스택, `4baf91b` 런처)**:
  - 새 헤더 `src/prediction/`:
    - `ego_sweep.hpp`(C9-1)
    - `predict.hpp`(C9-2, 기본 `velocity`, `line`은 장면의 교차로 곡선)
    - `st_plan.hpp`(C9-3)
    - `interaction.hpp`(C9-4)
    - 시험은 `test/prediction_test.cpp`(drive_logic_test에 들어감), `junction_turn_test.cpp`의 `TurnConflicts.*`입니다.
  - 고친 곳:
    - `junction_path`: 최소 반경, 서 있는 차와 대기선을 `Constraints`로 받음.
    - `junction_turn`: `turn_conflicts` 켬이면 정지선·빈 공간 규칙 대신 C9 판단. 차로 그대로 도는 경로도 점유를 봄.
    - drive_speed: 대기선을 정지선과 합침(planner의 정지 가상 선두를 다시 씀), 상한 `conflict`(`lane_end` 앞), 조금 나가기는 `CrawlSpeed`, 기록(`disengage_log`의 `turn_plan`·`phase`·`vehicle`·`waited_s`, 디버그 `prediction`, `turn_wait_m`).
    - 런처 시험 스위치 "회전할 때 다른 차를 보고 기다리기(시험)": 켰을 때만 저장.
    - 끄면 바뀌는 것이 없음(`TurnConflicts.OffChangesNothing`). colcon test 344개 실패 0·건너뜀 7.
  - 시험에서 보이는 동작(켬):
    - 3 m 차로 우회전에 맞은편 차: `wait at s 1153 for vehicle 4711 (…in 5.2-7.5 s…)` → `go (vehicle 4711 clear by …), waited 3.6 s`. 14 m 앞이면 서지 않고 늦춰 차를 먼저 보냄.
    - 멀리 선 차: 그냥 돎.
    - 공간 안에 선 차: `blocked by standing vehicle 4711 inside the space; no path around it`.
    - 조금 나가기 뒤 확인: `creeping to s … at 1.0 m/s` → `stayed standing 1.6 s after the creep: it yields, going`.
    - 세 번 끊기면 `(deadlock: 3 creeps broken off, waiting on)`.
  - C9와 다른 점(계약 첫 판의 실제 모양):
    - `wait_back_m`=2.
    - `plan_speed(w,p,in,Interaction&,set)`는 `interaction.hpp`에 있고 `st_plan.hpp`가 포함함.
    - 새 칸: `PredictContext`, `SpeedInputs`의 `what`·`right`·`stop_margin`·`must_stop`·`blocked_by`·`blocked_s`·`last`.
    - Blocked는 단계 1 말고도 서 있는 칸(주차, 또는 2 s 넘게 섬, 아직 지나지 않음)에서 나옴.
    - 닿지 않는 행위자와 자기 진입 가지의 교차로 곡선은 뺌.
    - 예측 끝까지 겹치는 칸은 끝이 열린 칸(t_out=∞)으로 둠.
    - Slow에 "지금 속도 유지" 후보와 `slow_keep_s`=0.5(Slow↔Go 흔들림 막기)를 둠.
    - 공간 앞에서 설 수 있는 트럭(2.5 m/s² 기준)은 상대 칸이 끝나기 전에 공간에 드는 Slow를 고르지 않고 Wait를 고름. 이것이 없어서 시뮬레이터 첫 실행에서 충돌이 났음.
    - hitch를 모르고 트레일러가 있으면 점유 시작을 고정(구간 30 m 앞).
    - 교착은 Wait에서만 셈.
    - `must_stop`은 150 m 안의 양보 아닌 모든 정지.
  - 하지 않은 것:
    - 조금 나가기의 신호 조건(상대 흐름이 빨강·미상이 아닐 것): 신호 상태는 있으나 연결 안 함.
    - 장면 공간에 옆 차로 넣기: 자료는 있으나 연결 안 함.
    - E4 의도와 E7은 43-2.
    - planner `speed_cap`은 43-2.
    - 공간 안에서는 상대 칸이 남아 있어도 계속 감(예측이 틀린 경우의 규칙, 그대로 둠).
    - 장면 차로의 진행 방향은 장면 자료에서 얻을 수 없음.
  - 시뮬레이터에서 찾은 것:
    - 시뮬레이터 ACC가 가상 정지 선두에 늦게 섬(필요 감속 1.41 m/s²에 실제 −0.3~−0.8 m/s², 브레이크 0.07–0.19).
    - 그래서 대기점이 "설 수 있는 곳"으로 밀리고, 공간 가장자리에 0.9 m/s로 닿아 계속 갔음(충돌 없음, 가장 가까운 AI 9.84 m).
    - 시뮬레이터 장면과 전후 숫자는 S51이 냄.
  - 게임에서 볼 것(△): 위 "43-1 회전"의 목록에 더해, 게임 ACC가 회전 대기선에 제때 서는지, 5.3 m에서의 추종 오차, 게임 안 계산 시간과 루프 주기, 실제 장면 선 종류(lane, centre, junction curve).
- **2026-12-05, 43-1s 끝(S51, 커밋 `e04a119` 시뮬레이터)**: 결과는 **켜면 아직 나쁩니다**. "볼 것(후)" 가운데 통과는 "남의 공간 이탈이 계획 + 0.4 m 안" 하나뿐입니다.
  - 시뮬레이터에 더한 것:
    - `--inject`(정한 때에 차를 놓음, 놓은 차만 `no_vehicles` 길을 씀)와 `--turn-conflicts`.
    - 회전마다 계획·실제 이탈, `ego_waits`, 대기 시간, `ai_for_ego`, 교착, 예측 비용.
    - C9 시험 셋, `python/turn_scenes.py`(전후 한 명령).
    - 이탈 측정이 갈라진 곡선에서 다른 갈래를 잡던 것도 고침(1.0 m를 5.4 m로 잼).
    - 끄면 전 빌드와 바이트 단위로 같습니다.
  - 장면:
    - 좁은 회전 6개에 맞은편 30 km/h 차를 넣음(48실행).
    - 연구 사례(몽펠리에 02R·01L, 하노버 10R, 30실행).
    - 3 m 차로 149개는 C1에서 모두 `no_vehicles`라 게임에 맞은편 AI가 없습니다(얻을 수 없음, 놓은 차로만 시험).
  - 전(끔) → 후(켬), 같은 provider `f5cd50b` 사본, 한 개씩 동시에 실행, 배율 중앙값 약 9배:

    | | 좁은 회전 48 | 연구 30 | 같은 계획 114 |
    |---|---|---|---|
    | 충돌 | 21 → 19 | 6 → 3 | 0 → 0 |
    | 끝까지 서 있음(120 s) | 0 → 12 | 0 → 5 | 0 → 17 |
    | 교착이 있었던 실행 | 0 → 12 | 0 → 0 | 0 → 17 |
    | 반경 6 m 아래 추종 오차 0.4 m 넘음 | 16 → 7 | 12 → 10 | 3 → 2 |
    | 이탈 중 AI 상자가 여유 안 | 27 → 17 | 12 → 3 | 0 → 1 |
    | 회전 중 AI 감속 2 m/s² 넘음 | 57 → 66 | 11 → 4 | 64 → 61 |
    | 회전 대기(서 있음으로 끝나지 않은 것, 중앙값/최대) | 3.8/7.6 s | 8.6/11.1 s | 6.6/36.2 s |
    | 예측 계산 p99(중앙값/최대) | 2.4/3.4 ms | 2.1/2.4 ms | 2.5/10.3 ms |

  - 주행 스택 쪽 원인(S51이 찾음, 이 세션이 코드 위치 확인):
    1. **충돌.** 대부분 트럭에게 양보해 선 AI를 받음.
       - Wait·Blocked여도 트럭이 대기선을 지나면 대기 위치가 `s_now + v²/(2·2.5)`로 트럭을 따라 밀림(`st_plan.hpp:346`).
       - 공간 가장자리에 닿으면 "inside the space: going on"(`:355`)이고, 그 뒤로는 Blocked도 보지 않음(`:343`).
       - 시뮬레이터 ACC는 2 m/s 아래에서 공회전 밀림(0.69 m/s²) 때문에 실제로 0.2–0.7 m/s²만 줄임.
    2. **교착.** 트럭 18–26 m 뒤에 같은 쪽을 보고 선 차(줄 선 차, 빨간불, 트럭 때문에 선 차)에도 서 있음에서 출발하는 가설이 붙음(`predict.hpp:192` 부근 `launch`). 기다리는 차가 바뀔 때마다 조금 나가기 횟수가 처음부터 다시 셈(`interaction.hpp:119`). 그래서 좁은 회전과 연구 장면에서 조금 나가기가 한 번도 없었음.
    3. **t34n0 서 있음.** 트럭에게 양보하는 AI가 트럭이 쓸 공간 안에 서 있어 Blocked가 나고, 둘이 서로 기다림. Blocked에는 조금 나가기가 없음.
    4. 하노버 10R 시드 2: 앞 교차로에서 차가 끊이지 않아 120 s 기다림.
  - 모자란 연결(S51): `Frame`에 `inside` 칸이 없음, 예측 비용은 결정 중인 구간 기록에만 있음, 계획 이탈은 C9를 켤 때만 계산됨, 예측기 선택이 노드 매개변수로 없음.
  - 시뮬레이터 쪽 남은 것: 같은 계획에서 직진에 가까운 교차로 5곳의 이탈이 계획 0.0, 실제 0.9–1.7 m(측정 문제인지 모름).
  - 게임에서 볼 것(△): 이 교차로들에서 게임 AI가 트럭이 쓸 자리 안에 서는지, 게임 ACC도 2 m/s 아래에서 늦게 서는지, 게임 AI가 트럭 상자가 갑자기 나타날 때 세게 서는지(시뮬레이터 AI는 최대 9 m/s²).
  - 다음: 위 1–3을 고치는 43-1b(L3)를 띄움. 기본값 `turn_conflicts` 꺼짐은 그대로입니다. 본 수집(688실행)은 43-1b 뒤로 미룸.
- **2026-12-05, 43-2p 끝(S53, provider `12bd984`, 설치함)**:
  - follow 모드 scene의 `junction` 선에 `prefab`(소문자 16진 uid, C3 event·C1 `item`과 같은 형식)과 `curve`(내비 곡선 번호, C1 `j:<uid>:<curve>`·C3 `others[].curve`와 같은 번호)를 붙였습니다. `intent` 예측이 AI를 그 곡선에 대응시킬 수 있습니다.
  - 주행 스택은 아직 이 칸을 읽지 않습니다(43-2에서 연결).
  - E4 곡선 번호가 서술자 번호와 같다는 것은 `junction_intent.hpp`의 12-02 탐침을 따른 것이고, 다시 확인하지 않았습니다.
  - S49b가 본 origin 회전 계획의 720 m `lane_end`는 provider가 지도를 맞게 읽은 결과입니다. 그 띠는 dead end와 invisible wall로 양쪽이 막힌 숨은 고속도로 위에서 출발합니다. 시뮬레이터에서 origin 띠를 다시 자르거나(출발점을 prefab `4ba12bfc0170000` 뒤로), 지금 SD 지도로 다시 계획해야 합니다(L4, 연결 안 됨).
- **2026-12-05, 43-1b 끝(S52, 커밋 `4c13b31`, 설치함, `c9_version` 2)**: 켜면 세 계획 모두 충돌 0입니다.
  - 고친 것(S51의 원인별):
    - 대기 중에는 대기 위치가 앞으로 나가지 않음.
    - Wait·Blocked 선 6 m 안, 3 m/s 아래에서는 `CrawlSpeed`로 감. 시뮬레이터에서 2 m/s 아래 약한 브레이크가 공회전 밀림 0.69 m/s²에 상쇄됐기 때문.
    - 칸의 여유가 10 s 안이면 대기 위치까지 `sqrt(2² + 2·1.5·d)`로 다가감. 그래서 늦게 정한 대기도 지킴.
    - Blocked는 서 있는 차의 상자(+0.3 m)가 트럭에 닿는 곳에서만.
    - 공간 안이라도 1 m/s 넘게 움직여 경로에 닿거나 경로 위에 서는 차 앞에서는 섬. 3 m까지 미끄러져 들어간 트럭도 섬.
    - 다른 정지 차 10 m 뒤에 줄 선 차에는 출발 가설을 붙이지 않음.
    - 1 m/s² 넘게 감속하는 차에는 그 자리에 서는 가설을 더함.
    - 트럭 몸체에 뒤에서 60° 안으로 먼저 닿는 경로(뒤따르는 차)는 칸을 만들지 않음.
    - 조금 나가기는 회전마다 셈. 기다리는 차만 남으면 공간 가장자리에서 조금 나감.
    - `Frame.inside`, 모든 구간의 예측 비용, 노드 매개변수 `turn_predictor`(`velocity` 기본, `line`).
  - 새 설정값: `approach_floor_mps`=2, `approach_decel_mps2`=1.5, `approach_window_s`=10, `hold_in_m`=3, `contact_margin_m`=.3, `follower_heading_deg`=60, `inside_moving_mps`=1, `inside_braking_mps2`=1, `blocked_still_mps`=.3, `creep_room_m`=.8, `braking_mps2`=1, `held_gap_m`=10, `crawl_m`=6, `crawl_mps`=3.
  - 시뮬레이터(provider `f5cd50b`, 끔 / S51 켬 / S52 켬):

    | | 좁은 회전 48 | 연구 30 | 같은 계획 114 |
    |---|---|---|---|
    | 충돌 | 21 / 19 / **0** | 6 / 3 / **0** | 0 / 0 / 0 |
    | 끝까지 서 있음 | 0 / 12 / 12 | 0 / 5 / **0** | 0 / 17 / **0** (시간 끝 1) |
    | 교착(횟수) | 0 / 71 / 24 | 0 / 0 / 0 | 0 / 123 / **0** |
    | 이탈 중 AI 상자가 여유 안(실행) | 27 / 17 / **1** | | |
    | 최소 거리 중앙값 | 0.31 / 0.85 / **5.55 m** | | |
    | 회전 중 AI 감속 2 m/s² 넘음 | 57 / 66 / 61 | 11 / 4 / **2** | 64 / 61 / 71 |
    | 회전 대기(중앙값/최대) | 0.0/1.2 / 0.2/121.8 / 24.1/125.9 s | 0.0/3.7 / 0.0/6.0 / 3.4/7.0 s | 0.0/34.3 / 1.2/216.1 / 1.1/57.0 s |
    | 예측 계산 p99 중앙값 | – / 2.4 / 1.9 ms | | |

  - 끄면 192실행 모두 S51 끔과 바이트 단위로 같음(실행 시간에 따라 바뀌는 칸 셋 빼고).
  - 남은 것:
    - 좁은 회전의 서 있음 12건은 모두 놓은 차와 서로 섬. 시뮬레이터 AI가 트럭 때문에 서는 'ego' 정지에 풀리는 조건이 없고(양보는 25 s 뒤 감), 그 차가 트럭이 쓸 자리 안(자기 prefab 입구)에 섬. 이 가운데 6건은 끄면 충돌 없이 지나갔음 → 시뮬레이터 꾸러미 S54.
    - 회전 중 AI 감속이 조금 늘었음. 트럭이 기다리는 동안 뒤·옆 차가 트럭 상자 앞에서 감속하기 때문.
    - sd-dijon-t36n2 시간 끝: 다른 교차로 곡선의 차가 3–5 s 간격으로 계속 오고 모두 `heading` 가설이라 101.9 s 기다림. 필요 이상의 대기일 가능성이 큼 → S54(시뮬레이터 쪽)와 S55(`line` 예측) 확인.
    - 직진에 가까운 교차로 5곳의 계획 대비 이탈(S51과 같음) → S54.
    - "돌아갈 다른 경로"(Blocked에서 다시 경로 만들기)는 연결 안 됨.
  - 게임에서 볼 것(△): 대기선까지 마지막 6 m를 3 m/s 아래로 가서 제자리에 서는지(게임 브레이크와 공회전), 접근 속도 상한 때문에 회전이 얼마나 느려지는지, 감속–정지 가설이 쓰는 AI 가속도가 게임 GT에서도 깨끗한지, `turn_predictor=line`.
- **2026-12-05, 게임 AI 정적 분석(S56, `research/ai_reaction/`)**: 게임 1.62.3.3을 Ghidra 읽기 전용으로 읽고 기록 다섯 개를 쟀습니다. 위 "게임 AI가 트럭에게 하는 일" 표를 채웠습니다. 판단에 쓸 것:
  - 플레이어도 같은 교차 칸 규칙으로 판정되므로 우선일 때 AI가 양보합니다.
  - 제동하지 않고 움직이는 트럭은 AI에게 "곧 온다"이고, 5 m 넘게 떨어져 완전히 선 트럭은 "오지 않는다"입니다. 그래서 조금 나가기는 정말로 의사 표시가 되고, 멀리 서서 기다리면 AI가 갑니다.
  - 교차로 회전 전에 깜빡이를 켜야 게임이 트럭의 칸을 맞게 고릅니다(△).
  - E7은 "누가 누구를 기다리나"를 직접 알려 주므로 교착 판정의 근거가 됩니다("정하지 않은 것" 3 → L1로 가능).
  - 시뮬레이터 AI 규칙 제안(같은 등급 여유 2.0 s, 자차 도착 시각 게임 식, 5 m 밖 정지 자차 무시, 양보 이벤트, 뒤 정지 간격 2.0 m, 비키기 끄기 시험)은 S54와 S55에 전달했습니다.
- **2026-12-05, E6·E7 추출(S57, core 0.72.0, `ets2_msgs` 0.11.0, 설치함)**: `TrafficState`에 AI 깜빡이(`blinker_state`)와 교차 칸 항목(`slot_entry_*`: 누가 어느 칸에 다가오거나 안에 있는지, 누구를 기다리는지, 칸까지 거리, 도착·통과 시각, 우선 등급·값, 대기 시간)이 붙었습니다. 플레이어 항목은 행위자 종류 2입니다. 교착 판정("정하지 않은 것" 3)과 "그 차가 우리 칸을 기다린다"의 근거로 쓸 수 있지만 게임 값을 보기 전이라 계획에는 아직 연결하지 않았습니다. E6 자리는 S56(`veh+0x4C0` 50·51비트)과 S57(모델 객체 +0x1B8 bit 20/21)이 다르게 봤고, core는 S57 쪽을 씁니다. 어느 쪽이 실제 램프인지는 게임에서 확인합니다.
- **2026-12-05, 43-2 교차로 진입(S55, 커밋 `c2c08a0`, 기본 꺼짐 `junction_c9`)**: planner 양보가 C9 칸 위에서 늦추기, 접근 상한, 방어, 조금 나가기, 교착 기록을 합니다. 끄면 규칙만과 바이트까지 같습니다. 시뮬레이터 26실행의 기록과 단위 시험 768조합 × 12틱으로 확인했습니다. 새 토픽 `/ets2/planning/speed_cap`(`std_msgs/Float64`)은 켰을 때만 매 틱 나가고, drive_speed는 0.5 s 안의 값만 상한 `planner`로 씁니다. drive_speed의 `turn_predictor`는 `intent`도 받습니다(E4 앞길 곡선 → line → velocity).
  - **설정값(코드의 `YieldSettings`)**
    - 실제 뒤끝: 트레일러 있음 12.589 m, 없음 2.0 m. 200 ms 안에 트레일러가 보이면 있음으로 봅니다.
    - 늦추기: 감속 0.5·1.0 m/s², 목표 속도는 지금의 75·50·25 %(최소 1 m/s). 늦춘 뒤 가려면 칸마다 0.5 s 여유가 있어야 합니다.
    - 접근 상한: 대기선에서 2 m/s, 앞으로 1.5 m/s²로 올라갑니다. 1 s 앞을 보고, 창은 10 s입니다.
    - 방어: 상대가 서려면 2.5 m/s²보다 크게 감속해야 하면 양보합니다.
    - 조금 나가기의 시작 조건: 대기선에서 4 s 섰고, 상대가 2 s 섰고, 상대가 구역 15 m 안에 있고, 그 앞 10 m에 선 차가 없을 때입니다.
    - 조금 나가기의 동작: 최대 3 m, 첫 구역 0.5 m 앞까지, 1 m/s로 나갑니다. 끝에서 1.5 s 확인하고, 3번 끊기면 교착입니다. 둘 다 6 s 서 있어도 교착으로 기록합니다.
  - **위 계획과 다른 점**
    1. 늦추기는 우선권으로 양보하는 상대에게만 씁니다. 먼저 온 차처럼 같은 우선권 상대에게는 쓰지 않습니다. 근거는 게임 `0x12BE100`입니다: AI는 −1 m/s²보다 약하게 감속하는 트럭을 가속 중으로 봅니다.
    2. 규칙만으로도 설 수 있는 자리에서는, 남의 칸이 끝난 뒤에야 대기선에 닿는 늦추기만 합니다. 설 수 있는 지점을 지났으면 규칙대로 기다립니다. 그래서 대기선 근처에서 기다림과 늦추기가 번갈아 나오지 않습니다.
    3. 조건을 지킨 늦추기는 다음 틱에 양보 중인 것으로 봅니다. 그 늦추기가 더는 안 되면 출발이 아니라 기다림입니다.
    4. 늦춘 뒤에는 clearing 0.5 s를 따로 기다리지 않습니다. 칸마다 0.5 s 여유가 있으면 바로 갑니다.
    5. 진입은 경로 쓸기가 없어서 `prediction` 기록의 칸이 회전과 다릅니다(`cells`, `change`, `approach`, `front_m`, `slack_s`, `yields`).
    6. `junction_c9_predictor=intent`는 planner 양보에서 지금의 출구 의도 판정을 켭니다. E4 곡선으로 갈래를 줄이는 것은 drive_speed 회전 쪽(`turn_predictor=intent`)입니다.
    7. 교착은 기록만 하고 계속 기다립니다. 게임처럼 시간이 지났다고 밀고 들어가지 않습니다.
  - **재생(녹화 20261201-210613, 열린 고리)**
    - 양보 시간(끔 → C9)은 w2 28.1 → 24.5 s, w1 12.1 → 11.0 s, w2b 13.1 → 12.9 s입니다.
    - 규칙과 다른 틱은 모두 늦추기였습니다(36, 10, 2).
    - 재생으로 늦추기 전환 결함 셋을 찾아 고쳤고, 각각 시험을 붙였습니다.
  - **시뮬레이터 넷째 주행 시드 12–24(기본 밀도와 밀도 20)**
    - 도착은 끔·켬 모두 13/13이고, 충돌과 교착은 0입니다.
    - 양보 결정 시간은 기본 밀도 29.6 → 27.6 s, 밀도 20 78.2 → 66.6 s로 줄었습니다.
    - 조금 나가기, 방어, 교착은 나오지 않았습니다.
  - **S51 같은 계획 114실행**
    - 끝 상태는 같고, 더 나빠진 실행은 0, 충돌 0입니다.
    - 양보 결정 합은 158.4 → 135.4 s로 줄었습니다.
    - **지켜볼 점:** 회전 최소 거리 중앙값이 11.18 → 7.37 m로 줄었습니다. 실행별로 보면 도착 시각이 어긋난 탓입니다. 예를 들어 t35n0은 트럭이 5 s 늦게 와서 43-1 규칙이 "too close to stop"으로 지나갔습니다(12.56 → 2.09 m). 해가 없다고 증명된 것은 아닙니다.
  - **디종 t36n2:** `turn_predictor=line`과 `intent`는 지나가지 않는 차의 칸을 없앱니다. 122.6 s 대기가 0 s가 되고, l1 실행은 67.0 → 19.7 s입니다. 게임에서 확인한 뒤 회전 예측기의 기본값을 line으로 바꿀지 정합니다(△).
  - **E4 곡선 번호:** 덤프 prefab 부분 102개 중 99개가 일치했고, 실패는 0입니다. E4 곡선 번호 = 서술자 순번 = scene `curve`입니다.
  - **연결 안 함**
    - E7(누가 누구를 기다리나)은 core 0.72.0이 내지만 L3는 읽지 않습니다.
    - 접근선이 없는 흐름의 velocity 대체는 없습니다. 넷째 주행에서는 흐름 94개 모두 접근선이 있었습니다.
    - AI가 다른 경로를 고르는 경우는 다루지 않습니다.
  - **시뮬레이터 패치:** `--junction-c9`, `--turn-predictor`, planner 상한, 조금 나가기, 측정 칸이 S55의 `Temp/s55/sim-c9-clean.patch`에 있었습니다. S54의 시뮬레이터 위에 손으로 합쳤습니다(커밋 `3c7667c`, 2026-12-05). S54가 이미 넣은 `--turn-predictor velocity|line`에 `intent`를 더했고, L3에 `junction_turn::Inputs::predictor`가 있으므로 `requires` 우회 함수는 뺐습니다. 연구 사례 30개를 `--junction-c9 --turn-predictor intent`로 돌려 충돌 0, 교차로 판단 틱과 접근 상한 틱이 쌓이는 것을 확인했습니다. 전체 세트는 `Temp/s54/merge`에서 돌고 있습니다.
- **2026-12-05, 게임식 AI 시뮬레이터에서 C9 켠 세트(`turn_conflicts`, 플래너는 규칙만; `Temp/s54/merge/after`, 15:02–15:53)**: S54의 끈 세트와 비교했습니다.
  - 좁은 회전 48: 충돌 11(끔) → 0, 대신 교착 19회가 17실행에서 생김. 13회는 AI가 강제로 풀었고, 6실행은 끝까지 풀리지 않음(`standing`으로 끝남 6). 회전마다 C9 대기 중앙값 12.3 s, 최대 131 s. 최소 거리 중앙값 1.0 → 6.6 m.
  - 연구 30: 충돌 0 → 0, 대기 중앙값 0.5 s, 최대 6 s. 교착 없음.
  - 같은 계획 114(끈 세트는 디스크가 차서 65만 돎): 충돌 0, 계획보다 0.4 m 넘게 나간 실행 5, C9 대기 최대 37 s.
  - 해석: S52 때(옛 AI) 켜면 교착 없이 충돌 0이었습니다. 게임처럼 트럭 앞에 서는 AI에서는 서로 기다리는 경우가 생깁니다. "교착을 알아챘을 때 할 일"(L3로 넘길 것 3)이 실제로 필요합니다. S55의 `junction_c9` 교착 규칙이 이를 푸는지는 다음 세트에서 봅니다.
- **2026-12-05, 같은 시뮬레이터에서 `--junction-c9 --turn-predictor intent`와 `line`(`Temp/s54/merge/c9-intent`, `line`; 10개 병렬로 16:35–16:46)**
  - 좁은 회전 48: 충돌 0, 교착 21회/19실행(끝까지 안 풀림 8). C9만 켠 세트(19회/17실행, 안 풀림 6)보다 줄지 않았습니다. `line` 예측도 24회/18실행(안 풀림 6).
  - 플래너의 교착 규칙은 한 번도 걸리지 않았습니다(`junction_c9.deadlock_ticks` 0, 늦추기 316틱, 방어 36틱, 접근 상한 1,185틱). 교착은 `drive_speed`의 회전 충돌(`junction_turn`, 대기선에서 기다림)에서 생기고, 플래너의 `junction_yield`는 그것을 보지 못합니다. 따라서 "교착을 알아챘을 때 할 일"은 `junction_turn` 쪽에 넣어야 합니다.
  - 연구 30과 같은 계획 114: 충돌 0, 교착 0. 같은 계획의 대기 최대 57 → 70 s.
  - 모으기 시험 10개(`smoke`, 600 s씩): 끝 arrived 2, left_strip 6, lane_end 1, standing 1, 표본 3,366개, 실시간 5.8배.
  - `--junction-c9`만(`Temp/s54/merge/c9`): 좁은 회전 충돌 0, 교착 20회(안 풀림 8실행). 연구·같은 계획은 교착 0.
- **2026-12-05, 좁은 회전 교착 19회의 원인(C9 켠 세트, 교착 직전 마지막 판단으로 나눔)**
  - 17회는 `Blocked`: 트럭이 돌 때 필요한 맞은편 공간 안에 AI가 트럭을 기다리며 서 있고 비켜 갈 길이 없음. 11회는 트럭이 이미 공간 안("inside the space: stopping before standing vehicle"), 6회는 공간 앞.
  - 1회는 다른 곡선의 차를 기다림, 1회는 조금 나가기를 3번 끊긴 뒤의 교착.
  - 시뮬레이터에서 풀린 13회는 모두 시뮬레이터 AI의 "오래 기다리면 감"으로 풀렸습니다. S56에 따르면 게임 AI에는 이 규칙이 없고 막히면 경적만 울립니다. **게임에서는 19회 모두 풀리지 않을 수 있습니다.**
  - 갈림길이 되는 사실이 하나 남았습니다: 게임 AI가 트럭이 크게 돌 때 쓰는 맞은편 공간의 **바깥**에 서는지, **안**에 서는지(시뮬레이터 AI는 S54의 자차 경로 예측 앞에 서는데, 그 경로가 트럭 몸이 차로 밖으로 나가는 1.9–2.4 m를 다 담지 않는 것으로 보임 △). 바깥이면 시뮬레이터 AI를 고치면 되고, 안이면 L3가 트럭 쪽에서 풀어야 합니다(더 좁은 경로로 지나가기, 조금 물러나기, 처음부터 공간에 들어가지 않기). 그래서 L3 수정은 게임 확인 뒤로 미룹니다.
  - 게임에서 볼 것: `turn_conflicts`를 켜고 맞은편 차가 오는 좁은 회전(3 m 길)에서, 맞은편 AI가 선 자리와 트럭 몸의 거리, AI가 다시 움직이는지(경적만 울리는지). 녹화(`/ets2/traffic`, 트럭 자세)로 남깁니다.
- **2026-12-05, 결정 바꿈(사용자): 게임 확인을 기다리지 않고 트럭 쪽에서 교착을 풉니다.** 사용자의 말: "그때 안되면 뭐 후진을 하든 양보를 하든 하면 되는거 아닌가". 게임 AI는 막히면 먼저 풀지 않으므로(S56) 게임 AI가 어디에 서든 트럭 쪽 해결이 있어야 합니다. 게임 확인은 얼마나 자주 생기는지만 바꿉니다.
  - **게임과 같은 조건의 기준선:** 시뮬레이터 AI의 "트럭을 25 s 기다리면 감"을 끄는 `--ai-ego-force 0`(커밋 `1dff92f`)으로 C9 켠 좁은 회전 48: 끝까지 서 있음 16실행(강제 출발이 있을 때 6). 교차로 셋(drive4-rb t8n0, drive4-road2 t1n0, drive4-road3 t34n0).
  - **실험: 막혔을 때 더 멀리 서기**(`blocked_back_m` 2 → 7 m, 게임 AI가 "5 m 밖에 선 트럭은 오지 않음"으로 보는 규칙 ✔ S56): 16 → 14. 트럭이 이미 공간 안에 있거나 바로 앞에 서 있어서 대부분 풀리지 않습니다. 되돌렸습니다.
  - **할 일: 막힘 풀기(후진 양보).** 트럭이 막혀 서 있고(`Blocked`, 공간 안에서 섬 포함) 상대가 서서 트럭을 기다리면(둘 다 몇 초 이상 섬, 상대 앞에 막는 것 없음), 뒤가 비어 있을 때 방금 지나온 길을 따라 1 m/s 이하로 물러납니다. 트럭 몸이 상대와 처음 닿는 자리에서 7 m 이상 떨어질 때까지, 최대 12 m입니다. 그다음 서서 상대가 지나가기를 기다리고, 상대가 떠나면 다시 판단합니다. 뒤가 막혀 물러날 수 없으면 서서 HUD에 운전자 개입을 띄우고 기록합니다.
    - L3: 판단(`st_plan`/`junction_turn`의 새 계획), 지나온 길 기록, 실행(`drive_speed`가 야드의 `Maneuver`·`yard_follow`로 기어 R, 후진 추종, 기어 D).
    - L4: 시뮬레이터 트럭 모델에 후진(측정한 운동학은 후진 포함, docs/29)과 기어 누름 흉내.
    - 확인: `--ai-ego-force 0` 좁은 회전 세트에서 끝까지 서 있음 16 → 0, 충돌 0. 연구·같은 계획은 그대로.
  - **1단계 끝남: `Maneuver.end_gear`**(커밋 `81b24f3`): 끝난 뒤 서서 원하는 기어로 바꿈(차로 주행으로 돌아갈 때 D). yard 시험: 6 m 후진 뒤 gearreverse 1번, gearup 2번(R → N → D), 주차 브레이크 없음.
  - **공간 안에서 서는 규칙 좁히기**(커밋 `146ba9e`, 기본 꺼짐; 시뮬레이터 `--inside-yield-decel`): 공간 안의 트럭은 3 m/s² 이하로 설 수 있는 차 때문에는 서지 않습니다(게임 AI는 길 안의 트럭 앞에서 섬, S56 측정 −4.2~−4.8 m/s²). 게임식 AI 좁은 회전 48: 끝까지 서 있음 16 → 13, 회전마다 대기 중앙값 14.3 → 5.7 s, 충돌 0. 남은 13은 AI가 이미 트럭이 쓸 공간에 서 있는 경우라 후진이 필요합니다.
  - **후진에 걸리는 것:** 차로 진행 거리(`LanePath::progress`)가 줄지 않게 되어 있어, 후진 뒤 차로 추종과 회전 판단이 위치를 다시 잡아야 합니다. provider의 따라가기가 뒤로 가는 트럭을 어떻게 다루는지도 봐야 합니다(L2).
  - **2단계 끝남: 자리 비키기 후진**(`control/make_room.hpp`, 시뮬레이터 `--make-room`, drive_speed `make_room` 파라미터 기본 켜짐, 자율주행 모드에서만).
    - 조건: 계획이 Blocked이거나 공간 안에서 Wait·Creep, 트럭과 상대 차가 둘 다 5 s 넘게 서 있음.
    - 동작: 지나온 길(0.5 m마다 기록한 base_link 자세와 히치각)을 거꾸로 따라 한 번에 8 m, 한 회전에서 모두 16 m까지 후진합니다. 무보슬립 운동학은 시간을 거꾸로 돌려도 성립하므로 트레일러가 지나온 자세 그대로가 따라갈 수 있는 궤적입니다. yard 추종기(`Maneuver`, R → 끝나면 D)가 실행합니다.
    - 뒤 확인: 후진 뒤 차체 끝(base_link 뒤 12.6 m)에서 4 m 안, 트럭 폭 절반 + 0.6 m 안에 차가 있으면 그만큼 줄이고, 2 m보다 짧으면 서서 "운전자 필요"를 기록합니다. 후진 중에는 2 m로 다시 보고 차가 들어오면 멈춥니다.
    - 차로 진행 거리: `LanePath::rewind`로 후진한 만큼 되돌립니다.
    - 시험: `make_room_test.cpp`(손으로 푼 값: 뒤차가 x 12에 있으면 7.0 m, x 20이면 멈춤, 16 m 한도, 후진 중 다가오는 차).
    - 결과(게임식 AI 좁은 회전 48, `--inside-yield-decel 3`): 끝까지 서 있음 13 → 4, 교착 끝 "풀림" 9, 충돌 0. 후진 12번(모두 7.8~8.1 m 또는 뒤차 때문에 짧게), 실패 0.
    - 연구 30·같은 계획 114: 후진을 켜도 표가 한 칸도 달라지지 않습니다(충돌 0, 교착 0, 끝 이유·대기 같음). 필요 없는 곳에서는 켜지지 않습니다.
    - **공간 안 예외 기본값 3으로**: 연구·같은 계획에서 3과 0을 비교해도 충돌·교착·끝 이유가 같고, 연구의 회전마다 대기 중앙값은 0.5 → 0.0 s입니다(트럭이 상대 여유 안을 지나는 실행 0 → 4, 충돌 0). 게임 AI가 회전하는 트럭 앞에서 4.2~4.8 m/s²로 서는 측정보다 낮은 값이라 기본으로 켭니다. 시뮬레이터는 `--inside-yield-decel`을 주지 않으면 L3 기본값을 씁니다.
    - 커밋: L3 `404ce9a`(ros2/install에 설치, planning·drive_logic(140)·messages·yard_session 시험 통과), 시뮬레이터 `bc3cdb9`.
    - 남은 4: 모두 트럭 바로 뒤에 AI가 붙어 있어 물러날 자리가 없는 경우입니다(drive4-rb t8n0 2, drive4-road3 t34n0 2). 게임에서도 뒤차는 물러나지 않으므로 이때는 "운전자 필요"로 서는 것이 맞고, 줄이려면 처음부터 들어가지 않는 쪽(예방)이 필요합니다.
    - 게임에서 볼 것: 차로 모드에서 R로 바꾸고 다시 D로 오는 키 입력, 후진 중 LCC·ACC 상태(조향 감시가 끼어드는지), provider 따라가기가 뒤로 간 트럭을 놓치지 않는지.
- **2026-12-05, 시뮬레이터 AI를 게임에 맞춤(S54, 커밋 `38ba9e7`)**: S56의 게임 규칙을 시뮬레이터 AI에 넣었습니다. 값과 출처(✔ 게임 / △ 시뮬레이터가 정함 / 📼 기록)는 [apps/sim README](../apps/sim/README.md) "AI 규칙" 9·10에 있습니다.
  - **끈 세트(C9 없음) 결과, 옛 → 새:** 좁은 회전 충돌 21 → 11, 연구 사례 6 → 0, 같은 계획(65/114까지) 0 → 0, 회전 중 AI가 2 m/s² 넘게 감속한 횟수 34 → 28. 켠 세트는 디스크가 차서 돌리지 못했습니다.
  - **계획보다 0.4 m 넘게 들어간 다섯 실행:** 넷은 재는 쪽 문제입니다. 추적 계획이 같은 prefab의 나란한 곡선을 썼습니다. 하나(de-city-2500 t0n2, 1.43 m)는 출발 직후 차선 변경 탓입니다. C9 휩쓸기에 차선 변경 옆 거리가 없습니다.
  - **디종 t36n2:** 기다린 27대 가운데 동쪽행 우회전 9대는 진짜 상대이고, 서쪽행 직진 10대는 실제로 만나지 않습니다(넓은 회전이 경로를 옮기면서 "다른 곡선"으로 본 것으로 보임 △). 8대는 띠 그래프에서 사라졌습니다. 띠가 반대 방향 차로를 뽑지 않아 상대 수가 게임과 다릅니다.
  - **L3로 넘길 것**
    1. 트럭 몸이 길을 막아 선 차에게는 출발 가설을 두지 않기.
    2. 좁은 길에서 "inside the space"로 막는 기준을 다시 보기. 3.7 m 떨어진 차에도 막혔습니다.
    3. 교착을 알아챘을 때 할 일 정하기.
    4. 넓은 회전으로 생긴 옆 차로 직진 차 기다림 줄이기.
    5. C9 휩쓸기에 차선 변경 옆 거리 넣기.

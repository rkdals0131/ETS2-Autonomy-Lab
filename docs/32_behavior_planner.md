# 32. 판단 계층(행동 트리 + 상태기계)

제어(ACC·LCC) 위에 올리는 판단 계층의 구조와 지금 상태입니다. 2026-10-22에 정한 계획의 2단계이고, 그날 만든 첫 뼈대를 설명합니다.

## 계층

```
Mission (전역 경로)        게임 GPS 경로(map_lane_provider --game-route) 또는 SD 지도 경로(--plan-route)
  ↓  <out>.route.json, walker의 route_turn / route_lane_mismatch event
Behavior: 행동 트리 (10 Hz) 무엇을 할지: 긴급, 대기, 운전자 의도, 경로 출구, 추월, 차로 유지
  ↓
Maneuver: 상태기계          어떻게 할지: 차선 변경 Idle → Signal → WaitGap → Execute → Done / Abort
  ↓
Control: drive_speed (50 Hz) ACC·LCC MPC
```

- **세계 모델(`planning/world.hpp`):** 트리와 상태기계가 보는 세계입니다.
  - 내용은 ego, 어시스트 상태, 운전자 깜빡이, 객체, 따라가는 차로와 옆 차로, 경로 event입니다.
  - 지금은 planner의 GT 어댑터가 채웁니다(`drive_speed`의 `AssistState`, `PowertrainState`, GT ego·교통, provider 차로 파일).
  - 인지로 바꿀 때도 이 구조체를 채우는 쪽만 바꾸면 됩니다. 트리와 상태기계는 어디서 온 값인지 모릅니다.
- **행동 트리:** BehaviorTree.CPP 4.10(robostack-jazzy `ros-jazzy-behaviortree-cpp`)을 씁니다.
  - 트리 모양은 `ros2/src/ets2_autonomy/config/behavior.xml`에 있고, 다시 빌드하지 않고 바꿀 수 있습니다(planner만 다시 시작).
  - node 구현은 `planning/behavior.hpp`에 있습니다.
- **상태기계(`planning/lane_change_fsm.hpp`):** tick마다 한 번, 트리가 이번 tick에 원한 쪽과 이유를 받아 한 걸음 갑니다.
  - 트리의 `ChangeLane` 행동은 이번 tick에 바꾸고 싶은 쪽과 이유만 남깁니다.
  - 상태기계가 진행 중이면 실행 중, 끝나면 성공, 중단되면 실패를 돌려줍니다.

## 트리 (`behavior.xml`)

`ReactiveFallback`이 tick마다 위에서부터 다시 봅니다. 처음 성립하는 가지가 이기고, 뒤에서 실행 중이던 가지는 멈춥니다. 가지는 `ReactiveSequence`라 조건을 매 tick 다시 봅니다. 그냥 `Sequence`는 실행 중인 자식부터 이어서 tick하기 때문에, 깜빡이를 꺼도 차선 변경이 계속되는 것을 단위 테스트에서 확인했습니다.

| 가지 | 조건 | 행동 |
|---|---|---|
| Emergency | 앞차 TTC < 2 s, 또는 GT로 설명되지 않는 라이다 장애물이 멈출 거리(1 s + 4 m/s² 제동 + 8 m) 안 | EmergencyBrake (지금은 표시만) |
| Assistance off | ACC·LCC 둘 다 꺼짐 | Standby |
| Driver intent | 운전자 깜빡이 | ChangeLane(그쪽, driver) |
| Route exit | 1.5 km 안의 `route_lane_mismatch`. 이벤트의 차로 번호는 그 prefab의 것이라, 트럭과 이벤트 사이에서 따르는 차로의 왼쪽부터 순위가 바뀌면 `route_side`는 0(기다림, S49 `route_lanes_hold`). 차로 수 변화는 보지 않음 | ChangeLane(출구로 가는 쪽, route). 출구가 max(150 m, 10 s×속도) 안이면 그쪽 차로가 생기기 전에 깜빡이를 켬(S49 이른 신호, `route_early_m`·`route_early_s`) |
| Overtake | 설정 속도보다 10 km/h 넘게 느린 앞차(100 m 안)가 8 s 이어짐, 왼쪽 차로 간격 비었음, 왼쪽 차로가 경로 출구를 지금 차로보다 먼저 놓치지 않음(S49 `RouteAllows`, 1.5 km 안) | 정책 `auto`: ChangeLane(왼쪽, overtake). `confirm`(기본): ProposeOvertake("signal left to confirm"), 운전자가 왼쪽 깜빡이를 켜면 Driver intent 가지가 받음 |
| Keep right (2026-11-30) | 아래 조건이 6 s(`keep_right_hold_s`) 이어짐 | 정책 `auto`: ChangeLane(오른쪽, keep right). `confirm`(기본): ProposeKeepRight("signal right to confirm"), 깜빡이는 내지 않음 |
| (나머지) | — | KeepLane |

**Keep right의 조건**(`keep_right_ready`, `planning/behavior.hpp`). 추월한 뒤 오른쪽 차로로 돌아오는 가지입니다. 시뮬레이터 기준선에서 추월 뒤 왼쪽 차로에 남는 것이 보여서 넣었습니다([35](35_remaining_work_plan.md#시뮬레이터-뼈대에서-나온-것-2026-11-30-p3-1)).

- ACC가 켜져 있고 오른쪽 차로가 있습니다.
- 차선 변경이 진행 중이 아닙니다.
- 오른쪽 차로의 간격 판정(`gap_problem`)이 비어 있습니다. 트레일러도 상자 하나로 셉니다.
- 오른쪽 차로의 앞 150 m(`keep_right_range_m`) 안에 설정 속도보다 10 km/h 넘게 느린 차가 없습니다.
- 경로가 왼쪽 차로를 요구하지 않습니다(`route_side` ≥ 0, 1.5 km 안).
- 오른쪽 차로가 경로 출구를 지금 차로보다 먼저 놓치지 않습니다(S49 `route_allows`). 경로 변경이 차로를 기다리는 동안에도 추월과 keep right는 나오지 않습니다.
- 정지가 걸린 신호가 가까우면 시작하지 않습니다(`StopNotNear`).
- 위 가지(Overtake 등)가 이겨서 이 노드가 0.5 s 넘게 평가되지 않으면 6 s를 처음부터 다시 셉니다. 한 번 옮긴 뒤에도 다시 셉니다. 3차로에서 맨 오른쪽까지는 두 번에 나눠 갑니다.

## 차선 변경 상태기계

| 상태 | 들어가는 조건 | 나가는 조건 |
|---|---|---|
| Idle | 시작, 또는 Done·Abort 뒤 이유가 사라짐 | 트리가 차선 변경을 원함 → Signal |
| Signal | 이유가 생김 | 깜빡이가 3 s 켜져 있었음 → WaitGap(운전자 깜빡이는 켠 시각부터 셈) |
| WaitGap | 깜빡이 시간이 참 | 실행기가 그쪽으로 옮기기 시작 → Execute |
| Execute | 실행기의 차선 변경 진행 중 | 합류가 끝남 → Done, LCC가 합류 전에 조향을 멈춤(`AssistState.lane_change_interrupted`, 또는 AssistState가 끊김) → Abort |
| Done / Abort | 끝남 / 이유가 사라졌거나, 그쪽 차로가 없거나, 다른 쪽을 원함, 또는 실행기의 차선 변경이 중단됨 | 이유가 사라질 때까지 유지 → Idle. 예외 둘은 아래 |

- Done과 Abort는 이유가 남아 있는 동안 유지합니다. 차선 변경 뒤 운전자 깜빡이가 켜진 채로 남아 있어도 같은 깜빡이로 두 번 바꾸지 않습니다.
- 예외(운전자 깜빡이가 아닌 이유만): Done에서 새 차로를 따라가고 레버가 꺼졌는데 같은 쪽을 계속 원하면 다시 Signal입니다(P1-1, `4abed52`). "그쪽 차로 없음"으로 Abort가 된 뒤 같은 쪽을 계속 원하면, 그쪽 차로가 1 s 동안 이어서 있고 레버가 꺼졌을 때 다시 Signal입니다(P2-5c와 같이, `restart_hold_s`). 재시작 대기는 S49부터 0.5 s입니다. 다른 Abort(이유 사라짐, 실행기 중단, 다른 쪽을 원함)는 그대로 유지합니다. Abort에서 다른 쪽으로 다시 시작하게 했더니 경로 대기와 추월이 매 tick 번갈아 바뀌어(S49 stuttgart, 결정 105번) 지웠습니다.
- S49: Done에서 운전자 깜빡이가 아닌 이유가 다른 쪽을 원하면(새 차로를 따라가고 진행 중인 변경이 없을 때) 그쪽으로 다시 Signal입니다. 자동 추월의 Done(왼쪽)에 머무는 동안 경로가 오른쪽을 원해 koln 출구를 놓치던 것을 고쳤습니다.
- S49: 이번 변경에서 한 번 본 목표 차로가 Signal·WaitGap에서 사라져도 2.5 s(`lane_gone_hold_s`) 안이면 상태를 유지합니다("no lane on that side for now"). 옆 차로 파일 하나를 잠깐 못 읽거나, provider가 잃은 옆 차로를 다시 찾는 동안(2 s마다, provider `f5cd50b`부터는 트럭이 10 m 갈 때마다도) 경로 변경이 중단되고 재시작에 4–9 s가 걸리던 것입니다. 변경을 시작할 때 이미 없는 차로는 곧바로 Abort이고, 이른 신호(`early`)일 때만 "no lane on that side yet: signalling"으로 기다립니다.
- S49b(`b306e11`): 운전자 깜빡이가 아닌 이유의 변경이 "그쪽 차로 없음"으로 Abort인 동안(`waits_for_lane()`), ChangeLane 노드는 FAILURE 대신 RUNNING을 돌려줍니다. 전에는 경로 가지가 실패해 아래쪽 Overtake가 원하는 쪽을 가져갔고, 그 뒤 차로가 생겨도 경로 변경이 다시 시작되지 않았습니다(origin t28n2: 62.4 s에 `lane change right (overtake)`). 트리의 조건이 Reactive라서, 경로 이벤트가 지나거나 LaneFree·KeepRightReady가 거짓이 되면 가지는 그대로 풀립니다. 운전자 깜빡이의 Abort는 전처럼 FAILURE입니다.
- S49: 경로 변경을 끝내 못 하고 출구를 지나면 결정 문구에 `keep lane; the route's lane change to the right not made (…)`처럼 이유가 남습니다.
- S49 틈 만들기(`control/lane_change_request.hpp`, drive_speed): 보조가 켠 깜빡이로 간격을 기다리는 차선 변경은, 목표 차로가 한 차로 옆으로 남는 거리(`lane_room`)를 지금 속도로 나눈 값이 20 s 미만이고 막는 차가 옆이나 앞에 있으면, 막는 차 속도 −4 m/s로 늦춥니다(순항 목표의 절반 아래로는 내리지 않음, 디버그 상한 `lane_change_gap`). 대기 문구에 `; slowing to go behind it`이 붙고, 틈이 오기 전에 차로가 끝나면 `; no gap came in time`이 붙습니다. 운전자가 켠 깜빡이에는 걸지 않습니다. 시뮬레이터 실행에서는 아직 발동한 적이 없습니다.
- 실행기(`drive_speed`)가 차선을 옮기기 시작하면, 계획이 무엇이었든 Execute로 따라갑니다.
- `drive_speed`의 차선 변경은 합류가 끝날 때 끝남(done), 그 전에 LCC가 조향을 멈추면(운전자 조향, 합류 경로에서 벗어남, LCC 꺼짐) 중단(interrupted)입니다(`control/lane_change_request.hpp`의 `finish`). 중단된 쪽은 `AssistState.lane_change_interrupted`에 다음 차선 변경이 시작될 때까지 남습니다. 게임에서는 아직 시험하지 않았습니다(2026-11-23).
- 간격 판정(`gap_problem`, `planning/world.hpp`)은 `drive_speed`가 쓰는 함수 `lane_gap`(`control/lane_gap.hpp`)을 그대로 부릅니다(앞: 앞범퍼에서 5 m + 0.5 s + 3 s 접근 속도, 뒤: 뒤끝에서 5 m + 3 s 접근 속도). 다른 층의 차(입체교차)는 뺍니다. planner 쪽 입력은 앞범퍼가 `AssistState.truck_front_m`(0이거나 0.5 s 안에 AssistState가 없으면 6 m), 뒤끝이 200 ms 안에 트레일러 자세(`/ets2/ground_truth/trailer/pose`)가 왔으면 15 m, 아니면 3 m이고, 거리는 `base_link`(구동축)에서 잽니다. `drive_speed`는 기구학 뒤 기준점(`kinematic_axles.hpp`의 rear point)에서 재므로, 뒤쪽 한계가 그 기준점의 오프셋(0–0.5 m)만큼 `drive_speed`에서 더 뒤에 있습니다.

## 섀도 모드(보여 주기만)

2026-10-23부터 런처는 planner를 명령 모드(`command:=true`)로 띄웁니다(아래 "깜빡이 출력과 명령 모드"). 이 절은 노드 기본값 `command:=false`일 때의 동작입니다. 그때 planner는 **보여 주기만** 합니다. 실제 차선 변경은 여전히 `drive_speed`의 깜빡이 차선 변경이 판단하고 실행합니다.
- 운전자 깜빡이 가지는 그 실행을 그대로 따라 보여 줍니다.
- 경로·추월 가지는 간격이 비면 `gap free, would start`로 멈춰 있습니다.
- 깜빡이 출력 채널(계획 3단계)이 생기면 planner가 깜빡이를 켜고 `drive_speed`에 차선 변경을 지시하는 쪽으로 넘어갑니다.
- 그다음 `drive_speed`의 깜빡이 판단은 지웁니다.

## 상황판

- 메시지는 `ets2_msgs/BehaviorStatus`이고 `/ets2/planning/behavior`로 10 Hz입니다.
  - 트리 node(이름, 종류, 부모)를 매번 통째로 보냅니다(지금 19개).
  - 이번 tick에 각 node가 돌려준 값, 상태기계 상태 목록, 활성 상태, 이유, 판단 문장, `shadow`가 들어 있습니다.
- control node는 끝난 자식을 tick이 끝나기 전에 idle로 되돌립니다. 그래서 planner는 상태 변화 콜백(`StatusChangeLogger`)으로 tick 중의 값을 잡습니다.
- Foxglove 패널은 [apps/foxglove/behavior-board](../apps/foxglove/behavior-board/README.md)입니다. 활성 경로를 녹색으로 그립니다.
- 런처가 주행 보조와 함께 planner를 띄웁니다(로그 `planner.log`, 판단이 바뀔 때마다 한 줄).
- `AssistEngaged`가 꺼진 이유는 `drive_speed`가 실행 로그 폴더의 `disengage.jsonl`에 직전 10초와 함께 남깁니다([apps/launcher/README.md](../apps/launcher/README.md) "실행 로그").

## 검증

- ✔ `planning_test` 5개(2026-10-22):
  - 상태기계: 운전자 깜빡이 → 실행 → 완료 → 유지 → Idle, 중단 세 경우, 실행기 따라가기
  - 간격, 입체교차, 경로 쪽, TTC 계산
  - 실제 `behavior.xml`을 손으로 만든 세계로 tick: 대기, 차로 유지, 운전자 차선 변경 전 과정, 긴급, 8 s 뒤 추월 제안
- ✔ planner를 실행하니 10 Hz로 발행했고(1.1 s에 12개), 어시스트가 꺼진 상태의 트리 값이 맞았습니다(Assistance off 가지 성공, Emergency 조건 실패, 뒤 가지 tick 안 됨).
- △ 게임 주행 중의 판단과 Foxglove 화면은 아직 보지 않았습니다.

## 라이다 점유와 GT 합치기 (5단계 시작, 2026-10-22)

`occupancy` 노드(`perception/occupancy.hpp`, 10 Hz)가 라이다 세 대의 전체 점군을 tf2로 world에 옮겨 GT 교통과 합칩니다. 변환은 GT ego, base_link→cabin(동적), cabin→라이다(정적)를 잇습니다.

- **지면:** 2 m 칸마다 가장 낮은 반사점을 잡고, 주변 ±1칸(±2 m)의 최솟값을 그 칸의 지면으로 씁니다. 평면을 가정하지 않으므로 경사·고갯마루도 지면입니다. 점에서 창 끝까지 최대 4 m라 10% 경사에서 0.4 m입니다.
- **점 분류:** 지면 위 0.5~4.2 m는 장애물 점입니다. 트럭 높이보다 위인 다리·표지판은 뺍니다. 0.3 m 안은 관측된 노면입니다. 내 트럭과 트레일러 위 점은 뺍니다.
- **GT와 합치기:** GT 차량 상자(+0.6 m) 안의 장애물 점은 그 차가 설명합니다. 설명되지 않는 점이 GT가 모르는 장애물입니다(사고, 랜덤 인카운터, 떨어진 물체).
- **출력:**
  - `/ets2/perception/occupancy`: OccupancyGrid. world 기준이고 트럭 방향으로 뒤 20 m·앞 100 m·좌우 20 m, 0.5 m 칸입니다. 값은 −1 모름, 0 관측된 노면, 60 설명된 장애물, 100 설명 안 된 장애물입니다.
  - `/ets2/perception/obstacles`: Foxglove 점과 막힌 곳 표시입니다.
  - `/ets2/perception/blocked_m`: 따라가는 차로 위 첫 막힌 곳까지 거리입니다. 경로 중심 ±1.6 m 안에 설명 안 된 점 3개가 2 m 안에 몰려야 막힌 것으로 칩니다. 막힌 곳이 없으면 inf, 라이다가 없으면 NaN입니다.
- **planner:** Emergency 가지의 `ObstacleAhead`가 이 거리를 멈출 거리와 비교합니다(지금은 표시만).
- 런처가 띄웁니다. 라이다 체크가 꺼져 있으면 점군이 렌더되지 않아 NaN만 냅니다.
- ✔ `occupancy_test` 4개(합성 반사점): 차로 위 블록 40 m에서 막힘, GT 차량이 설명, ±8%·10% 경사는 지면(10% 경사 위 블록은 찾음), 트레일러·가드레일·흩어진 점 몇 개는 막힘 아님. 노드는 라이다 없이 NaN을 10 Hz로 냈습니다.
- 시각 맞추기: 2026-10-22 실측(80 km/h 앞차 추종)에서 교통 GT 시각 − 점군 시각은 중앙값 133 ms·p95 517 ms였고, 앞차 뒷면 점이 GT 상자 뒤끝보다 2–3 m 뒤에 찍혀 설명 안 된 장애물이 되었습니다. planner는 섀도 모드에서 20초 넘게 "앞 24–33 m 장애물" 긴급을 냈습니다. 그래서 모두 점군 시각(세 라이다 시각의 평균)에 맞춥니다: GT 차량은 속도로 그 시각까지 되돌리고 라이다 시각 차이만큼 길게 잡으며(`perception::moved`), 트럭과 트레일러 상자는 2 s ego 자세 기록에서 그 시각으로 보간합니다.
  - ✔ 같은 주행을 기존·수정 노드가 동시에 받아 100 s 비교(33–41 km/h 앞차 추종): 기존은 막힘 5번(앞차 4 m 뒤 22–24 m, 55–58 m), 수정은 0번이고 앞차 주변 설명 안 된 점 0개. `occupancy_test` 5개(시각 차이 테스트 추가) 통과.
- △ 확인할 것: 게임 라이다의 지면 반사, 터널·다리 아래, 차로 밖 물체, 트레일러가 꺾일 때 자기 점 제외. 실제 막힌 차로(사고, 랜덤 인카운터)는 아직 보지 않았습니다.

## 깜빡이 출력과 명령 모드 (3단계, 2026-10-22)

- **깜빡이 출력:** core·loader 0.48.0의 레버 누르기 위에 `drive_speed`의 `control/turn_signal.hpp`를 얹었습니다([브리지 문서](../bridge/README.md#운전-명령-api)). planner가 원하는 상태를 `/ets2/planning/turn_signal`로 내면 `drive_speed`가 레버를 눌러 맞춥니다.
- **누가 켰는지:** `AssistState.turn_signal_by`(1 운전자, 2 어시스트)와 `turn_signal_cancelled`(운전자가 어시스트 깜빡이를 끔)로 구분합니다.
  - planner의 "운전자 의도" 가지는 어시스트가 켠 깜빡이에서는 성립하지 않습니다.
  - 운전자가 어시스트 깜빡이를 끄면 경로·추월 차선 변경은 중단합니다.
- **명령 모드(`command:=true`, 기본 꺼짐):** planner가 자기 차선 변경(경로·추월)의 깜빡이를 Signal부터 Execute까지 켜 두고, 그 밖에는 끄라고 냅니다. 운전자 깜빡이는 `drive_speed`가 건드리지 않으므로 끄라는 값을 늘 보내도 됩니다.
  - 어시스트 깜빡이는 운전자 깜빡이와 같은 `drive_speed`의 차선 변경을 시작하되, 3 s 켜 둔 뒤에야 옮깁니다.
  - 그래서 별도의 실행 경로 없이 planner가 차선 변경을 시작하게 합니다.
- ✔ 단위 테스트를 모두 통과했습니다.
  - `ot_drive_test`: 소유자·epoch, 100 ms 누르기와 간격, 대기열, 해제
  - 릴레이 `ros_endpoint_test`: 누적값이 한 번씩만 넘어감
  - `planning_test`: 누르기, 운전자 깜빡이 보호, 취소, 비상등, 명령 모드 깜빡이
- 2026-10-23부터 런처가 명령 모드로 띄우고, provider follow에 `--route follow-lane.route.json`(게임 GPS 경로)을 줍니다.
  - GPS 목적지가 있으면 walker가 교차로에서 경로 출구를 고릅니다.
  - 지금 차로에서 그 출구에 못 가면 `route_lane_mismatch`가 나고, Route exit 가지가 1.5 km 앞부터 그쪽 차선 변경을 시작합니다.
  - 추월은 `overtake_policy` 기본 `confirm`이라 제안만 합니다.
- `drive_speed`의 깜빡이 차선 변경은 스위치가 켜져 있는 동안 유지되는 요청입니다(2026-10-23부터). 미리 켜 둔 깜빡이, 보조를 켜기 전에 켠 깜빡이, 옆 차로가 아직 없을 때 켠 깜빡이도 조건이 맞으면 옮기고, 한 번 켤 때 한 번만 옮깁니다.
- △ 게임 시험 전입니다(경로 출구 차선 변경, 미리 켠 깜빡이).

## 신호·차단기·목적지 정지 (2026-11-30 시작, 기본값 꺼짐)

게임 메모리에서 읽은 신호등 상태([34](34_game_traffic_state.md))로 정지선에 서는 기능입니다. [35](35_remaining_work_plan.md)의 P2-1입니다. 게임에서는 아직 돌리지 않았습니다.

**켜는 법.** 런처의 **판단** 줄에 있는 "신호·차단기·목적지에서 정지"를 체크합니다(2026-12-01). planner 파라미터 `signals`, `barriers`, `destination_stop`(모두 기본 `false`)을 한꺼번에 켭니다. 꺼져 있으면 판단은 하고 상황판에 `[shown only]`로 보이지만 정지 지점을 내지 않고, 차선 변경도 막지 않습니다. 옆의 "추월·복귀 자동"은 `overtake_policy:=auto`입니다. 선택은 `bridge/config/launcher.local.json`에 기억하고, 주행 보조가 도는 중에 바꾸면 planner만 다시 시작합니다.

**입력.**

- 차로 파일 `events`의 `traffic_light`(정지선의 누적 거리 `s`, 키 `prefab`·`semaphore`). planner가 1초마다 읽습니다.
- `/ets2/ground_truth/semaphores`. 매 tick 키로 이어 `planning::World`의 `lights`에 상태·남은 시간·시간표를 채웁니다. 토픽의 나이는 `semaphores_age_s`입니다.

**판단**(`planning/signal_stop.hpp`, ROS 없음). 앞 250 m(`signal_range_m`) 안에서 가장 가까운 신호 하나를 봅니다. d는 앞범퍼에서 정지선까지 거리에서 `stop_margin_m`(2 m)을 뺀 값이고, 필요한 감속도는 v²/(2d)입니다.

| 신호 | 판단 |
|---|---|
| 적색, 적색 뒤 황색 | 정지. 다만 새로 내는 정지에 3.2 m/s²(`signal_red_decel_mps2`, ACC 긴급 문턱 `dreq_on`과 같음)보다 센 감속이 필요하면 "red, too close to stop"으로 통과하고 `planner.log`에 한 줄 남김(2026-12-01, P1-8). 이미 낸 정지는 유지 |
| 황색 | 필요한 감속도가 2.5 m/s²(`amber_decel_mps2`) 이하면 정지, 넘으면 통과 |
| 녹색 | 통과. 다만 도착할 때(d/v초 뒤)의 상태를 남은 시간과 시간표로 계산해, 적색이면 미리 정지하고 황색이면 황색 규칙을 지금의 속도·거리로 적용 |
| 휴면(밤의 황색 점멸), 꺼짐 | 정지하지 않음 |
| 상태를 모름(그 키의 항목이 없거나 토픽이 0.5초보다 오래됨) | 필요한 감속도가 1.0 m/s²(`unknown_wait_decel_mps2`) 아래면 아직 정하지 않음. 1.0–2.5 m/s²(`unknown_decel_mps2`)면 정지, 넘으면 통과. 2.5는 ACC가 긴급 모드로 들어가는 기준(`dreq_on` 3.2 m/s²)과 거리를 두려고 3.0에서 낮춘 값 |
| 게임에 없는 신호(토픽은 살아 있는데 정지선 250 m(`absent_near_m`, planner 사거리 전체) 안에서도 그 키가 없음) | 정지하지 않음. 그 신호로 잡고 있던 정지도 풉니다. 2026-12-01(P1-8)에 30 m에서 바꿈: 세 기록에서 게임은 달리는 중 새 신호를 트럭에서 402–1541 m일 때 목록에 올렸음. 목록이 64개로 꽉 차면 가장 먼 항목까지만 믿고(`semaphore_reach`), 쓸 수 없는 메시지로는 "없음"을 정하지 않으며, 이번 접근에서 한 번 목록에 있던 신호가 빠지면 "상태 모름"으로 봄 |

- 한 번 정한 정지는 그 신호가 녹색이 될 때까지 유지합니다. 녹색인 동안 정한 정지("도착하면 적색")는 다음 녹색에서 풉니다.
- 녹색에서 정한 통과도 그 녹색이 끝날 때까지 유지하고, 끝나면 황색 규칙이 정합니다.
- 속도가 1 m/s 아래면 녹색은 그대로 통과입니다. 서 있을 때 도착 시간을 계산하면 어떤 녹색보다 길어져 영영 출발하지 못하기 때문입니다.
- 정지를 유지하다가 신호가 휴면이나 꺼짐으로 바뀌면 풉니다.
- 정지선이 앞범퍼보다 2 m 넘게 뒤에 있으면 지나간 신호입니다.
- 지도에서 칸을 찾지 못한 신호(`semaphore_type`이 `UseProfile`인 event)는 읽지 않습니다. 게임이 그 번호로는 아무것도 만들지 않기 때문입니다([34](34_game_traffic_state.md#신호등차단기-지도와-메모리-잇기)).
- 먼 신호를 기다리는 규칙은 첫 주행에서 넣었습니다. 게임은 가까워져야 신호를 주변 목록에 올리므로, 멀리서는 "상태 모름"이 먼저 뜨고 몇 초 뒤 상태가 잡혔습니다. 그동안 미리 감속하지 않게 합니다.

**차단기**(`planning/barrier_stop.hpp`, 2026-12-01). 차로 파일의 `toll_gate` event(톨게이트, 건널목 등 차단기 전부)를 신호 토픽의 차단기 항목과 잇습니다.

- 잇는 법: 먼저 키(prefab, 번호). 없으면 prefab 없이 올라온 항목(uid 0) 가운데 차단기 위치(`s_locator`, 없으면 `s`)에서 6 m 안의 가장 가까운 것.
- 정지선은 차단기 1 m 앞입니다. `drive_speed`가 앞범퍼를 정지선 2 m 앞에 세우므로 범퍼는 차단기 3 m 앞에 섭니다.
- 앞 150 m 안의 가장 가까운 차단기가 열림(3)이 아니면 정지합니다. 닫힘, 닫히는 중, 열리는 중, 상태 모름이 모두 정지이고, 신호와 달리 "너무 가까워서 통과"는 없습니다.
- 열리면 바로 풉니다. 정지선 15 m 안에서 열림을 보고 정한 통과는 지나갈 때까지 유지합니다(트럭이 밑에 있을 때 닫히기 시작해도 서지 않음). 더 멀리서 본 열림은 매 tick 다시 봅니다(앞차 때문에 열렸다가 도착 전에 닫히는 경우).
- 수동 요금소(`BarrierManualTimed`)는 이유에 `(manual booth)`가 붙습니다. 결제 키는 아직 운전자가 누릅니다(P2-3b).
- **회사·차고 문**(2026-12-07, S58): 차로 event가 없는 GT 차단기(prefab uid 0)도 차로에 투영해 정지로 잡습니다(`world.hpp` `add_gate_barriers`). 차로 폭/2 + 1.5 m 안에 있고, 축이 차로와 π/4 안이어야 합니다. 문 하나가 양방향에 항목 하나로 올라오므로 방향은 가리지 않습니다. 이유에 `(gate)`가 붙습니다. 이런 문은 플레이어 트럭의 앞범퍼가 약 13.3–13.9 m 안에 들어와야 열리기 시작해 5 s에 다 열립니다(`research/drive_reference`). 정지선 자리(범퍼가 팔 3 m 앞)가 그 안이므로, 서서 기다리면 열립니다.
- **게임에 없는 차단기**(2026-12-07, S58): 아래가 모두 맞으면 신호등의 "not in the game"처럼 지나가고, 잡혀 있던 정지도 풉니다(이유 `barrier not in the game`).
  - 토픽이 신선하고, 이어진 항목이 없습니다.
  - 정지선이 150 m 안이고, 목록이 닿는 거리 안입니다(게임은 차단기를 약 390–418 m부터 올림).
  - 이번 접근에서 한 번도 목록에 오른 적이 없습니다.
  - 차단기 지점 30 m 안에 게임 차단기 항목이 없습니다.
  - 2026-12-07 03:35에 crossing profile 차단기(574dcc14aa1103b7:0) 앞에서 30 s 넘게 서 있었던 일이 계기입니다.

**목적지**(`planning/destination_stop.hpp`, 2026-12-01). 경로 파일(`<차로 파일>.route.json`)의 끝 점을 1초마다 읽습니다.

- 경로의 남은 길이가 2 km 아래일 때만 봅니다.
- 따라가는 차로에서 끝 점에 가장 가까운 곳이 150 m(`destination_near_m`) 안이고, 그곳이 차로 파일의 끝이 아니면(차로가 그 뒤로도 이어지면) 거기가 정지선입니다.
- 서면 상황판에 `arrived at the destination: take over`가 뜹니다. 정지는 유지합니다.
- 건물 진입과 주차는 하지 않습니다.

**하나로 합치기.** 켜진 종류 가운데 정지를 원하는 것 중 가장 가까운 정지선 하나를 냅니다(`Context::stop_in_force`). 메시지의 이유는 1 신호, 2 차단기, 3 목적지입니다. 정지 종류가 모두 꺼진 채 시작한 planner는 3초 동안 취소를 보냅니다(런처가 스위치를 끄고 planner를 다시 띄웠을 때 `drive_speed`에 남은 정지를 풀기 위해).

**트리.** 뿌리가 `ReactiveSequence`("Tick")로 바뀌었고, 앞의 자식들이 항상 성공하는 `SignalStop`("Traffic light"), `BarrierStop`, `DestinationStop`, 마지막이 예전의 `ReactiveFallback`입니다. 그래서 신호 판단은 횡방향 가지와 상관없이 매 tick 합니다. 경로 출구와 추월 가지에는 `StopNotNear`가 들어가, 정지가 걸린 신호가 80 m(`signal_no_change_m`) 안에 있으면 차선 변경을 시작하지 않습니다. 운전자 깜빡이의 차선 변경은 막지 않고, 이미 넘어가는 중인 차선 변경은 계속합니다.

**출력.** `ets2_msgs/StopPoint`를 `/ets2/planning/stop`으로 10 Hz로 냅니다(`signals`가 켜져 있을 때만). `path_id`, 정지선의 누적 거리 `s`(정지가 없으면 NaN), 이유, 신호의 키가 들어 있습니다. 옆 차로 파일에서 같은 정지선을 찾으면 `other_path_id`·`other_s`에 넣습니다(아래 "차선 변경 직후").

**`drive_speed`.**

- 정지 지점이 오면 ACC에 서 있는 가상 앞차를 넣어, 앞범퍼가 정지선 2 m(`stop_margin_m`) 앞에 서게 합니다. 차로 끝에서 서는 기존 방식과 같은 코드입니다(`control/stop_point.hpp`). 차로 끝의 동작은 그대로입니다.
- 따라가는 경로의 `path_id`가 메시지의 `path_id`나 `other_path_id` 중 하나와 같을 때 그 정지선을 씁니다.
- 정지 지점은 새 메시지가 취소할 때까지 유지합니다. 1초 넘게 메시지가 없으면 정지를 유지하고 콘솔에 한 번 알립니다.
- 메시지가 전혀 없으면 예전과 똑같이 동작합니다.
- 정지가 풀리면 `drive_speed`가 ACC에 0.3초 동안 재출발 입력을 줍니다. 생성된 ACC는 정지 유지 상태에서 혼자 출발하지 않고(실제 앞차가 3초 안에 멀어질 때만 예외), 지금까지는 운전자가 가속 페달을 밟는 것이 재출발 입력이었기 때문입니다. 실제 차 뒤에 서 있던 경우에는 주지 않습니다.

**차선 변경 직후**(2026-11-30 추가). 차선을 옮기면 `drive_speed`는 옆 차로 파일을 따라가고, provider가 새 주 차로를 낼 때까지 planner가 읽은 파일과 `path_id`가 다릅니다. 그동안 정지 지점이 무시되지 않게 두 가지를 넣었습니다.

- planner가 옆 차로 파일(`.left`·`.right`)의 `traffic_light` event도 읽습니다. 정지를 정한 신호와 prefab이 같고, 정지선이 평면에서 가장 가까우며 25 m(`side_match_m`) 안인 event를 같은 정지로 봅니다. semaphore 번호는 비교하지 않습니다(같은 진입로의 차로마다 번호가 다를 수 있음).
- 맞는 항목이 없는 사이(planner는 새 파일을 읽었고 `drive_speed`는 아직인 때)에는 `drive_speed`가 마지막으로 맞았던 정지선까지의 거리를 달린 거리만큼 줄여 가며 3 s까지 씁니다. 같은 prefab의 정지가 계속 걸려 있을 때만입니다. 이 구간이 시작되면 콘솔에 한 번 알립니다.
- 알려진 한계: 옆 차로의 신호가 주 차로와 다른 신호 단계(전용 좌회전 신호 등)여도 주 차로의 결정을 그대로 씁니다.
- △ 옆 차로 파일에 신호 event가 실제로 나오는지와 3 s 안에 새 주 차로로 넘어가는지는 게임에서 봐야 합니다(디스크의 옛 차로 파일에는 키가 없어 대조하지 못함).

**검증.**

- ✔ 게임 없는 시험: `ets2_autonomy` 149개 중 실패 0, 건너뜀 2(기존 시험의 기대값은 고치지 않음). 새 시험은 판단 규칙 각각, 실제 시간표(16·3·24초)로 도착 때 상태 계산, 키로 잇기, 실제 `behavior.xml`로 tick, 정지 지점 배치, 옆 차로 정지선 맞추기, 차선 변경 사이의 거리 유지, Keep right 조건입니다.
- ✔ 닫힌 고리(시험용 플랜트, 50 km/h, 앞차 없음, 250 m 앞 정지선): 앞범퍼가 정지선 1.74 m 앞에 섰고(목표 2.0 m), 최대 감속 1.04 m/s², 긴급 모드 없음. 취소하자 재출발해 3.2초 뒤 순항 모드로 돌아갔습니다.
- △ 게임에서의 정지 위치와 재출발([35](35_remaining_work_plan.md)의 G2).

**알려진 빈 곳.**

- 정지선을 HUD나 Foxglove에 그리지 않습니다.
- 차단기와 목적지는 게임에서 본 적이 없습니다 △. 확인할 것: 톨게이트 차단기가 신호 토픽에 어떤 키로 올라오는지, 상태 값이 맞는지, 범퍼가 3 m 앞에 섰을 때 요금소가 반응하는지, GPS 끝 점이 도로에서 150 m 안인지.
- ~~게임이 신호를 30 m보다 먼저 주변 목록에 올린다고 가정했습니다.~~ 2026-12-01 세 기록으로 쟀습니다(위 표). 목록이 꽉 차는 밀집 도시와 세이브를 불러온 직후는 재지 않았습니다 △. 트럭이 지나갔는데 한 번도 목록에 없던 신호 4개는 모두 `TrafficLightMinor`/`TrafficLightMajor`였습니다(`UseProfile`이 아님). provider가 이런 신호를 미리 거를 수 있는지는 아직 모릅니다.

**교차로 양보와 회전 깜빡이(P2-5c, 2026-12-01).** 정지 이유 4(`yield`)가 같은 정지 경로로 더해졌습니다. 트리의 순서는 `SignalStop`, `BarrierStop`, `DestinationStop`, `JunctionYield`이고 가장 가까운 정지선 하나를 냅니다. 회전 깜빡이는 planner가 ±2로 내고 `drive_speed`는 그것을 차선 변경 요청으로 보지 않습니다. 규칙과 값은 [39](39_junction_conflicts.md)의 "구현"에 있습니다. 파라미터 `yields`, `yield_range_m`, `yield_margin_s`, `turn_blinkers`(기본 꺼짐, 런처의 정지 스위치가 켬).

**교통 GT가 끊긴 교차로(2026-12-01, S7).** `yields`가 켜져 있고, 범위 안 충돌 지점에 확인해야 할 흐름(우선권이 같거나 높고 신호로 비워지지 않은 흐름)이 있는데 교통 GT가 `yield_traffic_stale_s`(0.5 s)보다 오래됐으면, 그 교차로의 정지 위치에 "traffic unknown"으로 섭니다. 새로 잡는 정지에는 2.5 m/s² 규칙(멈추지 못하면 통과)이 같이 적용되고, 새 교통 GT가 와서 정상 규칙이 가라고 하면 바로 풉니다.

**수동 요금소 결제(2026-12-01, S7, 기본 꺼짐).** `planning/toll_activate.hpp`가 차단기 정지 다음에 매 tick 정합니다. 아래가 모두 맞을 때 게임의 `activate`(Enter)를 한 번 누릅니다.

- 차단기 판단이 정지이고 그 칸의 `semaphore_type`이 `toll_activate_types`(기본 `BarrierManualTimed`, 게임에서 확인할 가정)에 있음
- 차단기 상태가 닫힘이고 0.5 s 안의 값
- ACC가 켜져 있고 0.3 m/s 아래로 1.0 s 넘게 서 있음
- 앞범퍼가 정지선 15 m 안이거나 지났음
- 앞범퍼와 차단기 사이에 다른 차가 없음(줄 서 있을 때 헛누르지 않게)
- 같은 차단기에 3번 미만이고 마지막 누름에서 5 s가 지났음
- 아직 결제 전: `player.tollgate.paid` 이벤트가 오거나, 우리가 누른 뒤 차단기가 열리면 결제된 것으로 봄

- 경로: planner가 `/ets2/planning/activate`(`std_msgs/UInt32`, 요청 수)를 내고, `drive_speed`가 주행 중에 오른 값마다 한 번 `DriveCommand.activate_presses`를 올립니다(`control/activate_press.hpp`). 주행이 아닐 때 오른 값은 누르지 않습니다.
- 파라미터 `toll_activate`, `toll_activate_types`. 런처의 정지 스위치가 켭니다. loader 0.49.0이 설치되어야 실제로 눌립니다.
- 상황판: "barrier: paying (press 1/3)", "barrier: paid, waiting for the barrier", "barrier: not paid after 3 presses: pay by hand".
- △ 게임에서 볼 것: 수동 요금소의 종류 이름, 서는 자리가 결제 범위 안인지, 한 번에 결제되는지, `player.tollgate.paid`가 오는지.
- 남은 문제(기존 동작): 차단기 정지의 "통과 유지"는 정지선 15 m 안에서 열린 것을 보면 지날 때까지 유지합니다. 줄 서 있다가 앞차를 위해 열린 차단기를 보면, 팔이 다시 닫혀도 앞차를 따라 들어갈 수 있습니다. G3에서 확인하고, 필요하면 위의 "사이에 다른 차 없음" 조건을 통과 유지에도 넣습니다.

## 앞쪽 제한속도와 정지·양보 표지판 (계약 C4, 2026-12-01)

provider가 차로 파일에 내는 형식입니다(`bridge/map_lane_provider/README.md`의 "제한속도와 정지 표지판", 커밋 `1baf589`). planner 쪽(P2-8의 L3)은 이 형식을 읽습니다. 읽는 쪽은 모르는 칸을 무시합니다.

```json
{"type": "speed_limit", "s": 114.76, "limit_mps": 16.67, "source": "sign", "truck": false, "rule": "limit_60"}
```

| 칸 | 뜻 |
|---|---|
| `s` | 따라가는 차로에서 새 제한이 시작되는 곳. 같은 `s` 기준의 다른 event와 순서대로 섞여 나옵니다. 옆 차로 파일에도 나옵니다 |
| `limit_mps` | 새 제한(트럭 기준). 0은 제한 없음(주유소·회사 부지 등), `null`은 값을 정할 수 없음 |
| `source` | `sign`(지도 표지판), `rule`(prefab 곡선의 규칙이나 교통 구역), `default`(나라의 차로 등급별 트럭 기본값) |
| `truck` | 같은 자리의 승용차 제한과 다름 |
| `rule` | 바꾼 규칙의 이름(`limit_60`, `motorway_st`, `motorway_end`, `cross_end` 등) |

- 최상위 `speed_limit_mps`는 `points[0]`에서의 제한입니다.
- 게임의 값과 대조: 두 주행 기록의 SDK 제한속도 변화 5개를 모두 맞혔고, SDK 값이 늘 0.8–1.8 m 먼저 바뀌었습니다(자세 기준점 차이로 봄). planner는 ±2 m로 보면 됩니다.
- `junction` event(계약 C3)에 `stop_sign: true`, `give_way_sign: true`가 해당할 때만 붙습니다([39](39_junction_conflicts.md)).
- 이 값의 모델(나라 기본값, 표지판 규칙, 트럭 전용 값, 암묵 해제)은 독일 두 주행으로만 확인했습니다 △. 다른 나라, 도시 구역과 도시 표지판의 우선, 주유소의 0은 기록으로 보지 않았습니다.

**쓰는 쪽(2026-12-01, `03ed047`, 기본 꺼짐, 런처의 "교통 규칙" 스위치가 켬).**

- **제한속도 예고(`drive_speed`, `control/speed_limit_preview.hpp`, 파라미터 `limit_preview`, `limit_preview_deceleration_mps2` 0.45).** 지금 따라가는 차로 파일의 `speed_limit` event로, 낮은 제한 l마다 상한 √(target(l)² + 2·a·(s − 2 − 앞범퍼 s))를 둡니다. target(l) = 1.09·l − 0.3은 SDK 제한을 따를 때의 목표와 같습니다. 그래서 앞범퍼가 표지판 2 m 전일 때 그 제한에 닿습니다. 지난 제한은 기준점이 s + 5 m를 지날 때까지 유지하고, 앞의 높은 제한은 SDK가 바뀌기 전에는 속도를 올리지 않습니다. 0(제한 없음)은 낮추지 않고, `null`은 버립니다. 감속 0.45는 곡선 규칙과 같은 값입니다(ACC 설정 속도 램프가 최대 0.5라 0.5로 계획하면 늦음).
- **정지 표지판(planner, `planning/stop_sign.hpp`, 정지 이유 5, 파라미터 `stop_signs`).** 250 m 안에 정지 표지판이 있는 교차로의 정지 위치에서 0.3 m/s 아래로 1.0 s 서야 합니다(앞범퍼가 정지 위치 6 m 안일 때만 셈. 줄 뒤에서 선 것은 세지 않음). 그 뒤 출발 여부는 양보 판단이 정합니다. 새 정지에 2.5 m/s²가 넘게 필요하면 통과합니다. 한 교차로에서는 한 번만 섭니다. 같은 선이면 이유 5가 4보다 먼저입니다.
- **양보 표지판.** `give_way_sign`이 있는 교차로에서는 우선권이 같은 흐름도 우리보다 먼저로 보고 겹치면 양보합니다(그 흐름에서 구역 15 m 안에 선 차도 셈). 정지 표지판만 있는 교차로는 바꾸지 않습니다(서로 기다리다 아무도 못 가는 일을 막음).
- 오프라인 점검(provider 실행, 운동학 트럭): 첫 주행의 80→60 구간에서 곡선이 없다고 가정하면 예고 없이는 표지판에 86 km/h로 닿고, 예고가 있으면 표지판 3.9 m 전에 64 km/h가 됩니다. 실제 곡선 그대로는 곡선 규칙이 이미 속도를 줄여 차이가 1 km/h뿐이었습니다. 둘째 주행 출구 램프 끝의 교차로(`stop_sign`과 `give_way_sign`)에서는 정지 위치 2.00 m 앞에 서고 1.1 s 뒤 출발했습니다.
- △ 게임에서 볼 것: SDK가 바뀌는 시점이 2 m·5 m 기준에 맞는지, ACC가 0.45 프로파일을 따라가는지, 정지 표지판의 정지 위치와 재출발, 양보 표지판에서 AI와 맞물림, 런처가 실행 중에 보내는 `ros2 param set`.
- **교차로 감속(2026-12-01, P2-4c, `drive_speed`의 `junction_speed_cap`, planner의 `yield_junction_speed_cap`, 기본 꺼짐, 런처의 "교통 규칙" 스위치가 둘 다 켬).** junction 구간(반경 30 m 아래) 안에서 max(8 km/h, √(1.0 m/s² · R)), 앞에서는 0.45 m/s²로 줄입니다. 양보 판단의 통과 시간도 같은 규칙(`control/junction_speed.hpp`)으로 세므로, planner가 보는 충돌 구역의 시간이 drive_speed가 실제로 지나는 시간과 같습니다. 크게 도는 회전(`junction_paths`, 시험)과 함께 [36](36_junction_turn_path.md)의 "P2-4c 결과"에 있습니다.

## 다음

1. **게임에서 깜빡이 채널 확인:** loader 0.48.0 설치와 게임 재시작이 필요합니다. 이어서 명령 모드로 경로 출구 차선 변경과 추월을 시험합니다.
2. **추월 정책:** planner 파라미터 `overtake_policy`(`confirm` 기본, `auto`)로 넣었습니다(✔ 단위 테스트). 게임에서는 명령 모드와 함께 시험합니다.
3. **WorldModel 메시지:** 세계 모델을 토픽으로 내서 인지 노드가 채울 수 있게 합니다.
4. **AEB와 최소위험 정지:** 라이다와 GT를 합친 OGM으로 경로 위 장애물을 봅니다(5단계).
5. **학습형 판단 계층(2026-11-30 결정, [01 G4](01_requirements_and_decisions.md)):** 긴급·보조 꺼짐·운전자 깜빡이 가지는 규칙으로 남기고 나머지를 학습 정책으로 바꾸는 구성을 조사했습니다([33](33_learned_planner_research.md), 추천 단계).
6. **신호등·차단기 상태:** 게임 메모리에서 읽어 세계 모델에 넣습니다([34](34_game_traffic_state.md)).

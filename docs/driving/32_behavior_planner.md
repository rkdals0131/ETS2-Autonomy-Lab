[문서](../README.md) › [규칙 기반 주행](README.md)

# 32. 판단 계층(행동 트리 + 상태기계)

제어(ACC·LCC) 위의 규칙 기반 판단 계층입니다. 학습형 전술 정책([33](../learning/33_learned_planner_research.md), [38](../learning/38_policy_contract.md))이 경로 출구·추월·차로 유지 가지를 대신할 자리이고, 긴급·보조 꺼짐·운전자 깜빡이와 정지 판단은 규칙으로 남습니다.

## 계층

```
Mission (전역 경로)        게임 GPS 경로(map_lane_provider --game-route) 또는 SD 지도 경로(--plan-route)
  ↓  <out>.route.json, walker의 route_turn / route_lane_mismatch event
Behavior: 행동 트리 (10 Hz) 정지 판단, 긴급, 대기, 운전자 의도, 경로 출구, 추월, 오른쪽 복귀, 차로 유지
  ↓
Maneuver: 상태기계          차선 변경 Idle → Signal → WaitGap → Execute → Done / Abort
  ↓
Control: drive_speed (50 Hz) ACC·LCC MPC, 정지선 가상 앞차, 차선 변경 실행
```

- **세계 모델(`planning/world.hpp`)**: ego, 어시스트 상태, 깜빡이, 객체, 따라가는 차로와 옆 차로, 경로 event, 신호. 지금은 GT 어댑터가 채우고, 인지로 바꿀 때는 이 구조체를 채우는 쪽만 바꿉니다(01 G3). 트리와 상태기계는 값의 출처를 모릅니다.
- **행동 트리**: BehaviorTree.CPP 4.10. 모양은 `config/behavior.xml`(planner 재시작만으로 바뀜), node는 `planning/behavior.hpp`. rclcpp를 쓰지 않아 게임 없는 시뮬레이터(`apps/sim`)에서 같은 코드가 돕니다.
- **상태기계(`planning/lane_change_fsm.hpp`)**: tick마다 트리가 원한 쪽과 이유를 받아 한 걸음 갑니다. 트리의 `ChangeLane`은 진행 중이면 RUNNING, 끝나면 SUCCESS, 중단이면 FAILURE입니다.
- **명령 모드**(`command:=true`, 런처 기본): planner가 원하는 깜빡이 상태를 `/ets2/planning/turn_signal`로 내고 `drive_speed`가 레버를 눌러 맞춥니다. 어시스트 깜빡이는 운전자 깜빡이와 같은 `drive_speed` 차선 변경을 시작하므로(3 s 뒤 옮김) 별도 실행 경로가 없고, 실행기가 옮기기 시작하면 상태기계는 계획과 상관없이 Execute로 따라갑니다. 누가 켰는지는 `AssistState.turn_signal_by`, 운전자가 끈 것은 `turn_signal_cancelled`로 구분합니다. `command:=false`면 보여 주기만 합니다.

## 트리 (`behavior.xml`)

뿌리 `ReactiveSequence`("Tick")에 항상 성공하는 정지 판단(`SignalStop`, `BarrierStop`, `DestinationStop`, `JunctionYield`)이 먼저 오고, 마지막이 횡방향 `ReactiveFallback`입니다. 그래서 정지 판단은 횡방향 가지와 상관없이 매 tick 돕니다. 가지는 `ReactiveSequence`라 조건을 매 tick 다시 봅니다(그냥 `Sequence`는 깜빡이를 꺼도 차선 변경이 계속됐음).

| 가지 | 조건 | 행동 |
|---|---|---|
| Emergency | 앞차 TTC < 2 s, 또는 GT로 설명되지 않는 라이다 장애물이 멈출 거리(1 s + 4 m/s² + 8 m) 안 | EmergencyBrake(지금은 표시만) |
| Assistance off | ACC·LCC 둘 다 꺼짐 | Standby |
| Driver intent | 운전자 깜빡이(어시스트가 켠 것 제외) | ChangeLane(그쪽, driver) |
| Route exit | 1.5 km 안의 `route_lane_mismatch`, 정지가 걸린 신호가 80 m 안이 아님 | ChangeLane(출구 쪽). 출구가 max(150 m, 10 s×속도) 안이면 차로가 생기기 전에 깜빡이 |
| Overtake | 설정 속도보다 10 km/h 넘게 느린 앞차(100 m 안)가 8 s, 왼쪽 간격 빔, 왼쪽이 출구를 먼저 놓치지 않음 | `overtake_policy` `confirm`(기본): 제안만, 운전자 왼쪽 깜빡이로 확정. `auto`: ChangeLane(왼쪽) |
| Keep right | 아래 조건이 6 s 이어짐 | `confirm`: 제안만. `auto`: ChangeLane(오른쪽) |
| (나머지) | — | KeepLane |

- 경로 event의 차로 번호는 그 prefab 기준이라, 트럭과 event 사이에서 차로 순위가 바뀌면 `route_side`는 0(기다림)입니다. 경로 변경이 차로를 기다리는 동안 추월과 keep right는 나오지 않습니다. **Keep right**(`keep_right_ready`)는 시뮬레이터 기준선에서 추월 뒤 왼쪽 차로에 남는 것이 보여 넣었습니다. 조건: ACC 켜짐, 트럭이 움직이는 중(서 있으면 대기 줄이거나 정지 중이지 추월 뒤가 아님. 예외로 StandingLead가 8 s를 채운 선 앞차 뒤에서는 바로 오른쪽으로 빠짐), 오른쪽 차로 있음, 차선 변경 중 아님, 오른쪽 간격 빔(트레일러 포함), 오른쪽 앞 150 m 안에 느린 차 없음, 경로가 왼쪽을 요구하지 않고 오른쪽이 출구를 먼저 놓치지 않음, 가까운 정지 신호 없음. 위 가지가 이겨 0.5 s 넘게 평가되지 않으면 6 s를 다시 셉니다. 자기 차선 변경을 시작한 뒤(Signal, WaitGap)에는 간격을 조건으로 보지 않고, 경로 변경처럼 깜빡이를 켠 채 WaitGap에서 간격을 기다립니다(간격 때문에 철회되면 6 s를 다시 세게 되기 때문). 이번 틱에 실패한 조건 이름은 planner 디버그 기록의 `lane_change.keep_right_failed`에 남습니다.
- **요금소·건널목 안에서는 차선 변경을 시작하지 않습니다**(`NotInBarrierPlaza`, `low_speed_zone.hpp`의 `barrier_plaza`). 경로, 차로 끝, 정책, 선 앞차, 추월, keep right의 차선 변경이 모두 해당하고, MPPI의 차로 레버도 그 구간에서는 쓰지 않습니다. 이미 옮기는 중(Execute)이면 끝내고, 운전자의 깜빡이는 막지 않습니다.
  - 구간은 차단기가 속한 prefab의 junction 구간입니다. 요금소라면 차로가 부스로 갈라지는 곳부터 다시 합쳐지는 곳까지입니다. 차로 파일에 `toll_gate` event가 없고 게임 차단기 항목으로만 잡힌 요금소도 그 항목의 prefab으로 찾습니다. prefab이 없는 회사·차고 문은 차단기 앞 150 m, 뒤 50 m입니다.
  - 2026-12-11 주행에서 이 구간의 길이는 요금소 두 곳이 290 m, 416 m였고, 건널목은 양쪽 6.9 m였습니다.
  - 이유: 그 주행에서 트럭이 부스를 지나 선 채로 keep right를 시작했습니다. 그 바람에 난간 너머 옆 부스 차로로 따르는 차로를 바꿨고, 옆 부스의 닫힌 차단기에 섰습니다. 부스 사이에는 섬과 난간이 있고, 부스 차로들은 결국 같은 출구로 모이므로, 차로가 합쳐진 뒤 바꾸면 됩니다.

## 차선 변경 상태기계

Idle → Signal(트리가 원함) → WaitGap(깜빡이 3 s, 운전자 깜빡이는 켠 시각부터) → Execute(실행기가 그쪽으로 옮기기 시작) → Done(합류 끝) 또는 Abort(합류 전에 LCC가 조향을 멈춤, `AssistState.lane_change_interrupted`). Done·Abort는 이유가 사라질 때까지 유지한 뒤 Idle입니다.

- Done·Abort를 유지하므로 켜진 채 남은 운전자 깜빡이로 두 번 바꾸지 않습니다. 다시 시작은 운전자 깜빡이가 아닌 이유만 합니다: Done에서 같은 쪽(레버 꺼짐)이나 다른 쪽을 계속 원할 때, "그쪽 차로 없음" Abort 뒤 그 차로가 0.5 s 이어서 있을 때. 다른 Abort에서 다른 쪽으로 다시 시작하게 했더니 경로 대기와 추월이 매 tick 번갈아 바뀌어 지웠습니다.
- 한 번 본 목표 차로가 Signal·WaitGap에서 사라져도 2.5 s(`lane_gone_hold_s`) 안이면 유지합니다. 옆 차로 파일이 잠깐 끊길 때 경로 변경이 중단되던 것입니다. "그쪽 차로 없음" Abort 동안 경로 가지는 FAILURE 대신 RUNNING(`waits_for_lane()`)을 돌려줍니다. 실패하면 아래 Overtake가 쪽을 가져가 출구를 놓쳤습니다.
- 틈 만들기(`control/lane_change_request.hpp`): 어시스트 깜빡이로 간격을 기다리는데 목표 차로가 20 s 안에 끝나고 막는 차가 있으면 막는 차 속도 −4 m/s로 늦춥니다(순항 목표 절반 아래로는 안 내림).
- 간격 판정(`gap_problem`)은 `drive_speed`의 `lane_gap`(`control/lane_gap.hpp`)을 그대로 부릅니다. 앞은 앞범퍼에서 5 m + 0.5 s + 3 s 접근 속도, 뒤는 뒤끝에서 5 m + 3 s 접근 속도이고 다른 층의 차는 뺍니다. 트레일러 자세가 200 ms 안에 왔으면 뒤끝 15 m, 아니면 3 m입니다.
- `drive_speed`의 깜빡이 차선 변경은 스위치가 켜져 있는 동안 유지되는 요청이고 한 번 켤 때 한 번만 옮깁니다.
- `mppi: drive`에서는 MPPI의 레버(±1)가 트리의 차선 변경 명령을 대신합니다(`planning::published_lever`, 시뮬레이터와 공유). 레버가 0이면 교차로 깜빡이(±2)는 그대로 나갑니다. 단, 상태기계가 Execute(`drive_speed`가 옮기는 중)이면 트리의 차선 변경 깜빡이(±1)가 끝날 때까지 나갑니다. MPPI는 차로가 목표 차로로 바뀌는 순간 `lane` 갈래를 고르고 레버를 0으로 내리므로, 이 규칙이 없으면 옮기는 도중에 깜빡이가 꺼집니다. 트리가 원하지 않았는데 레버로 시작된 변경은 `active_reason`이 레버 주인(`lever`, `driver`)입니다. 나머지 트리와 상태기계는 바뀌지 않습니다. `off`와 `shadow`에서는 트리의 명령을 냅니다. planner 로그의 `Lever:` 줄에 명령과 그 출처가 남습니다.

## 상황판과 라이다 점유

- `/ets2/planning/behavior`(`ets2_msgs/BehaviorStatus`, 10 Hz): 트리 node 전체와 이번 tick 값(control node가 끝난 자식을 tick 안에 idle로 되돌려 `StatusChangeLogger`로 잡음), 상태기계, 이유, 판단 문장, `shadow`. 패널은 [behavior-board](../../apps/foxglove/behavior-board/README.md), 로그는 `planner.log`, 보조 해제 이유는 `disengage.jsonl`입니다.
- `occupancy` 노드(`perception/occupancy.hpp`, 10 Hz)는 라이다 세 대의 점군을 world로 옮겨 GT 교통과 합칩니다. 2 m 칸 최저점으로 지면을 잡아 경사도 지면으로 보고, GT 차량 상자(+0.6 m)가 설명하지 못하는 지면 위 0.5–4.2 m 점이 GT가 모르는 장애물입니다. `/ets2/perception/blocked_m`(차로 중심 ±1.6 m 안 첫 막힌 곳, 없으면 inf, 라이다 없으면 NaN)을 Emergency가 봅니다. 교통 GT와 점군의 시각 차이(중앙값 약 130 ms)로 앞차 뒷면이 가짜 장애물이 되어, GT 차량은 속도로 점군 시각까지 되돌리고 트럭·트레일러 상자는 ego 자세 기록에서 보간합니다. 게임 라이다의 지면 반사, 터널·다리 아래, 실제 막힌 차로는 아직 보지 않았습니다 △.
  - **차로 옆 구멍**(2026-12-11): 창(2 m 칸 3×3)의 가장 낮은 칸이 트럭 노면 평면(GT ego 자세의 높이와 위 축)보다 0.3 m 넘게 낮으면, 그 창의 지면은 세 번째로 낮은 칸 − 0.3 m까지 올립니다. 차·난간 옆 지면은 평면 위에 있으므로 가장 낮은 점을 그대로 씁니다.
  - 이유: 2026-12-11 주행의 두 요금소에서 섬 연석 틈의 반사가 노면보다 0.4–0.94 m 낮았습니다. 그 바람에 옆 차로 노면이 지면 위 0.5–0.94 m 장애물이 됐습니다(전방 17–22 m). 제동 중 차체 숙임(0.9–1.0°)은 원인이 아니었습니다.
  - 그 칸은 곧바로 앞 라이다가 지면을 못 보는 구간에 들어가 지워지지 않았고, 트럭은 열린 게이트 뒤에서 섰습니다. 앞 라이다(노면 위 3.03 m, 맨 아래 빔 13° 아래)는 범퍼 앞 약 12.6 m까지 노면을 못 봅니다. 범퍼 앞 6.3 m 안의 높이 1.5 m 차도 못 봅니다.
  - 그래서 그 구간의 기억은 지우지 않습니다. 앞에 선 실제 차를 잃기 때문입니다. 맞바꾼 것: 제동으로 숙인 평면은 20 m 앞에서 약 0.32 m 낮아지므로, 그때는 노면보다 0.5–0.6 m 깊은 구멍이 이 조건에 안 걸릴 수 있습니다.

## 신호·차단기·목적지 정지 (2026-11-30 시작, 기본값 꺼짐)

게임 메모리의 신호·차단기 상태([34](../game/34_game_traffic_state.md))로 정지선에 섭니다. 런처 **판단** 줄의 "신호·차단기·목적지에서 정지"가 planner 파라미터 `signals`, `barriers`, `destination_stop`, `yields`, `turn_blinkers`, `toll_activate`(기본 모두 꺼짐)를 켭니다. 꺼져 있으면 판단은 상황판에 `[shown only]`로만 보입니다. 입력은 차로 파일 event `traffic_light`(정지선 `s`, 키 `prefab`·`semaphore`)·`toll_gate`, 경로 파일 끝 점, `/ets2/ground_truth/semaphores`입니다.

**신호**(`planning/signal_stop.hpp`). 앞 250 m 안의 가장 가까운 신호 하나, d = 앞범퍼 → 정지선 − 2 m, 필요한 감속 v²/(2d).

| 신호 | 판단 |
|---|---|
| 적색, 적색 뒤 황색 | 정지. 새 정지에 3.2 m/s²(ACC 긴급 문턱 `dreq_on`) 넘게 필요하면 통과 |
| 황색 | 반응 0.6 s 동안 간 거리를 뺀 남은 거리에서 2.5 m/s² 이하로 설 수 있으면 정지, 아니면 통과(1 m/s 아래는 반응 없음; `stop_reaction_s`, 양보선과 같은 값, [39](39_junction_conflicts.md)). 신호를 모를 때도 같음 |
| 녹색 | 통과(사용자 결정). 도착 때 신호가 바뀔지 미리 계산하지 않음. 그래서 녹색으로 달리다 황색을 만나면 황색 규칙으로 정함 |
| 휴면, 꺼짐 | 정지하지 않음 |
| 상태 모름(항목 없음, 토픽 0.5 s 넘게 오래됨) | 1.0 m/s² 아래면 보류, 1.0–2.5면 정지, 넘으면 통과 |
| 게임에 없는 신호(토픽은 살아 있는데 250 m 안에서도 키가 없음) | 정지하지 않음. 게임은 신호를 수백 m 앞부터 목록에 올림. 목록이 64개로 꽉 차면 가장 먼 항목까지만 믿음 |

- 정한 정지는 그 신호가 녹색이 될 때까지 유지합니다. 지도에서 칸을 못 찾은 신호(`semaphore_type` `UseProfile`)는 게임이 만들지 않으므로 읽지 않습니다.
- **차단기**(`planning/barrier_stop.hpp`): `toll_gate` event를 키(없으면 6 m 안의 uid 0 항목)로 잇고, 150 m 안 가장 가까운 차단기가 열림이 아니면 차단기 1 m 앞에 섭니다. "너무 가까워 통과"는 없고, 15 m 안에서 본 열림은 트럭이 0.5 m/s 넘게 움직여 지나가는 동안만 유지합니다. 서 있으면 매 tick 상태로 다시 판단합니다. 앞범퍼가 이미 팔을 지난 채로 처음 만난 차단기(옆 부스 차로의 팔이 트럭 옆에 있는 경우)는 정지 대상이 아닙니다. 다가오며 판단하던 차단기는 그 아래를 지나는 동안에도 계속 셉니다. 차로 event 없는 회사·차고 문(GT 항목 uid 0)도 차로에 투영해 잡습니다(앞범퍼가 약 13 m 안에 와야 열리므로 정지선에서 기다리면 열림). 이번 접근에서 목록에 한 번도 없고 30 m 안에 게임 항목도 없는 차단기는 지나갑니다.
  - 팔 위치(`perception/barrier_arm.hpp`): 게임 차단기 항목의 yaw는 막는 차로 방향이고, 팔은 받침점에서 그 방향의 오른쪽으로 뻗습니다(톨 4cd14de44866b317 양방향, 회사 문 4cd14de4a9e6ad28에서 확인). 키로 이은 항목의 팔이 event의 `s_locator` 지점을 가로지르지 않으면, 같은 prefab에서 가로지르는 항목(받침점이 가장 가까운 것)으로 바꿉니다.
  - 같은 prefab의 다른 부스 항목은 따로 문으로 더하지 않습니다. 2026-12-09 녹화에서 차로 event는 맞는 부스(:2, :1)를 줬지만, 옆 차로 부스(:26, :25)가 문으로 더해져 정지선이 6 mm 가까워 이 항목이 골라졌고, 그 팔이 열리자 닫힌 :2로 들어갔습니다(18:09:51, 18:33:27).
  - **요금소 칸 고르기**(provider, 2026-12-11 사용자 승인):
    - 게임은 요금소의 몇 칸만 플레이어 트럭에 열고, 게임 경로가 가리키는 칸과 다를 때가 많습니다. 그래서 provider가 지도에서 트럭이 쓸 수 있는 칸(`usable`)을 고릅니다.
    - `usable`은 소형차 전용 곡선도, 트럭을 막는 교통 규칙(`toll_small`, `no_trucks`, `escort_only`, `buses_only`, `rail_tram`)도 없는 경로로 닿고, 수동 또는 자동 차단기인 칸입니다.
    - 요금소에서 고른 경로가 `usable` 칸도, 차단기 없는 트럭 길도 지나지 않으면 같은 진입 곡선의 다른 경로로 바꿉니다. 그런 경로가 없으면 prefab 진입점에 `route_lane_mismatch`(`reason` `toll_booth`, `lanes_ok`는 그런 칸에 닿는 차로)를 냅니다. 그러면 "Route exit" 가지가 요금소 구간 전에 차로를 옮깁니다(구간 안에서는 차선 변경을 시작하지 않음).
    - profile에 칸이 없는 SemaphoreId는 그 profile의 마지막 칸 형식으로 읽습니다. 게임 semaphore 기록에서 `ab_toll`의 11–19가 자동이었고, 칸이 하나뿐인 profile은 모든 번호가 그 형식이었습니다. 이 규칙으로 형식을 모르는 트럭 칸뿐인 진입이 123곳에서 1곳으로 줄었습니다(진입 382곳, 칸 1,436개).
    - 남은 가설(다음 주행의 audit "요금소" 절에서 봄): 수동 칸이 activate 없이도 열리는지, 실제로 열린 칸이 `usable` 칸인지, 오스트리아의 차단기 없는 트럭 차로에서 요금·벌금이 어떻게 처리되는지. 01:02 주행에서는 activate를 누르지 않았는데 두 요금소 모두 결제됐고, 트럭이 자동 칸과 수동 칸 사이를 지나 어느 칸이 받았는지는 가리지 못했습니다.
  - LiDAR(`occupancy_node`): GT 차단기 팔의 띠(받침점에서 6 m, 폭 1 m)는 상태와 관계없이 GT 차량처럼 "설명됨"입니다. 열리는 중·열림이면 그 띠 칸을 근거리 격자에서 도로(0)로 내보내, zone detour·planner `mppi_near`·yard가 기억한 팔 증거가 0.5 s 안에 지워집니다. 닫힌 팔의 정지는 차단기 정지(GT 상태)가 맡습니다.
  - zone detour: 차단기 정지가 걸려 있으면 계획하지 않고 hold만 합니다. hold는 트럭 뒤로 가지 않습니다(접촉이 40 m 안이면 지금 자리에서 섬). ACC는 간격 0 이하의 앞차를 없는 것으로 보기 때문입니다.
- **수동 요금소**(`planning/toll_activate.hpp`): 닫힌 `BarrierManualTimed` 앞 15 m 안에 1 s 넘게 섰고 사이에 다른 차가 없으면 `activate`를 누릅니다(`/ets2/planning/activate` → `DriveCommand.activate_presses`, 5 s 간격 최대 3번, `player.tollgate.paid`나 열림으로 결제 판단).
- **목적지**(`planning/destination_stop.hpp`): 경로가 2 km 안으로 남으면 경로 끝 점에 가장 가까운 차로 위 지점(150 m 안, 차로 끝이 아님)에 서고 `arrived at the destination: take over`를 띄웁니다. 건물 진입과 주차는 하지 않습니다. **양보**는 정지 이유 4로 같은 경로에 들어갑니다([39](39_junction_conflicts.md)). 교통 GT가 0.5 s보다 오래되면 확인할 흐름이 있는 교차로에서 "traffic unknown"으로 섭니다.

**출력과 `drive_speed`.** 켜진 종류 중 가장 가까운 정지선 하나를 `ets2_msgs/StopPoint`(`/ets2/planning/stop`, 10 Hz: `path_id`, `s`(없으면 NaN), 이유 1 신호 / 2 차단기 / 3 목적지 / 4 양보 / 5 정지 표지판, 키, `other_path_id`·`other_s`)로 냅니다. `drive_speed`는 따라가는 경로가 `path_id`나 `other_path_id`와 같으면 ACC에 서 있는 가상 앞차를 넣어 앞범퍼를 정지선 2 m 앞에 세웁니다(`control/stop_point.hpp`). 정지는 취소 메시지까지 유지하고, 풀리면 ACC에 0.3 s 재출발 입력을 줍니다(생성 ACC는 정지 유지에서 혼자 출발하지 않음). 차선을 옮긴 직후에는 planner가 옆 차로 파일의 같은 prefab·25 m 안 정지선을 `other_*`로 내고, 없으면 `drive_speed`가 마지막 정지선 거리를 달린 만큼 줄여 3 s까지 씁니다.

## 앞쪽 제한속도와 정지·양보 표지판 (계약 C4, 2026-12-01)

provider가 차로 파일에 내는 형식입니다([map_lane_provider](../../bridge/map_lane_provider/README.md) "제한속도와 정지 표지판"). 읽는 쪽은 모르는 칸을 무시합니다.

```json
{"type": "speed_limit", "s": 114.76, "limit_mps": 16.67, "source": "sign", "truck": false, "rule": "limit_60"}
```

| 칸 | 뜻 |
|---|---|
| `s` | 따라가는 차로에서 새 제한이 시작되는 곳. 옆 차로 파일에도 나옴 |
| `limit_mps` | 새 제한(트럭 기준). 0은 제한 없음, `null`은 정할 수 없음 |
| `source` | `sign`(지도 표지판), `rule`(prefab 곡선 규칙이나 교통 구역), `default`(나라의 차로 등급별 트럭 기본값) |
| `truck` | 같은 자리의 승용차 제한과 다름 |
| `rule` | 바꾼 규칙 이름(`limit_60`, `motorway_st`, `motorway_end`, `cross_end` 등) |

- 최상위 `speed_limit_mps`는 `points[0]`의 제한입니다. `junction` event(C3)에는 해당할 때만 `stop_sign: true`, `give_way_sign: true`가 붙습니다. SDK 제한속도는 이 위치보다 0.8–1.8 m 먼저 바뀝니다(독일 주행으로만 확인 △).
- **제한속도 예고**(`control/speed_limit_preview.hpp`): 낮은 제한마다 √(target² + 2·0.45·(s − 2 − 앞범퍼 s)) 상한. 0.45 m/s²는 ACC 설정 속도 램프(최대 0.5)가 따라갈 수 있는 값입니다. 높은 제한은 SDK가 바뀌기 전에는 따르지 않습니다.
- **정지 표지판**(`planning/stop_sign.hpp`, 이유 5): 정지 위치에서 0.3 m/s 아래로 1.0 s 선 뒤 양보 판단이 출발을 정합니다. **양보 표지판**이 있으면 우선권이 같은 흐름에도 양보합니다. **교차로 감속**(`control/junction_speed.hpp`): junction 구간에서 max(8 km/h, √(1.0·R)), 앞에서 0.45 m/s²로 줄입니다. 양보 판단도 같은 함수로 통과 시간을 세어 planner와 `drive_speed`가 맞습니다([36](36_junction_turn_path.md)). 런처 "교통 규칙" 스위치가 켭니다.

## 다음

- 게임에서 확인할 것: 명령 모드의 경로 출구 차선 변경·추월, 신호·차단기·요금소·목적지 정지 위치와 재출발, 정지 표지판·제한속도 예고, 옆 차로 신호 event.
- 학습형 전술 정책이 경로 출구·추월·차로 유지 가지를 대신합니다([33](../learning/33_learned_planner_research.md), [35](../project/35_remaining_work_plan.md)). 세계 모델을 토픽으로 내 인지 노드가 채우게 하고, AEB·최소위험 정지는 라이다 점유로 경로 위 장애물을 봅니다. 정지선은 아직 HUD·Foxglove에 그리지 않습니다.

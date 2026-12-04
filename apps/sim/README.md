# 게임 없는 판단 계층 시뮬레이터 (P3-1)

학습형 판단 정책([docs/33](../../docs/33_learned_planner_research.md))을 게임 밖에서 학습하기 위한 시뮬레이터 뼈대입니다. `planning::World`를 채우는 또 하나의 어댑터이고, 자차는 `drive_speed`의 코드로 결정을 실행합니다. 학습할 때와 게임에서 돌릴 때 관측과 실행기가 같은 코드입니다. ROS를 쓰지 않습니다.

## 빌드와 시험

저장소 루트에서:

```powershell
pixi run cmake -S apps/sim -B apps/sim/build -G Ninja -DCMAKE_BUILD_TYPE=Release
pixi run cmake --build apps/sim/build
pixi run ctest --test-dir apps/sim/build --output-on-failure      # C++ 시험 17개 + Python 시험
$env:ETS2_SLOW_TESTS = '1'; pixi run ctest --test-dir apps/sim/build -R "BaselineTenMinutes|PythonWrapper"   # 느린 시험의 원래 길이
pixi run apps/sim/build/sim_baseline.exe --seeds 1,2,3            # 행동 트리 기준선과 속도
pixi run apps/sim/build/sim_baseline.exe --policy idm_mobil --seeds 1,2,3   # 두 번째 기준선
```

- 환경 변수 `ETS2_SLOW_TESTS`(S42, 2026-12-04): 기본 실행에서 느린 시험 둘을 줄입니다. `BaselineTenMinutes`(10분 시뮬레이션 3번, 약 1분)는 `ETS2_SLOW_TESTS=1`일 때만 돌고 아니면 건너뜀으로 나옵니다(종료 코드 77, ctest `SKIP_RETURN_CODE`). `PythonWrapper`는 기본으로 ctypes 연결 확인에 필요한 만큼만 돕니다(무작위 결정 50번, 10초 에피소드, 몇 초). `ETS2_SLOW_TESTS=1`이면 원래 길이(결정 1,000번, 60초 에피소드, 약 40초)입니다.
- `sim_baseline.exe` 옵션: `--scenario <id>`, `--minutes <분>`, `--policy bt|idm_mobil|keep|random`, `--tree <behavior.xml>`.
- 학습 파이프라인(병렬 환경, 모방, PPO, 평가, ONNX)은 [apps/learn](../learn/README.md)에 있습니다.
- Python 래퍼는 `apps/sim/python/ets2sim.py`입니다. pixi의 Python과 `py -3` 모두에서 됩니다(numpy 필요). DLL이 쓰는 BehaviorTree.CPP는 `.pixi/envs/default/Library/bin`에서 찾습니다.
- C++20입니다. 저장소 헤더(`path_following.hpp`의 `<numbers>`)가 C++20을 씁니다.

## 저장소 코드를 그대로 쓰는 곳

| 부분 | 저장소 코드 | 시뮬레이터에서 |
|---|---|---|
| 세계 모델 | `planning/world.hpp` | 10 Hz로 채움. 차로는 `LanePath` 창(provider follow 파일처럼 1.2 km, 1.5 m 점) |
| 행동 트리, 상태기계 | `planning/behavior.hpp`, `planning/lane_change_fsm.hpp`, `config/behavior.xml` | 기준선은 실제 트리(추월 정책 `auto`), 학습 정책은 같은 `Context`에 차선 변경 의도를 넣음 |
| 차선 변경 실행 | `control/lane_change_request.hpp`, `control/lane_gap.hpp`, `control/lane_merge.hpp` | `gt_drive_node.cpp`와 같은 순서로 호출. 깜빡이는 planner의 지휘 모드 출력(`turn_signal`) |
| 종방향 | `control/acc_mpc.hpp`(생성된 ACC MPC), `control/lead_selection.hpp`, `control/lead_tracker.hpp` | 플랜트는 `longitudinal_test.cpp`의 것: 가속도가 요청을 0.4 s 지연으로 따르는 질점 |
| 횡방향 | `control/lateral_controller.hpp`(차선 변경 시작 시 목표 차로 오차), `control/lane_merge.hpp` | 운동학: 견인차가 합류 기준선을 그대로 따라감, 트레일러는 `lateral_sim_test.cpp`의 운동학 연결각 모델 |

저장소 헤더는 고치지 않았고 감싼 것도 없습니다. 행동 트리 파일에 이 빌드가 모르는 노드가 있으면(다시 빌드하지 않고 트리를 고친 경우) 늘 실패하는 조건으로 등록하고 `stubbed_nodes()`와 기준선 출력에 적습니다.

### 횡방향 모델

견인차의 횡위치는 `LaneMerge`의 기준선(차선 변경은 `lane_change_lateral_acceleration_mps2`=0.9, `lane_change_min_s`=4, `parameters.hpp`의 기본값)을 오차 없이 따릅니다. `lateral_sim_test.cpp`에서 LCC가 기준선을 cm 단위로 따르므로 차선 변경 시간은 실제 합류 길이로 정해집니다(80 km/h에서 시작 뒤 5.4 s). LCC MPC와 측정 조향 계통을 매 프레임 돌리지 않는 이유는 속도입니다. ACC MPC 한 번이 이미 0.77 ms이고, 조향 계통은 판단 수준의 관측에 거의 영향이 없습니다. 트레일러는 연결점(구동축 뒤 0.478 m)과 유효 축거 7.851 m의 운동학 모델로 따라오며, 충돌과 교통의 차로 점유에 트레일러 상자를 씁니다.

## 도로와 교통

- **도로:** 한 방향 1–4차로(시나리오는 2–4), 4.5 m 차로, 기준선(맨 오른쪽 차로 중심)을 직선·150 m 클로소이드·완만한 원호(R 900–3000 m)로 만듭니다. 길이 30 km(10분 주행에 충분). 시드가 곡선 배치를 정합니다. 차로 번호 0이 맨 오른쪽입니다.
- **교통:** IDM(속도)과 MOBIL(차선 변경, 유럽식 비대칭: 왼쪽으로는 새 뒤차의 손해, 오른쪽으로는 옛 뒤차의 이득을 보고 오른쪽 편향 0.3 m/s²). 승용차 4–5 m·100–135 km/h, 그중 20%는 승합차(5.9–7.2 m, 희망 속도 0.8배), 세미트레일러는 견인차 6.0–6.6 m + 트레일러 11.3–13.8 m·70–82 km/h·IDM 시간 간격 1.8–2.4 s, 3차로 이상에서 세미트레일러는 오른쪽 두 차로만. 희망 속도는 제한속도 80 km/h 기준이고 시나리오의 제한속도에 비례해 바뀝니다. 세미트레일러는 IDM 차량 하나이고 상자 두 개(트레일러의 `towed_by`=견인차 id)로 나옵니다.
- 2026-12-01에 첫 주행 기록으로 바꾼 값: 세미트레일러 희망 속도 70–90 → 70–82 km/h, 견인차 길이 6.0–6.9 → 6.0–6.6 m, 세미트레일러 IDM 시간 간격 1.5–2.0 → 1.8–2.4 s, 승합차를 새로 넣음. 근거는 [apps/learn](../learn/README.md#기록에서-본-교통-2026-12-01)의 표입니다.
- 교통은 자차 뒤 500 m·앞 1,200 m에 있고 밀도(기본 10대/km/차로)를 맞추게 가장자리에서 채웁니다. 자차는 교통에게 앞차·뒤차로 보입니다. `World.objects`에는 자차 뒤 150 m·앞 250 m의 상자가 들어갑니다(게임 GT 범위를 흉내).

## 실행 주기와 인터페이스

- 제어 50 Hz, planner(행동 트리·상태기계) 10 Hz, 결정은 `decision_dt_s`(기본 1.0 s)마다.
- `reset(seed, scenario)`, `step(action)`. 시나리오: 0 기본(3차로, 곡선, 10대/km/차로), 1 2차로, 2 4차로·16대/km/차로, 3 빈 도로, 4 시드로 무작위(차로 2–4, 밀도 4–18, 트럭 비율, 곡선, 시작 차로, 설정 속도, 제한속도 80 또는 90 km/h). 제한속도는 시나리오 필드 `speed_limit_kmh`(기본 80, 0이면 없음)입니다.
- Python: `Ets2SimEnv(policy="external"|"behavior_tree"|"idm_mobil", scenario=0, action_set="all"|"lane", **필드)`; `reset(seed, options)` → `(obs, info)`, `step(a)` → `(obs, reward, terminated, truncated, info)`, `info["action_mask"]`, `info["metrics"]`, `info["teacher_action"]`. 필드 이름은 `src/sim_capi.cpp`의 `apply`에 있습니다.
- 핸들은 서로 독립입니다. 여러 프로세스가 각자 DLL을 읽어 시뮬레이터를 하나씩 돌립니다(`apps/learn/vecenv.py`). 한 핸들을 여러 스레드에서 쓰면 안 됩니다.

### 정책 세 가지

| 정책 | `sim_create`의 번호 | 하는 일 |
|---|---|---|
| external | 0 | `step(action)`의 행동을 실행 |
| behavior_tree | 1 | 저장소의 행동 트리가 운전. 행동은 무시 |
| idm_mobil | 2 | 두 번째 기준선. 결정마다 `Sim::idm_mobil_action()`을 같은 행동 인터페이스로 실행. 행동은 무시 |

- **IDM+MOBIL 기준선:** 정책이 보는 `World`(차로와 상자)에서 트럭과 이웃 차의 IDM 가속도로 유럽식 MOBIL을 계산합니다. 정중함 0.3, 문턱 0.2 m/s², 오른쪽 편향 0.3 m/s², 새 뒤차 안전 감속 2 m/s²입니다. 오른쪽으로 갈 때는 지금 차로의 앞차가 계속 한계입니다(오른쪽 추월 금지). 차선 변경은 마스크가 허락하고 상태기계가 Idle·Done·Abort이고 실행기가 옮기는 중이 아닐 때만 시작합니다. 시작한 변경은 상태기계가 Signal·WaitGap인 동안 같은 쪽을 계속 내고, 간격 대기가 10 s(`idm_mobil_wait_s`)를 넘으면 keep으로 포기합니다. 옮기기 시작하면(Execute) keep을 냅니다. 옮기는 중의 변경은 keep에도 끝까지 가고, 같은 쪽을 쥔 채 끝나면 상태기계가 그쪽으로 한 번 더 바꾸기 때문입니다(P1-1, `4abed52`). 그다음 결정에서 새 차로를 기준으로 MOBIL을 다시 계산합니다. 속도는 시나리오의 설정 속도와 시간 간격으로 ACC가 맡습니다.
- **교사 신호(`teacher_action`, C ABI `sim_teacher_action`):** 직전 결정 단계의 결정을 정책 행동으로 적은 것입니다. 행동 트리는 그 단계의 planner tick 가운데 차선 변경을 원한 첫 tick의 쪽(change_left 또는 change_right), 없으면 keep입니다. 상태기계가 Signal·WaitGap인 동안 트리가 원하면 라벨이 그쪽이고, Idle·Done·Abort에서 트리가 원한 tick도 셉니다. tick이 시작할 때 상태기계가 Execute(옮기는 중)인 tick은 원함으로 세지 않습니다(2026-12-01 바꿈, docs/38): 옮기기는 keep이어도 끝까지 가고, 끝나는 결정에서 같은 쪽을 쥐고 있으면 상태기계가 그쪽으로 한 번 더 바꾸기 때문입니다. 행동이 "지금 원하는 쪽"이므로 이것이 트리가 한 일을 하는 정책 행동입니다. 시험 `TeacherActionFromTree`가 처음부터 끝까지 Execute인 단계의 라벨이 keep인지 봅니다. IDM+MOBIL은 실행한 행동, external은 받은 행동입니다. reset 뒤에는 keep입니다.
- 자차가 깜빡이를 켰거나 차선 변경 중이면 교통은 그 차로로 자차 앞뒤 20 m 안에서 차선을 바꾸지 않습니다(`Traffic::step`의 MOBIL). 이것이 없을 때 IDM+MOBIL 기준선이 옆 차로에서 같은 차로로 들어오는 차와 부딪혔습니다.

### 행동

행동과 마스크는 계약 C2([docs/38](../../docs/38_policy_contract.md))입니다.

| 번호 | 행동 | 실행 | 마스크(0이면 못 함) |
|---|---|---|---|
| 0 | keep | 원하는 쪽 없음. 아직 옮기기 전(Signal, WaitGap)인 차선 변경은 취소, 옮기는 중(Execute)이면 끝까지 | 늘 1 |
| 1 | change_left | 다음 결정까지 왼쪽을 원함. 상태기계가 Signal 3 s → WaitGap → 실행기가 간격이 비면 옮김 → Done. 하나를 끝내려면 같은 쪽을 이어서 골라야 함. 옮기기가 끝나 새 차로를 따라가고 레버가 꺼진 뒤에도 고르고 있으면 그쪽으로 한 번 더 바꿈(깜빡이 3 s부터, P1-1). 차로 하나만 넘어가려면 옮기기 시작한 뒤 keep | 아래 |
| 2 | change_right | 같음, 오른쪽 | 아래 |
| 3 | speed_up | 설정 속도 +5 km/h(상한까지). 원하는 쪽 없음으로 봄 | 상한 미만 |
| 4 | speed_down | −5 km/h(40까지). 같음 | 최소 초과 |
| 5 | gap_shorter | 시간 간격 −0.3 s(1.0까지). 같음 | 최소 초과 |
| 6 | gap_longer | +0.3 s(3.0까지). 같음 | 최대 미만 |

- **차선 변경의 마스크:** 상태기계가 이미 그쪽으로 옮기는 중(Execute)이면 1. 아니면 그쪽 차로가 있고, 상태기계나 실행기가 반대쪽으로 옮기는 중이 아니고, 정지가 걸린 지점이 80 m(`signal_no_change_m`) 안에 없고, 그쪽 간격이 비었거나(`gap_problem`) 상태기계가 그쪽으로 Signal·WaitGap 중일 때 1입니다. 시작은 간격이 빌 때만, 시작한 뒤에는 간격이 막혀도 계속 원할 수 있습니다. 다만 WaitGap에 10 s(`wait_max_s`) 넘게 있으면 그쪽은 0입니다(기다림의 한계, docs/38).
- **한 구현:** 마스크와 관측은 planner의 `ros2/src/ets2_autonomy/src/planning/policy_io.hpp`(`action_mask`, `observe`)를 그대로 부릅니다. 시뮬레이터는 `World`, `Context`, `ObservationExtras`만 채웁니다. 게임과 시뮬레이터가 같은 입력에 같은 값을 냅니다.
- **상한:** 설정 속도의 상한은 min(`set_speed_max_kmh` 100, 제한속도 × 1.09 − 0.3 m/s)입니다(`drive_speed`의 `speed_limit_tolerance`·`speed_limit_margin_mps`). reset에서 설정 속도도 이 안으로 맞춥니다.
- **`lane` 행동 집합:** 시나리오 필드 `lane_only=1`(Python `action_set="lane"`)이면 3–6번의 마스크가 늘 0입니다.
- 마스크된 행동을 넣어도 그대로 실행기에 넘어갑니다. 실행기는 게임에서처럼 기다리거나 거절합니다.
- 바뀐 점(2026-12-01): 예전의 "한 번 요청하고 10 s 안에 시작하지 않으면 버림"(`lane_change_wait_s`)은 없어졌습니다.

### 관측 (계약 C2)

길이 118의 float32이고 [docs/38](../../docs/38_policy_contract.md)의 표 그대로입니다. 구현은 planner의 `planning/policy_io.hpp`이고 `src/observation.hpp`는 그 이름들을 `sim::`으로 가져오기만 합니다.

| 칸 | 내용 |
|---|---|
| 0–2 | 속도 /25, 설정 속도(18칸의 상한으로 자름) /25 (m/s), 시간 간격 /3 s |
| 3–4 | 차로 번호 /3(0 맨 오른쪽), 차로 수 /4 |
| 5–6 | 왼쪽·오른쪽 차로 있음 |
| 7–8 | 실행기의 차선 변경 진행 쪽, 대기 중인 요청 쪽(−1 왼쪽, 1 오른쪽) |
| 9–14 | 상태기계 상태 one-hot(Idle, Signal, WaitGap, Execute, Done, Abort) |
| 15 | 상태기계의 쪽 |
| 16 | 따라가는 차로에서의 횡오프셋 /4.5 m |
| 17–18 | 제한속도 /25, 설정 속도 상한 /25 (m/s) |
| 19–20 | 경로가 원하는 쪽, 그 지점까지 거리 /1500 m(없으면 1). 합성 도로에는 경로가 없어 0과 1 |
| 21 | 따라가는 차로 끝까지 거리 /1000 m(1000 m 안에 없으면 1). 합성 도로는 도로 끝이고 에피소드가 그 전에 끝나 늘 1 |
| 22–23 | 정지가 걸려 있음, 그 정지선까지 /250 m(없으면 1). 합성 도로에는 정지가 없어 0과 1 |
| 24–27 | 앞차: 있음, 간격(범퍼 사이) /100 m, 상대 속도 /10 m/s, 1/TTC(0–2) |
| 28–117 | 차로 3개(따라가는 차로, 왼쪽, 오른쪽) × (앞 3대, 뒤 3대), 칸마다 5개: 있음, 그 차로에서의 상대 호 길이(상자 중심) /100 m, 상대 속도 /10 m/s, 길이 /20 m, 트레일러 여부 |

- 세미트레일러는 상자 두 개라 두 칸을 씁니다. 없는 차로와 빈 칸은 0입니다.
- 19–23은 `World.route`와 `Context::stop_in_force()`에서 읽으므로, 시뮬레이터가 경로나 정지를 갖게 되면 같은 코드로 채워집니다.

### 보상과 끝

- 결정마다: 진행 − 0.1 × 이번에 시작한 차선 변경 수 − 앞차 TTC가 2 s 미만인 시간 × (2 − TTC)/2 − 0.15 × 오른쪽 차로 유지 위반 시간 − 0.02 × 깜빡이만 켜 있던 시간 − 0.01 × 속도·간격 행동.
- **진행:** 따라가는 차로 중심을 따라 간 거리(합류 기준선 위, 결정 동안)를 제한속도로 같은 시간 간 거리로 나눈 값, 최대 1입니다. 제한속도가 없으면 상한으로 나눕니다. 예전에는 기준선(맨 오른쪽 차로 중심)의 호 길이를 25 m/s로 나눴고, 왼쪽 곡선의 안쪽 차로에서 크게 잡혔습니다. `metrics`의 거리도 같은 차로 중심 거리입니다.
- **깜빡이 비용(`signal_cost` 0.02/s):** 깜빡이가 켜 있고 실행기가 아직 옮기지 않는(Signal, WaitGap) 시간입니다. 차선 변경 하나에 최소 3 s라 0.06이고, 시작하지 않을 깜빡이를 켰다 껐다 하는 것을 막습니다. `metrics`의 `signal_idle_s`입니다.
- **설정 비용(`setting_cost` 0.01):** 속도·간격 행동 하나마다입니다. 값이 바뀌지 않는 반복을 막습니다.
- **오른쪽 차로 유지:** 맨 오른쪽 차로가 아닌 동안, 오른쪽 차로의 간격이 비어 있고(`planning::gap_problem`) 그 차로에서 트럭 기준점보다 앞 150 m 안(상자 중심의 그 차로 호 길이)에 트럭보다 느린 차가 없으면 1초에 `keep_right_cost`(기본 0.15, 예전 0.05)만큼 뺍니다. 0.15로 정한 이유: 이 벌점이 붙는 때는 오른쪽 차로가 비고 빠르므로 왼쪽에 있어 얻는 진행이 없습니다. 돌아가는 차선 변경 비용 0.1 + 깜빡이 0.06을 1–2초 안에 되찾는 크기이고, 시속 16 km 느린 트럭 뒤에 갇힐 때 잃는 진행(약 0.2/s)보다 작아 추월의 이득을 덮지 않습니다. planner와 같은 10 Hz로 보고, 차선 변경 중에는 보지 않습니다. 범위는 `keep_right_clear_m`(기본 150)입니다. 맨 오른쪽 차로 밖에 있던 시간은 `metrics`의 `out_of_right_s`, 벌점이 붙은 시간은 `keep_right_s`입니다.
- 충돌(자차 견인차·트레일러 상자와 교통 상자의 겹침) 또는 도로 이탈(견인차 앞이나 트레일러 뒤가 도로 가장자리에서 0.5 m 넘게 나감): −10, `terminated`.
- 10분(`episode_s`) 또는 도로 끝 근처: `truncated`.
- 가중치는 시나리오 필드(`progress_weight`, `lane_change_cost`, `ttc_limit_s`, `ttc_weight`, `terminal_penalty`, `keep_right_cost`, `keep_right_clear_m`)입니다.

### 도메인 무작위화

`randomize=1`이면 `reset`이 에피소드마다 시드로 아래 값을 뽑아 시나리오 값을 덮습니다(`sim.hpp`의 `Randomization`, `randomized()`). 기본은 꺼짐이고, 꺼져 있으면 지금과 같은 동작입니다(무작위화는 도로·교통과 다른 난수열을 씀).

| 항목 | 범위(기본) | 필드 |
|---|---|---|
| 교통 밀도 | 4–18대/km/차로 | `dr_density_per_km_lane_min/_max` |
| 트럭 비율 | 0.15–0.5 | `dr_truck_share_min/_max` |
| 승용차 희망 속도 | 아래 끝 90–110 km/h, 폭 20–40 km/h | `dr_car_v0_low_kmh_*`, `dr_car_v0_width_kmh_*` |
| 트럭 희망 속도 | 아래 끝 65–75 km/h, 폭 10–20 km/h | `dr_truck_v0_low_kmh_*`, `dr_truck_v0_width_kmh_*` |
| 차량 길이 | 승용차·견인차·트레일러 길이 범위에 0.9–1.1배 | `dr_length_scale_*` |
| 자차 질량 | 15–40 t, MPC의 사전값은 질량 × (1 ± 0.2) | `dr_ego_mass_kg_*`, `dr_mass_prior_error` |
| 시작 시간 간격 | 1.0–2.2 s(0.3 s 단위로 맞춤) | `dr_time_gap_s_*` |

- 승합차 비율 0.05–0.3(`dr_van_share_*`)도 뽑습니다. 트럭 희망 속도의 폭 범위는 기록에 맞춰 10–20에서 6–14 km/h로 줄였습니다.
- 질량이 있으면(`ego_mass_kg` > 0) 플랜트 가속도가 `ego_power_w`(기본 330 kW)/(질량 × 속도, 속도는 5 m/s 이상)로 제한되고 `ego_mass_prior_kg`가 ACC MPC의 `mass_prior_kg`로 갑니다. 0이면 지금처럼 제한 없음과 모르는 사전값입니다.
- 교통 범위는 무작위화 없이도 필드로 바꿀 수 있습니다: `car_v0_min_kmh`, `car_v0_max_kmh`, `truck_v0_min_kmh`, `truck_v0_max_kmh`, `car_length_min_m`·`_max_m`, `tractor_length_min_m`·`_max_m`, `trailer_length_min_m`·`_max_m`.
- 범위는 근거 없이 정한 첫 값입니다 △. 게임 기록(G1)에 맞춰 다시 정해야 합니다.

## 파일

| 파일 | 내용 |
|---|---|
| `src/road.*` | 기준선, Frenet 변환, `LanePath` 창 |
| `src/traffic.*` | IDM·MOBIL 교통, 상자 생성 |
| `src/sim.*` | 자차, 실행기, `World`, planner tick, 보상 |
| `src/observation.*` | 관측 벡터 |
| `src/sim_capi.cpp` | C ABI(`ets2sim.dll`) |
| `src/baseline_main.cpp` | 기준선 실행기 |
| `tests/sim_test.cpp` | C++ 시험(ctest 이름 = 함수 이름). P3-4에서 더한 것: `TeacherActionFromTree`, `KeepRightReward`, `IdmMobilKeepsRightAndPasses`, `DomainRandomization`. 계약 C2에서 더한 것: `ObservationLayout`(118칸을 칸마다), `SustainedLaneChange`, `MaskRule` |
| `python/ets2sim.py`, `python/test_ets2sim.py` | ctypes 래퍼와 그 시험 |

## 빠진 것

- 경로 출구 event(`World.route`), 제한속도 변화, 곡선 속도(`curve_speed.hpp`: 이 도로의 곡선은 너무 완만해 걸리지 않음), 차로 끝(provider 파일 끝을 정지 차량으로 보는 규칙), 합류·분기 차로, 신호.
- 교통 모델을 고속도로 기록에 맞추기(첫 기록은 밤 도시 6.5분이라 고속도로 속도·차선 변경 빈도·밀도를 말해 주지 않음), 추월 금지(오른쪽 추월) 규칙.

# 실제 지도 시뮬레이터 (P3-3a, 2026-12-01, 1단계)

실제 지도의 한 구역(계약 C1 차로 그래프, [docs/37](../../docs/37_lane_graph_file.md))에서 AI 교통과 자차를 닫힌 루프로 돌립니다. 시내(교차로, 신호, 양보, 정지 표지판, 목적지)의 판단을 게임 없이 시험하고, 학습 플래너의 자료(장면과 자차가 실제로 달린 앞 8초 궤적)를 만드는 것이 목적입니다. 위의 합성 고속도로 시뮬레이터와 Python 바인딩은 그대로이고, 새 기능은 새 소스(`src/city/`)와 새 대상(`ets2sim_city`, `sim_city`, `city_test`)입니다.

## 구조

```
C1 차로 그래프(provider --export-lane-graph) ─┐
교차로 덤프(provider --dump-junction)        ├─ Graph: 차로·연결·신호 키, 곡선 우선권, 충돌 지점
기록의 신호 시간표(city_signal_plans.py)      ┘        │
                                                      ▼
            AI 교통(city_traffic): 경로 고르기 + IDM + 신호·우선권·간격 수용 + 경로 앞 점유 검사
                                                      │ 상자(교통 GT 형식)
자차 위치 0.5 s마다 ──▶ provider --follow --snapshot - ──▶ 차로 파일(.left/.right, 모든 event)
      ▲                                                       │ 1초마다(planner_node와 같은 읽기)
      │                                     planning::Context + config/behavior.xml (10 Hz)
      │                                                       │ 정지 지점, 깜빡이 요청
      │                               drive_speed 횡방향 사슬(50 Hz, S36): 쓰는 차로(0.25 s마다 세 파일),
      │                               깜빡이 레버 누름, 깜빡이 차선 변경, 교차로 회전, LCC 상태·합류,
      │                               생성된 LCC MPC, VirtualEps ─▶ 상대 조향 입력
      │                                                       │
      └── 측정 플랜트(조향 1차 + 굴절차) ◀── drive_speed 종방향 사슬(50 Hz): 제한속도, 곡선 속도, 교차로 상한,
                                   차로 끝·정지 지점 가상 앞차, 제한속도 예고, 앞차 선택, 생성된 ACC MPC
```

- **자차의 차로 파일은 provider가 씁니다.** 게임과 같은 코드(`map_lane_provider`의 follow)가 자차 위치로 차로 파일을 만들고, planner는 그 파일을 `planner_node.cpp`와 같은 방식으로 읽습니다(신호·차단기·교차로·충돌 지점·제한속도·정지/양보 표지판 event 전부). `apps/replay`와 같은 stdin snapshot 방식이고, 시뮬레이터가 답을 받을 때까지 기다리므로 실시간보다 빨리 돌아도 결과가 같습니다. C1 그래프와 차로 파일은 같은 provider 규칙으로 만든 것이라 선이 cm 단위로 같습니다(docs/37).
- **planner**: 저장소의 행동 트리를 그대로 돌립니다. 런처의 "교통 규칙" 스위치처럼 정지 종류 전부(신호, 차단기, 목적지, 교차로 양보, 정지 표지판), 교차로 회전 깜빡이, 양보의 교차로 속도 상한을 켭니다. 추월은 런처 기본값처럼 `confirm`(제안만)이고, `--overtake auto`이면 추월과 오른쪽 차로 복귀를 스스로 합니다(S36부터 차선 변경을 실행함).
- **자차 종방향**: `gt_drive_node.cpp`의 순서 그대로입니다. 플랜트는 합성 시뮬레이터와 같은 0.4 s 지연 질점이고, 2 m/s 아래와 HOLD에서는 `longitudinal_test.cpp`의 저속 모형(페달 출력, 기어 크리프)을 씁니다. 기어와 엔진 회전수는 속도로 정합니다(약 2.2 m/s마다 한 단).
- **자차 횡방향**(S36, `--lateral drive`가 기본): 아래 "횡방향 사슬과 표본 v2"를 봅니다. `gt_drive_node.cpp`의 횡방향 사슬을 같은 순서로 돌려 측정 플랜트(조향 1차, 굴절차 운동학)를 몹니다. S36 전 모형(구동축이 따라가는 차로 위 `LanePath::local`을 정확히 따라가고 트레일러는 `sim.cpp`의 연결각 모형)은 `--lateral snap`으로 남겼습니다.
- **AI 교통**: 차로 끝마다 다음 차로를 고르고(직진 3배 가중), IDM으로 앞차를 따릅니다. 교차로 진입선 앞에서 신호(적색·적색 뒤 황색은 섬, 황색은 3 m/s² 안에 설 수 있으면 섬)와 우선권을 봅니다. 우선권은 서술자의 `PriorityModifier`(planner의 충돌 event와 같은 값)이고, 우리 차로의 충돌 지점마다 우선권이 높은(같으면 먼저 오는) 흐름의 차(AI와 자차)를 그 구역에 들어가고 나오는 시각으로 계산해 앞뒤 1.5 s 안에 겹치면 기다립니다. 우선권이 낮은 흐름이라도 이미 교차로 안에 있거나 설 수 없을 만큼 빠른 차(2.5 m/s² 초과)에게는 양보합니다. 25 s 넘게 기다리면 갑니다. 경로 앞 30 m 안에서 방향이 45° 안인 상자(다른 차로의 차, 자차의 트레일러)도 앞차로 봅니다. 그래프의 `entries`에서 생기고(포아송, 경로 차로 시간당 420대, 곁가지 180대, 앞이 비었을 때만) 끝 차로에서 사라집니다. 승용차(3.9–4.9 m), 승합차(15%), 버스·단차 트럭(5%, 10–12 m)이고, 희망 속도는 50 km/h × 0.9–1.1입니다(C1에 제한속도가 없음).
- **충돌 지점**: 덤프의 교차 레코드(교차·합쳐짐·같은 흐름 교차)를 C1 차로에 투영하고, 레코드가 없는 차로 쌍은 기하(선이 교차, 끝점 공유)로 더합니다. 덤프가 없으면 기하만 쓰고 우선권은 회전으로 추정합니다(직진 12, 우회전 11, 좌회전 10; 곁가지는 6, 5, 4).
- **신호**: 게임처럼 신호마다 녹색·황색·적색·적색 뒤 황색 길이, 주기, 시작 차이가 있고 위치는 `(공통 시각 + 시작 차이) mod 주기`입니다([docs/34](../../docs/34_game_traffic_state.md)). 기록에서 본 신호는 그 시간표(`city_signal_plans.py`), 나머지는 기록에서 가장 흔한 쌍(Minor 16/3/32/1 s, Major 24/3/24/1 s, 주기 52 s, Major 시작 차이 30 s)입니다. 교차로마다 공통 시각의 원점을 시드로 뽑습니다. planner에는 그래프의 모든 신호가 SemaphoreState 항목으로 갑니다.
- **player_blocked**(C1, 2026-12-01): 플레이어 트럭만 막는 건물이 가로지르는 차로입니다. AI는 지나가고, 시뮬레이터가 그래프 위에 만드는 자차의 경로(목적지 선, AI가 보는 자차 계획)는 이 차로를 피합니다. 자차 자신은 provider의 차로를 따르므로 provider가 피합니다. 칸이 없는 옛 파일은 막힘 없음으로 읽습니다.

## 돌리는 법

provider는 `apps/replay/out/provider`의 빌드(main)를 `apps/sim/out/provider`로 복사해 씁니다(provider가 빌드 폴더에 캐시를 쓰므로 따로 둠). 게임 압축 파일은 읽기만 합니다.

```powershell
# 빌드와 시험(자기 빌드 폴더)
pixi run cmake -S apps/sim -B apps/sim/build-s36 -G Ninja -DCMAKE_BUILD_TYPE=Release
pixi run cmake --build apps/sim/build-s36 -j 2
pixi run ctest --test-dir apps/sim/build-s36          # 기존 18개 + City 16개 (S42부터 + StripTools; BaselineTenMinutes는 ETS2_SLOW_TESTS=1일 때만)

# 지도 구역 하나: C1 그래프(약 10 s)와 그 교차로 prefab 덤프(약 2분, 한 번만)
$G = 'D:\SteamLibrary\steamapps\common\Euro Truck Simulator 2'
research/tools/dotnet10/dotnet.exe apps/sim/out/provider/map_lane_provider.dll --game $G --export-lane-graph --from 7084.25,18881.0,-156.75 --distance-m 2500 --out apps/sim/out/maps/de-city-2500.json
# 그래프의 junction 차로 item(uid)을 쉼표로 이어 줍니다
research/tools/dotnet10/dotnet.exe apps/sim/out/provider/map_lane_provider.dll --game $G --dump-junction <uid,uid,...> > apps/sim/out/maps/de-city-2500.junctions.json
# 기록의 신호 시간표
apps/learn/.venv/Scripts/python apps/sim/python/city_signal_plans.py bridge/recordings/20261201-010731-6e11b4e7/bag apps/sim/out/maps/drive1.signals.json

# 에피소드 하나와 그림
pixi run apps/sim/build-s36/sim_city.exe --graph apps/sim/out/maps/de-city-2500.json --junctions apps/sim/out/maps/de-city-2500.junctions.json --signals apps/sim/out/maps/drive1.signals.json --provider apps/sim/out/provider/map_lane_provider.dll --game $G --out apps/sim/out/de-city-seed1 --seed 1
apps/learn/.venv/Scripts/python apps/sim/python/city_render.py apps/sim/out/de-city-seed1 --graph apps/sim/out/maps/de-city-2500.json
```

| `sim_city` 옵션 | 기본값 | 뜻 |
|---|---|---|
| `--graph`, `--junctions`, `--signals` | — | C1 그래프, 그 prefab 덤프(없으면 기하와 추정), 신호 시간표(없으면 기본값) |
| `--provider`, `--game`, `--dotnet` | —, `ETS2_DIR`, `research/tools/dotnet10/dotnet.exe` | provider DLL, 게임 폴더, .NET |
| `--lane-file` | — | provider 대신 고정 차로 파일(시험용) |
| `--out` | — | 출력 폴더. provider의 차로 파일은 `<out>/work/lane` |
| `--seconds`, `--seed` | 900, 1 | 에피소드 길이, 시드(교통, 신호 원점) |
| `--start x,y,heading`, `--goal x,y`, `--goal-back`, `--no-goal` | 그래프의 시작, 띠 끝 60 m 전 | 출발, 목적지(planner의 경로 끝) |
| `--set-speed`, `--start-speed` | 60, 30 km/h | ACC 설정 속도(제한속도가 덮음), 시작 속도 |
| `--density`, `--spawn-route`, `--spawn-branch`, `--ai-speed`, `--no-traffic` | 10/km, 420/h, 180/h, 50 km/h | AI 교통 |
| `--virtual-lead-range` | 0 | 0보다 크면 차로 끝·정지 지점 가상 앞차를 이 거리 안에서만 더 줌(P3-3a의 우회). 0이면 `drive_speed`의 규칙(`control/acc_leads.hpp`)만 씀 |
| `--no-taps` | 켜짐 | HOLD에서 운전자의 가속 페달 누름 흉내를 끔 |
| `--no-samples`, `--log-radius` | 켜짐, 160 m | 학습 표본, 기록에 넣는 AI 범위 |
| `--lateral` | `drive` | 자차 횡방향: `drive`(S36, `drive_speed`의 횡방향 사슬과 측정 플랜트), `snap`(S36 전: 차로 위에 고정) |
| `--junction-paths` | 꺼짐 | `drive_speed`의 크게 돌기(`junction_paths`, 런처의 시험 스위치). 켜면 provider가 장면 파일(반경 180 m)도 씀 |
| `--overtake` | `confirm` | planner의 `overtake_policy`. `auto`면 추월과 오른쪽 차로 복귀를 실행함(`drive`만) |
| `--lane-departure-s` | 1 | 움직이는데 LCC가 이만큼 조향하지 않으면 끝냄(`lane_departure`) |
| `--route` | — | provider follow에 넘기는 경로 파일(`--route`). walker가 경로 위 prefab에서 경로의 출구를 고르고, 지금 차로로 그 출구에 못 가면 `route_lane_mismatch`를 내서 planner가 차선을 바꿈(아래 "경로 띠와 병렬 배치") |
| `--max-standing-s` | 0 | 0보다 크면 이만큼 서 있으면 끝냄(`standing`, S42). 교차로 안에서 막힌 AI 줄 뒤에서 서 있는 표본이 배치를 채우지 않게 함 |
| `--sample-every`, `--future-step`, `--future-s`, `--past-step`, `--past-s` | 0.5, 0.1, 8, 0.5, 1 s | 표본 간격, 앞 궤적 간격과 길이, 물체 과거 간격과 길이(C7 v2) |
| `--map-name`, `--commit` | 그래프 파일 이름, `git rev-parse HEAD` | `samples.meta.json`의 `map`, `commit` |

## 출력

| 파일 | 내용 |
|---|---|
| `metrics.json` | 끝난 이유(`arrived`, `collision`, `passed_destination`, `left_strip`, `stuck`: 운전자 누름 5번에도 출발하지 못함, `lane_end`, `lane_departure`: 움직이는데 LCC가 1 s 넘게 조향하지 않음, `standing`: `--max-standing-s`보다 오래 서 있음, `timeout`), 걸린 시간, 진행 거리, 평균·최고 속도, 충돌, 적색 통과(앞범퍼가 적색 신호의 정지선을 넘음), 정지 목록(시각, 위치, 길이, 이유: 신호·교차로 양보·정지 표지판·목적지·차단기·앞차·차로 끝), ACC 비상 제동 진입, 운전자 누름(`driver_taps`), `drive_speed`가 스스로 준 재출발 입력(`stack_resumes`, `acc_leads.hpp`의 `HoldRelease`), 막혔을 출발(`launch_blocks`), AI 수·강제 진입·AI끼리 겹침, 단계별 비용(`lateral`, 그 가운데 `lcc_mpc`, `junction_turns`), 실시간 대비 속도, 횡방향 지표(`lateral`: 아래 "횡방향 사슬과 표본 v2"), 쓴 표본 수 |
| `episode.jsonl` | 0.2 s마다 자차(위치, 방향, 속도, 가속도, 연결각), planner 정지(이유, 거리), 깜빡이 레버, `lat`(`drive`: 적용 조향, 쓰는 차로에서의 횡 위치, 그 자리의 합류 경로 횡 위치, LCC 상태 0 꺼짐·1 조향·3 찾는 중, 차로 파일 0 따르는 파일·−1/1 옆, 진행 중 차선 변경, LCC MPC 상태), ACC 앞차와 모드, AI 상자(차로, 대기 이유), 신호 상태 |
| `decisions.jsonl` | planner 판단 문구가 바뀔 때, 정지가 끝날 때, 적색 통과, `drive_speed`의 재출발 입력(`acc resume`, 이유), 운전자 누름(`driver tap`), LCC 상태 바뀜(`lcc`), 차선 변경(`lane change waits`·`start`·`done`·`interrupted`, 요청 철회), 크게 돌기 기록(`junction turn`), 차로 이탈(`lane departure`) |
| `samples.jsonl` | 학습 표본, 계약 C7 v2([docs/42](../../docs/42_trajectory_yard_sample_contracts.md)): 0.5 s마다 자차 좌표계(구동축 원점, x 앞, y 왼쪽)의 장면(아래 "횡방향 사슬과 표본 v2")과 자차가 실제로 달린 앞 8초 궤적(0.1 s마다 x, y, 방향, 속도, 연결각) |
| `samples.meta.json` | 표본의 지도 이름, 시드, 커밋(`commit_dirty`: 추적 파일에 고친 것이 있었음, 계약에 없는 칸), 간격, 교사(행동 트리 SHA-256, planner 스위치), 횡방향 모형 설명 |
| `overview.png`, `timeline.png`, `frames/NNNN.png` | `city_render.py`: 구역 전체의 자차 경로(속도 색)와 정지 표시, 속도와 정지 이유의 시간표, 자차 중심 140 m 그림 |

## 돌려 본 결과 (2026-12-01, 시드 1–4, `apps/sim/out/batch`)

두 구역: `de-city-2500`(첫 주행의 독일 도시 본선 2.5 km, 신호 23개, `--from 7084.25,18881.0,-156.75`)과 `de-start`(첫 주행 출발점부터 870 m, 신호·양보 표지판·정지 표지판 교차로, `--from 7306.35,18705.9,112.27`). 덤프, 첫 주행의 신호 시간표, 설정 속도 60 km/h.

| 구역, 시드 | 끝 | 시각 | 거리 | 정지(이유) | 실시간 대비 |
|---|---|---|---|---|---|
| de-city 1 | 도착 | 320 s | 2,446 m | 신호 3, 앞차 1, 목적지 1 | 21.4배 |
| de-city 2 | 도착 | 186 s | 2,446 m | 목적지 1 | 18.4배 |
| de-city 3 | 도착 | 269 s | 2,446 m | 신호 2, 목적지 1 | 20.8배 |
| de-city 4 | 목적지 지나침 | 230 s | 2,467 m | 신호 1 | 21.4배 |
| de-start 1 | 충돌 | 40 s | 300 m | — | 26.2배 |
| de-start 2 | 충돌 | 65 s | 299 m | 신호 1 | 24.7배 |
| de-start 3 | 출발 못함 | 82 s | 496 m | 신호 1 | 26.2배 |
| de-start 4 | 시간 끝 | 900 s | 730 m | 신호 1, 정지 표지판 1, 앞차 3 | 14.4배 |

- 실시간 대비 속도는 provider의 첫 지도 열기(6.6–8.9 s)를 뺀 값입니다. 비용의 가장 큰 몫은 생성된 ACC MPC(20 Hz)와 그 밖의 `drive_speed` 사슬(곡선 속도 700 m 앞까지 5 m마다, 앞차 투영)이고, provider 답은 호출당 약 1.5 ms입니다. AI가 많아지면(de-start 4, 260대) 교통이 가장 큽니다.
- 적색 통과 0, 정지선 넘음 0. 충돌 둘과 목적지 지나침, 출발 못함은 아래 "찾은 것"입니다. de-start 4는 AI 줄이 prefab `4cd14de42d66a369` 안까지 밀려 서로 막혔고(강제 진입 89, AI끼리 겹침 46) 자차는 그 뒤에서 690 s 기다렸습니다. AI 모형에 "교차로 안에서 서지 않기" 규칙이 없기 때문입니다.

## P1-12 뒤 (2026-12-01, `--virtual-lead-range 0`, `apps/sim/out/p112-before`, `p112-final`)

아래 "찾은 것"을 `drive_speed`와 planner에서 고친 뒤 같은 두 구역, 같은 시드를 우회 없이(`drive_speed`와 같은 0) 돌렸습니다. 고친 규칙은 저장소 헤더(`control/acc_leads.hpp`, `planning/junction_yield.hpp`, `planning/signal_stop.hpp`, `planning/behavior.hpp`)에 있고 `drive_speed`와 이 시뮬레이터가 같은 코드를 부릅니다.

| 구역, 시드 | 전: 끝, 시각, 거리 | 후: 끝, 시각, 거리 | 후: 정지(이유) | 후: `drive_speed` 재출발 |
|---|---|---|---|---|
| de-city 1 | 출발 못함 140 s, 1,024 m | 도착 323 s, 2,446 m | 신호 2, 앞차 2, 목적지 1 | 4 |
| de-city 2 | 도착 186 s | 도착 184 s | 목적지 1 | 0 |
| de-city 3 | 출발 못함 52 s, 187 m | 도착 266 s | 신호 2, 목적지 1 | 2 |
| de-city 4 | 출발 못함 55 s, 187 m | 도착 224 s | 신호 1, 목적지 1 | 1 |
| de-start 1 | 충돌 40 s, 300 m | 충돌 223 s, 775 m | 신호 1, 정지 표지판 1, 앞차 2 | 3 |
| de-start 2 | 충돌 65 s, 299 m | 도착 214 s, 809 m | 신호 2, 정지 표지판 1, 앞차 1, 목적지 1 | 4 |
| de-start 3 | 출발 못함 82 s, 496 m | 시간 끝 900 s, 792 m | 신호 2, 정지 표지판 1, 앞차 2 | 4 |
| de-start 4 | 시간 끝 900 s, 730 m | 도착 155 s, 805 m | 정지 표지판 1, 앞차 3 | 3 |

- 운전자 누름: 전 0–7번(합 30, 반응 시간 없는 옛 흉내), 후 모두 0. `launch_blocks` 0.
- 후의 충돌 하나(de-start 1, 223 s): 트럭이 신호 줄에서 앞차 뒤에 섰는데 트레일러가 prefab `4cd14de42d66a369` 안에 걸쳐 있었고, 비스듬히 가로지르던 AI가 서 있는 트레일러를 받았습니다. AI는 경로 앞 45° 안의 상자만 앞차로 보고, planner에는 "교차로 안에 서지 않기" 규칙이 없습니다(아래 "찾은 것").
- 후의 적색 통과 둘(de-start 2 109.7 s, de-start 3 136.1 s): 황색에서 "can stop"(필요 감속 1.3–1.6 m/s²)으로 정한 정지선을 생성된 ACC가 2.4–2.8 m 넘겼습니다(아래 "찾은 것").
- 시간 끝(de-start 3): AI 줄이 prefab `4cd14de42d66a369` 안에서 서로 막혔고(AI끼리 겹침 42, 강제 진입 89) 트럭은 3.2 m 앞에 700 s 동안 움직이지 않은 AI 뒤에서 바르게 섰습니다. planner는 그동안에도 신호 주기마다 판단을 냈습니다.
- 이 표의 후는 AI 생성 규칙(`TrafficParams::spawn_clear_m`, 아래)을 바꾼 뒤입니다. 생성 규칙을 바꾸기 전(`p112-after2`)에는 de-start 1·2의 충돌 상대가 트럭 26–30 m 앞 교차로 안에 충돌 2.6–3.4 s 전에 생겨났습니다(고치기 전과 P3-3a 배치에서도 같은 차, 같은 시각).

## 찾은 것 (게임 스택, 게임에서는 확인하지 않음 △)

P1-12에서 고친 것(`control/acc_leads.hpp`의 머리말과 docs의 P1-12 기록): 아래 첫 셋과 넷째의 planner 쪽. 넷째의 provider 쪽은 P1-11입니다.

- **먼 가상 앞차 때문에 다시 출발하지 못함** △: 생성된 ACC는 GO 상태에서 서 있는 앞차(`lead_valid`, 속도 0.5 m/s 미만)가 있고 트럭이 1 m/s 아래면 거리와 상관없이 STOP으로 돌아갑니다(`apps/control/matlab/acc/generated/ACC_Controller.cpp`의 GO 상태). `drive_speed`는 차로 끝을 늘 서 있는 가상 앞차로 주고(`gt_drive_node.cpp`의 `lane_end_lead`, 600–1000 m 앞), 목적지 정지는 2 km 안에서 늘 걸려 있습니다. 그래서 신호에서 완전히 선 뒤 정지가 풀려 재출발 입력이 와도 다시 섭니다. 시뮬레이터는 이 두 가상 앞차를 250 m 안에서만 주고(`--virtual-lead-range`), 그 덕에 출발할 수 있었던 횟수를 `launch_blocks`로 셉니다. 250 m 안의 정지선으로 다가가는 출발은 시뮬레이터에서도 막힙니다: 신호에서 선 뒤 녹색이 되자 가장 가까운 정지가 17 m 앞 정지 표지판 선으로 바뀌었고, 운전자 누름을 208번 해도 GO에서 STOP으로 돌아가 900 s 동안 서 있었습니다(`de-start` 시드 3, 52.7 s부터). 이제 이런 경우는 누름 5번 뒤 `stuck`으로 끝냅니다.
- **정지가 더 먼 정지로 바뀌면 재출발 입력이 없음** △: `StopPointState`는 정지가 취소될 때만 0.3 s 재출발 입력을 줍니다(`control/stop_point.hpp`의 `receive`). 신호가 녹색이 되어 가장 가까운 정지가 목적지(수백 m 앞)로 바뀌면 취소가 아니므로 HOLD에 남습니다. 시뮬레이터에서는 운전자 누름 흉내가 풀고 `driver_taps`로 셉니다.
- **움직이는 앞차가 정지 지점을 가림** △: ACC는 가장 가까운 앞차 하나만 봅니다(`select_lead`). 앞차가 목적지 정지선을 지나가는 순간 서 있는 가상 앞차가 몇 m 앞에 나타나 비상 제동(5.4 m/s²)으로도 서지 못하고 지나칩니다(`de-city` 시드 4, 224–228 s: 정지선 26 m 앞에서 15 m/s로 앞차를 따르다 정지선을 넘음. 처음 돌렸을 때는 그대로 13.5 km를 더 달려 이제 정지선을 20 m 넘으면 `passed_destination`으로 끝냄). 신호에서는 앞차도 서므로 드물고, 앞차와 상관없는 정지(목적지, 우리만 서는 양보·정지 표지판)에서 생깁니다.
- **합쳐짐 묶음의 접근선이 실제 합류점 전에서 끝남**: prefab `4cd14de47826a1d4`(첫 주행 출발 근처, 우리 쪽 양보 표지판)의 합쳐짐 묶음은 두 지점을 한 묶음으로 갖습니다(곡선 4·37은 끝점 (7104.95, 18838.46), 곡선 20·38은 곡선 31의 시작 (7109.89, 18844.08)). 차로 파일의 충돌 event는 곡선 38·20 흐름의 접근선을 실제 합류점 7.5 m 앞(곡선 31 시작)에서 끝내고, planner는 그 너머를 곧게 20 m 늘려 봅니다. 곡선 31을 따라 도는 차는 그 선에서 벗어나 planner가 "go (clear)"로 판단했고, 우선권 11인 그 차가 우선권 9인 트럭 앞에 합류해 트럭이 뒤에서 받았습니다(`de-start` 시드 1·2, 40 s·65 s). provider의 접근선을 다음 곡선으로 잇거나 planner가 묶음을 지점별로 나눠 보아야 합니다. P1-12 정정: 접근선이 끊긴 것은 맞지만(planner가 이제 충돌 지점까지 잇습니다), 시드 1·2의 충돌 상대는 띠 가장자리인 이 prefab 안의 진입 차로(곡선 0, 22)에서 충돌 2.6–3.4 s 전에 생겨난 AI였습니다. 트럭은 그 전에 이미 정지 위치를 지나 있었습니다. 이제 자차 150 m 안의 진입 차로에서는 AI가 생기지 않습니다(`spawn_clear_m`).
- **정지 지점 바로 앞에서 기어가면 "too close to stop"**(P1-12에서 찾고 고침): 정지 규칙(신호, 양보, 정지 표지판)의 필요 감속은 정지 위치 2 m 앞까지 v²/(2d)였고, 그 2 m 안에서 0.1 m/s 넘게 움직이면 무한대였습니다. 정지 표지판에서 0.19 m/s로 기어가며 양보 판단으로 넘어간 트럭이 우선권 차가 오는데 "go (too close to stop)"로 가서 받혔습니다(de-start 4, 162.7 s). 이제 1 m/s 아래에서는 정지 위치 자체까지로 잽니다(`planning/signal_stop.hpp`의 `stop_decel_mps2`).
- **늦게 생긴 정지선을 ACC가 넘김** △(P1-12에서 찾음, 고치지 않음): 황색에서 "can stop"(필요 감속 1.3–1.6 m/s², 기준 2.5)으로 정한 정지선을 생성된 ACC가 2.4–2.8 m 넘겨 적색 통과가 됐습니다(de-start 2: 10 m 앞 16 km/h, de-start 3: 27 m 앞 32 km/h). STOP 모드의 접근 곡선은 목표 근처 선형 구간에 v/k(k = 0.8 /s, 8.9 m/s에서 11 m)를 남기고 감속을 3.0 m/s²에서 자르며, 비상 진입(필요 감속 3.2)은 그 꼬리를 세지 않습니다. 고칠 곳은 ACC 모델(늦은 정지선에서 곡선의 감속 상한이나 비상 진입)이거나, planner의 황색 판단을 ACC가 실제로 낼 수 있는 정지 거리로 하는 것입니다. 생성 코드를 손으로 고치지 않는다는 규칙과 황색 판단의 기준을 바꾸는 일이라 주 세션의 결정으로 남겼습니다.
- **교차로 안에 서서 막음** △(P1-12에서 찾음, 고치지 않음): planner는 교차로 진입을 우선권 차와의 시각으로만 정하고, 나갈 자리가 있는지는 보지 않습니다. 트럭이 신호 줄에서 앞차를 따라 들어가 트레일러가 교차로 안에 걸친 채 섰고, 시뮬레이터의 AI가 받았습니다(de-start 1, 223 s).

## 게임과 다른 점

- AI: 차선 변경 없음, 트레일러 달린 트럭 없음(단차 상자), 차로별 제한속도 없음(50 km/h 기준), 반대 방향 차로와 교차로를 곧게 가로지르는 흐름은 C1 띠에 없음(띠에 드나드는 흐름만 있음). 우선권 값은 게임 서술자의 것이지만 간격 수용과 시각 계산은 이 모형의 것입니다. 주차 차량 없음. 자차 150 m 안의 진입 차로에서는 생기지 않음(`spawn_clear_m`, P1-12: 띠 가장자리의 진입 차로가 교차로 안일 수 있음). 경로 앞 45° 밖의 상자(비스듬히 선 트레일러)는 보지 못함.
- 신호: 공통 시각이 게임 시계와 맞지 않음(교차로마다 무작위), 휴면 없음, 게임이 만들지 않는 신호(목록에 없는 키)도 모두 있음, 차단기는 늘 열림.
- 자차: 횡방향 플랜트는 측정한 조향 1차와 굴절차 운동학이고 타이어 미끄러짐이 없음(조향 지연은 게임에서 0프레임으로 쟀으므로 넣지 않음, [docs/29](../../docs/29_reference_truck_dynamics.md)의 "트레일러 저속 선회·후진"; 3프레임은 그 전 `research/junction_turn`의 가정)(`--lateral snap`은 S36 전의 오차 없는 운동학), 경사 없음, 질량 사전값 없음(ACC가 20.3 t에서 학습; 플랜트가 질량을 쓰지 않으므로 `drive_speed`의 트레일러 없는 사전값 규칙은 넣지 않음).
- planner 입력: 교통 GT가 늘 새것(0.5 s 오래됨 없음), 신호 목록 64개 제한 없음, 지금 제한속도는 SDK가 아니라 차로 파일의 `speed_limit` event로 정함.
- 운전자: HOLD에 1 s 넘게 있고 기다릴 것(가까운 정지선, 서 있는 가까운 앞차)이 없는 상태가 1 s(반응 시간) 이어졌는데 `drive_speed`가 재출발 입력을 주지 않았으면 가속 페달을 누른 것으로 봄(`driver_taps`). P1-12 전에는 반응 시간이 없어 `drive_speed`의 재출발과 같은 프레임에 누름이 세어졌습니다.

## 횡방향 사슬과 표본 v2 (S36, 2026-12-04)

자차를 차로 위에 고정하지 않고, 게임 스택의 횡방향 사슬로 측정 플랜트를 몹니다. 학습 표본의 앞 궤적이 이제 실제 조향(LCC MPC의 추적 오차, 회전에서 안쪽으로 붙기, 차선 변경)을 담습니다.

- **플랜트**(`src/city/truck_plant.hpp`): 조향은 1차(`d적용/dt = a(v)·입력 − c(v)·적용`, 지연 없음, 적용 한계 1.0, 변화율 0.83 /s까지), 앞바퀴각 = 0.707 × 적용입니다. a(v)는 정지·5·10·15 km/h에서 저속 회전 측정(2026-12-01: 0.74, 0.63, 0.60, 0.61), 20–80 km/h에서 태그 액슬을 든 2026-10-20 sysid(0.569, 0.488, 0.404, 0.315), 그 위는 `VirtualEps`의 표이고, c(v)는 같은 sysid입니다(0–20 km/h는 0에서 0.933까지 직선). 트랙터는 구동축(`base_link`) 둘레의 자전거 모형이고 유효 축거 L1 = 3.126 + 0.276·δ²입니다. 트레일러는 구동축 0.513 m 뒤 오륜에서 운동학으로 끌리고, 킹핀에서 무미끄럼점까지 7.937 m입니다([docs/29](../../docs/29_reference_truck_dynamics.md)의 측정).
- **사슬**(`CitySim::lateral_frame`): `gt_drive_node.cpp`의 순항 모드 순서 그대로입니다. 0.25 s마다 쓰는 차로(따르는 파일의 새 판으로 늘림, 트럭이 차로를 벗어나 있으면 세 파일에서 지금 차로를 찾음, provider가 다른 차로로 넘어가면 같은 차로를 가진 파일에서 이어받고 합류는 유지) → 깜빡이 레버 관찰 → 깜빡이 차선 변경(`LaneChangeRequest`, 옆 차로 파일과 `lane_along`, `lane_gap`, 시작하면 `LaneMerge` 0.9 m/s²·4 s로 옆 파일 차로를 씀) → 교차로 회전(`junction_turn::Turns`: 속도 상한, `--junction-paths`면 크게 돌기) → 구동축에서의 차로 오차(`LateralController`, 6 m + 0.7 s) → `lane_fit`, `LccState`, 합류 시작·끝, 차선 변경 끝 → 생성된 LCC MPC(`lateral=mpc`, 입력이 나쁘면 기본 순수 추종) → `VirtualEps`(6.5 rad/s) → 상대 조향 입력입니다. 제어기 쪽 값은 `drive_speed`의 것(축거 3.158 m, 0.70 rad/단위, 트레일러 연결, 연결각)이고 플랜트의 측정값(0.707, L1(δ))과 다릅니다. 곡선 속도·교차로 상한·차로 끝은 LCC가 조향할 때만, 제한속도 예고·정지선·앞차는 트럭이 차로 위에 있을 때만 줍니다(`drive_speed`와 같음).
- **깜빡이**: planner의 요청(`turn_signal_command`, 차선 변경 ±1, 교차로 회전 ±2)을 `TurnSignalControl`이 레버 누름으로 바꾸고, 게임처럼 누름이 그쪽 레버를 켜고 끕니다. planner에는 레버, 누가 켰는지, 운전자 취소, `drive_speed`의 차선 변경 요청·진행·중단이 `AssistState`처럼 갑니다.
- **끝**: 움직이는데(1 m/s 넘게) LCC가 1 s 넘게 조향하지 않으면 `lane_departure`로 끝냅니다(`--lane-departure-s`).
- **횡방향 지표**(`metrics.json`의 `lateral`, 움직일 때 0.1 s마다): 조향하는 경로(차로, 합류 중이면 합류 경로)에 대한 구동축의 오차 RMS·p95·최대, 합류 밖 차로 중심에서의 최대 횡 위치, 트랙터 네 모서리가 쓰는 차로 가장자리를 넘은 최대와 0.3 m 넘은 시간, 트레일러 양옆 네 점(앞, 가운데, 축, 뒤)이 쓰는 차로를 넘은 최대(교차로 구간 안과 도로 따로)와 그 시각, 트레일러가 그래프의 모든 차로 밖으로 나간 최대(가장 가까운 차로 8 m 안만, 처음 25 m 제외: C1 띠가 트럭 위치에서 시작함)와 시간, LCC가 찾는 중인 시간, 조향 한계에 닿은 시간, 최대 연결각·앞바퀴각, LCC MPC 상태별 프레임 수, 차선 변경 시작·끝·중단, 차로 찾기·이어받기 수입니다. 차선 변경 중에는 쓰는 차로 기준의 넘음을 세지 않습니다.
- **표본 v2**(계약 C7): 각 줄에 `"v": 2`. `ego`에 `yaw_rate`, `steer`(적용 앞바퀴각; `snap`은 운동학 요 각속도에 해당하는 각), `lane_change`(planner 차선 변경 상태기계의 Signal/WaitGap/Execute → `signal`/`wait_gap`/`execute`, 그 밖은 `none`), `trailer`(0.513, 7.937, 13.6 m; `snap`은 0.478, 7.851)를 더했습니다. `lanes`는 자차 80 m 안 C1 차로(점 2 m마다)이고, `rel`은 자차의 C1 사슬(지나온 차로, 지금, 앞 150 m 계획)이 0, 그 왼쪽·오른쪽 차로가 −1/+1, 그 밖은 null입니다. `speed_limit`은 늘 −1입니다(C1에 제한속도가 없음). `objects`는 9칸이고 `kind`는 승용차·승합차 0, 버스·단차 1, `a`와 `id`는 시뮬레이터 교통의 값입니다. `objects_past`는 지금 나열한 물체의 0.5 s, 1.0 s 전 상자 중심(지금 자차 좌표계)입니다. `junctions`는 planner가 따르는 경로의 150 m 안(지나는 중인 것 포함) 교차로이고, `turn`은 진입–진출 방향 차 ±30°로 나눴고, `conflicts`는 충돌 지점마다 한 줄에 상대 흐름 가운데 가장 높은 우선권을 씁니다. `goal`은 planner의 경로 목적지까지 그 선을 따라 잰 거리입니다. `teacher`는 행동 트리의 이번 틱 `want_side`와 교차로 양보 정지(`yield_stop.stop`)입니다. `future`는 0.1 s마다 8 s까지 `[dt, x, y, yaw, v, hitch]`이고, 표본은 0.5 s마다입니다. 옆에 `samples.meta.json`을 씁니다.

### 돌려 본 결과 (2026-12-04, `apps/sim/out/batch-s36`)

P1-12 뒤 표와 같은 두 구역, 같은 시드, 같은 지도 파일입니다. 기본값(`--lateral drive`, 추월 `confirm`, 크게 돌기 꺼짐)으로 돌렸습니다. 다른 작업이 CPU를 함께 쓰는 동안 두 개씩, 낮은 우선순위로 돌렸으므로 실시간 대비 속도는 그때의 부하에 따라 다릅니다(de-city는 부하가 더 컸을 때, de-start는 차로 밖 측정을 고친 뒤 다시 돌린 것이고 끝·지표는 처음 돌린 것과 같음).

| 구역, 시드 | 끝, 시각, 거리 | P1-12 뒤 | 정지(이유) | 실시간 대비 | 추적 오차 RMS / 최대 | 트랙터 차로 밖 최대 | 트레일러 차로 밖 최대(교차로) | 트레일러 모든 차로 밖 최대 | 최대 연결각 |
|---|---|---|---|---|---|---|---|---|---|
| de-city 1 | 도착 322.5 s, 2,446 m | 도착 322.5 s | 신호 2, 앞차 2, 목적지 1 | 6.8배 | 0.008 / 0.064 m | 0 | 0 | 0 | 4.3° |
| de-city 2 | 도착 184.2 s | 도착 184.2 s | 목적지 1 | 5.5배 | 0.010 / 0.064 m | 0 | 0 | 0 | 4.3° |
| de-city 3 | 도착 265.6 s | 도착 265.6 s | 신호 2, 목적지 1 | 5.3배 | 0.009 / 0.069 m | 0 | 0 | 0 | 4.3° |
| de-city 4 | 도착 223.5 s | 도착 223.5 s | 신호 1, 목적지 1 | 6.0배 | 0.010 / 0.068 m | 0 | 0 | 0 | 4.3° |
| de-start 1 | 충돌 219.5 s, 775 m | 충돌 222.6 s, 775 m | 신호 1, 정지 표지판 1, 앞차 2 | 8.1배 | 0.062 / 0.404 m | 0.89 m | 1.51 m | 1.51 m | 38.5° |
| de-start 2 | 도착 214.4 s, 809 m | 도착 214.4 s | 신호 2, 정지 표지판 1, 앞차 1, 목적지 1 | 8.6배 | 0.066 / 0.410 m | 0.90 m | 1.51 m | 1.51 m | 38.5° |
| de-start 3 | 시간 끝 900 s, 792 m | 시간 끝 900 s | 신호 2, 정지 표지판 1, 앞차 2 | 10.0배 | 0.063 / 0.395 m | 0.87 m | 1.51 m | 1.51 m | 38.5° |
| de-start 4 | 도착 155.4 s, 805 m | 도착 155.4 s | 정지 표지판 1, 앞차 3 | 11.4배 | 0.055 / 0.374 m | 0.83 m | 1.51 m | 1.51 m | 38.5° |

- **끝은 P1-12 뒤와 같습니다.** 일곱은 끝·시각·거리가 같고, 적색 통과도 같은 신호입니다(de-start 2 109.7 s, de-start 3 135.6 s(P1-12 뒤 136.1 s), 황색 "can stop" 정지선을 ACC가 넘김, 위 "찾은 것"). 충돌은 de-start 1의 하나뿐이고 P1-12 뒤와 같은 것입니다(775 m, 앞차 69 뒤에 선 트럭의 트레일러를 prefab `4cd14de42d66a369`의 교차로 차로를 비스듬히(17°) 지나던 AI 14가 받음, 연결각 0). 3.1 s 이르게 일어났습니다. 모든 에피소드에서 LCC가 조향을 놓친 시간은 0이고 `lane_departure`도 0입니다. 조향 한계(1.0)에 닿은 시간도 0이고, 가장 큰 앞바퀴각은 33.0°(적용 0.82)입니다.
- **트레일러가 회전 안쪽으로 붙습니다.** de-start의 차로 밖 값은 모두 같은 좌회전(prefab `4cd14de4ea66a021`, 약 10 km/h, 85°)에서 나왔습니다. 트랙터 앞 모서리가 바깥으로 0.9 m, 트레일러가 안쪽으로 1.5 m 나가고, 트레일러는 그 자리의 C1 차로 모두에서도 1.5 m 밖입니다(교차로 안쪽 모서리, C1 차로가 덮지 않는 곳). 같은 시드의 `--lateral snap`(`snap-de-start-s2`)도 트레일러 차로 밖이 1.60 m여서(옛 상수 0.478·7.851 m), 이 값은 대부분 굴절차의 회전 안쪽 붙음이고 제어 오차는 작습니다. 크게 돌기(`paths-de-start-s2`)는 이 교차로에서 "넓은 경로 중 트랙터를 차로 안에 두면서 트레일러를 더 안에 넣는 것이 없음"으로 차로를 그대로 썼고, 끝의 `4cd14de4ece6a3aa`에서 AI가 비운 뒤 왼쪽으로 1.25 m 넓혀 돌았습니다(202.9 s, 도착 11 s 전). 끝과 지표의 최대값은 크게 돌기를 끈 것과 같습니다.
- **실시간 대비 속도**: 5.3–11.4배(P1-12 뒤 19.0–29.1배). 같은 부하에서 돌린 de-start 2는 `snap` 19.2배, `drive` 8.6–10.1배로 절반 아래입니다. 비용의 가장 큰 몫은 생성된 LCC MPC입니다(프레임당 0.8–1.6 ms, 횡방향 사슬 비용의 73–80%, 벽시계의 38–50%). 정지해 있어도(저속 상태) 매 프레임 돕니다. 내부 관측기가 있어 20 ms마다 불러야 하므로 줄이지 않았습니다.
- **앞 궤적이 이제 차로 중심선과 다릅니다**(표본의 `future` 점과 같은 표본의 `route` 선 사이 거리의 표본별 최대, 8개 에피소드 4,839개). 회전(앞 8 s에 방향이 0.5 rad 넘게 바뀜) 236개: 중앙값 0.08 m, p90 0.40 m, 최대 0.43 m. 직진 4,603개: 중앙값 0.007 m, p90 0.05 m, p99 0.19 m. `snap`은 같은 시드의 회전 43개에서 최대 0.09 m(`LanePath::local`의 평활)입니다. 차선 변경: `--overtake auto`(`auto-de-city-2500-s1`)에서 planner가 15.3 s에 오른쪽 복귀를 신호했고, `drive_speed`가 3 s 뒤 오른쪽 파일 차로로 합류를 시작해(81 m, 처음 4.47 m 옆) 23.8 s에 끝냈습니다. provider가 새 차로로 넘어간 뒤 같은 차로를 가운데 파일에서 이어받았습니다(이어받기 1). 그 차선 변경 표본 17개(Signal·Execute)는 중앙값 4.16 m, 최대 4.52 m입니다. 도착 319.1 s(기본 322.5 s)입니다.
- 기본 실행 8개에는 차선 변경이 없습니다. 추월이 `confirm`이고, 두 띠의 차로 파일은 `--route` 없이 만들어 경로 차선 변경 event(`route_lane_mismatch`)가 없기 때문입니다. 행동 트리에는 차로 끝 차선 변경 가지가 없습니다(차로 끝은 policy 입력에만 있음). 경로 출구 차선 변경은 합성 시험(`CityEgoChangesLane`)에서만 돌렸습니다.

## AI 출구 의도 (P1-17, 2026-12-02)

planner의 교차로 양보가 AI의 앞길(`TrafficState` 0.8.0의 `path_*`·`slot_*`, core 0.69.0)을 쓰는 규칙(`planning/junction_intent.hpp`, `junction_yield.hpp` 머리말)을 시뮬레이터에서 돌립니다.

- **AI의 의도(`CitySim::ai_intent`)**: core처럼 자차에서 가까운 AI 48대에 줍니다. 구간 0은 차 앞범퍼가 있는 도로(두 prefab 사이의 도로 차로를 이은 것) 또는 prefab 부분(한 prefab의 교차로 차로를 이은 것)이고 그 시작부터 셉니다. 그 뒤로 계획을 같은 식으로 최대 8구간 냅니다. prefab 부분에는 prefab uid, 덤프의 `map_index`로 들어오고 나가는 node(안이면 −1), 곡선 첫·끝 번호가 들어갑니다. 교차 칸은 덤프의 교차 레코드(모든 종류) 가운데 지나지 않은 것을 경로 순서로 최대 8개 냅니다. 지금 차로에서는 앞범퍼가 칸의 구간(레코드 점 앞 반경)에 들어서면 그 칸을 뺍니다. 게임이 칸을 언제 빼는지는 재지 않았으므로 가장 이른 쪽을 고른 것입니다. 그래서 planner의 "구역 가까이면 빼지 않음" 예외를 시험할 수 있습니다. 구간 0의 진행 거리는 core 0.69.0처럼 모름(NaN)입니다.
- **이 의도는 정확합니다**(차가 그 계획대로 갑니다). 그래서 `on`의 결과는 게임 의도로 얻을 수 있는 것의 **상한**입니다.
- 의도 판정 자체 점검(`metrics.json`의 `yield_intent`): planner 추적에서 "지난다"와 "나간다"(구역 가까이라 남긴 것은 뺌)로 판정된 차를 차와 충돌 지점마다 한 번씩 지켜봅니다. 상자 중심이 그 지점 3 m 안에 오면 지난 것이고, 사라지거나 60 s가 지나면 지나지 않은 것입니다. `leaves_passed`(나간다고 했는데 지남)와 `passes_left`(지난다고 했는데 안 옴)를 세고, 틀린 것 10개까지 `wrong`에 남깁니다.

| `sim_city` 옵션 | 기본값 | 뜻 |
|---|---|---|
| `--yield-intent` | `off` | planner의 `yield_use_intent`(`off`/`shadow`/`on`). 런처의 planner는 기본이 `shadow` |
| `--intent-match` | `auto` | prefab 부분을 찾는 법(`auto`/`uid`/`position`) |
| `--intent-no-uid` | 꺼짐 | 의도의 지도 uid를 0으로(위치 방식만 쓰게) |
| `--planner-debug` | 꺼짐 | 교차로를 보는 틱마다 planner debug 기록(`planner_debug.hpp`)을 `planner_debug.jsonl`에 |
| `--complete-prefabs` | 꺼짐 | 덤프에서 띠가 뺀 prefab 곡선(회전교차로에서 띠 밖 도로로 나가는 출구 등)을 교차로 차로로 더함. 다음 곡선이 없으면 출구(차가 사라짐) |

### 돌려 본 결과 (2026-12-02, `out/p117`(off), `out/p117f`(off), `out/p117h`(on, 유지 규칙 포함))

넷째 주행 21:21:30 지점부터 2 km(`maps/drive4-rb.*`), 시드 1–12, 600 s. **시뮬레이터 AI의 의도는 정확하므로 아래 on의 이득은 상한입니다.**

| 세트 | off | on |
|---|---|---|
| `rb`(P1-13 띠, 기본 교통) 12 | 도착 11, 충돌 1, 평균 220.1 s, 양보 정지 0 | 같음(끝·시각 12개 모두 같음), 판단이 다른 틱 0 / 13,426 |
| `rbd`(P1-13 띠, 밀도 20/km, 생성 ×2) 12 | 도착 8, 충돌 4, 평균 289.5 s, 양보 정지 0 | 같음, 다른 틱 0 / 20,342 |
| `cr`(`--complete-prefabs`, 기본 교통) 12 | 도착 12, 평균 216.5 s | 도착 12, 평균 215.6 s(시드 8: 224.1 → 213.9 s), 다른 틱 28 / 13,469 |
| `cdh`(`--complete-prefabs`, 밀도 20, 경로 ×2, 곁가지 ×6) 12 | 도착 8, 충돌 4, 양보 정지 1(5.2 s), 평균 234.8 s | 도착 7, 충돌 5, 양보 정지 0(시드 8: 264.4 → 254.5 s, 시드 11: 219.3 → 216.6 s), 다른 틱 231 / 13,000 |
| `cdh` on을 uid 없이(위치 방식만) | — | `cdh` on과 끝·시각이 모두 같음 |

- **P1-13 띠에서는 차이가 없습니다.** C1 띠에는 트럭 진입 지점 앞에서 원을 떠나 띠 밖 도로로 가는 출구 곡선이 없습니다(예: `2f99e8188a475262`의 곡선 9 다음은 13뿐이고, 덤프에는 출구 12도 있음). 그래서 AI가 우리 지점 전에 나갈 수 없고, 이 planner(P1-13)는 이 띠에서 양보로 서지도 않았습니다. 출구를 더한 `--complete-prefabs`로 비교했습니다. `rbd`는 P1-13 보고의 dense 세트와 시작 AI 수(55)는 같지만 시드 1 결과가 달라 옵션이 같은지 확인하지 못했습니다.
- `cdh`의 충돌: 넷은 off와 같은 시드·같은 시각이고, 늘 T자 `2f99e8184fc7538c`에서 우선권이 낮은 AI(곡선 15)가 우선인 트럭 앞으로 들어온 것입니다(트럭 "go (our priority)", P1-13 보고와 같은 종류). on에서 새로 생긴 하나(시드 1, 179.6 s)도 같은 종류입니다(T자 `2f99e81857875150` 곡선 15). on이 앞 회전교차로(129.5 s, off는 잠깐 양보)를 먼저 지나는 바람에 다른 시각에 그 T자에 닿았습니다. 의도 판정은 틀리지 않았습니다(아래 점검). 교착은 두 모드 모두 0입니다.
- 의도 판정 자체 점검(on 다섯 세트 합, uid 없는 `cdh` 포함): "나간다"(구역 가까이라 남긴 것 제외) 82건 중 지점을 지난 것 0, "지난다" 116건 중 오지 않은 것 0.
- 칸을 가장 이르게 빼는 이 시뮬레이터에서는, 지나가는 차가 칸 구간 안에서 "나간다"로 잘못 판정됩니다(`rbd` 섀도 debug 기록). 그런 차는 모두 앞범퍼가 구역 시작에서 4.2 m 안이었고, 예외 범위(r/2 + 3 m, 반경 8.2 m에서 7.1 m)가 남겼습니다.
- **유지 규칙**(`junction_yield.hpp` 머리말): 처음 배치(`out/p117f`, 유지 규칙 없음)의 `cdh` 시드 8에서는 "나간다"던 차의 판정이 prefab 입구에서 "모른다"로 바뀌었습니다(그 부분에 남은 칸이 없음). 이미 가던 트럭이 정지선 8.7 m 앞에서 양보해 2.1 m/s²로 섰습니다(ACC 비상 진입 1). 유지 규칙을 넣은 뒤(`out/p117h`) 그 시드에서는 늦은 양보와 비상 진입이 없습니다.

## 경로 띠와 병렬 배치 (S42, 2026-12-04)

S36의 v2 시험 배치(6,285줄)는 차선 변경 중인 줄이 0.3%뿐이었습니다. 띠의 차로 파일을 `--route` 없이 만들어 경로 차선 변경 event(`route_lane_mismatch`)가 없었고, 추월은 `--overtake auto` 한 에피소드(17줄)에서만 나왔기 때문입니다. 그래서 띠마다 경로 파일을 붙이고, 띠·시드·옵션 목록을 둘씩 낮은 우선순위로 돌리는 실행기를 더했습니다.

### 띠 만들기 (`python/city_strips.py`)

```powershell
# 경로 파일(게임 GPS 경로, SD 경로)에서 띠 하나: 자르기, C1 그래프, 덤프, 차로별 출발, 회전 이탈 경로
py -3 apps/sim/python/city_strips.py make --route apps/replay/out/routes/drive4-rev3.route.json --from-item 0 --to-item 42 --name s42-drive4-road1 --maps apps/sim/out/maps-s42 --sdmap-cache apps/sim/out/maps-s42/sdmap-cache.bin
# 경로 없이 만든 띠(apps/sim/out/maps)에 C1과 덤프로 경로 파일과 회전 이탈 경로를 만듦
py -3 apps/sim/python/city_strips.py c1route --graph apps/sim/out/maps/de-city-2500.json --junctions apps/sim/out/maps/de-city-2500.junctions.json --signals apps/sim/out/maps/drive1.signals.json --name s42-de-city-2500 --maps apps/sim/out/maps-s42
py -3 apps/sim/python/city_strips.py info --strip apps/sim/out/maps-s42/s42-de-city-2500.strip.json
```

- **`make`**: 경로 파일의 item `[from, to)`를 잘라(`gap` item에서 멈춤, 선은 s로 자르고 `start`·`goal`을 새로 둠) provider의 `--export-lane-graph --from <경로 시작> --route <자른 경로>`로 C1 그래프를 만듭니다. 게임 GPS 경로가 트럭이 갈 수 없는 곡선을 쓰면 export가 "prefab X: no curves from node"로 실패하므로, 그 prefab 앞에서 다시 자르고 다시 만듭니다(drive5 item 26, drive4 rev3 item 155). 그다음 그래프의 교차로 item을 덤프하고(`<n>.junctions.json`), 첫 도로의 같은 방향 차로마다 10 m 들어간 출발 자세(`lane_starts`, rank 0 = 가장 왼쪽)를 적습니다.
- **`c1route`**: 경로 없이 만든 띠의 경로 파일을 C1에서 만듭니다. `route_item` 차로를 첫 도로에서 거리 순으로 따라가 prefab마다 들어오는 node(그 prefab 밖에서 오는 곡선의 시작 node)와 나가는 node를 덤프의 `input_curves`·`output_curves`로 찾습니다. prefab item만 있고 `goal`과 선은 없습니다(provider의 walker는 prefab의 uid와 들어오고 나가는 node만 읽음).
- **회전 이탈 경로**(`<n>-t<k>n<j>.route.json`, 두 명령 모두): 경로의 k번째 prefab에서 경로가 아닌 차로로 나가는 곡선이 있고 그 너머 가지가 120 m 넘으면(`player_blocked` 아님), 경로를 그 prefab까지 자르고 나가는 node를 그 가지의 node j로 바꿉니다. `goal`이 없으므로 `sim_city --no-goal`로 돌립니다. 여러 차로 도로에서는 walker가 "지금 차로로는 이 출구에 못 감"(`route_lane_mismatch`)을 내고 planner가 경로 차선 변경을 합니다. 가지 방향이 30°보다 크게 돌면 `left`/`right`, 아니면 `straight`(고속도로 출구 등)입니다.
- 결과 `<n>.strip.json`: 원 경로와 자른 범위, 그래프·덤프·경로 파일, 출발 자세, 그래프 요약(차로 길이, 여러 차로 도로 길이, 최대 차로 수, 경로 밖 같은 방향 차로, 신호, 교차로 수), 회전 이탈 경로 목록.

이번에 만든 띠(`apps/sim/out/maps-s42`, 81 MB, provider의 SD 캐시 74 MB 포함). 게임 경로는 읽기만 했습니다.

| 띠 | 경로 출처 | 경로 길이 | 여러 차로 도로 | 최대 차로 | 출발 차로 | 회전 이탈 |
|---|---|---|---|---|---|---|
| `s42-de-city-2500` | C1(`apps/sim/out/maps`, 신호 drive1) | 2,557 m | 2,178 m | 2 | 2 | 10 |
| `s42-de-start` | C1(신호 drive1) | 871 m | 0 | 1 | 1 | 2 |
| `s42-drive4-rb` | C1 | 2,100 m | 0 | 1 | 1 | 5 |
| `s42-drive2-exit` | `apps/replay/out/routes/drive2-rev1-reconstructed` item 0–46(47번이 페리 `gap`) | 3,957 m | 807 m | 3 | 3 | 5 |
| `s42-drive3-city` | `bridge/recordings/logs/20261201-110751/follow-lane.route.json`(rev 17) item 2–43 | 1,214 m | 0 | 1 | 1 | 8 |
| `s42-drive4-town` | `drive4-rev1` item 1–29 | 1,533 m | 178 m | 2 | 1 | 5 |
| `s42-drive4-road1`, `road2`, `road3` | `drive4-rev3` item 0–41, 42–101, 102–154(159–161은 18.5 km 페리 `gap`) | 2,982, 3,049, 2,739 m | 236, 0, 0 m | 2, 1, 1 | 1 | 5, 3, 5 |
| `s42-drive5-city` | `drive5-rev1` item 0–25 | 2,011 m | 0 | 1 | 1 | 4 |
| `s42-sd-dijon` | `research/junction_turn/lanes/tmp/city_dijon.route.json`(SD 경로) item 270–306 | 3,023 m | 1,905 m | 2 | 2 | 5 |
| `s42-sd-koln` | `city_koln.route.json` item 380–426(고속도로) | 3,019 m | 2,166 m | 4 | 3 | 5 |

- 사용자 주행의 경로 파일은 대부분 한 차로 길입니다(drive3, drive5, drive4의 시골길). 경로 차선 변경은 drive2의 고속도로 출구, de-city의 회전 이탈, SD 경로의 dijon·koln에서 나옵니다. `gt-path`의 `follow-lane.route.json`은 "no route"(rev 2)이고, 그 rev 1은 drive5-rev1과 같습니다.

### 배치 (`python/city_batch.py`)

```powershell
py -3 apps/sim/python/city_batch.py plan --maps apps/sim/out/maps-s42 --seeds 1-4 --auto-share 0.5 --seconds 600 --extra "s42-sd-koln=--set-speed 90 --ai-speed 70 --max-standing-s 120" ... --out apps/sim/out/batch-s42/plan.json
py -3 apps/sim/python/city_batch.py run --plan apps/sim/out/batch-s42/plan.json --out apps/sim/out/batch-s42 --jobs 2 --minutes 75 --gzip-episode
py -3 apps/sim/python/city_batch.py summary --out apps/sim/out/batch-s42 --plan apps/sim/out/batch-s42/plan.json
```

- **plan**: 띠마다 (자기 경로 + 회전 이탈 경로) × 출발 차로 × 시드. 여러 차로 띠에서는 `--auto-share`만큼 `--overtake auto`(1이면 같은 실행을 `confirm`과 `auto`로 한 번씩, 아니면 시드로 뽑음). `--extra "<띠>=<sim_city 옵션>"`은 띠별 옵션, `--skip`은 뺄 회전 이탈 경로, `--traffic-per-route`는 경로마다 다른 교통(시드 1000 × 시드 + 경로 번호). 표본의 지도 이름은 띠 이름이므로 traj의 나눔은 (띠, 시드)를 한쪽에 둡니다. 이름은 `<띠>-<own|tKnJ>-l<출발 차로>-<confirm|auto>-s<시드>`이고 순서는 시드 먼저입니다(`--minutes`로 끊어도 모든 띠가 들어감).
- **run**: `--jobs`개(기본 2)를 낮은 우선순위(`BELOW_NORMAL_PRIORITY_CLASS`, provider 자식도 물려받음)로 돌립니다. `<out>/<이름>/metrics.json`이 있으면 끝난 것이고, 다시 돌리면 건너뜁니다. 끝나지 않은 폴더는 지우고 처음부터 돌립니다. `--minutes` 뒤에는 새 실행을 시작하지 않습니다. `--gzip-episode`는 끝난 실행의 `episode.jsonl`을 gzip합니다(`city_render.py`의 입력, 약 5 KB/표본).
- **summary**: 실행마다, 그리고 묶음(전체, 추월 방식, 경로 종류, 띠/종류/추월)마다 끝 이유, 시뮬레이션 시간, 벽시계, 실시간 대비, 표본 수, 차선 변경 줄(`ego.lane_change.state`가 none이 아닌 줄)과 그 이유(판단 문구 "lane change left (route): ..."의 괄호; "other"는 planner가 이미 "keep lane"인데 `drive_speed`가 아직 옮기는 줄)를 `summary.json`·`summary.md`에 씁니다.

### `sim_city`에서 고친 것

- **경로가 차선 변경을 요구하는 띠의 목적지 선**: 목적지 선(planner의 경로 끝)을 `route_item` 차로의 `next`로 잇다가 이어지는 차로가 없으면 멈췄습니다. 경로가 옆 차로로 옮겨 가야 하는 곳(drive2의 고속도로 출구)에서 목적지가 879 m에 생겨 거기서 "도착"했습니다. 이제 같은 도로의 옆 차로(왼쪽 먼저, 6개까지) 가운데 이어지는 것으로 바꿔 잇습니다.
- **`--max-standing-s`**(기본 0, 꺼짐): 이만큼 서 있으면 `standing`으로 끝냅니다. drive2 시험에서 자차가 교차로 안에 막힌 AI 줄(AI 94) 뒤에서 627.7 s 서 있다 시간 끝이 됐습니다. 배치는 120 s를 줍니다.
- **띠 출구를 지난 자차를 AI가 계속 봄**(시험 배치 뒤): 자차 앞범퍼가 띠의 출구 차로(`next` 없음) 끝을 지나면 자차의 C1 차로가 없어져 AI에게서 사라졌습니다. 회전 이탈 가지가 띠 끝 바로 너머에서 끝나는 길(provider 차로 끝 `road_end`)이면 자차가 차로 끝에 서는데, 그 뒤에 섰던 AI가 다시 출발해 트레일러를 받았습니다(drive3 t18n3: 앞범퍼가 출구 차로 `r:40c8c8046b0f209d:b:0` 끝(118.06 m) 4.8 m 너머, AI 68이 20 m 뒤에 섰다가 다시 가속). 이제 앞범퍼가 그 끝에서 30 m 안이면 AI에게는 자차가 그 차로 끝에 있습니다. `left_strip`은 그대로 셉니다. 시험 배치의 충돌 31개를 고친 빌드로 다시 돌리니(`apps/sim/out/batch-s42-fix`) 10개가 충돌 없이 끝났습니다(`lane_end` 9, `left_strip` 1).

### 시험 배치 결과 (2026-12-04, `apps/sim/out/batch-s42`)

12개 띠, 시드 1–4, 여러 차로 띠의 `--auto-share 0.5`(시드로 뽑음), `--seconds 600`, 시골길·고속도로 띠는 `--set-speed 90`(drive4·koln은 `--ai-speed 70`), 모든 띠 `--max-standing-s 120`. 계획 400개 가운데 75.1분 동안 212개를 돌렸습니다(시드 1·2 전부, 시드 3의 12개). 다른 작업이 CPU를 함께 쓰는 동안 둘씩, 낮은 우선순위였습니다.

| 묶음 | 실행 | 끝 | 표본 | 차선 변경 줄 | 이유 |
|---|---|---|---|---|---|
| 전체 | 212 | 도착 21, 띠 벗어남 126, 차로 끝 22, 충돌 31, 서 있음 12 | 74,555 | 2,338 (3.14%) | 경로 1,201, 추월 593, 오른쪽 복귀 336, 기타 208 |
| 추월 `confirm` | 140 | | 51,880 | 510 (0.98%) | 경로 470, 기타 40 |
| 추월 `auto` | 72 | | 22,675 | 1,828 (8.06%) | 경로 731, 추월 593, 오른쪽 복귀 336, 기타 168 |
| 여러 차로 띠, `confirm` | 69 | | 30,735 | 510 (1.66%) | 자기 경로 3.36%, 회전 이탈 1.17% |
| 여러 차로 띠, `auto` | 72 | | 22,675 | 1,828 (8.06%) | 자기 경로 6.92%, 회전 이탈 8.40% |
| 한 차로 띠 | 71 | | 21,145 | 0 | |
| 자기 경로 / 회전 이탈 | 40 / 172 | | 16,724 / 57,831 | 3.51% / 3.03% | |

| 띠 | 실행 | 끝 | 실시간 대비 | 표본 | 차선 변경 줄 | 이유 |
|---|---|---|---|---|---|---|
| de-city-2500 | 45 | 도착 4, 충돌 6, 차로 끝 8, 띠 벗어남 27 | 5.5배 | 15,957 | 766 (4.8%) | 경로 440, 오른쪽 복귀 163, 추월 104, 기타 59 |
| drive2-exit | 33 | 충돌 8, 띠 벗어남 16, 서 있음 9 | 5.7배 | 12,967 | 456 (3.5%) | 경로 180, 추월 169, 오른쪽 복귀 68, 기타 39 |
| sd-dijon | 26 | 도착 3, 충돌 2, 띠 벗어남 21 | 6.0배 | 12,950 | 565 (4.4%) | 경로 246, 추월 145, 오른쪽 복귀 93, 기타 81 |
| sd-koln | 12 | 띠 벗어남 12 | 5.1배 | 2,476 | 539 (21.8%) | 경로 335, 추월 175, 기타 29 |
| drive4-road1 | 12 | 도착 2, 충돌 1, 띠 벗어남 9 | 5.4배 | 4,659 | 12 (0.3%) | 오른쪽 복귀 12 |
| 나머지 7개(de-start, drive3-city, drive4-rb·road2·road3·town, drive5-city) | 84 | | 6.3–7.9배 | 25,546 | 0 | |

- **차선 변경 줄이 v2 배치의 0.3%에서 3.1%가 됐습니다.** 경로 차선 변경은 `confirm`에서도 나오고(여러 차로 띠 1.7%), 추월과 오른쪽 복귀는 `auto`에서만 나옵니다. `auto`가 같은 띠의 차선 변경 줄을 약 5배로 늘립니다. 차선 변경 줄은 여러 차로 도로가 긴 네 띠(de-city, drive2-exit, dijon, koln)에서만 나옵니다. drive4-town(178 m)과 road1(236 m)은 여러 차로 구간이 짧아 거의 없습니다.
- **traj의 상황 분류로는 6.4%입니다.** v2 캐시(`apps/learn/runs/traj/cache-s42`, `--lane-chunks 64`)는 표본 56,886개(207 에피소드, (띠, 시드) 31묶음), 1,271 MB(22.3 KB/표본)입니다. 상황 `lane_change` 3,668개(6.4%)는 판단 문구가 "lane change"로 시작하는 줄(신호 전 대기 포함)도 셉니다. 같은 줄 17,068개(23%)와 같은 파일 5개를 뺐습니다. 회전 이탈 경로는 같은 시드·출발 차로·추월 방식이면 회전 prefab 전까지 자기 경로와 똑같이 달리기 때문입니다(아래 계획의 `--traffic-per-route`).
- **짧은 GPU 학습**(`apps/learn/.venv-cuda`, `single-100k`, 5 epoch, 31 s, RTX 3060 Ti; `runs/traj/s42-check`): 나눔은 묶음 단위(train 42,069 / val 1,247 / test 13,570). 시험 13,570개에서 ADE 2.11 m, FDE@8 5.75 m(route_cv 3.72 / 9.80 m)입니다. 상황별 평가에 `lane_change` 칸이 시험 표본 1,918개로 들어가고, 이 칸이 가장 어렵습니다(ADE 2.83 m, FDE 7.85 m; route_cv 4.22 / 10.72 m). 31묶음뿐이라 차선 변경이 많은 묶음(de-city 시드 2, dijon 시드 1·3, koln 시드 1, drive2 시드 3)이 시험으로 가서 차선 변경 표본의 52%가 시험에 있습니다.
- **실시간 대비**는 전체 6.1배(실행별 1.7–12.0배, 중앙값 7.6배)였습니다. 다른 작업의 부하가 줄어든 뒤반부가 빨랐습니다. 실행 하나는 평균 352표본, 프로세스로 약 42 s(provider 시작 포함)입니다.

### 찾은 것 (시뮬레이터에서만 본 것 △)

- **충돌 31개**(212개 가운데, 같은 사건을 묶으면 27개). 위의 띠 출구 문제를 고친 뒤 21개(17개 사건)가 남았습니다. 교차로에서 AI가 자차 옆이나 트레일러로 들어옴 7(de-city t4n0·t7n2, drive2 t15n1·t30n0, drive4-road1 t12n2, drive5 t24n0; drive2 t15n1은 자차가 "go (our priority)"), 맞은편 AI와 스침 7(회전 중 트랙터 앞 모서리나 트레일러, 좁은 양방향 길의 직진. drive2 t27n0에서는 우회전 중 트랙터 왼쪽 앞 모서리가 맞은편 차로 중심에서 0.21 m), 끼어든 AI 때문에 자차가 세게 줄인 뒤 뒤 AI가 받음 1(dijon, AI 98), 합류하는 AI를 자차가 받음 1(drive4-road2, "emergency: lead 0.1 s away"), S36의 de-start 1입니다. AI 모형(차로 점유만 보고 자차 상자의 휩쓸린 영역은 보지 않음)과 좁은 길의 기하를 더 봐야 합니다. 충돌까지의 표본은 스택의 주행이므로 그대로 씁니다.
- **koln에서 고속도로 출구를 놓침**: 경로 차선 변경이 오른쪽 차로로 가야 할 때 그 차로가 "that lane leaves this one within the lane change"(차선 변경 길이 안에서 갈라짐)로 기다리다 요청이 철회되고(104.2 s), 자차가 경로 밖 차로로 가서 띠를 벗어났습니다(12개 모두 `left_strip`). 갈라지는 출구 차로로 들어가는 차선 변경을 더 일찍 시작하거나 허용하는 일은 planner·`drive_speed` 쪽입니다.
- **교차로 안에 막힌 AI 줄**: drive2-exit의 `standing` 9개(그리고 drive4-road2 3개)는 교차로 안에서 서로 막힌 AI 줄 뒤에서 120 s 서 있은 것입니다. AI 교통의 교착 규칙(지금은 오래 기다린 AI를 강제로 보냄)을 더 봐야 합니다.

### 모으기 계획 (규칙 교사가 정해진 뒤, 아직 돌리지 않음)

```powershell
py -3 apps/sim/python/city_batch.py plan --maps apps/sim/out/maps-s42 --seeds 1-4 --auto-share 1 --traffic-per-route --seconds 600 `
  --extra "s42-drive2-exit=--set-speed 90 --max-standing-s 120" --extra "s42-sd-dijon=--set-speed 90 --max-standing-s 120" `
  --extra "s42-sd-koln=--set-speed 90 --ai-speed 70 --max-standing-s 120" --extra "s42-drive4-road1=--set-speed 90 --ai-speed 70 --max-standing-s 120" `
  --extra "s42-drive4-road2=--set-speed 90 --ai-speed 70 --max-standing-s 120" --extra "s42-drive4-road3=--set-speed 90 --ai-speed 70 --max-standing-s 120" `
  --extra "s42-drive4-town=--set-speed 90 --ai-speed 70 --max-standing-s 120" --extra "s42-de-city-2500=--max-standing-s 120" `
  --extra "s42-de-start=--max-standing-s 120" --extra "s42-drive3-city=--max-standing-s 120" --extra "s42-drive4-rb=--max-standing-s 120" `
  --extra "s42-drive5-city=--max-standing-s 120" --out apps/sim/out/collect/plan.json
py -3 apps/sim/python/city_batch.py run --plan apps/sim/out/collect/plan.json --out apps/sim/out/collect --jobs 2 --gzip-episode
```

- **띠 × 시드 × 옵션**: 12개 띠(회전 이탈 경로는 지금의 `strip.json` 그대로, koln 4개와 drive2 1개가 시험 배치 뒤 더해짐), 시드 1–4, 여러 차로 띠는 모두 `auto`, `--traffic-per-route`. 실행 460개(여러 차로 띠 328, 한 차로 띠 132)입니다.
- **추월은 `auto`만**: 같은 장면에서 `confirm`은 느린 앞차 뒤에 남고 `auto`는 추월하므로, 섞으면 교사 궤적이 장면만으로 정해지지 않습니다(조건 없는 궤적 정책에는 서로 다른 답). 학습할 정책은 운전자 확인 없이 도는 스택이므로 `auto`로 모읍니다. `confirm`은 따로 평가용으로 둘 수 있습니다(시드 9, `--auto-share 0`).
- **`--traffic-per-route`**: 시험 배치의 같은 줄 23%를 없애고, (띠, 시드) 묶음이 경로마다 따로 생겨 나눔이 고르게 됩니다(시험 배치는 31묶음뿐이라 차선 변경 표본의 52%가 시험으로 감).
- **예상**(시험 배치의 종류별 평균: 실행당 표본, 차선 변경 비율, 프로세스 시간): 표본 약 142,000개, 차선 변경 줄 약 8,300개(5.9%, `ego.lane_change.state` 기준; traj 상황 기준은 더 높음), 벽시계 약 2.5시간(둘씩, 시험 배치와 같은 부하). 디스크는 v2 캐시 약 3.3 GB(23.4 KB/표본), `samples.jsonl` 약 1.6 GB(11.6 KB/표본), `episode.jsonl.gz` 약 0.03 GB(0.23 KB/표본)로 모두 약 5 GB입니다. 같은 줄이 줄어드는 만큼 캐시는 이보다 작을 수 있습니다.
- **차선 변경 줄의 목표는 5–8%(그리고 모두 5,000줄 이상)입니다.** 이유: 여러 차로 길에서 `auto` 교사가 스스로 내는 비율이 8%이고 한 차로 길은 0%이므로, 그보다 훨씬 높게 맞추면 교사가 실제로 하지 않는 만큼 차선 변경을 더 보게 됩니다(단일 궤적 머리는 차선 유지와 변경을 평균 내는 쪽으로 흔들림). 반대로 상황별 평가에서 `lane_change` 칸이 안정하려면 시험 쪽에 1,000개쯤 있어야 하고, 시험 몫 20%면 모두 5,000개가 필요합니다. 더 필요하면 모을 때가 아니라 학습할 때 표본 가중으로 올립니다. 위 계획은 5.9%, 8,300줄로 이 안에 듭니다.
- 여러 차로 도시 띠가 de-city와 dijon뿐입니다. SD 경로(`--plan-route`)로 여러 차로 도시 띠를 더 만들면 경로 차선 변경과 추월이 도시에서 더 나옵니다.

## 파일 (실제 지도 시뮬레이터)

| 파일 | 내용 |
|---|---|
| `src/city/graph.*` | C1 읽기, 덤프의 우선권·교차 레코드, 기하 충돌 지점, 신호 키, 격자 찾기 |
| `src/city/signals.*` | 신호 시간표, 상태, SemaphoreState 항목 |
| `src/city/city_traffic.*` | AI 교통 |
| `src/city/lane_source.*` | provider 자식 프로세스(stdin snapshot), 고정 차로 파일 |
| `src/city/city_sim.*` | 자차, planner, drive_speed 횡방향·종방향 사슬, 지표, 기록, 표본(C7 v2), `samples.meta.json` |
| `src/city/truck_plant.hpp` | 자차 횡방향 플랜트(S36): 측정 조향 1차와 굴절차 운동학 |
| `src/city/city_main.cpp` | `sim_city` 명령 |
| `tests/city_test.cpp` | 합성 교차로 시험 16개: `CityGraphLinks`, `CityGeometricConflicts`, `CitySignalPlan`, `CityAiStopsAtRed`, `CityAiYieldsToPriority`, `CityEgoStopsAtRedLight`, `CityEgoArrives`, `CityEgoYieldsToCrossTraffic`, P1-17의 `CityAiIntent`(AI 계획을 의도 칸으로), `CityEgoGoesWhenTheCarTurnsOff`(교차 전에 빠지는 차: off는 7.8 s 양보, on은 양보 없이 6.3 s 먼저 지남), `CityCompletePrefabs`, S36의 `CityPlantTurns`(플랜트만: 조향 1차의 정상값, 효과 축거의 요 각속도, 원 위의 연결각, 정지 상태의 상한), `CityEgoTracksTheLane`(0.6 m 옆에서 LCC 합류로 중심에 돌아옴, 2.4 m 옆은 1 s 뒤 `lane_departure`, snap은 차로 위), `CityEgoTurnsAtTheJunction`(반경 15 m 좌회전: 추적 오차 0.17 m, 트레일러가 안쪽으로 0.99 m 차로 밖, 연결각 0.52 rad), `CityEgoChangesLane`(경로 출구 event로 planner가 왼쪽 깜빡이, 3 s 뒤 `drive_speed`의 깜빡이 차선 변경이 왼쪽 차로 파일로 합류), `CitySamplesV2`(C7 v2의 모든 칸, 앞 궤적 0.1 s 간격 80점, 자차 좌표계, 물체 과거, meta, SHA-256) |
| `python/city_signal_plans.py`, `python/city_render.py` | 기록의 신호 시간표, 그림(`apps/learn/.venv`의 mcap·matplotlib) |
| `python/city_strips.py` | S42: 경로 파일을 따라 띠 만들기(자르기, provider `--export-lane-graph --route`, 덤프, 차로별 출발 자세), 경로 없이 만든 띠의 경로 파일과 회전 이탈 경로(C1과 덤프로) |
| `python/city_batch.py` | S42: 띠·시드·옵션 목록(plan), 병렬 실행(run: 기본 2개, 낮은 우선순위, 끝난 것 건너뜀), 요약(summary: 끝 이유, 실시간 대비, 차선 변경 줄) |
| `python/test_city_strips.py` | S42: 위 두 도구의 시험(합성 띠, 게임·provider 없음). ctest 이름 `StripTools` |

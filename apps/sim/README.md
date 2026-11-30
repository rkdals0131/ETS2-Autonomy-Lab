# 게임 없는 판단 계층 시뮬레이터 (P3-1)

학습형 판단 정책([docs/33](../../docs/33_learned_planner_research.md))을 게임 밖에서 학습하기 위한 시뮬레이터 뼈대입니다. `planning::World`를 채우는 또 하나의 어댑터이고, 자차는 `drive_speed`의 코드로 결정을 실행합니다. 학습할 때와 게임에서 돌릴 때 관측과 실행기가 같은 코드입니다. ROS를 쓰지 않습니다.

## 빌드와 시험

저장소 루트에서:

```powershell
pixi run cmake -S apps/sim -B apps/sim/build -G Ninja -DCMAKE_BUILD_TYPE=Release
pixi run cmake --build apps/sim/build
pixi run ctest --test-dir apps/sim/build --output-on-failure      # C++ 시험 14개 + Python 시험
pixi run apps/sim/build/sim_baseline.exe --seeds 1,2,3            # 행동 트리 기준선과 속도
pixi run apps/sim/build/sim_baseline.exe --policy idm_mobil --seeds 1,2,3   # 두 번째 기준선
```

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
- **교통:** IDM(속도)과 MOBIL(차선 변경, 유럽식 비대칭: 왼쪽으로는 새 뒤차의 손해, 오른쪽으로는 옛 뒤차의 이득을 보고 오른쪽 편향 0.3 m/s²). 승용차 4–5 m·100–135 km/h, 세미트레일러는 견인차 6.0–6.9 m + 트레일러 11.3–13.8 m·70–90 km/h, 3차로 이상에서 세미트레일러는 오른쪽 두 차로만. 세미트레일러는 IDM 차량 하나이고 상자 두 개(트레일러의 `towed_by`=견인차 id)로 나옵니다.
- 교통은 자차 뒤 500 m·앞 1,200 m에 있고 밀도(기본 10대/km/차로)를 맞추게 가장자리에서 채웁니다. 자차는 교통에게 앞차·뒤차로 보입니다. `World.objects`에는 자차 뒤 150 m·앞 250 m의 상자가 들어갑니다(게임 GT 범위를 흉내).

## 실행 주기와 인터페이스

- 제어 50 Hz, planner(행동 트리·상태기계) 10 Hz, 결정은 `decision_dt_s`(기본 1.0 s)마다.
- `reset(seed, scenario)`, `step(action)`. 시나리오: 0 기본(3차로, 곡선, 10대/km/차로), 1 2차로, 2 4차로·16대/km/차로, 3 빈 도로, 4 시드로 무작위(차로 2–4, 밀도 4–18, 트럭 비율, 곡선, 시작 차로, 설정 속도).
- Python: `Ets2SimEnv(policy="external"|"behavior_tree"|"idm_mobil", scenario=0, **필드)`; `reset(seed, options)` → `(obs, info)`, `step(a)` → `(obs, reward, terminated, truncated, info)`, `info["action_mask"]`, `info["metrics"]`, `info["teacher_action"]`. 필드 이름은 `src/sim_capi.cpp`의 `apply`에 있습니다.
- 핸들은 서로 독립입니다. 여러 프로세스가 각자 DLL을 읽어 시뮬레이터를 하나씩 돌립니다(`apps/learn/vecenv.py`). 한 핸들을 여러 스레드에서 쓰면 안 됩니다.

### 정책 세 가지

| 정책 | `sim_create`의 번호 | 하는 일 |
|---|---|---|
| external | 0 | `step(action)`의 행동을 실행 |
| behavior_tree | 1 | 저장소의 행동 트리가 운전. 행동은 무시 |
| idm_mobil | 2 | 두 번째 기준선. 결정마다 `Sim::idm_mobil_action()`을 같은 행동 인터페이스로 실행. 행동은 무시 |

- **IDM+MOBIL 기준선:** 정책이 보는 `World`(차로와 상자)에서 트럭과 이웃 차의 IDM 가속도로 유럽식 MOBIL을 계산합니다. 정중함 0.3, 문턱 0.2 m/s², 오른쪽 편향 0.3 m/s², 새 뒤차 안전 감속 2 m/s²입니다. 오른쪽으로 갈 때는 지금 차로의 앞차가 계속 한계입니다(오른쪽 추월 금지). 마스크가 허락할 때만 change_left·change_right를 내고, 속도는 시나리오의 설정 속도와 시간 간격으로 ACC가 맡습니다.
- **교사 신호(`teacher_action`, C ABI `sim_teacher_action`):** 직전 결정 단계의 결정을 정책 행동으로 적은 것입니다. 행동 트리는 상태기계가 Idle일 때 그 단계에서 처음 차선 변경을 원한 쪽(change_left 또는 change_right), 아니면 keep입니다. 정책이 행동을 보낼 시점과 같습니다. IDM+MOBIL은 실행한 행동, external은 받은 행동입니다. reset 뒤에는 keep입니다.
- 자차가 깜빡이를 켰거나 차선 변경 중이면 교통은 그 차로로 자차 앞뒤 20 m 안에서 차선을 바꾸지 않습니다(`Traffic::step`의 MOBIL). 이것이 없을 때 IDM+MOBIL 기준선이 옆 차로에서 같은 차로로 들어오는 차와 부딪혔습니다.

### 행동

| 번호 | 행동 | 실행 | 마스크(0이면 못 함) |
|---|---|---|---|
| 0 | keep | 없음. 진행 중인 차선 변경은 계속 | 늘 1 |
| 1 | change_left | 차선 변경 의도를 상태기계에 넣음: Signal 3 s → WaitGap → 실행기가 간격이 비면 시작 → Done. 10 s 안에 시작하지 않으면 버림 | 왼쪽 차로가 있고 `gap_problem`이 비었고, 차선 변경·합류가 진행 중이 아니고 상태기계가 Idle |
| 2 | change_right | 같음, 오른쪽 | 같음 |
| 3 | speed_up | 설정 속도 +5 km/h(최대 90) | 최대 미만 |
| 4 | speed_down | −5 km/h(최소 40) | 최소 초과 |
| 5 | gap_shorter | 시간 간격 −0.3 s(최소 1.0) | 최소 초과 |
| 6 | gap_longer | +0.3 s(최대 3.0) | 최대 미만 |

마스크된 행동을 넣어도 그대로 실행기에 넘어갑니다. 실행기는 게임에서처럼 기다리거나 거절합니다.

### 관측 (잠정, 계약 C2가 확정)

길이 111의 float32입니다. 정의는 `src/observation.hpp`에 있습니다.

| 칸 | 내용 |
|---|---|
| 0–2 | 속도 /25, 설정 속도 /25 (m/s), 시간 간격 /3 s |
| 3–4 | 차로 번호 /3(0 맨 오른쪽), 차로 수 /4 |
| 5–6 | 왼쪽·오른쪽 차로 있음 |
| 7–8 | 실행기의 차선 변경 진행 쪽, 대기 중인 요청 쪽(−1 왼쪽, 1 오른쪽) |
| 9–14 | 상태기계 상태 one-hot(Idle, Signal, WaitGap, Execute, Done, Abort) |
| 15 | 상태기계의 쪽 |
| 16 | 따라가는 차로에서의 횡오프셋 /4.5 m |
| 17–20 | 앞차: 있음, 간격(범퍼 사이) /100 m, 상대 속도 /10 m/s, 1/TTC(0–2) |
| 21–110 | 차로 3개(따라가는 차로, 왼쪽, 오른쪽) × (앞 3대, 뒤 3대), 칸마다 5개: 있음, 그 차로에서의 상대 호 길이(상자 중심) /100 m, 상대 속도 /10 m/s, 길이 /20 m, 트레일러 여부 |

- 세미트레일러는 상자 두 개라 두 칸을 씁니다. 없는 차로와 빈 칸은 0입니다.
- 차로 번호, 차로 수, 시간 간격은 지금 `World`에 없습니다. 게임에서 같은 관측을 만들려면 planner 노드가 이 셋을 채워야 합니다.

### 보상과 끝 (잠정)

- 결정마다: 진행(기준선 호 길이, 25 m/s로 1 s면 1) − 0.1 × 이번에 시작한 차선 변경 수 − 앞차 TTC가 2 s 미만인 시간 × (2 − TTC)/2 − 0.05 × 오른쪽 차로 유지 위반 시간.
- **오른쪽 차로 유지:** 맨 오른쪽 차로가 아닌 동안, 오른쪽 차로의 간격이 비어 있고(`planning::gap_problem`) 그 차로에서 트럭 기준점보다 앞 150 m 안(상자 중심의 그 차로 호 길이)에 트럭보다 느린 차가 없으면 1초에 `keep_right_cost`(기본 0.05)만큼 뺍니다. planner와 같은 10 Hz로 보고, 차선 변경 중에는 보지 않습니다. 범위는 `keep_right_clear_m`(기본 150)입니다. 맨 오른쪽 차로 밖에 있던 시간은 `metrics`의 `out_of_right_s`, 벌점이 붙은 시간은 `keep_right_s`입니다.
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
| `tests/sim_test.cpp` | C++ 시험(ctest 이름 = 함수 이름). P3-4에서 더한 것: `TeacherActionFromTree`, `KeepRightReward`, `IdmMobilKeepsRightAndPasses`, `DomainRandomization` |
| `python/ets2sim.py`, `python/test_ets2sim.py` | ctypes 래퍼와 그 시험 |

## 빠진 것

- 경로 출구 event(`World.route`), 제한속도 변화, 곡선 속도(`curve_speed.hpp`: 이 도로의 곡선은 너무 완만해 걸리지 않음), 차로 끝(provider 파일 끝을 정지 차량으로 보는 규칙), 합류·분기 차로, 신호.
- 교통 모델을 게임 기록에 맞추기, 차량 크기·행동의 무작위화 폭 조정, 추월 금지(오른쪽 추월) 규칙.

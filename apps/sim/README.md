# 게임 없는 판단 계층 시뮬레이터 (P3-1)

[56 상호작용 정책](../../docs/learning/56_interactive_policy.md)에서 합성 교통의 같은 초기 상태에 서로 다른 행동을 적용해 학습하고 지도에서 MPPI와 함께 주행하는 방법을 설명합니다. `sim_city`의 기본 차로 판단은 기존 스택입니다. `--lane-policy`와 MPPI 작업자의 `--lane-options 가중치.pt`를 함께 주면 배운 차로 요청을, `--lane-mobil`만 추가하면 같은 실행기에 합성 도로의 IDM·MOBIL 요청을 연결합니다. 두 경우 모두 궤적 작업자는 계속 필요합니다. 경로·차로 끝 변경은 행동 트리가 우선 처리합니다.

`--check-lane-entries`는 위 두 실험 정책과 합성 도로의 `traj.options drive`에서 쓸 수 있습니다. 방향지시 중 두 차로 건너의 차량이 목표 차로에 들어오면서 트럭과 겹칠 것으로 보이면 차로 이동 요청을 보류합니다. 기본은 꺼짐입니다. `closed_loop.py plan`에서는 `--policy-sim-args=--check-lane-entries`로 전달합니다.

경로상 필요한 이동의 속도를 따로 실험하려면 `closed_loop.py plan`에 `--mppi-args="--samples 2048 --prepare-speed apps/learn/runs/decision/prepare/motion-effort.pt --prepare-choice effort"`를 전달합니다. `--prepare-speed`를 `--prepare-shadow`로 바꾸면 제안만 남깁니다. `--policy-sim-args=--prepare-ahead`를 함께 쓰면 목표 차로가 트럭 옆에 닿기 전, 방향지시 시간 안에 도달 가능한 지점에서 준비할 수 있습니다. 지도에서 위치와 속도를 읽으며 차로 변경 실행 조건은 유지합니다.

`--prepare-speed slot`은 목표 차로에서 각 감속으로 들어갈 수 있는 가장 이른 시점을 계산합니다. 이동을 시작하면 감속 제안을 해제합니다. 같은 후보로 학습한 정책은 `--prepare-speed apps/learn/runs/decision/prepare/slot-residual68.pt --prepare-choice effort`처럼 체크포인트로 지정합니다. `--prepare-shadow`는 체크포인트를 받습니다. 학습 방법과 최초 간격 계산의 효과를 [실험 56](../../docs/learning/56_interactive_policy.md#출구를-놓친-원인이-선택기였나-후보였나)에 구분했습니다.

같은 실행 조건에서 학습 효과를 비교할 때는 `--policy-sim-args="--check-lane-entries --lane-mppi-lever --prepare-ahead"`로 MPPI 방향지시를 양쪽에 적용합니다. `--mppi-args`에 `--lane-objective keep`을 넣으면 필요한 경로 변경을 유지하면서 자발적인 변경만 끕니다. `traj.options collect --profiles`로 모은 자료에서 `--representation motion`으로 학습한 가중치에 한해 `--lane-profiles`와 `--prepare-speed`를 함께 쓸 수 있습니다. 이때 차로 요청과 진입 준비 감속을 함께 고릅니다. `closed_loop.py summary --out <폴더> --route-root .`는 GPS 경로를 따라간 거리와 끝점 이격을 보고합니다. `own` GPS 경로에서 도착은 시뮬레이터의 정차 판정과 경로 진행률 99% 초과, 앞 범퍼와 목적지 사이 10 m 미만을 모두 요구합니다. 기준 밖 정차는 `off_goal`, 확인할 기록이 없는 도착은 `unverified_arrival`입니다. 원래 판정은 `sim_end`에 남습니다.

시뮬레이터에서 주변 교통 가정을 나눠 볼 수 있습니다. `--ai-speed map`은 도로별 희망 속도, `--traffic-window 573,646`은 트럭 주위 차량의 생성·제거 반경(m), `--ai-merge-headway-s 0`은 합류하는 차가 먼저 통과할 때 필요한 선행 시간(기본 3초)을 바꿉니다. 마지막 설정은 모델 오차에 따른 차이를 재는 실험입니다. `--inject`에서 `speed`는 희망 속도이고 `initial`로 초기 속도를 별도로 지정할 수 있습니다.

학습형 판단 정책([docs/33](../../docs/learning/33_learned_planner_research.md))을 게임 밖에서 학습하기 위한 시뮬레이터 뼈대입니다. `planning::World`를 채우는 또 하나의 어댑터이고, 자차는 `drive_speed`의 코드로 결정을 실행합니다. 학습할 때와 게임에서 돌릴 때 관측과 실행기가 같은 코드입니다. ROS를 쓰지 않습니다.

## 빌드와 시험

저장소 루트에서:

```powershell
pixi run cmake -S apps/sim -B apps/sim/build -G Ninja -DCMAKE_BUILD_TYPE=Release
pixi run cmake --build apps/sim/build
pixi run ctest --test-dir apps/sim/build --output-on-failure      # C++ 시험 17개 + City 시험 20개(S47) + Python 시험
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

견인차의 횡위치는 `LaneMerge`의 기준선(차선 변경은 `lane_change_lateral_acceleration_mps2`=0.9, `lane_change_min_s`=4, `control/defaults.hpp`의 기본값)을 오차 없이 따릅니다. `lateral_sim_test.cpp`에서 LCC가 기준선을 cm 단위로 따르므로 차선 변경 시간은 실제 합류 길이로 정해집니다(80 km/h에서 시작 뒤 5.4 s). LCC MPC와 측정 조향 계통을 매 프레임 돌리지 않는 이유는 속도입니다. ACC MPC 한 번이 이미 0.77 ms이고, 조향 계통은 판단 수준의 관측에 거의 영향이 없습니다. 트레일러는 연결점(구동축 뒤 0.478 m)과 유효 축거 7.851 m의 운동학 모델로 따라오며, 충돌과 교통의 차로 점유에 트레일러 상자를 씁니다.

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

행동과 마스크는 계약 C2([docs/38](../../docs/learning/38_policy_contract.md))입니다.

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

길이 118의 float32이고 [docs/38](../../docs/learning/38_policy_contract.md)의 표 그대로입니다. 구현은 planner의 `planning/policy_io.hpp`이고 `src/observation.hpp`는 그 이름들을 `sim::`으로 가져오기만 합니다.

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

실제 지도의 한 구역(계약 C1 차로 그래프, [docs/37](../../docs/game/37_lane_graph_file.md))에서 AI 교통과 자차를 닫힌 루프로 돌립니다. 시내(교차로, 신호, 양보, 정지 표지판, 목적지)의 판단을 게임 없이 시험하고, 학습 플래너의 자료(장면과 자차가 실제로 달린 앞 8초 궤적)를 만드는 것이 목적입니다. 위의 합성 고속도로 시뮬레이터와 Python 바인딩은 그대로이고, 새 기능은 새 소스(`src/city/`)와 새 대상(`ets2sim_city`, `sim_city`, `city_test`)입니다.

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

- **자차의 차로 파일은 provider가 씁니다.** 게임과 같은 코드(`map_lane_provider`의 follow)가 자차 위치로 차로 파일을 만들고, planner는 그 파일을 `planner_node.cpp`와 같은 방식으로 읽습니다(신호·차단기·교차로·충돌 지점·제한속도·정지/양보 표지판 event 전부). `apps/replay`와 같은 stdin snapshot 방식이고, 시뮬레이터가 답을 받을 때까지 기다리므로 실시간보다 빨리 돌아도 결과가 같습니다. 예외가 하나 있습니다. provider는 옆 차로가 없을 때 다시 찾는 간격에 벽시계(2 s)를 씁니다. `f5cd50b` 전에는 이 조건뿐이라 실시간보다 8–10배 빨리 돌면 80–100 m 추가 차로를 놓쳤습니다(S49b, koln 셋째 출구). 지금은 트럭이 10 m 갈 때마다도 찾지만, 서 있거나 느릴 때는 배율에 따라 재탐색 횟수가 조금 다를 수 있습니다. 묶음을 비교할 때는 같은 provider 빌드를 쓰고, 그 경로와 실시간 배율을 적습니다. C1 그래프와 차로 파일은 같은 provider 규칙으로 만든 것이라 선이 cm 단위로 같습니다(docs/37).
- **planner**: 저장소의 행동 트리를 그대로 돌립니다. 런처의 "교통 규칙" 스위치처럼 정지 종류 전부(신호, 차단기, 목적지, 교차로 양보, 정지 표지판), 교차로 회전 깜빡이, 양보의 교차로 속도 상한을 켭니다. 추월은 런처 기본값처럼 `confirm`(제안만)이고, `--overtake auto`이면 추월과 오른쪽 차로 복귀를 스스로 합니다(S36부터 차선 변경을 실행함).
- **자차 종방향**: `gt_drive_node.cpp`의 순서 그대로입니다. 플랜트는 합성 시뮬레이터와 같은 0.4 s 지연 질점이고, 2 m/s 아래와 HOLD에서는 `longitudinal_test.cpp`의 저속 모형(페달 출력, 기어 크리프)을 씁니다. 기어와 엔진 회전수는 속도로 정합니다(약 2.2 m/s마다 한 단).
- **자차 횡방향**(S36, `--lateral drive`가 기본): 아래 "횡방향 사슬과 표본 v2"를 봅니다. `gt_drive_node.cpp`의 횡방향 사슬을 같은 순서로 돌려 측정 플랜트(조향 1차, 굴절차 운동학)를 몹니다. S36 전 모형(구동축이 따라가는 차로 위 `LanePath::local`을 정확히 따라가고 트레일러는 `sim.cpp`의 연결각 모형)은 `--lateral snap`으로 남겼습니다.
- **AI 교통**: 차로 끝마다 다음 차로를 고르고(직진 3배 가중), IDM으로 앞차를 따릅니다. 교차로 진입선 앞에서 신호(적색·적색 뒤 황색은 섬, 황색은 3 m/s² 안에 설 수 있으면 섬)와 우선권을 봅니다. 우선권은 서술자의 `PriorityModifier`(planner의 충돌 event와 같은 값)이고, 우리 차로의 충돌 지점마다 우선권이 높은(같으면 먼저 오는) 흐름의 차(AI와 자차)를 그 구역에 들어가고 나오는 시각으로 계산해 앞뒤 1.5 s 안에 겹치면 기다립니다. 우선권이 낮은 흐름이라도 이미 교차로 안에 있거나 설 수 없을 만큼 빠른 차(2.5 m/s² 초과)에게는 양보합니다. 25 s 넘게 기다리면 갑니다. 경로 앞 30 m 안에서 방향이 45° 안인 AI 상자(다른 차로의 차)도 앞차로 봅니다. 자차는 S47부터 상자와 앞으로 3 s 동안 휩쓸 영역으로 봅니다(진입선에서 기다림, 길 위에서 섬, 맞은편이면 차로 안에서 비킴, 아래 "AI 규칙과 충돌 원인 (S47)"). 그래프의 `entries`에서 생기고(포아송, 경로 차로 시간당 420대, 곁가지 180대, 앞이 비었을 때만) 끝 차로에서 사라집니다. S47부터 게임처럼 C1 class `no_vehicles` 길에서는 생기지 않고 그 길로 가지 않습니다. 승용차(3.9–4.9 m), 승합차(15%), 버스·단차 트럭(5%, 10–12 m)이고, 기본 희망 속도는 50 km/h × 0.9–1.1입니다. `--ai-speed map` 실험에서는 [C1](../../docs/game/37_lane_graph_file.md)의 `speed_mps`에 같은 차량별 배율을 적용하고 다음 차로가 느리면 기존 곡선 감속 범위에서 미리 줄입니다. 정보가 빠진 곳에는 50 km/h를 쓰고 직접 넣은 차량의 지정 속도는 유지합니다.
- **충돌 지점**: 덤프의 교차 레코드(교차·합쳐짐·같은 흐름 교차)를 C1 차로에 투영하고, 레코드가 없는 차로 쌍은 기하(선이 교차, 끝점 공유)로 더합니다. 덤프가 없으면 기하만 쓰고 우선권은 회전으로 추정합니다(직진 12, 우회전 11, 좌회전 10; 곁가지는 6, 5, 4).
- **신호**: 게임처럼 신호마다 녹색·황색·적색·적색 뒤 황색 길이, 주기, 시작 차이가 있고 위치는 `(공통 시각 + 시작 차이) mod 주기`입니다([docs/34](../../docs/game/34_game_traffic_state.md)). 기록에서 본 신호는 그 시간표(`city_signal_plans.py`), 나머지는 기록에서 가장 흔한 쌍(Minor 16/3/32/1 s, Major 24/3/24/1 s, 주기 52 s, Major 시작 차이 30 s)입니다. 교차로마다 공통 시각의 원점을 시드로 뽑습니다. planner에는 그래프의 모든 신호가 SemaphoreState 항목으로 갑니다.
- **player_blocked**(C1, 2026-12-01): 플레이어 트럭만 막는 건물이 가로지르는 차로입니다. AI는 지나가고, 시뮬레이터가 그래프 위에 만드는 자차의 경로(목적지 선, AI가 보는 자차 계획)는 이 차로를 피합니다. 자차 자신은 provider의 차로를 따르므로 provider가 피합니다. 칸이 없는 옛 파일은 막힘 없음으로 읽습니다.

## 돌리는 법

provider는 `apps/replay/out/provider`의 빌드(main)를 `apps/sim/out/provider`로 복사해 씁니다(provider가 빌드 폴더에 캐시를 쓰므로 따로 둠). 게임 압축 파일은 읽기만 합니다.

```powershell
# 빌드와 시험(자기 빌드 폴더)
pixi run cmake -S apps/sim -B apps/sim/build-s36 -G Ninja -DCMAKE_BUILD_TYPE=Release
pixi run cmake --build apps/sim/build-s36 -j 2
pixi run ctest --test-dir apps/sim/build-s36          # 기존 18개 + City 20개(S47) + StripTools(S42); BaselineTenMinutes는 ETS2_SLOW_TESTS=1일 때만

# 지도 구역 하나: C1 그래프(약 10 s)와 그 교차로 prefab 덤프(약 2분, 한 번만)
$G = 'D:\SteamLibrary\steamapps\common\Euro Truck Simulator 2'
research/tools/dotnet10/dotnet.exe apps/sim/out/provider/map_lane_provider.dll --game $G --export-lane-graph --from 7084.25,18881.0,-156.75 --distance-m 2500 --out apps/sim/out/maps/de-city-2500.json
# 그래프의 junction 차로 item(uid)을 쉼표로 이어 줍니다
research/tools/dotnet10/dotnet.exe apps/sim/out/provider/map_lane_provider.dll --game $G --dump-junction <uid,uid,...> > apps/sim/out/maps/de-city-2500.junctions.json
# 기록의 신호 시간표
apps/learn/.venv-cuda/Scripts/python apps/sim/python/city_signal_plans.py bridge/recordings/20261201-010731-6e11b4e7/bag apps/sim/out/maps/drive1.signals.json

# 에피소드 하나와 그림
pixi run apps/sim/build-s36/sim_city.exe --graph apps/sim/out/maps/de-city-2500.json --junctions apps/sim/out/maps/de-city-2500.junctions.json --signals apps/sim/out/maps/drive1.signals.json --provider apps/sim/out/provider/map_lane_provider.dll --game $G --out apps/sim/out/de-city-seed1 --seed 1
apps/learn/.venv-cuda/Scripts/python apps/sim/python/city_render.py apps/sim/out/de-city-seed1 --graph apps/sim/out/maps/de-city-2500.json
```

| `sim_city` 옵션 | 기본값 | 뜻 |
|---|---|---|
| `--graph`, `--junctions`, `--signals` | — | C1 그래프, 그 prefab 덤프(없으면 기하와 추정), 신호 시간표(없으면 기본값) |
| `--provider`, `--game`, `--dotnet` | —, `ETS2_DIR`, `research/tools/dotnet10/dotnet.exe` | provider DLL, 게임 폴더, .NET |
| `--lane-file` | — | provider 대신 고정 차로 파일(시험용) |
| `--out` | — | 출력 폴더. provider의 차로 파일은 `<out>/work/lane` |
| `--seconds`, `--seed` | 900, 1 | 에피소드 길이, 시드(교통, 신호 원점) |
| `--start x,y,heading`, `--goal x,y`, `--goal-back`, `--no-goal` | 그래프의 시작, 경로 끝 60 m 전 | 목적지가 켜져 있으면 명시한 좌표를 우선합니다. `--route`에 경로선이 있으면 그 선을 쓰고, 없으면 그래프에서 이어진 차로를 씁니다. `metrics.json`의 `goal_xy`는 목표 좌표, `final_goal_distance_m`는 종료한 트럭 기준점과 그 좌표 사이의 평면 직선거리입니다. |
| `--set-speed`, `--start-speed` | 60, 30 km/h | ACC 설정 속도(제한속도가 덮음), 시작 속도 |
| `--density`, `--spawn-route`, `--spawn-branch`, `--ai-speed`, `--no-traffic` | 10/km, 420/h, 180/h, 50 km/h | AI 교통. `--ai-speed map`은 생성한 차량에 C1 차로 종류별 주행 속도를 사용한다. 표지판 제한속도와는 다르다. |
| `--virtual-lead-range` | 0 | 0보다 크면 차로 끝·정지 지점 가상 앞차를 이 거리 안에서만 더 줌(P3-3a의 우회). 0이면 `drive_speed`의 규칙(`control/acc_leads.hpp`)만 씀 |
| `--no-taps` | 켜짐 | HOLD에서 운전자의 가속 페달 누름 흉내를 끔 |
| `--no-samples`, `--log-radius` | 켜짐, 160 m | 학습 표본, 기록에 넣는 AI 범위 |
| `--lateral` | `drive` | 자차 횡방향: `drive`(S36, `drive_speed`의 횡방향 사슬과 측정 플랜트), `snap`(S36 전: 차로 위에 고정) |
| `--junction-paths` | 꺼짐 | `drive_speed`의 크게 돌기(`junction_paths`, 런처의 시험 스위치). 켜면 provider가 장면 파일(반경 180 m)도 씀 |
| `--turn-conflicts` | 꺼짐 | S51: `drive_speed`의 `turn_conflicts`(C9, docs/43). 예측 헤더가 든 L3 빌드에서만(아래 "좁은 회전과 맞은편 차") |
| `--inject` | — | S51: 정해진 때 AI 차 하나를 놓음(여러 번). 형식은 아래 "좁은 회전과 맞은편 차" |
| `--overtake` | `confirm` | planner의 `overtake_policy`. `auto`면 추월과 오른쪽 차로 복귀를 실행함(`drive`만) |
| `--lane-departure-s` | 1 | 움직이는데 LCC가 이만큼 조향하지 않으면 끝냄(`lane_departure`) |
| `--route` | — | provider follow에 넘기는 경로 파일(`--route`). walker가 경로 위 prefab에서 경로의 출구를 고르고, 지금 차로로 그 출구에 못 가면 `route_lane_mismatch`를 내서 planner가 차선을 바꿈(아래 "경로 띠와 병렬 배치") |
| `--max-standing-s` | 0 | 0보다 크면 이만큼 서 있으면 끝냄(`standing`, S42). 교차로 안에서 막힌 AI 줄 뒤에서 서 있는 표본이 배치를 채우지 않게 함 |
| `--sample-every`, `--future-step`, `--future-s`, `--past-step`, `--past-s` | 0.5, 0.1, 8, 0.5, 1 s | 표본 간격, 앞 궤적 간격과 길이, 물체 과거 간격과 길이(C7 v2) |
| `--map-name`, `--commit` | 그래프 파일 이름, `git rev-parse HEAD` | `samples.meta.json`의 `map`, `commit` |

### 입력 폴더 다시 만들기 (2026-12-12)

`apps/sim/out/maps*`는 실험 출력이 아니라 sim의 입력입니다. 디스크를 정리할 때 지우지 않습니다. 지워졌다면 아래 순서로 다시 만듭니다. provider는 `apps/sim/out/provider`, 게임 폴더는 `$G`입니다.

- **`maps`: C1 그래프 세 개와 그 덤프**
  - `--export-lane-graph`의 `--from`/`--distance-m`:
    - `de-city-2500`: `7084.25,18881.0,-156.75` / 2500
    - `de-start`: `7306.35,18705.9,112.27` / 1200
    - `drive4-rb`: `-8245.42,-50789.97,-94.36` / 2000
  - 덤프에 넘기는 uid 목록은 `city_strips.graph_summary(<그래프>)["junction_items"]`를 쉼표로 이은 것입니다.
  - 신호 시간표는 위 `city_signal_plans.py` 명령으로 만듭니다.
- **`maps-s42`**
  - 먼저 `apps/sim/out/provider/sdmap-cache.bin`을 `maps-s42/sdmap-cache.bin`으로 복사하고, 모든 `make`에 `--sdmap-cache`로 그 파일을 넘깁니다.
  - `c1route`로 만드는 띠: `de-city-2500`, `de-start`(둘 다 `--signals maps/drive1.signals.json`), `drive4-rb`. 이름은 `s42-<이름>`입니다.
  - `city_strips.py make`로 만드는 띠(띠 이름 ← 경로 파일, item 범위):

    | 띠 | 경로 파일 | item 범위 |
    |---|---|---|
    | `s42-sd-dijon` | `research/junction_turn/lanes/tmp/city_dijon.route.json` | 270–307 |
    | `s42-sd-koln` | `research/junction_turn/lanes/tmp/city_koln.route.json` | 380–427 |
    | `s42-drive2-exit` | `apps/replay/out/routes/drive2-rev1-reconstructed.route.json` | 전체 |
    | `s42-drive5-city` | `apps/replay/out/routes/drive5-rev1.route.json` | 전체 |
    | `s42-drive4-town` | `apps/replay/out/routes/drive4-rev1.route.json` | `--from-item 1` |
    | `s42-drive3-city` | `bridge/recordings/logs/20261201-110751/follow-lane.route.json` | `--from-item 2` |
    | `s42-drive4-road1`·`road2`·`road3` | `apps/replay/out/routes/drive4-rev3.route.json` | 0–42, 42–102, 102–159 |
- **`maps-s47`, `maps-s54`:** 아래 "여러 차로 도시 띠"와 "출발 도시 띠"의 명령 그대로입니다.
- **`maps-s51`:** S51의 `turn_scenes.py strips`로 만듭니다. 이 도구는 저장소에서 빠졌으므로 `git show 2e162bb^:apps/sim/python/turn_scenes.py`로 꺼내 경로를 맞춰 씁니다.
- **MPPI 72주행 계획(`apps/sim/out/mppi72`)**
  1. `city_batch.py plan --maps apps/sim/out/maps-s42 --seeds 16-19 --auto-share 0 --lanes all --turns none --traffic-per-route --seconds 600 <모으기 계획의 띠별 --extra> --out base.json`
  2. `closed_loop.py plan --from-plan base.json --policies teacher,mppi --dump --policy-sim-args="--sample-every 0.1 --route-ahead 250 --lane-radius 150 --object-radius 120 --direct-control" --out plan.json`
- **지금 provider와의 차이:** 막힌 출구를 피하므로 `s42-de-city-2500`의 경로가 2,574 m이고 회전 이탈이 2개입니다. 다른 S42 띠의 회전 이탈 수도 아래 표와 다릅니다. 다시 만든 띠로 돌린 결과는 옛 배치 결과와 바로 비교하지 않습니다.

## 출력

| 파일 | 내용 |
|---|---|
| `metrics.json` | 끝난 이유(`arrived`, `collision`, `passed_destination`, `left_strip`, `stuck`: 운전자 누름 5번에도 출발하지 못함, `lane_end`, `lane_departure`: 움직이는데 LCC가 1 s 넘게 조향하지 않음, `standing`: `--max-standing-s`보다 오래 서 있음, `timeout`), 걸린 시간, 진행 거리, 평균·최고 속도, 충돌, 적색 통과(앞범퍼가 적색 신호의 정지선을 넘음), 정지 목록(시각, 위치, 길이, 이유: 신호·교차로 양보·정지 표지판·목적지·차단기·앞차·차로 끝), ACC 비상 제동 진입, 운전자 누름(`driver_taps`), `drive_speed`가 스스로 준 재출발 입력(`stack_resumes`, `acc_leads.hpp`의 `HoldRelease`), 막혔을 출발(`launch_blocks`), AI 수·강제 진입·AI끼리 겹침, 단계별 비용(`lateral`, 그 가운데 `lcc_mpc`, `junction_turns`), 실시간 대비 속도, 횡방향 지표(`lateral`: 아래 "횡방향 사슬과 표본 v2"), 쓴 표본 수 |
| `episode.jsonl` | 0.2 s마다 자차(위치, 방향, 속도, 가속도, 연결각), planner 정지(이유, 거리), 깜빡이 레버, `lat`(`drive`: 적용 조향, 쓰는 차로에서의 횡 위치, 그 자리의 합류 경로 횡 위치, LCC 상태 0 꺼짐·1 조향·3 찾는 중, 차로 파일 0 따르는 파일·−1/1 옆, 진행 중 차선 변경, LCC MPC 상태), ACC 앞차와 모드, AI 상자(차로, 대기 이유), 신호 상태 |
| `decisions.jsonl` | planner 판단 문구가 바뀔 때, 정지가 끝날 때, 적색 통과, `drive_speed`의 재출발 입력(`acc resume`, 이유), 운전자 누름(`driver tap`), LCC 상태 바뀜(`lcc`), 차선 변경(`lane change waits`·`start`·`done`·`interrupted`, 요청 철회), 크게 돌기 기록(`junction turn`), 차로 이탈(`lane departure`); 정책이 몰 때(`--traj-policy`) 차선 변경 동안 목표 차로를 쓰는 차로로 둔 것(`lane kept for the lane change`, 변경마다 한 줄: `offset_m` 지금 목표 차로에서 떨어진 거리, `start_offset_m` 시작 때 떨어진 거리)과 트럭이 있는 차로를 다시 잡은 것(`lane re-found`: `offset_m`, `changing`, `from_side`·`to_side`, `same_path`) |
| `samples.jsonl` | 학습 표본, 계약 C7 v2([docs/42](../../docs/learning/42_trajectory_yard_sample_contracts.md)): 0.5 s마다 자차 좌표계(구동축 원점, x 앞, y 왼쪽)의 장면(아래 "횡방향 사슬과 표본 v2")과 자차가 실제로 달린 앞 8초 궤적(0.1 s마다 x, y, 방향, 속도, 연결각) |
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

- AI: 차선 변경 없음, 트레일러 달린 트럭 없음(단차 상자), 차로별 제한속도 없음(50 km/h 기준), 반대 방향 차로와 교차로를 곧게 가로지르는 흐름은 C1 띠에 없음(띠에 드나드는 흐름만 있음). 우선권 값은 게임 서술자의 것이지만 간격 수용과 시각 계산은 이 모형의 것입니다. 주차 차량 없음. 자차 150 m 안의 진입 차로에서는 생기지 않음(`spawn_clear_m`, P1-12: 띠 가장자리의 진입 차로가 교차로 안일 수 있음). AI끼리는 경로 앞 45° 밖의 상자를 보지 못함(자차의 상자와 휩쓸 영역은 S47부터 방향과 상관없이 봄). 맞은편 자차를 피해 차로 안에서 비키기만 하고 차로를 넘지 않음.
- 신호: 공통 시각이 게임 시계와 맞지 않음(교차로마다 무작위), 휴면 없음, 게임이 만들지 않는 신호(목록에 없는 키)도 모두 있음, 차단기는 늘 열림.
- 자차: 횡방향 플랜트는 측정한 조향 1차와 굴절차 운동학이고 타이어 미끄러짐이 없음(조향 지연은 게임에서 0프레임으로 쟀으므로 넣지 않음, [docs/29](../../docs/vehicle/29_reference_truck_dynamics.md)의 "트레일러 저속 선회·후진"; 3프레임은 그 전 `research/junction_turn`의 가정)(`--lateral snap`은 S36 전의 오차 없는 운동학), 경사 없음, 질량 사전값 없음(ACC가 20.3 t에서 학습; 플랜트가 질량을 쓰지 않으므로 `drive_speed`의 트레일러 없는 사전값 규칙은 넣지 않음).
- planner 입력: 교통 GT가 늘 새것(0.5 s 오래됨 없음), 신호 목록 64개 제한 없음, 지금 제한속도는 SDK가 아니라 차로 파일의 `speed_limit` event로 정함.
- 운전자: HOLD에 1 s 넘게 있고 기다릴 것(가까운 정지선, 서 있는 가까운 앞차)이 없는 상태가 1 s(반응 시간) 이어졌는데 `drive_speed`가 재출발 입력을 주지 않았으면 가속 페달을 누른 것으로 봄(`driver_taps`). P1-12 전에는 반응 시간이 없어 `drive_speed`의 재출발과 같은 프레임에 누름이 세어졌습니다.

## 횡방향 사슬과 표본 v2 (S36, 2026-12-04)

자차를 차로 위에 고정하지 않고, 게임 스택의 횡방향 사슬로 측정 플랜트를 몹니다. 학습 표본의 앞 궤적이 이제 실제 조향(LCC MPC의 추적 오차, 회전에서 안쪽으로 붙기, 차선 변경)을 담습니다.

- **플랜트**(`src/city/truck_plant.hpp`): 조향은 1차(`d적용/dt = a(v)·입력 − c(v)·적용`, 지연 없음, 적용 한계 1.0, 변화율 0.83 /s까지), 앞바퀴각 = 0.707 × 적용입니다. a(v)는 정지·5·10·15 km/h에서 저속 회전 측정(2026-12-01: 0.74, 0.63, 0.60, 0.61), 20–80 km/h에서 태그 액슬을 든 2026-10-20 sysid(0.569, 0.488, 0.404, 0.315), 그 위는 `VirtualEps`의 표이고, c(v)는 같은 sysid입니다(0–20 km/h는 0에서 0.933까지 직선). 트랙터는 구동축(`base_link`) 둘레의 자전거 모형이고 유효 축거 L1 = 3.126 + 0.276·δ²입니다. 트레일러는 구동축 0.513 m 뒤 오륜에서 운동학으로 끌리고, 킹핀에서 무미끄럼점까지 7.937 m입니다([docs/29](../../docs/vehicle/29_reference_truck_dynamics.md)의 측정).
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

장거리 평가에서 지도 공급기는 50 Hz 제어 25프레임마다 호출합니다. 이전에 누적 시각의 나머지로 판단하던 버전은 1,418.5초 이후 공급기 갱신이 멎으므로 그 이후의 차로 끝 정지를 정책 간 차이로 해석할 수 없습니다. [녹화 경로 비교](../../docs/learning/56_interactive_policy.md)를 참고하세요.

### 띠 만들기 (`python/city_strips.py`)

`city_signal_plans.py`에 `--route-out <경로.json>`을 주면 같은 녹화에서 `/ets2/map/route`의 길이가 가장 긴 GPS 경로도 꺼낸다. 재탐색으로 여러 경로가 있을 때 하나를 통째로 골라 `city_strips.py make --route`에 넘긴다. 녹화의 경로와 신호 주기를 쓰더라도 신호의 시작 시각과 주변 교통은 시드에 따라 달라진다.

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

- **충돌 31개**(212개 가운데, 같은 사건을 묶으면 27개). 위의 띠 출구 문제를 고친 뒤 21개(17개 사건)가 남았습니다. 교차로에서 AI가 자차 옆이나 트레일러로 들어옴 7(de-city t4n0·t7n2, drive2 t15n1·t30n0, drive4-road1 t12n2, drive5 t24n0; drive2 t15n1은 자차가 "go (our priority)"), 맞은편 AI와 스침 7(회전 중 트랙터 앞 모서리나 트레일러, 좁은 양방향 길의 직진. drive2 t27n0에서는 우회전 중 트랙터 왼쪽 앞 모서리가 맞은편 차로 중심에서 0.21 m), 끼어든 AI 때문에 자차가 세게 줄인 뒤 뒤 AI가 받음 1(dijon, AI 98), 합류하는 AI를 자차가 받음 1(drive4-road2, "emergency: lead 0.1 s away"), S36의 de-start 1입니다. AI 모형(차로 점유만 보고 자차 상자의 휩쓸린 영역은 보지 않음)과 좁은 길의 기하를 더 봐야 합니다. 충돌까지의 표본은 스택의 주행이므로 그대로 씁니다. S47에서 원인을 나누고 AI 쪽을 고쳤습니다(아래 "AI 규칙과 충돌 원인 (S47)").
- **koln에서 고속도로 출구를 놓침**: 경로 차선 변경이 오른쪽 차로로 가야 할 때 그 차로가 "that lane leaves this one within the lane change"(차선 변경 길이 안에서 갈라짐)로 기다리다 요청이 철회되고(104.2 s), 자차가 경로 밖 차로로 가서 띠를 벗어났습니다(12개 모두 `left_strip`). 갈라지는 출구 차로로 들어가는 차선 변경을 더 일찍 시작하거나 허용하는 일은 planner·`drive_speed` 쪽입니다.
- **교차로 안에 막힌 AI 줄**: drive2-exit의 `standing` 9개(그리고 drive4-road2 3개)는 교차로 안에서 서로 막힌 AI 줄 뒤에서 120 s 서 있은 것입니다. AI 교통의 교착 규칙(지금은 오래 기다린 AI를 강제로 보냄)을 더 봐야 합니다. S47에서 고쳤습니다(줄 맨 앞 차가 뒤에 선 차에게 양보함).

### 모으기 계획 (규칙 교사가 정해진 뒤, 아직 돌리지 않음; S47에서 새 띠와 비율을, S54에서 origin 띠와 C9 옵션을 고침)

```powershell
py -3 apps/sim/python/city_batch.py plan --maps apps/sim/out/maps-s42 --seeds 1-4 --auto-share 1 --traffic-per-route --seconds 600 `
  --extra "s42-drive2-exit=--set-speed 90 --max-standing-s 120" --extra "s42-sd-dijon=--set-speed 90 --max-standing-s 120" `
  --extra "s42-sd-koln=--set-speed 90 --ai-speed 70 --max-standing-s 120" --extra "s42-drive4-road1=--set-speed 90 --ai-speed 70 --max-standing-s 120" `
  --extra "s42-drive4-road2=--set-speed 90 --ai-speed 70 --max-standing-s 120" --extra "s42-drive4-road3=--set-speed 90 --ai-speed 70 --max-standing-s 120" `
  --extra "s42-drive4-town=--set-speed 90 --ai-speed 70 --max-standing-s 120" --extra "s42-de-city-2500=--max-standing-s 120" `
  --extra "s42-de-start=--max-standing-s 120" --extra "s42-drive3-city=--max-standing-s 120" --extra "s42-drive4-rb=--max-standing-s 120" `
  --extra "s42-drive5-city=--max-standing-s 120" --common-args "--junction-paths --turn-conflicts" --out apps/sim/out/collect/plan.json
# S47: 여러 차로 도시 띠 3개(S54: s47-sd-origin은 뺌. 출발이 양쪽 끝이 막힌 숨은 길이라 S53)
py -3 apps/sim/python/city_batch.py plan --maps apps/sim/out/maps-s47 --strips s47-sd-calais,s47-sd-kassel,s47-sd-stuttgart --seeds 1-4 --auto-share 1 --traffic-per-route --seconds 600 `
  --extra "s47-sd-calais=--set-speed 90 --max-standing-s 120" --extra "s47-sd-kassel=--set-speed 90 --max-standing-s 120" `
  --extra "s47-sd-stuttgart=--set-speed 90 --max-standing-s 120" --common-args "--junction-paths --turn-conflicts" --out apps/sim/out/collect/plan-s47.json
# S54: 숨은 길 뒤에서 시작하는 출발 도시 띠
py -3 apps/sim/python/city_batch.py plan --maps apps/sim/out/maps-s54 --seeds 1-4 --auto-share 1 --traffic-per-route --seconds 600 `
  --extra "s54-sd-origin=--set-speed 90 --max-standing-s 120" --common-args "--junction-paths --turn-conflicts" --out apps/sim/out/collect/plan-s54.json
# 세 계획을 같은 폴더로(이름이 겹치지 않음). --exe는 커밋된 ros2 헤더(C9가 든 L3)와 S54의 AI 규칙으로 컴파일한 빌드
# (작업 트리의 L3가 고치는 중이면 -DETS2_STACK_ROOT=<git archive 사본>으로 빌드, 아래 S54 절). run의 기본값은 build-s42
py -3 apps/sim/python/city_batch.py run --plan apps/sim/out/collect/plan.json --out apps/sim/out/collect --jobs 2 --gzip-episode --exe <빌드>/sim_city.exe `
  --provider apps/sim/out/provider-12bd984/map_lane_provider.dll
py -3 apps/sim/python/city_batch.py run --plan apps/sim/out/collect/plan-s47.json --out apps/sim/out/collect --jobs 2 --gzip-episode --exe <빌드>/sim_city.exe `
  --provider apps/sim/out/provider-12bd984/map_lane_provider.dll
py -3 apps/sim/python/city_batch.py run --plan apps/sim/out/collect/plan-s54.json --out apps/sim/out/collect --jobs 2 --gzip-episode --exe <빌드>/sim_city.exe `
  --provider apps/sim/out/provider-12bd984/map_lane_provider.dll
py -3 apps/sim/python/city_batch.py summary --out apps/sim/out/collect
```

- **S54에서 고친 것.** 모든 실행에 `--junction-paths --turn-conflicts`(`plan --common-args`)를 줍니다. 교사가 회전에서 C9 판단(43-1b, L3 4c13b31)으로 움직이고, 회전 기록(`turns`)이 남습니다. 출발 도시 띠는 `s47-sd-origin`(18경로) 대신 `s54-sd-origin`(10경로, 아래 "S54" 절)입니다. 실행은 688개에서 656개가 됩니다. S42 띠 460, S47 띠 3개 156, S54 띠 40입니다. 표본 수와 차선 변경 비율의 예상은 S47 때 것이라 origin 몫(S47 띠 표본의 약 1/4)만큼 바뀝니다. 다시 세지 않았습니다. provider는 S53의 `provider-12bd984`입니다. f5cd50b와 다른 것은 장면 교차로 줄의 새 키 둘(prefab, 곡선 번호)뿐이라 시뮬레이터 결과는 같습니다.

- **띠 × 시드 × 옵션**: 16개 띠(S42 12개, S47 4개), 시드 1–4, 여러 차로 띠는 모두 `auto`, `--traffic-per-route`입니다. 회전 이탈 경로는 지금의 `strip.json` 그대로이고, S42 시험 뒤 더한 koln 4개와 drive2 1개가 들어 있습니다(S47에서 시험함). 실행은 688개입니다. S42 띠가 460개(여러 차로 띠 328, 한 차로 띠 132), S47 띠가 228개(모두 여러 차로)입니다.
- **추월은 `auto`만**: 같은 장면에서 `confirm`은 느린 앞차 뒤에 남고 `auto`는 추월하므로, 섞으면 교사 궤적이 장면만으로 정해지지 않습니다(조건 없는 궤적 정책에는 서로 다른 답). 학습할 정책은 운전자 확인 없이 도는 스택이므로 `auto`로 모읍니다. `confirm`은 따로 평가용으로 둘 수 있습니다(시드 9, `--auto-share 0`).
- **`--traffic-per-route`**: 시험 배치의 같은 줄 23%를 없애고, (띠, 시드) 묶음이 경로마다 따로 생겨 나눔이 고르게 됩니다(시험 배치는 31묶음뿐이라 차선 변경 표본의 52%가 시험으로 감).
- **예상**: S42 띠는 시험 배치의 종류별 평균으로 표본 약 142,000개, 차선 변경 줄 약 8,300개(5.9%)입니다. S47의 같은 계획에서 실행당 표본과 `confirm`의 차선 변경 비율은 S42와 같았습니다. S47 띠는 S47 시험(시드 1)의 4배로 표본 약 54,000개, 차선 변경 줄 약 6,200개(11.4%)입니다. 모두 표본 약 196,000개, 차선 변경 줄 약 14,500개(7.4%, `ego.lane_change.state` 기준; traj 상황 기준은 더 높음)입니다. 벽시계는 S47 시험의 속도(둘씩, 실행 하나에 S42 띠 12.1 s, S47 띠 8.7 s)로 약 2.1시간입니다. 디스크는 `samples.jsonl` 약 2.3 GB(11.2–12.3 KB/표본), v2 캐시 약 4.6 GB(23.4 KB/표본), `episode.jsonl.gz` 약 0.05 GB로 모두 약 7 GB입니다.
- **차선 변경 줄의 목표는 5–8%(그리고 모두 5,000줄 이상)입니다.** 이유: 여러 차로 길에서 `auto` 교사가 스스로 내는 비율이 8–11%이고 한 차로 길은 0%이므로, 그보다 훨씬 높게 맞추면 교사가 실제로 하지 않는 만큼 차선 변경을 더 보게 됩니다(단일 궤적 머리는 차선 유지와 변경을 평균 내는 쪽으로 흔들림). 반대로 상황별 평가에서 `lane_change` 칸이 안정하려면 시험 쪽에 1,000개쯤 있어야 하고, 시험 몫 20%면 모두 5,000개가 필요합니다. 더 필요하면 모을 때가 아니라 학습할 때 표본 가중으로 올립니다. 위 계획은 7.4%, 14,500줄로 이 안에 듭니다(S42 띠만이면 5.9%).
- **띠별 비율**: S47 띠의 차선 변경 줄은 calais 1.9%, origin 7.4%, kassel 15.5%, stuttgart 23.4%입니다. stuttgart는 실행이 짧아(평균 83 s, 위 "시험 배치 (S47)") 표본이 적고 비율이 높습니다. 모두 합한 비율이 8%를 넘게 되면 stuttgart를 먼저 줄입니다(시드 1–2만).

## AI 규칙과 충돌 원인 (S47, 2026-12-04)

S42 시험 배치의 충돌 17건(21실행)과 교착(`standing`) 12실행을 기록으로 나눈 뒤, AI 쪽 원인만 시뮬레이터에서 고쳤습니다. 자차(L3 스택) 쪽 원인은 고치지 않고 재현 명령과 함께 남겼습니다. 충돌 기록(`metrics.json`의 `collision`, 아래 규칙 8)은 S47에서 더했으므로, S42의 원인은 마지막 프레임의 상자, 판단 문구, 횡방향 지표와 그림으로 정했습니다.

### 충돌 원인 (S42, `batch-s42-fix`가 덮은 `batch-s42`)

- **(가) AI가 자차·트레일러를 보지 못함: 12건.** 자차가 C1 차로 밖(provider가 띠에 없는 출구 곡선을 고름)으로 나가 AI에게서 사라짐 1(de-city t4n0), 회전하는 자차의 트레일러가 옆 직진 차로를 덮었는데 상자 중심과 방향(45°) 검사로 걸러짐 4(de-city t7n2, drive2 t30n0 l0·l1, drive2 t27n0 l1), 교차로 안에 선 트레일러 뒤끝 1(de-start), 진입선에서 "yield 0"으로 기다리던 AI가 시각 계산이 풀리자 아직 진입로를 덮고 있는 트레일러로 출발 2(drive4-road2 t1n0, road3 t34n0), 우회전하는 트랙터가 들어오는 길로 진입 1(drive5 t24n0 s2), 회전교차로의 고리 위 AI가 들어오는 자차를 앞차로 보지 못함 1(drive4-road1 t12n2, `leader()`의 합류 검사가 다음 차로부터만), 합류 곡선 위 AI 2(drive4-road2 own, dijon의 차로 줄어듦).
- **(나) 자차의 회전이 맞은편 차로로 들어감: 2건.** drive2 t27n0 s1 l0(우회전으로 들어간 양방향 길, 트랙터 왼쪽 앞 모서리가 가운데 선을 1.11 m 넘음), drive4-rb t8n0 s2(좌회전 뒤 오른쪽 굽은 길에서 0.30 m). L3에 재현 명령과 함께 넘겼습니다.
- **(다) 그 밖: 3건.** 고가 아래 고속도로의 AI와 2D 상자 검사(drive2-exit t15n1, 높이 차 9 m), 차로 중심 간격 2.5 m인 좁은 길에서 승합차·버스와 스침 2(drive2 t27n0 s2, drive5 t24n0 s3).
- **17건 가운데 11건(13실행)은 부딪힌 AI가 C1 class `no_vehicles` 길을 지나온 차였습니다.** 게임은 이 길(traffic lane 종류 `no_vehicles`)에 AI 교통을 돌리지 않습니다(provider `SdMap.LaneSpeed`의 설명, [docs/37](../../docs/game/37_lane_graph_file.md)의 `class`). 시뮬레이터는 class를 읽기만 하고 AI 생성과 다음 차로 고르기에 쓰지 않았습니다. (나) 2건과 (다)의 좁은 길 2건이 모두 여기에 들고(좁은 길은 차로 폭 3 m, 중심 간격 2.5 m), (가) 가운데 7건(drive2 t27n0 l1, t30n0 l0·l1, drive4-road2 t1n0·own, road3 t34n0, drive5 t24n0 s2)도 그 길에서 생겨 교차로로 나온 AI입니다. 나머지 6건(de-city t4n0·t7n2, de-start, drive2 t15n1, drive4-road1 t12n2, dijon)은 AI가 다니는 길입니다.
- 교착 12실행은 모두 같은 모양이었습니다. 줄 맨 앞 AI가 바로 뒤에 선 AI(다음 교차로에서 다른 곡선으로 갈 차)에게 우선권을 양보했습니다(drive2: AI 35가 "yield 36", drive4-road2: AI 1이 "yield 44"). drive2에서는 녹색마다 잠깐 풀려 기다린 시간이 0으로 돌아가 25 s 강제 진입에도 닿지 않았습니다.

### AI 규칙 (`city_traffic.*`)

게임 AI에 가까운 단순한 규칙만 더했습니다.

0. **`no_vehicles` 길에는 AI가 없습니다.** class가 `no_vehicles`인 도로 차로에서는 처음 배치와 진입 생성을 하지 않고, 다음 차로로 고르지 않습니다. prefab 곡선은 다음 차로 가운데 AI가 갈 수 있는 것이 있을 때만(또는 다음 차로가 없을 때) 고릅니다. 갈 곳이 그런 길뿐이면 그 차로 끝에서 사라집니다(띠 끝과 같음).
1. **자차는 어느 차로에 있든 상자로 보입니다.** `CitySim::ego_movers()`는 자차가 C1 차로 밖이어도 상자(트랙터, 트레일러)를 넘깁니다. 거기에 앞으로 3 s 동안 0.5 s마다 예측한 상자 12개(`Mover::swept`)를 더합니다. 예측은 구동축이 C1 계획(앞범퍼가 있는 차로부터)을 따라가는 pure pursuit(앞범퍼 자리에서 4 m + 0.6 s 앞의 점, 바퀴 40.5° 안)이고, 트레일러는 플랜트의 굴절차 운동학, 속도는 지금 가속도를 유지한 값(0과 max(지금 속도, 14 m/s) 사이)입니다. C1 차로 밖이면 지금 요 각속도를 유지합니다.
2. **교차로 진입선**: AI의 prefab 통과 경로(진입선부터 prefab 끝 + 4 m, 2 m마다 AI 폭 + 0.2 m 상자)에 자차의 지금 상자가 걸리면 섭니다(`why` "ego"). 예측 상자는 AI가 그 점에 있을 시각(서 있으면 1.5 m/s²로 출발, 8 m/s까지)이 상자의 시각 ±1 s 안일 때 걸린 것으로 봅니다. 상자가 AI 경로와 같은 쪽(30° 안)을 향하면(합류, 자차가 가는 길로 회전해 들어감) AI가 그 점에 상자보다 3 s(`merge_headway_s`) 넘게 먼저 닿거나 상자가 지나고 1 s 뒤일 때만 걸리지 않습니다. 예측이 3 s까지이므로, 자차가 3 s 안에 올 합류 지점이면 AI는 자차 뒤로 들어갑니다. 예측 상자에 걸리면 그 앞에 서는 곳으로 봅니다(앞차 속도 0). S47 전에는 자차 속도로 가는 앞차로 보아, 느린 AI가 빠른 자차 바로 앞이나 트레일러 옆으로 합류했습니다(drive4-road2 own, dijon). 자기 차로들에서 자기 뒤에 줄 선 자차의 예측 상자는 보지 않습니다(따라오는 자차 때문에 서지 않음). AI가 자차보다 우선권이 높으면(자차가 아직 그 prefab 앞이고, 자차 차로와 AI 차로의 충돌 지점에서 AI 우선권이 높거나 자차 신호가 적색) 예측 상자는 보지 않습니다. 자차가 양보하지 않는 실수를 AI가 덮지 않게 하려는 것입니다. 이 대기는 25 s 강제 진입이 없고, 6 m/s² 넘게 줄여야 설 수 있으면 가되 길 위에서 3번으로 섭니다. S54부터 서는 곳은 10번(트럭 길 앞)이고, 서 있는 자차의 예측 상자는 보지 않습니다(9번).
3. **가는 길**: 경로 앞 30 m(빠르면 v²/(2·2 m/s²) + 10 m)의 경로 상자에 자차의 지금 상자가 겹치면 그 앞에서 섭니다. 방향은 보지 않고, 앞차 속도는 자차 속도의 경로 방향 성분(0 이상)입니다. 앞 60 m 안에서 합류하면(우선권이 같거나 높은 차로와 끝이 같은 차로: 합류, 차로 줄어듦, 도로로 회전해 들어감) 2번과 같은 시각 규칙으로 예측 상자도 보고, 걸리면 그 앞에 섭니다(앞차 속도 0). AI끼리는 전과 같습니다(중심이 경로 안, 방향 45° 안).
4. **지금 차로의 합류**: 지금 차로가 앞에서 다른 차로와 합쳐지면, 그 차로 끝 12 m 안의 차(자차 포함)도 앞차로 봅니다(전에는 다음 차로부터만 봄).
5. **맞은편 자차**: 맞은편 방향(120° 넘게)인 자차 상자가 AI의 차로 띠(AI 반폭 + 0.3 m)에 들어오면, AI가 자기 차로 안에서 반대쪽으로 비킵니다. 최대 (차로 폭 − AI 폭)/2 − 0.05 m(1 m 이하), 0.6 m/s로 옮깁니다(`Vehicle::shift`, 상자와 교통 GT에 들어감). 비켜도 겹치면 3번으로 섭니다. 차선은 바꾸지 않습니다. S54: `--ai-move-aside 0`(`TrafficParams::ego_shift`)으로 끕니다. 게임에서 확인되지 않은 동작입니다(△ S56: 게임이 옆으로 비키는 것은 자기 차로에 붙은 트럭에게만 보임. 녹화 📼에서 맞은편 AI는 줄이기만 하고 서거나 비키지 않았음). 기본값은 켜짐으로 S47과 같습니다.
6. **교착(먼저 온 차가 먼저)**: 우선권 계산에서 자기 차로들에서 자기 뒤에 줄 선 차(자차 포함)는 뺍니다. 충돌 구역 앞 진입선에서 기다리는 차는, 내가 기다리지 않거나 그 차가 나보다 늦게 기다리기 시작했으면 뺍니다. 우선권(또는 자차) 대기 시간은 서 있는 동안 잠깐 풀려도 이어지고, 신호 대기는 세지 않습니다(전에는 적색 대기도 세어 녹색이 되자마자 강제 진입할 수 있었음).
   - **25 s 강제 진입(`TrafficParams::wait_force_s`)은 시뮬레이터가 교착을 풀려고 둔 장치입니다.** 우선권 대기("yield N", 자차에게 하는 "yield 0" 포함)가 25 s를 넘으면 들어갑니다. 게임에는 자차를 기다리는 AI에게 이런 시간 제한이 없습니다(✔ S56). 가장 가까운 것은 따로 있는 양보 사건입니다(20–30 s 기다린 뒤, 2–18/26 m/s, 35 m 안, 3–5 s 제한 ✔). 이 사건은 시뮬레이터에 넣지 않았습니다(연결 안 함). 그래서 강제 진입은 게임의 동작이 아니며, `deadlocks`의 끝 "forced"와 `ai.forced_goes`로 따로 셉니다.
7. **높이**: 높이 차가 3 m 넘는 상자끼리는 만나지 않습니다(고가 위와 아래). 자차 충돌, AI끼리 접촉, AI가 보는 자차에 모두 씁니다. planner에 가는 교통 GT에는 높이를 넣지 않았습니다(△ 연결 안 함: 스택 입력을 S42와 같게 둠).
8. **충돌 기록**: `metrics.json`의 `collision`에 시각, AI(id, 종류, 차로, `why`, 기다림, 속도, 비킨 거리), 부딪힌 부분(`tractor`/`trailer`), 상대 방향, 높이 차, 자차 차로·속도·연결각을 씁니다.
9. **자차의 도착 시각은 게임이 플레이어에게 하는 대로 잽니다(S54, `TrafficParams::ego_game_timing`, `--ai-ego-timing game|s47`).** 값은 S56이 게임 1.62.3.3을 읽은 것입니다(`research/ai_reaction/README.md`, 교차로 판단 0x12FB380, 플레이어 도착 0x12BE100).
   - ✔ 자차가 0.01 m/s 아래(`ego_still_mps`; 게임은 플레이어 속도를 0.01 아래에서 0으로 봄)이고 충돌 구역 시작에서 5 m(`ego_far_m`, `--ai-ego-far-m`) 넘게 떨어져 있으면 "오지 않음"입니다. 그 자차에게 하던 우선권 대기("yield 0")를 풉니다(`why` "released", `ai.ego_releases`). 정해진 대기 시간으로 푸는 것이 아니라, 게임처럼 매 결정마다 이 조건을 봅니다.
   - ✔ 자차가 1 m/s²(`ego_braking_mps2`)보다 세게 줄이고 있으면 도착 시각은 거리/속도입니다(서 있으면 오지 않음). 아니면 0.7 m/s²(`ego_accel_mps2`, `--ai-ego-accel`)로 max(지금 속도, 25 m/s)까지 가속한다고 봅니다.
   - ✔ 같은 우선권끼리 겹침의 여유는 2.0 s(`ego_yield_margin_s`, `--ai-ego-margin-s`)입니다. AI끼리는 전과 같이 1.5 s(`yield_margin_s`)입니다. 합류형 교차로에서 게임이 플레이어에게 더하는 +1.5/−0.5 s는 넣지 않았습니다(연결 안 함).
   - △ 게임의 "슬롯 시작"을 시뮬레이터의 충돌 구역 시작(충돌 지점 − 반경/2)으로 봤습니다. 서 있는(0.01 m/s 아래) 자차의 3 s 예측 상자(`Mover::swept`)는 보지 않고 지금 상자만 봅니다. 시뮬레이터가 정한 것이며, 서서 기다리는 트럭의 "출발 가정" 상자 때문에 AI가 서지 않게 하려는 것입니다.
   - 끄면(`s47`) S47의 시각(자차를 AI처럼: 1.5 m/s²로 8 m/s까지, 여유 1.5 s, 기다리는 자차가 3 m 넘게 떨어져 있으면 오지 않음)입니다.
10. **기다리는 AI는 트럭 길 앞에서 섭니다(S54, `TrafficParams::stop_short`, `--ai-stop-short 0|1`).** 우선권이나 자차 때문에 서는 AI(신호 정지는 아님)는 진입선이 아니라, 진입선까지 자기 길에서 자차의 앞 경로(`Mover::path`)가 처음 0.5 m(`short_clear_m`, `--ai-short-clear`) 안에 들어오는 곳 앞에 섭니다. 3 m/s²(`short_decel_mps2`, `--ai-short-decel`)로 설 수 있거나 이미 서 있을 때만입니다(못 서면 진입선). 서는 곳이 바뀐 결정은 `ai.short_stops`에 셉니다.
   - 📼 S56의 녹화에서 게임 AI는 교차로를 지나는 트럭 약 10 m 앞에서 섰고(2–5 s 기다림), 줄 선 AI는 트레일러 끝 1.9–2.6 m 뒤에 섰습니다. 감속은 6 m/s²까지 봤습니다. 10 m라는 거리를 값으로 넣지는 않았습니다. 시뮬레이터는 트럭이 실제로 지날 곳 앞에 섭니다.
   - 자차의 앞 경로: 구동축이 따르는 차로(planner가 고른 차로, LCC가 따르는 것)를 0.25 m씩 60 m(`ego_path_m`, `--ai-ego-path-m`) 따라가고, 트레일러는 굴절차 운동학으로 2 m마다 상자를 둡니다(L3 C9의 몸 휩쓸기와 같은 곳). 0.1 s마다 새로 만듭니다. 차로가 없으면 C1 계획을 따라갑니다. 디버깅: 환경 변수 `ETS2_CITY_PATH_AT=<t>`면 그 시각의 상자를 한 번 출력합니다.
   - 시뮬레이터가 정한 것(△): AI 길과 25°(`short_parallel_deg`, `--ai-short-parallel-deg`) 안으로 나란한 경로 상자(옆 차로를 지나가는 트럭, 같은 차로 앞의 트럭)는 `short_pass_m`(기본 0, `--ai-short-pass`) 안일 때만 셉니다. 0이면 둘이 지나갈 수 없는 곳만입니다. 좁은 장면에서는 옆 차로를 지나는 트레일러와 0.14–0.42 m 떨어진 자리에 선 차가 있었습니다. 나란한 상자도 0.5 m로 세면 좁은 길에서 AI의 길 전체가 나란히 지나는 트럭 경로와 겹칩니다. 그러면 첫 겹침이 AI 바로 앞이라 거기 설 수 없어 진입선에 섰습니다(트럭 길 앞에 서지 못함). 0.35로 해 보니 drive4-rb b80이 다시 끝까지 서 있었습니다.

### 여러 차로 도시 띠 (S47, `apps/sim/out/maps-s47`)

```powershell
# SD 경로(provider --plan-route, 런처용 bridge/build를 실행만 함; 첫 실행에 SD 캐시를 만듦, 약 70 s)
research/tools/dotnet10/dotnet.exe bridge/build/map_lane_provider/Release/net10.0/map_lane_provider.dll --game "D:\SteamLibrary\steamapps\common\Euro Truck Simulator 2" `
  --plan-route --from "-32386.8,-5168.2,0.4" --to "-30763.8,-4231.9" --out apps/sim/out/maps-s47/s47-plan-calais --sdmap-cache apps/sim/out/maps-s47/sdmap-cache.bin
py -3 apps/sim/python/city_strips.py make --route apps/sim/out/maps-s47/s47-plan-calais.route.json --name s47-sd-calais --maps apps/sim/out/maps-s47 `
  --provider bridge/build/map_lane_provider/Release/net10.0/map_lane_provider.dll --sdmap-cache apps/sim/out/maps-s47/sdmap-cache.bin
# 이미 있는 SD 경로(research/junction_turn/lanes/tmp, 읽기만 함)의 도시 구간
py -3 apps/sim/python/city_strips.py make --route research/junction_turn/lanes/tmp/city_kassel.route.json --from-item 603 --to-item 647 --name s47-sd-kassel --maps apps/sim/out/maps-s47 --provider <같음> --sdmap-cache <같음>
py -3 apps/sim/python/city_strips.py make --route research/junction_turn/lanes/tmp/city_stuttgart.route.json --from-item 523 --to-item 557 --name s47-sd-stuttgart --maps apps/sim/out/maps-s47 --provider <같음> --sdmap-cache <같음>
py -3 apps/sim/python/city_strips.py make --route research/junction_turn/lanes/tmp/city_koln.route.json --from-item 11 --to-item 42 --name s47-sd-origin --maps apps/sim/out/maps-s47 --provider <같음> --sdmap-cache <같음>
```

| 띠 | 경로 출처 | 경로 길이 | 여러 차로 도로 | 최대 차로 | 출발 차로 | 경로 위 신호 교차로 / 그래프의 신호 | 교차로 item | 회전 이탈 |
|---|---|---|---|---|---|---|---|---|
| `s47-sd-calais` | `--plan-route` Calais 시내 item 0–26 | 2,008 m | 850 m | 2 | 1 | 5 / 15 | 18 | 8 |
| `s47-sd-kassel` | `city_kassel` item 603–647(Kassel 시내) | 3,186 m | 2,215 m | 4 | 3 | 3 / 13 | 37 | 5 |
| `s47-sd-stuttgart` | `city_stuttgart` item 523–557(Stuttgart 시내) | 3,085 m | 1,997 m | 4 | 2 | 3 / 10 | 30 | 5 |
| `s47-sd-origin` | `city_koln` item 11–42(SD 경로들의 공통 출발 도시, 시작 (-29885, -35824)) | 2,034 m | 1,249 m | 3 | 2 | 5 / 16 | 32 | 8 |

- `--plan-route`로 Kassel, Erfurt, Stuttgart 시내를 지나가게 고른 출발·도착점은 provider가 시내를 피하는 우회 고속도로(경로 위 신호 0)를 골랐고, 출발 도시 안의 경로는 막힌 item을 지나 ETA가 4,019 s였습니다(띠로 만들지 않아 그 경로 파일은 지움). 그래서 Calais만 `--plan-route`로 만들고, 나머지 셋은 이미 있는 SD 경로에서 신호 교차로가 모인 도시 구간을 잘랐습니다.
- 네 띠 모두 경로가 지나는 도로에 `no_vehicles` 차로가 없습니다(출발 도시 띠의 곁가지 5개만). SD 캐시(74 MB)는 띠를 만든 뒤 지웠습니다. 다시 만들 때는 provider가 처음 실행에서 다시 만듭니다(약 70 s).

### 시험 배치 (S47, 2026-12-04, `apps/sim/out/batch-s47`)

```powershell
# 같은 계획(plan-same.json, 114개): S42 시험 배치의 충돌·서 있음 33개를 먼저, 그다음 시드 1의 나머지. S42와 같은 이름과 인자(같은 띠, 같은 시드)
py -3 apps/sim/python/city_batch.py run --plan apps/sim/out/batch-s47/plan-same.json --out apps/sim/out/batch-s47/same --jobs 2 --minutes 24 --gzip-episode `
  --exe apps/sim/build-s47/sim_city.exe --provider apps/sim/out/provider/map_lane_provider.dll
# S42 시험 뒤 더한 회전 이탈 경로(koln t11n2·t20n1·t22n2·t28n1, drive2 t9n1) × 출발 차로 3, 시드 1, auto, --traffic-per-route (plan-turns.json, 15개)
py -3 apps/sim/python/city_batch.py run --plan apps/sim/out/batch-s47/plan-turns.json --out apps/sim/out/batch-s47/turns --jobs 2 --minutes 6 --gzip-episode --exe apps/sim/build-s47/sim_city.exe --provider apps/sim/out/provider/map_lane_provider.dll
# 새 띠 4개, 시드 1, auto (57개)
py -3 apps/sim/python/city_batch.py plan --maps apps/sim/out/maps-s47 --seeds 1 --auto-share 1 --traffic-per-route --seconds 600 `
  --extra "s47-sd-calais=--set-speed 90 --max-standing-s 120" --extra "s47-sd-kassel=--set-speed 90 --max-standing-s 120" `
  --extra "s47-sd-stuttgart=--set-speed 90 --max-standing-s 120" --extra "s47-sd-origin=--set-speed 90 --max-standing-s 120" --out apps/sim/out/batch-s47/plan-newstrips.json
py -3 apps/sim/python/city_batch.py run --plan apps/sim/out/batch-s47/plan-newstrips.json --out apps/sim/out/batch-s47/new --jobs 2 --minutes 26 --gzip-episode `
  --exe apps/sim/build-s47/sim_city.exe --provider bridge/build/map_lane_provider/Release/net10.0/map_lane_provider.dll
```

- 둘씩, 낮은 우선순위로 돌렸습니다. 배치 시간은 모두 89분입니다. 고치는 도중의 빌드로 충돌·서 있음 33개를 확인한 10.2분과, `no_vehicles` 규칙 전 빌드로 같은 계획 83개를 돌리다 멈춘 21.6분이 들어 있습니다. 최종 빌드로는 같은 계획 23.0분, 회전 경로 2.0분, 새 띠 8.3분이 걸렸습니다. 아래 L3 헤더 확인에 23.9분을 썼습니다.
- 같은 계획은 S42와 비교할 수 있게 S42가 쓴 provider 사본(`apps/sim/out/provider`)으로 돌렸습니다. 새 띠는 런처용 `bridge/build`의 provider로 만들고 돌렸습니다(실행만 함).

같은 계획 114개, S42(`batch-s42-fix`가 덮은 `batch-s42`)와 S47. S47 칸은 HEAD의 `ros2` 헤더로 컴파일한 값입니다. 그 빌드로 돈 54개(`batch-s47/same-headl3`)는 그 값이고, 나머지 60개는 작업 트리 헤더 빌드(`batch-s47/same`)의 값입니다. 두 빌드로 모두 돈 54개 가운데 51개가 똑같았습니다(아래 "L3 헤더").

| | S42 | S47 |
|---|---|---|
| 끝 | 도착 9, 충돌 21, 차로 끝 15, 띠 벗어남 57, 서 있음 12 | 도착 17, 충돌 0, 차로 끝 23, 띠 벗어남 74, 서 있음 0 |
| 시뮬레이션 시간 | 6.46 h | 6.57 h |
| 실시간 대비 | 5.6배 | 5.9배(HEAD 헤더 빌드 54개), 11.5배(작업 트리 헤더 빌드 114개) |
| 표본 | 44,646 | 45,463 |
| 차선 변경 줄 | 1,379 (3.09%): 경로 689, 추월 291, 오른쪽 복귀 287, 기타 112 | 1,203 (2.65%): 경로 681, 추월 198, 오른쪽 복귀 225, 기타 99 |
| `confirm` / `auto`의 차선 변경 줄 | 0.87% / 10.09% | 0.85% / 8.04% |
| AI끼리 접촉 / 강제 진입 | 421 / 152 | 123 / 50 |

- **충돌 21개와 서 있음 12개가 모두 없어졌습니다.** 서 있던 12개는 도착 5, 차로 끝 6, 띠 벗어남 1이 됐고, 충돌하던 21개는 띠 벗어남 17, 차로 끝 2, 도착 2가 됐습니다.
- `no_vehicles` 규칙 전 빌드(83개)에서는 충돌 7개가 남았습니다. drive2 t27n0 l2·t30n0 l0(시드 1), drive4-rb t8n0(시드 1·2), drive4-road2 t1n0, road3 t34n0, drive5 t24n0(시드 2)입니다. 5개는 AI가 진입선에서 `why` "ego"로 서 있었고(3개는 차로 안에서 0.24–0.32 m 비킴), 자차의 회전하는 트랙터가 그 차로로 들어와 받았습니다. drive5 t24n0은 교차로 안에 선 AI를 같은 식으로 받았습니다. drive2 t27n0 l2는 좁은 길(차로 중심 간격 2.5 m)에서 맞은편 버스가 0.2 m 비키고 0.3 m/s까지 줄였는데 직진하던 자차가 받았습니다. 7개 모두 그 AI는 `no_vehicles` 길에서 생긴 차였습니다. 규칙 0으로 이 7개도 없어졌습니다.
- **차선 변경 줄의 차이는 거의 dijon 한 장면입니다.** dijon `auto` 네 실행(own, t21n2, t31n0 l0·l1)은 같은 교통(시드 1)이라 같은 장면을 지납니다. S42에서는 신호 앞에 선 AI 155를 241.5 s에 추월했다가(실행마다 추월 23줄, 복귀 13–15줄) 오른쪽 복귀 요청이 철회되고(260.8 s) 268 s에 띠를 벗어났습니다. S47에서는 그 자리의 앞차(AI 3)가 움직이고 있어 추월하지 않았고, 347 s에 도착했습니다. 이 장면이 차이 176줄 가운데 약 150줄입니다. HEAD 헤더 빌드로도 같았으므로(dijon own 16줄, t21n2 18줄) L3 변경이 아니라 AI 쪽 변경에서 온 차이입니다. 경로 차선 변경과 `confirm`은 거의 그대로입니다.
- **실시간 대비**는 부하에 따라 달랐습니다. 같은 54개가 작업 트리 헤더 빌드에서는 10.9배, HEAD 헤더 빌드에서는 5.9배였습니다(그 시간에 다른 꾸러미가 CPU를 씀). S42 시험 배치도 다른 작업과 CPU를 함께 썼습니다. AI 규칙의 비용(10 Hz마다 경로 상자 2 m 간격, 자차 예측 상자 12개)은 따로 재지 않았습니다.
- AI끼리 접촉은 S47에서 높이 차 3 m 넘는 쌍을 빼고 셉니다(규칙 7). 그래서 S42 값과 바로 비교되지는 않습니다.
- **L3 헤더**: `apps/sim`은 저장소의 `ros2` 헤더를 그대로 컴파일합니다. S47 배치의 빌드(13:53)에는 S48이 고치던 작업 트리의 헤더(`planning/world.hpp` 등)가 들어 있었습니다. 그래서 HEAD의 `ros2`에 S47의 sim 소스만 얹은 빌드(`git archive`로 저장소 밖에 꺼냄)로 같은 계획 54개를 다시 돌렸습니다(`batch-s47/same-headl3`, 충돌·서 있음 33개와 차선 변경 줄이 S42와 다른 실행 위주). 51개는 결과가 똑같았고, dijon 두 개는 차선 변경 줄 1줄 차이였습니다. de-city t0n2 l0 s1만 달랐습니다. HEAD L3는 S42처럼 경로 차선 변경을 "that lane leaves this one within the lane change"로 철회해(6.12 s) 317 s에 띠를 벗어났습니다. 작업 트리 L3는 3.02 s에 차선 변경을 해서 회전 이탈로 들어가 52.5 s에 차로 끝이었습니다. 그러니 위 표에서 dijon과 de-city 나머지의 차이는 AI 쪽 변경에서 온 것입니다. koln own l0·l2(S42 69·27줄, S47 44줄씩), dijon t31n0 l1, t36n2 l0·l1은 시간 예산 때문에 HEAD L3로 돌리지 않았습니다(△).
- HEAD 헤더 빌드는 저장소 밖 폴더에서 이렇게 만들었습니다. 같은 계획은 그 `sim_city.exe`를 `--exe`로 주고 위 명령 그대로 돌렸습니다(`--out apps/sim/out/batch-s47/same-headl3`). 마지막 `ctest`(39개 중 38개 통과, `BaselineTenMinutes` 건너뜀, 42.4 s)도 이 빌드로 돌렸고 로그는 `batch-s47/ctest-headl3.log`입니다.

```powershell
git archive HEAD apps/sim ros2/src/ets2_autonomy apps/control/matlab/acc/generated apps/control/matlab/lcc/generated bridge/common | tar -x -C <폴더>
# <폴더>/apps/sim의 src, tests, python, CMakeLists.txt를 작업 트리의 것으로 덮어씀. vcvars64를 부른 셸에서:
cmake -S <폴더>/apps/sim -B <폴더>/apps/sim/build -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_C_COMPILER=cl -DCMAKE_CXX_COMPILER=cl `
  -DCMAKE_PREFIX_PATH=.pixi/envs/default/Library -DPython3_EXECUTABLE=.pixi/envs/default/python.exe
cmake --build <폴더>/apps/sim/build -j 2
```

회전 경로 15개와 새 띠 57개(작업 트리 헤더 빌드로만 돌림; HEAD 헤더 빌드와 다를 수 있는 곳은 아래 "L3 헤더"):

| 묶음 | 실행 | 끝 | 실시간 대비 | 표본 | 차선 변경 줄 | 이유 |
|---|---|---|---|---|---|---|
| koln 회전 이탈 4개 × 3차로 | 12 | 띠 벗어남 12 | 11.0배 | 2,379 | 321 (13.5%) | 경로 169, 추월 79, 오른쪽 복귀 60, 기타 13 |
| drive2 t9n1 × 3차로 | 3 | 띠 벗어남 3 | 12.2배 | 389 | 87 (22.4%) | 오른쪽 복귀 55, 추월 24, 기타 8 |
| `s47-sd-calais` | 9 | 도착 1, 차로 끝 7, 띠 벗어남 1 | 12.1배 | 3,063 | 57 (1.9%) | 경로 30, 오른쪽 복귀 20, 기타 7 |
| `s47-sd-kassel` | 18 | 띠 벗어남 18 | 10.5배 | 5,262 | 818 (15.5%) | 추월 402, 경로 336, 기타 80 |
| `s47-sd-stuttgart` | 12 | 띠 벗어남 12 | 10.8배 | 1,784 | 417 (23.4%) | 추월 191, 오른쪽 복귀 98, 경로 91, 기타 37 |
| `s47-sd-origin` | 18 | 도착 2, 차로 끝 13, 띠 벗어남 3 | 12.0배 | 3,422 | 252 (7.4%) | 경로 116, 오른쪽 복귀 100, 추월 27, 기타 9 |

- 충돌과 서 있음은 없습니다. koln은 S42와 같이 모두 띠 벗어남입니다(아래 "L3에 넘기는 것").
- 새 띠의 도시 구간에서 경로 차선 변경(573줄)과 추월(620줄)이 나옵니다. calais는 여러 차로 도로가 850 m뿐이라 적습니다.
- stuttgart는 실행이 짧습니다(평균 83 s). 자기 경로 두 실행은 약 65 s에 경로선에서 멀어지기 시작해(64 s 3.5 m, 68 s 12.8 m) 91 s에 1,385 m 지점에서 띠를 벗어났습니다. 그 사이 경로 차선 변경 판단은 없었습니다. 원인(provider 차로와 띠 경로가 갈라지는 곳인지)은 보지 않았습니다(△ 추출 안 함). 그래서 표본이 적고 차선 변경 비율이 높습니다.

### L3에 넘기는 것 (S47에서 고치지 않음)

- **koln 고속도로 출구**: 위 재현은 `sd-koln-own-l0-confirm-s1`입니다(`plan-same.json`의 인자, S47 빌드). 81.86 s "that lane leaves this one within the lane change"로 기다리다, 85.96 s "that lane is not beside the truck", 86.0 s "no lane on that side", 86.62 s 요청 철회입니다. 그 뒤 "keep lane"으로 127.3 s에 띠를 벗어납니다. koln의 18실행이 모두 같습니다(own·t44n0 × 3차로, 새 회전 이탈 4개 × 3차로).
- **(나) 회전 중 트랙터가 맞은편 차로로**: 아래 실행 모두 좁은 `no_vehicles` 길(차로 폭 3 m)로 들어가거나 거기서 나오는 회전입니다. 그래서 S47부터는 그 차로에 AI가 없어 충돌하지 않습니다. 게임에서도 이 길에는 AI가 없습니다. AI가 다니는 좁은 길에서 같은 회전을 하면 같은 문제가 납니다. 값은 `metrics.json`의 `lateral`입니다(트랙터 네 모서리의 차로 밖 최대 / 차로 밖에 있던 시간 `tractor_out_s`, 트레일러의 교차로 차로 밖 최대와 그 시각, 추적 오차 최대).
  - drive2-exit t27n0 l0 s1(우회전): 1.00 m / 1.8 s, 2.15 m(236.1 s), 0.37 m. S42에서는 왼쪽 앞 모서리가 가운데 선을 1.11 m 넘었습니다(229.3 s).
  - drive2-exit t30n0 l0 s1(우회전): 2.07 m / 5.3 s, 2.22 m(247.1 s), 1.50 m.
  - drive4-rb t8n0 l0 s1·s2(좌회전 뒤 오른쪽 굽은 길): 0.89 m / 4.7 s, 2.17 m(135.7 s), 0.28 m.
  - drive4-road2 t1n0 l0 s1: 0.99 m / 2.8 s, 2.27 m(24.2 s), 0.35 m.
  - drive4-road3 t34n0 l0 s2(좌회전): 0.97 m / 2.4 s, 2.23 m(203.9 s), 0.39 m.
  - drive5-city t24n0 l0 s2(우회전): 2.35 m / 6.4 s, 2.57 m(252.3 s), 1.61 m.
  - 재현 명령은 각 실행의 `plan-same.json` 인자에 `--provider apps/sim/out/provider/map_lane_provider.dll --game <게임 폴더> --out <폴더>`를 붙입니다. drive4-rb는 시드 1과 2가 같은 값이었습니다.

## 좁은 회전과 맞은편 차 (S51, 2026-12-04, docs/43 묶음 43-1s)

docs/43의 회전 충돌 판단(계약 C9, `drive_speed`의 `turn_conflicts`)을 시뮬레이터에서 보려고 넣은 것입니다. 새 옵션을 주지 않으면 동작은 그대로입니다(같은 실행의 `episode.jsonl`·`decisions.jsonl`·`samples.jsonl`이 바이트 단위로 같고 `metrics.json`에 칸만 늘어남).

### 옵션

- **`--inject "<spec>"`**(여러 번 줄 수 있음): 정해진 때 AI 차 하나를 차로에 놓습니다(`city_traffic.hpp`의 `Injection`). 자리는 `lane=<C1 id>;back=<m>`(그 차로 끝에서 m 뒤, 모자라면 앞 차로로 거슬러 감) 또는 `s=<m>`, 또는 `pos=<x>,<y>[,<방향 deg>]`(8 m 안, 방향 45° 안의 가장 가까운 차로). 때는 `at=<s>` 또는 `near=<x>,<y>,<m>`(자차 앞범퍼가 그 점에서 m 안에 들어올 때), 그 뒤 `delay=<s>`. 나머지는 `speed=<km/h>`(기본 40), `kind=car|van|bus`, `length=<m>`, `stand=1`(서 있는 차: 움직이지 않고 C9 예측에는 주차 차로 넘김), `name=`입니다. 놓은 차만 `no_vehicles` 길을 다닐 수 있습니다(다음 차로 고르기). 자리가 없거나("no room") 자차 상자와 겹치면("on the ego") 20 s까지 다시 해 봅니다. 놓은 차는 `despawned`에 세지 않고 `ai.injected`, `ai.injected_gone`에 셉니다. 결과는 `metrics.json`의 `injections`와 `decisions.jsonl`의 `inject` event입니다.
- **`--turn-conflicts`**: `drive_speed`의 `turn_conflicts`(C9)를 `gt_drive_node.cpp`와 같은 자리에 넣습니다. `junction_turn::Inputs`에 `conflicts`, 가속도, 연결각, 트레일러, 곡선·교차로 상한 전의 속도(설정 속도와 제한속도), 지키는 정지(150 m 안의 planner 정지, 양보가 아닌 것)를 주고, AI 목록(`TrafficObject`)에 가속도와 주차 여부를 채웁니다. `Frame`의 `conflict_cap`은 속도 상한으로, `wait_line_s`(Wait, Blocked)는 planner 정지선보다 가까우면 그 대신 ACC의 정지선으로, Creep은 `CrawlSpeed`의 페달로 씁니다. 이 정지는 `stops`에 "turn conflict"로 남습니다. 예측 헤더(`prediction/st_plan.hpp`)가 없는 L3로 빌드하면 이 옵션은 오류를 냅니다(시험 세 개는 ctest에서 꺼짐).

### `metrics.json`의 새 칸

- **`turns`**: 따르는 차로의 교차로 구간(`junction` event)마다 하나. 앞범퍼가 구간 40 m 앞에 올 때부터 트레일러 끝이 구간을 지날 때까지 0.1 s마다 잽니다. 트랙터 6점(앞·가운데·뒤 × 양옆)과 트레일러 14점(길이 7곳 × 양옆)을 C1 차로와 비교합니다. 자기 차로는 두 가지를 합친 것입니다. 첫째, 기록이 열릴 때(구간 40 m 앞) C1 추적의 차로에서 시작해 구간 30 m 뒤까지 그래프를 따라간 차로입니다. 갈림마다 따르는 경로에서 가장 덜 벗어나는 다음 차로를 고릅니다(점들의 최대 거리, 한 차로 더 앞까지 보고, 3.5 m 안; 넓은 회전의 경로는 곡선 1.5 m 옆). 둘째, 기록이 열려 있는 동안 C1 추적이 지난·있던·앞으로 갈(6개) 차로입니다. C1 추적만으로는 여러 조각으로 갈라진 곡선에서 다른 갈래를 잡는 일이 있었습니다. 그때는 반경 10 m 회전에서 경로 곡선 밖 1.0 m인 트레일러를 5.4 m로 잰 적이 있어(2026-12-05) 첫째를 더했습니다. 쓴 차로 id는 `own_lanes`에 남습니다.
  - `encroach`: `out_m`(자기 차로 띠 밖 최대, 트랙터·트레일러 따로), `others_m`(남의 차로 띠 안으로 들어간 최대; 같은 높이, 6 m 안), `oncoming_m`(그 가운데 방향이 120°보다 다른 차로), `others_s`, `t_in`·`t_out`, 따르는 차로 기준 값(`lane_tractor_out_m`, `lane_trailer_out_m`, `error_max_m`: 추적 오차), 남의 공간에 있는 동안 가장 가까운 AI 상자 거리(`min_distance_m`, `distance_ai`), 같은 자리를 자차 점과 AI 상자가 지난 시각 차의 최소(`time_gap_s`, 상자를 길이 방향 2 m·옆 0.5 m 키운 값 `time_gap_grown_s`), 키운 상자가 1 s 안에 덮은 0.1 s 표본 수(`inside_margin`), C9의 계획 값(`planned_out_m`: 그 구간 EgoSweep들의 `out_m` 최대, `planned_others_m`: 남의 공간 안 최대)과 차이(`out_over_planned_m`, `others_over_planned_m`).
  - `ai_for_ego`: 그 회전 동안(끝 뒤 8 s까지) 자차 때문에 줄이거나 선 AI 사건 수, 선 수, 최대 감속, 2 m/s² 넘은 수. `ego_waits`: 그 동안의 자차 정지(이유, 길이 `duration_s`). `wait_s`, `conflict_wait_s`("turn conflict" 정지만), `deadlocks`. `c9`: `turn_conflicts`일 때 계획이 바뀐 시각과 계획·단계·차(`plans`), 가장 긴 대기, 접근(creep) 수, 마지막 C9-5 기록.
- **`ai_for_ego`**(실행 전체): AI 차의 `for_ego`(1 자차가 그 차로 앞에, 2 자차 상자가 길에, 3 예측 상자, 4 정지선에서 "ego", 5 정지선에서 자차에게 양보 "yield 0")가 2 이상이고 줄이거나 서 있던 구간마다 사건 하나(1 s 끊기면 새 사건): 수, 선 수, 줄인 수, 최대 감속, 2 m/s² 넘은 수, 놓은 차 수, 전체 목록입니다. 긴 배송에서 앞의 40개까지만 남기면 후반에 접촉한 차량의 반응이 빠져 제한을 해제했습니다.
- **`deadlocks`**: 자차가 어떤 AI 차 때문에(ACC 앞차, planner 교차로 양보의 차, C9의 차) 10 s 넘게 서 있고 그 차도 자차 때문에 10 s 넘게 서 있는 경우(서로 기다림). 자차가 기다리는 차가 바뀌었다가 돌아오면 새 사건으로 셉니다. S54에서 풀린 것(끝별)과 끝까지 안 풀린 것으로 나눴습니다(아래 "S54" 절).
- **`cost_ms.prediction`**, **`prediction_cost`**(`calls`, `p99_ms`, `max_ms`): 결정을 내린 구간의 C9 기록이 새로 만들어질 때마다 그 기록의 `cost_ms`. 모든 구간의 C9 시간은 `cost_ms.junction_turns`에 들어 있습니다.
- `episode.jsonl`의 `c9`(`turn_conflicts`일 때만): [구간, 계획, 대기선까지 provider 거리, 상한, creep, 차, 단계, ACC에 준 대기선까지 앞범퍼 거리].

### 장면

- `plan-narrow.json`(48): S47의 좁은 회전 여섯(t27n0, t30n0, t8n0, t1n0, t34n0, t24n0: 모두 `no_vehicles` 길)에 `plan-same.json`의 인자 그대로, 출구 길의 맞은편 차로에 차 하나를 놓습니다. 그 차로가 교차로에 닿는 점에서 앞범퍼가 40 m 안에 오면 20·50·80·110 m 뒤에 30 km/h로. 시드는 그 실행의 것과 3.
- `plan-research.json`(30): `research/junction_turn/out/cases.csv`의 3 m 길 사례 셋. 사례와 이 띠들의 3 m 차로(S42–S51 띠의 149개)는 C1에서 모두 `no_vehicles`입니다(게임 AI가 다니지 않음). 그래서 3 m 길에서 AI가 다니는 4.5 m `local` 길로 나가는 몽펠리에 `narrow_x_r1_minim_t`의 우회전 02R(반경 3.5 m, 사례 가운데 가장 좁음)과 좌회전 01L, 그리고 양쪽이 3 m인 하노버 `minim_t` 10R(놓은 차만)을 골랐습니다. C1 띠는 자기 길의 반대 방향 차로를 넣지 않으므로, 각 회전을 그 교차로를 다른 쪽으로 지나는 띠의 회전 이탈로 만듭니다(출구 길의 교차로로 오는 차로가 그 띠의 들어오는 곁가지). 02R의 출구 곁가지는 83 m 뒤 플레이어만 막는 벽("dead end")에서 끝나 `lane_end`로 끝납니다. 시드 1·2마다 놓지 않은 실행 하나와 위와 같은 네 가지.
- `plan-same.json`(114): S47의 것 그대로.
- 모든 실행에 `--junction-paths`. 이름이 두 묶음에서 같아 `compare`가 짝짓습니다. provider는 `apps/sim/out/provider-f5cd50b`(고치지 않음)입니다. 이 provider는 옆 차로 찾기를 벽시계 2 s마다도 하므로 같은 실행도 부하에 따라 조금 달라질 수 있습니다. 전후는 같은 부하(한 개씩 동시에)로 돌립니다.

### 결과 (2026-12-05, `apps/sim/out/batch-s51`)

- **빌드.**
  - 전(before): L3 85f8178(C9 헤더 없음)에 지금 작업 트리의 `apps/sim`을 얹은 빌드, `--junction-paths`.
  - 후(after): L3 2533408(S50의 C9 커밋, 00:30) 뒤 00:52에 만든 작업 트리 빌드, `--junction-paths --turn-conflicts`.
  - 두 빌드의 해시는 `final-headers.txt`에 있습니다. C9를 켜지 않으면 후 빌드는 전 빌드와 같습니다(t27n0 실행의 `episode`·`decisions`·`samples`가 바이트 단위로 같음).
- **실행 조건.**
  - provider는 `provider-f5cd50b`이고, 끝난 뒤 31개 파일의 크기와 시각이 그대로였습니다.
  - 한 개씩 동시에 돌렸습니다. 다만 전이 12분 먼저 끝나, 후의 같은 계획 마지막 16회쯤은 혼자 돌았습니다.
  - 실행마다 실시간 대비(rtf)는 `results-*/run.log`와 `turns-summary.json`에 있습니다. 중앙값은 다음과 같습니다(전 → 후).

    | 묶음 | rtf 중앙값 |
    |---|---|
    | 좁은 회전 | 9.45 → 8.73 |
    | 연구 | 8.82 → 8.58 |
    | 같은 계획 | 9.34 → 8.89 |

- **결과 파일.** 비교는 `compare.txt`, 경로 판정은 `results-*/route-check.txt`(S49의 `route_check.py`)입니다.

| | 좁은 회전 48 | 연구 30 | 같은 계획 114 |
|---|---|---|---|
| 충돌 | 21 → 19 | 6 → 3 | 0 → 0 |
| 끝까지 서 있음(120 s) | 0 → 12 | 0 → 5 | 0 → 17 |
| 도착 | – | – | 19 → 19 |
| 교착이 있었던 실행(차 수) | 0 → 12 (14) | 0 → 0 | 0 → 17 (17) |
| 반경 6 m 아래 추적 오차 0.4 m 넘음 | 16 → 7 (최대 1.80 m, t24n0) | 12 → 10 (02R, 1.99 m) | 3 → 2 |
| 남의 공간 이탈이 계획 + 0.4 m 넘음 | – → 0 | – → 0 | – → 0 |
| 남의 공간에서 키운 AI 상자 1 s 안(실행 수) | 27 → 17 | 12 → 3 | 0 → 1 |
| 회전 중 AI 감속 2 m/s² 넘음 | 57 → 66 | 11 → 4 | 64 → 61 |
| 회전 충돌 대기(서 있음으로 끝나지 않은 실행의 회전) | 9회, 중앙값 3.8 s, 최대 7.6 s | 10회, 8.6 s, 11.1 s | 14회, 6.6 s, 36.2 s |
| C9 기록 시간 p99(실행별 중앙값/최대) | 2.4/3.4 ms | 2.1/2.4 ms | 2.5/10.3 ms |

- 같은 계획의 경로 판정에서 경로를 벗어난 실행 37개는 전후가 같은 줄입니다. 그 가운데 32개는 출발 0 s에 벗어난 것으로, 경로 파일에 출발 길이 없어서 생깁니다. 마지막 prefab에서 다른 쪽으로 간 실행은 0 → 10이고, 모두 회전을 마치지 못하고 서 있음으로 끝난 실행입니다.
- docs/43 "볼 것(후)"
  - 맞은 것: 남의 공간 이탈이 계획 + 0.4 m를 넘은 회전은 없습니다.
  - 아닌 것: 충돌 0, 교착 0, AI 2 m/s² 넘는 감속 0, 반경 6 m 아래 추적 오차 0.4 m 미만, 같은 계획 114회에서 서 있음이 늘지 않음.
- **원인.** 후 빌드의 기록으로 본 것이며, 고치는 것은 L3입니다.
  - **충돌:** 자차에게 양보하려고 정지선에 선 AI 차를 받았습니다. Wait나 Blocked가 나도 대기선이 "멈출 수 있는 곳"(`st_plan.hpp:346`, 2.5 m/s² 가정)으로 트럭을 따라 밀립니다. 그러다 `leave_s`에 닿으면 "inside the space: going on"(`st_plan.hpp:355`)이 되고, 그 뒤로는 Blocked도 보지 않습니다(`:343`). ACC는 맞은편이나 다른 곡선에 선 차를 앞차로 보지 않습니다. 2 m/s 아래 저속 제동은 공회전 밀림 때문에 0.2–0.7 m/s²밖에 내지 못합니다.
  - **교착(좁은 회전 t27n0·t30n0·t8n0의 8회, 같은 계획 17회 가운데 상대의 자리를 본 15회):** C9가 기다린 차는 트럭 18–26 m 뒤에 같은 쪽(−5°~−41°)을 보고 서 있는 차입니다. 트럭 뒤에 줄 선 차, 또는 빨간불이나 "ego" 때문에 선 차입니다. 이런 차에도 서 있음에서 출발하는 직선 가설이 붙어(`predict.hpp:192`) 트럭의 공간을 지나는 것으로 예측됩니다. 또 기다리는 차가 바뀔 때마다 creep 조건이 처음부터 다시 셉니다(`interaction.hpp:119`).
  - **t34n0 서 있음 4회:** 자차에게 양보하는 AI 차가 공간 안에 서 있어 Blocked가 났고, 둘이 서로 기다렸습니다.
  - **연구 장면 서 있음 5회:** 하노버 10R 시드 2는 앞 교차로(`456b66acd9ec0389`)에서 차가 끊이지 않아 120 s를 기다렸습니다.

### 시험

`CityInjectedVehicle`(합성 교차로: `no_vehicles` 출구로 가는 놓은 차, 서 있는 승합차, 잘못된 자리·속도)와 S51의 C9 시험 셋입니다. C9 시험 셋의 조건은 3 m 차로 우회전, 반경 8 m T자, 출구는 3 m 양방향 길, 맞은편 차로는 T를 곧게 지남, 장면 파일 없음입니다. 세 시험은 다음과 같습니다: `CityTurnWaitsForOncoming`(15 km/h 버스가 회전할 때쯤 T에 옴. 대기선 앞에서 1 m/s 아래로 줄이고, 몸이 맞은편 차로에 들어가는 때가 버스가 지난 뒤여야 함. 버스는 앞범퍼가 T에서 40 m일 때 놓아 대기를 대기선 30 m쯤 앞에서 정하게 함. 처음처럼 12 m 앞에서 정하면(6 m/s, 1.4 m/s² 필요) 2 m/s 아래 저속 제동이 공회전 밀림을 이기지 못해 0.2–0.7 m/s²밖에 못 줄였음. 그러면 대기선이 트럭을 따라 공간까지 밀리고 "inside the space"로 지나감. 끝까지 서는 것은 요구하지 않음: 대기가 먼저 풀릴 수 있음), `CityTurnGoesPastFarStandingCar`(150 m 밖에 선 차: 서지 않고 돎), `CityTurnBlockedByStandingVan`(앞이 돌아 나갈 자리에 선 승합차: Blocked, 차로를 벗어나기 전에 섬). 세 시험은 예측 헤더가 없는 L3에서는 ctest에서 꺼집니다.

## 게임식 AI 대기와 C9 지표 (S54, 2026-12-05)

S56이 게임 1.62.3.3의 AI 반응을 읽은 것(`research/ai_reaction/README.md`)에 맞춰 AI가 자차를 기다리는 규칙을 고치고(위 "AI 규칙" 9·10, 5·6의 S54 문장), L3 43-1b(4c13b31)의 C9 값을 지표에 넣었습니다. 새 규칙을 끄면(`--ai-ego-timing s47 --ai-stop-short 0`) S47–S52의 시뮬레이터와 결과가 같습니다(아래 "같은지 확인").

### 옵션

- `--ai-ego-timing game|s47`(기본 game), `--ai-ego-far-m 5`, `--ai-ego-accel 0.7`, `--ai-ego-margin-s 2`: 규칙 9.
- `--ai-stop-short 0|1`(기본 1), `--ai-ego-path-m 60`, `--ai-short-decel 3`, `--ai-short-clear 0.5`, `--ai-short-parallel-deg 25`, `--ai-short-pass 0`: 규칙 10.
- `--ai-move-aside 0|1`(기본 1): 규칙 5.
- `--turn-predictor velocity|line`: `drive_speed`의 `turn_predictor`(43-1b, `junction_turn::Inputs::predictor`)를 실행마다 고릅니다. 주지 않으면 L3 설정의 것(velocity)입니다. `line`은 provider 장면 파일의 교차로 선(게임의 곡선)을 따라 예측합니다. `Inputs::predictor`가 없는 L3로 빌드하면 이 옵션은 오류입니다.
- 모든 값은 `metrics.json`의 `ai_rules`에 남습니다.
- CMake `-DETS2_STACK_ROOT=<폴더>`: 시뮬레이터가 컴파일할 스택(`ros2/src/ets2_autonomy`, `apps/control/matlab/*/generated`)을 다른 트리에서 가져옵니다. 작업 트리의 L3를 다른 사람이 고치는 동안 커밋된 L3로 빌드할 때 씁니다(`git archive <커밋> ros2/src/ets2_autonomy apps/control/matlab/acc/generated apps/control/matlab/lcc/generated`를 푼 폴더). 기본값은 이 저장소입니다.

### `metrics.json`의 새 칸

- **`deadlocks`**: `count`, 풀린 것의 끝별 수 `resolved`, 끝까지 안 풀린 수 `never_resolved`, 목록(`t`, `ai`, `end`; 안 풀렸으면 null). 끝은 AI 쪽부터 봅니다. "ai gone"(사라짐), "forced"(25 s 강제 진입, 규칙 6의 시뮬레이터 장치), "released"(자차가 오지 않아 대기를 풂, 규칙 9), "creep"(C9 접근 중에 트럭이 움직임), "truck went", "ai went", "other"입니다. `decisions.jsonl`에는 "deadlock ended" event가 남습니다.
- **`ai.ego_releases`**(규칙 9로 푼 "yield 0" 대기 수), **`ai.short_stops`**(서는 곳을 트럭 길 앞으로 옮긴 결정 수, 규칙 10).
- **`prediction_cost.every_span`**: 갱신마다 모든 구간의 C9 시간(`junction_turn::Frame::cost_ms`, 43-1b)의 합, 갱신 수, p99, 최대. 그전의 `p99_ms`·`max_ms`는 결정한 구간의 기록이 새로 만들어질 때만 잰 것입니다. **`prediction_cost.inside_s`**: 결정한 구간의 몸이 남의 공간에 있던 시간(`Frame::inside`, 제어 주기 20 ms마다 셈). **`prediction_cost.predictor`**: `--turn-predictor` 값. **`turns[].c9.inside_s`**: 회전 기록 동안의 같은 시간(0.1 s마다 셈).

### 도구

- `city_batch.py plan --common-args "<인자>"`: 모든 실행에 붙일 인자(모으기 계획의 `--junction-paths --turn-conflicts`).

### 결과 (2026-12-05, `%TEMP%/s54/final`, 끝나지 못함)

- 빌드: 옛 = HEAD(dc846da)의 `apps/sim`, 새 = S54 작업 트리의 `apps/sim`. 둘 다 L3 4c13b31(`-DETS2_STACK_ROOT`, `git archive HEAD`)로 빌드했습니다. provider는 `provider-12bd984`이고 한 개씩 동시에 돌렸습니다.
- 끈 세트(`--junction-paths`, C9 없음)만 좁은 회전 48·연구 30을 다 돌렸습니다. 같은 계획은 옛 67/114, 새 65/114에서 멈췄습니다. 08:30쯤부터 다른 프로젝트의 프로세스가 CPU를 100% 쓰면서 실시간 대비가 9배에서 5배로 떨어졌고, 09:04에 C 드라이브가 가득 차(여유 134 MB) 배치가 멈췄습니다. 켠 세트(C9)와 line 세트는 돌리지 못했습니다.

| 끈 세트 | S52 전(옛 빌드, f5cd50b) | 옛 | 새 |
|---|---|---|---|
| 좁은 회전 48: 충돌 | 21 | 21 | 11 |
| 좁은 회전: 끝(띠 벗어남 / 차로 끝 / 충돌) | 23 / 4 / 21 | 23 / 4 / 21 | 25 / 12 / 11 |
| 좁은 회전: 트럭 길 앞 정지 / 강제 진입 | – | 0 / 18 | 288 / 20 |
| 연구 30: 충돌 | 6 | 6 | 0 |
| 연구: 대기 풀기 / 트럭 길 앞 정지 / 강제 진입 | – | 0 / 0 / 10 | 15 / 58 / 10 |
| 같은 계획(옛 67, 새 65): 충돌 | 0(114) | 0 | 0 |
| 같은 계획: 회전 중 AI 2 m/s² 넘음 | 64(114) | 34 | 28 |
| rtf 중앙값(좁은 / 연구 / 같은) | 11.4 / 11.6 / 11.2 | 8.9 / 6.5 / 5.0 | 8.9 / 6.5 / 5.1 |

- **같은지 확인.** 옛 빌드 + provider 12bd984의 좁은 회전·연구 78개는 S52 전(provider f5cd50b)과 모두 같았습니다(`identity`, 벽시계 값 뺌). 새 빌드에 `--ai-ego-timing s47 --ai-stop-short 0`을 준 실행 하나(drive2-exit t27n0 b50 s1)도 S52 전과 같았습니다. 새 규칙을 켠 새 빌드는 78개 가운데 14개가 옛 빌드와 같았습니다.

### 출발 도시 띠 (`apps/sim/out/maps-s54`)

```powershell
py -3 -I apps/sim/python/city_strips.py make --route research/junction_turn/lanes/tmp/city_koln.route.json --from-item 23 --to-item 50 --name s54-sd-origin `
  --maps apps/sim/out/maps-s54 --provider apps/sim/out/provider-12bd984/map_lane_provider.dll --sdmap-cache <SD 캐시 사본>
```

- `s47-sd-origin`(item 11–42)은 숨은 길(item 11–21, 양쪽 끝이 막힘: S53)에서 출발했습니다. 그래서 숨은 길 끝 prefab `4ba12bfc0170000`(item 21) 뒤의 첫 도로 item 23부터 다시 잘랐습니다. 끝은 길이를 비슷하게 하려고 item 50(도로 `50c17be72eb0024`)입니다.

| 띠 | 경로 길이 | 여러 차로 도로 | 최대 차로 | 경로 위 신호 교차로 / 그래프의 신호 | 교차로 item | 회전 이탈 | 실행(시드 1) |
|---|---|---|---|---|---|---|---|
| `s47-sd-origin` | 2,034 m | 1,249 m | 3 | 5 / 16 | 32 | 8(좌 2, 우 3, 직진 3) | 18 |
| `s54-sd-origin` | 1,847 m | 1,149 m | 4 | 0 / 1(곁가지의 주유소) | 25 | 4(모두 직진) | 10 |

- 새 띠는 경로 위 신호 교차로가 없고 회전 이탈이 모두 "straight"(곁가지가 17° 안팎으로 갈라짐)입니다. 옛 띠의 경로 위 신호 교차로 5개(item 11, 13, 15, 17, 21)와 좌우 회전 4개(t6: item 17, t10: item 21)는 숨은 길 구간에 있었습니다. 우회전 t11n1(item 22, prefab `562f71bfb5b0001`)은 숨은 길 끝 바로 뒤라 새 띠의 출발 앞에 남습니다. 띠는 도로 item에서 시작하므로 item 23부터입니다.
- 지금 provider로 같은 출발점에서 다시 계획하면(`--plan-route`) 숨은 길 대신 지역 도로를 돌아 4.4 km 뒤 item 37에서 옛 경로에 붙습니다. 그 경로(신호 7개, `no_vehicles` 차로 21개, 플레이어만 막힌 곳 5)는 지시대로 옛 경로를 따랐으므로 띠로 만들지 않았습니다. 경로 파일은 S54 임시 폴더에만 있습니다.
- 계획: `apps/sim/out/batch-s54/plan-origin.json`(10), S47의 새 띠 계획에서 origin 18개를 이것으로 바꾼 `apps/sim/out/batch-s54/plan-newstrips.json`(49). 모으기 계획은 위 "모으기 계획".

### 찾은 것 (시뮬레이터에서 본 것, 게임에서는 확인하지 않음 △)

- **같은 계획인데 남의 공간 이탈이 계획보다 0.4 m 넘게 큰 다섯 실행(S52 후 빌드).**
  - sd-koln-t44n0 l0·l1·l2(prefab `6dd8023e5f20000`, 0.97 m)와 drive3-city-t38n2(prefab `40c8c804878f194d`, 0.91 m)는 재는 쪽의 문제입니다. 트럭이 실제로 지난 곡선 뒤의 도로 차로(`r:2935de23c04321:b:1`, `r:40c8c80470cf1933:f:0`) 안으로 트랙터 앞 모서리가 0.5 m 들어간 것을 남의 차로로 셌습니다. C1 추적의 계획이 같은 prefab의 나란한 곡선(koln :28 대 :6, drive3 :18 대 :19)을 써서 그 도로 차로가 자기 차로에 들지 않았습니다. 추적 오차는 0.04 m 안입니다. 자기 차로에 자기 교차로 곡선들의 다음 차로를 더하면 될 것으로 보입니다(시험하지 않음). 옛·새 결과를 비교하려고 이번에는 고치지 않았습니다.
  - de-city-2500-t0n2(1.43 m, 4.4–6.4 s)는 실제로 옆으로 간 것입니다. 출발 직후 prefab `4cd14de431a69fbc` 안에서 planner가 차선을 바꿨습니다(`lat` lane_side 1, 목표 옆 거리 3.96 → 1.53 m). 모서리가 나란한 곡선 사이에 있었습니다. C9의 몸 휩쓸기에 차선 변경 옆 거리가 없어 계획 값은 0입니다.
- **dijon t36n2 l0 시드 1의 시간 끝(S52 후 빌드, 회전 `322febe8c90d0001`에서 101.9 s 대기).** 300–414 s에 C9가 기다린 차 27대를 트럭이 실제로 지난 자리와 비교했습니다(`waitfor.py`, 상자 사이 최소 거리).
  - 9대(남쪽으로 우회전하는 동쪽행 오른쪽 차로 `b:1`, 곡선 25→3→30→23→15)는 트럭의 휩쓸기와 2.7–3.0 m 겹칩니다. 트럭(서쪽행 왼쪽 차로에서 남쪽으로 좌회전, 곡선 10→20→22→1→15)과 같은 출구 곡선 15로 들어가므로 진짜 상대입니다. 다만 띠에 동쪽행 직진 곡선(5→6→28)이 없어(C1 띠는 자기 도로의 반대 방향 차로를 넣지 않음) 이 차로의 차가 모두 우회전합니다. 게임보다 상대가 많습니다.
  - 10대(서쪽행 오른쪽 차로 `f:1`의 직진, 24→27→26)는 트럭이 실제로 지난 자리에서 1.74–1.86 m 밖이었습니다. C9가 "another junction curve, heading"으로 기다린 차들이지만 실제로는 만나지 않았습니다. 넓은 회전이 경로를 0.5 m 옮겨 "다른 교차로 곡선"을 쓰게 되면서 그 곡선의 차로 본 것으로 보입니다(△, L3 쪽 판단).
  - 8대(동쪽행 왼쪽 차로 `b:0`)는 띠의 그래프에서 그 차로에 다음 차로가 없어(직진 곡선 8→0→16을 내보내지 않음) 교차로 14.6–16.7 m 앞에서 사라졌습니다. C9는 직선 가설로 이 차들이 교차로를 지난다고 봤습니다. 게임에서는 곡선 0이 트럭의 곡선 1을 (−22276.0, −16392.0) 근처에서 가로지르므로 진짜 상대일 것입니다. 시뮬레이터에서만 없는 상대입니다(띠에 뽑지 않음).
  - 새 시뮬레이터 + velocity(기본): 같은 회전에서 신호 26.5 s, 회전 충돌 51.7 s를 기다렸고 598.3 s에 띠를 벗어났습니다(S52 후: 600 s 시간 끝). 상대는 같은 세 무리였습니다(`b:1` 우회전 5대 −2.7~−3.0 m, `f:1` 직진 4대 1.86–1.87 m 밖, `b:0` 5대 14.6–16.6 m 앞에서 사라짐). `--turn-predictor line`: 트럭이 그 회전에 34 s 일찍 와서(앞의 다른 회전부터 교통이 갈라짐) 신호 6.5 s만 기다리고 회전 충돌 대기 0으로 지났고, 494.3 s에 띠를 벗어났습니다. 가설은 "line 21", "line 22"(장면 선)가 대부분이었습니다. 같은 교통에서 비교한 것이 아니므로 line이 이 대기를 없앤다고 말할 수는 없습니다. velocity 실행의 신호 위반 1(274.9 s에 이 교차로의 적색 정지선을 넘고 1 s 뒤 신호로 섬)은 S52 후에도 있었습니다. line 실행은 0입니다.
- **좁은 회전 장면에서 끝까지 서 있는 실행(S52 후 빌드에서 서 있던 12개를 C9를 켜고 새 규칙으로 다시 돌림, `%TEMP%/s54/try7/narrow`).** drive4-rb 4개는 모두 띠 끝까지 갔고, t1n0 b110 2개도 갔습니다. 남은 것은 t1n0 b50 2개와 road3 t34n0 4개 가운데 3개입니다.
  - t1n0: 출구 길의 두 차로 중심 간격이 2.0 m입니다. 트럭(2.5 m)과 승용차(1.85 m)가 비켜 가려면 2.175 m가 필요해 지나갈 수 없습니다. S51의 장면은 게임 AI가 다니지 않는 `no_vehicles` 길에 차를 놓은 것이라 게임에서는 생기지 않는 상황입니다. AI는 트럭이 C9 없이(S52 전 빌드) 지난 자리에서 3.7 m 떨어져 섰는데도 L3는 "inside the space: stopping before standing vehicle X; no path around it"으로 섰습니다.
  - road3: AI가 옆 차로를 지나는 트레일러와 0.14 m 떨어져 섰습니다. L3의 접촉 여유 0.3 m보다 작아 L3는 막혔다고 봅니다.
  - drive4-rb(고치는 도중): L3가 126 s 서 있던 AI 32의 출발 가설 때문에 기다렸습니다. 그 차의 길은 트럭 몸이 막고 있었고, L3 스스로 "deadlock with vehicle 32 ... waiting for the truck"이라고 썼습니다.
  - drive4-rb의 구역 검사가 기다리는 트럭의 차로와 겹친 것은 판정 오류가 아니었습니다. 트랙터나 트레일러가 실제로 AI 길 위에 있었습니다. t1n0에서는 상자에 더한 0.2 m 때문만이었습니다.
  - 자차가 오지 않아 푼 대기(`ego_releases`)는 좁은 장면에서 0이었습니다. 트럭이 구역 5 m 안에 서 있거나 몸이 길 위에 있었습니다. 게임에서도 그때는 풀지 않습니다.

### L3에 넘기는 것 (S54에서 고치지 않음)

- 트럭 몸이 길을 막고 있는 서 있는 차에게는 출발 가설을 두지 않기(drive4-rb, L3가 스스로 교착을 알아챈 경우에도 기다림).
- 좁은 길의 "inside the space" 막힘: 3.7 m 떨어진 차에도 막혔습니다. 차로 중심 간격 2.0–2.5 m에서 접촉 여유 0.3 m와 트랙터 여유 0.35 m는 큽니다.
- L3가 교착을 알아챘을 때 할 일(지금은 기다리기만 함).
- 넓은 회전으로 "다른 교차로 곡선"을 쓰게 될 때 그 곡선과 실제로 만나지 않는 옆 차로 직진 차를 기다림(dijon, 위).
- C9 휩쓸기에 차선 변경 옆 거리가 없음(de-city-2500 t0n2, 위).

### 시험

- `CityAiTimesTheTruckAsTheGame`: 합성 교차로에서 AI 차와 트럭이 같은 충돌 구역에 옵니다(트럭이 우선).
  - (1) 트럭이 구역 시작 11 m 앞에서 0.4 m/s로 8 s 기어 온 뒤 7.8 m 앞에 섭니다. game이면 AI가 양보("yield 0")하다 트럭이 선 뒤 풀고(8.12 s) 들어갑니다(9.90 s, `ego_releases` 1). s47이면 기어 오는 트럭을 오지 않는 것으로 보고 양보 없이 4.26 s에 들어갑니다.
  - (2) 트럭이 구역 4 m 앞에 서 있으면 game은 양보하고 20 s 동안 들어가지 않습니다(5 m 안). s47은 4.26 s에 들어갑니다.
  - (3) 풀린 순간 트럭이 3 m/s로 다시 오면 AI는 다시 서고(트럭이 지나는 동안 앞범퍼 y −12.98 m, 진입선 y −10), 트럭이 지난 뒤 20.90 s에 들어갑니다. 접촉 없음.
- `CityAiStopsShortOfTheTruckPath`: 진입선(y −10) 4.7–7.3 m 앞 남쪽 길을 가로지르는 트럭 경로 상자(트레일러 휩쓸기처럼)가 있는 동안 서 있는 트럭에게 양보하는 AI는 그 앞에 섭니다(앞범퍼 y −21.26 m, `short_stops` 1). 상자가 없어지면 진입선 앞(−13.00)까지 옵니다. 끄면 처음부터 진입선 앞(−12.99)에 섭니다.
- `CityAiKeepsOutOfTheEgoSweep`의 둘째 부분은 자차가 8 m/s로 움직이게 바꿨습니다(서 있는 자차의 예측 상자는 규칙 9에서 보지 않음).

## 닫힌 고리 평가 (S91, 2026-12-08, docs/46 2b)

학습 궤적 망(`apps/learn/traj`)이 `sim_city`에서 실제로 트럭을 몰게 하고, 규칙 교사와 같은 띠·시드에서 끝·충돌·적색 통과·교착·시간·승차감을 비교합니다. 열린 고리 ADE/FDE만으로는 플래너가 나아졌는지 알 수 없기 때문입니다.

### 고른 설계와 까닭

- **`sim_city --traj-policy "<명령 줄>"`**: 정책을 자식 프로세스로 띄웁니다(provider와 같은 한 줄 묻고 한 줄 답하는 방식, `LineProcess`). 표본 시각(0.5 s)마다 `samples.jsonl`에 쓰는 바로 그 장면(C7 v2, `future`만 없음)에 `pose`(구동축의 세계 x, y, yaw)를 붙여 보내고, `{"traj": [[dt, x, y, yaw, v], ...]}`(그 장면의 자차 좌표계) 또는 `{"world": [[t, x, y, yaw, v], ...]}`를 받습니다. 시뮬레이터는 답을 기다리므로 결과가 벽시계와 관계없습니다.
  - 장면을 만드는 코드가 표본과 같으므로 망은 학습 때와 같은 입력을 봅니다. 특징 만들기(`traj/scene.py`의 `tensorize`)를 C++로 옮기지 않아도 됩니다. 합성 고속도로의 C ABI(`ets2sim.dll`)에는 도시 시뮬레이터가 없어서, C ABI를 새로 만드는 것보다 이 길이 쌉니다.
- **궤적 따르기**(`src/city/traj_follow.*`, `TrajFollow`): 스택에는 아직 순항용 C5 궤적 추종기가 없습니다(docs/42 C5의 "다음 묶음"). 그래서 가장 작은 것을 넣었습니다.
  - 가로: 궤적 점을 지금 쓰는 차로에 투영한 옆 위치를 그 차로의 기준(옆 위치, 방향, 곡률)으로 줍니다. 차선 변경의 `LaneMerge`가 LCC MPC에 주는 것과 같은 입력이라, 조향은 스택의 LCC MPC·`VirtualEps`·측정 플랜트가 그대로 합니다. 트럭이 차로 폭의 반보다 멀어지면 세 파일에서 트럭이 있는 차로를 다시 찾습니다(`lane re-found`).
    - 예외: planner의 차선 변경이 진행 중(`start`부터 `done`·`interrupted`까지)이고 트럭이 떠난 차로와 목표 차로 사이(시작 때 목표 차로에서 떨어진 쪽, 그 거리 + 차로 폭의 반 안)에 있으면 목표 차로를 그대로 씁니다(`lane kept for the lane change`). 스택이 몰 때와 같이 장면의 경로 선(`route`)이 목표 차로로 옮겨 갑니다. 그 띠를 벗어나면(반대쪽, 더 먼 곳) 다시 찾습니다. 정책 실행의 `metrics.json`에는 `lateral.lane_changes.kept_on_target`(목표 차로를 둔 변경 수)과 `lateral.policy_refinds`(다시 찾은 수)가 붙습니다. 시험 `CityTrajKeepsTheTargetLane`(교사 실행을 `replay`로 다시 몰기: 변경 내내 쓰는 차로가 목표 차로).
    - 고치기 전(2026-12-08까지의 하네스)에는 이 예외가 없어, 차선 변경을 시작한 바로 그 주기에 옛 차로로 되돌아갔습니다. 망은 닫힌 고리에서 "경로 선이 목표 차로에 있는" 장면을 본 적이 없었고, 차선 변경이 필요한 실행은 모두 실패했습니다(`apps/learn/runs/traj/s94f/report/failures.md` 3.1). 그때 모은 DAgger 자료의 망 차례에도 같은 되돌림이 들어 있습니다.
    - 쓰는 차로를 바꾸는 다른 곳은 정책 모드와 스택이 같은 코드입니다: 0.25 s마다 파일 읽기(`read_lanes`: 같은 차로를 새 판으로 늘리기, 트럭이 기준 경로에서 차로 폭의 반보다 멀면 `find_lane`, provider가 다른 차로로 넘어가면 같은 차로를 다른 파일에서 가져오기)와 레버의 차선 변경 시작(경로가 시키는 차선 변경도 planner의 레버로 같은 길). 정책 모드에서 `read_lanes`의 "기준 경로"는 궤적이므로, 트럭이 자기 궤적에서 차로 폭의 반보다 벗어나야 다시 찾습니다.
  - 세로: 플랜트(가속도가 요청을 0.4 s 지연으로 따름)에 `a = a_ff + 1.5·(v_ref − v) + 0.5·(s_ref − s)`를 줍니다(전진 거리 s는 궤적 선 위 투영, 상한은 주행 스타일의 가속, 하한 −8.1). 마지막 점 뒤에는 그 점에 머뭅니다.
    - `a_ff`는 궤적 자신의 속도 프로필에서 나오고, 출발할 때와 달릴 때가 다릅니다.
      - 달릴 때: 궤적 속도의 기울기, `(v(t+0.65) − v(t+0.15)) / 0.5`입니다(플랜트 지연 0.4 s만큼 앞). 망의 제동 답(앞은 세게, 뒤는 기어감)을 앞쪽 그대로 따릅니다. 시험 `CityTrajFollowStandAndStart`: 10 m/s에서 4 m/s²로 2 m/s까지(2 s에 12 m), 뒤는 0.5 m/s²로 16 m에 서는 답에서 −4 m/s²(3 s 평균이면 2·(13.75 − 30)/9 = −3.61). 지연 플랜트는 2 s에 12.88 m, 2.27 m/s(3 s 평균이면 13.8 m, 3.0 m/s)이고 15.93 m에 섭니다.
      - 출발할 때(궤적 속도와 트럭 속도가 모두 0.5 m/s 아래): 지금부터 3 s 동안 궤적이 가는 거리(속도 적분)를 지금 궤적 속도에서 등가속도로 가는 가속도입니다. 그 3 s 안에서 궤적이 서면(그 점부터 창 끝까지 0.1 m 못 감) 창을 그 점에서 끊습니다. "1 s 서 있다가 0.5 m/s²로 출발"하는 답이 0.5 s마다 새로 와도 트럭이 출발합니다(같은 시험: 10 s에 2.17 m, 0.24 m/s; 7786f51 전의 법칙(기울기와 옛 붙잡기)은 0 m).
      - 두 법칙 가운데 더 센 제동을 고르는 것(min)은 넣지 않았습니다. 기록된 적색 사건(`s107-eval`의 둘 다·고침 없음 빌드, 각 17·12개)에서 답의 8 s 끝은 거의 모두 정지선을 넘습니다(넘침 0.1–21 m; 선 앞에서 끝난 답이 있던 것은 기어 넘은 3개뿐, −0.5–0.1 m). 망이 이미 선을 넘는 답을 내므로, 답보다 세게 서는 규칙은 추종이 아니라 정책을 고치는 일입니다.
    - 붙잡기: 궤적의 끝이 트럭 앞 1 m 안이고 트럭이 0.5 m/s보다 느리면 2 m/s²로 잡습니다. 고치기 전에는 "지금과 1 s 뒤의 궤적 속도가 모두 0.05 m/s 아래"일 때만 잡아서, 8 s 동안 1–2 m를 기어가는 답에 트럭이 기어갔고(적색 정지선 넘기), 천천히 출발하는 답의 첫 0.5 s마다 잡혀 출발하지 못했습니다.
    - 추종기는 궤적만 봅니다. planner의 정지선·신호·목적지는 추종기에 가지 않습니다. 정지선 앞에 서는 것은 정책이 배울 일이고, 답의 끝이 정지선을 넘으면 트럭도 넘습니다.
  - planner는 계속 돌고(장면의 정지·신호·교차로·목적지가 거기서 나옴), ACC·LCC 사슬도 트럭 상태 위에서 돌지만, planner의 레버(차선 변경·회전 깜빡이)와 정지선, ACC의 출력은 트럭에 가지 않습니다. 운전자 누름 5번 실패의 `stuck` 끝도 쓰지 않습니다(서 있는 시간 한도는 `--max-standing-s`, 전체 시간 한도는 `--seconds`로 정함).
  - 첫 답이 오기 전 0.5 s만 스택이 몹니다.
- **정책**(`python/traj_policy.py`, numpy만; `net`은 torch): `replay --teacher <교사 실행 폴더>`(교사가 실제로 달린 길을 세계 좌표로; 하네스 점검), `route_cv`(경로 선을 지금 속도로), `rule_stop [--ignore-lights]`(경로 선을 설정 속도로, planner의 정지 2 m 앞에 1.5 m/s²로 섬; 앞차는 보지 않음), `net --model <entries/<이름>/model.pt>`(가장 그럴듯한 모드).
- **실행기** `python/closed_loop.py`는 `city_batch.py plan`의 실행마다 정책 하나씩(`<기준>__<정책>`), 교사(`teacher`, 같은 것을 한 번 더 `teacher_b`)를 먼저, 나머지를 그다음에 돌립니다. `summary`가 정책별 표, 띠별 표, 교사와의 짝 비교를 `summary.md`·`summary.json`에 씁니다. 목적지가 있는 경로에서는 `arrived`만 완주로 셉니다. 목적지가 없는 회전 경로에서는 `lane_end`와 `left_strip`도 완주입니다. 예전 보고서에는 목적지 전의 `lane_end`도 완주에 포함되어 있습니다. 교착 종료는 `standing`·`stuck`이고 제한시간 종료(`timeout`)와 주행 중 교착 사건은 별개입니다. `episode.jsonl`(0.2 s)에서 세로 저크, 가로 가속(v × 요 각속도), 가로 저크의 p95와 적용 조향 변화량을 잽니다. [56](../../docs/learning/56_interactive_policy.md)의 직접 제어 실험은 `policy_scenes.jsonl.gz`에서 실제 가속 요청 변화, 같은 시각의 계획 위치 차이, 풀이 지연도 함께 잽니다.

```powershell
# 학습 자료(규칙 교사, C7 v2)와 망
pixi run python apps/sim/python/city_batch.py plan --maps apps/sim/out/maps-s42 --seeds 1-3 --auto-share 0 --traffic-per-route --seconds 600 <띠별 --extra> --out apps/sim/out/s91-train/plan.json
pixi run python apps/sim/python/city_batch.py run --plan apps/sim/out/s91-train/plan.json --out apps/sim/out/s91-train --jobs 10 --minutes 30 --gzip-episode --exe <빌드>/sim_city.exe --provider apps/sim/out/provider-12bd984/map_lane_provider.dll
# apps/learn에서
.venv-cuda/Scripts/python -m traj cache --src ../sim/out/s91-train --out runs/traj/cache-s91 --lane-chunks 64
.venv-cuda/Scripts/python -m traj train --cache runs/traj/cache-s91 --run runs/traj/s91 --name single-100k --size 100k --head single
# 닫힌 고리(저장소 루트에서): 계획, 실행(교사 먼저), 요약
pixi run python apps/sim/python/closed_loop.py plan --maps apps/sim/out/maps-s42 --seeds 7-8 --turns none --traffic-per-route --seconds 600 <띠별 --extra> --policies teacher,teacher_b,replay,route_cv,rule_stop,net=apps/learn/runs/traj/s91/entries/single-100k/model.pt --out apps/sim/out/s91-eval/plan.json
pixi run python apps/sim/python/closed_loop.py run --plan apps/sim/out/s91-eval/plan.json --out apps/sim/out/s91-eval --jobs 10 --exe <빌드>/sim_city.exe
pixi run python apps/sim/python/closed_loop.py summary --out apps/sim/out/s91-eval
```

- 정책의 Python은 기본이 `apps/learn/.venv-cuda`이고 `-E`로 띄웁니다. pixi 환경의 `PYTHONPATH`(Python 3.14의 numpy)를 물려받으면 numpy를 읽지 못합니다.
- 작업 트리에서 돌릴 때는 `apps/sim/out`의 지도·provider 폴더와 `research/tools/dotnet10`이 있어야 하고(본 트리의 것을 junction으로 이어 씀), `run --python`에 본 트리의 `.venv-cuda` Python을 줍니다.
- `plan --lanes first`(기본)는 출발 차로가 여럿이면 `--lanes all`의 첫 차로와 같은 `--start`를 줍니다. 이전 계획 파일에서 이 인자가 빠져 "No lane at the start position"이 난 경우에는 계획을 다시 만듭니다.

### 하네스 점검 (2026-12-08, `apps/sim/out/s91-check`, 망 없이)

S42 띠 12개의 자기 경로, 시드 7(`--traffic-per-route`, 7000), 600 s, 띠별 `--extra`는 모으기 계획과 같음. dijon·koln은 `--lanes first`라 출발하지 못해 빠졌고(위), 10개 띠입니다.

| 정책 | 실행 | 완주 | 충돌 | 적색 통과 | 교착 | 그 밖 | 교사와 같은 끝 | 같은 끝의 \|시간 차\| 중앙값 / 최대 | \|거리 차\| 중앙값 |
|---|---|---|---|---|---|---|---|---|---|
| teacher | 10 | 10 | 0 | 0 | 0 | - | - | - | - |
| teacher_b(같은 실행 다시) | 10 | 10 | 0 | 0 | 0 | - | 10 | 0.0 / 0.0 s | 0.0 m |
| replay(교사가 달린 길을 `--traj-policy`로) | 10 | 10 | 0 | 0 | 0 | - | 10 | 0.0 / 0.1 s | 0.1 m |
| route_cv(점검 시점 7개) | 7 | 0 | 2 | 1 | 1(시간 끝) | 차로 이탈 3, 목적지 지남 1 | 0 | - | - |

- **외부 궤적 길이 교사를 그대로 재현합니다.** replay는 열 띠 모두 교사와 끝이 같고 시간 차가 0.1 s 안, 거리 차가 0.1 m 안입니다. 위치 차는 에피소드 내내 수 cm입니다(drive4-road2: 0.00–0.04 m). 시뮬레이터는 같은 시드에서 결정적이라(teacher_b 차이 0) 이 차이가 따르기 오차의 전부입니다.
- 처음 replay(고치기 전)는 drive4-road2에서 교사가 도착한 뒤 마지막 기록 속도 0.11 m/s로 계속 굴러 목적지를 20 m 지났습니다(`passed_destination`). 궤적 끝을 지나면 그 점에 서도록 고쳤고(`TrajFollow::accel`, 시험 `CityTrajFollow`) 그 뒤 도착 227.1 s로 교사와 같습니다.
- route_cv(지금 속도로 경로 선)는 예상대로 앞차를 받고(2), 곡선에서 차로를 벗어나고(3), 적색을 지나고(1), 목적지에서 서지 않습니다(1). 하네스가 나쁜 정책을 나쁘게 잽니다.

### 손으로 만든 사례: 적색에 서는 궤적과 지나는 궤적 (`apps/sim/out/s91-red`, 교통 없음)

de-city-2500, drive2-exit, drive3-city, drive4-town의 자기 경로, 시드 7·8, `--no-traffic --max-standing-s 120`. `rule_stop`과 `rule_stop --ignore-lights`는 신호 정지 하나만 다르므로, 교사가 적색에 선 곳에서 뒤의 것은 적색을 지나야 합니다(미리 아는 결과).

| 정책 | 실행 | 적색 통과(실행) | 끝 |
|---|---|---|---|
| teacher | 8 | 0 (0) | 도착 6, 띠 끝 2 |
| rule_stop | 8 | 0 (0) | 도착 4, 차로 이탈 2(drive4-town), 띠 끝 너머에서 provider가 답하지 않음 2(de-city) |
| rule_stop `--ignore-lights` | 8 | 10 (4): de-city 4·4, drive2-exit s8000 1, drive4-town s7000 1 | 같음 |

- 예상대로 서는 쪽은 0, 지나는 쪽은 적색을 만난 모든 곳에서 셌습니다. drive3-city와 drive2-exit s7000은 두 정책의 시각·끝이 같습니다(적색을 만나지 않음).
- 이 배치는 `rule_stop`에 곡선 속도를 넣기 전 판(drive4-town의 차로 이탈은 곡선을 66 km/h로 들어간 것)과 뒤 판이 섞여 있습니다. 곡선 속도를 넣은 판으로 다시 돌리는 것은 `s91-red2`(아래)입니다. de-city의 두 정책은 목적지 없는 띠 끝에서 서지 않고 지나가 provider가 띠 밖에서 멈췄습니다(`provider_error`; 교사는 그 전에 `lane_end`).

### 망과 규칙 교사 비교 (2026-12-08, `apps/sim/out/s91-eval`, `s91-red2`)

- **망**: `single-100k`. 학습 자료 `apps/sim/out/s91-train`(S42 띠 12개, 시드 1–3, `--auto-share 0`, 계획 345개 가운데 30분 안에 끝난 258개). 캐시 `apps/learn/runs/traj/cache-s91`(75,928 표본, 257 에피소드, 173 묶음, 306 s). 학습 26 epoch, 258 s, RTX 3060 Ti(`runs/traj/s91`).
- **열린 고리**(시험 15,240 표본): ADE 1.14 m, FDE@8 2.91 m, 옆 0.36 m, 앞뒤 0.99 m. `route_cv`는 4.59 / 12.25 m입니다.
- **닫힌 고리**: 시드 8·9(학습에 없음), 띠 12개의 자기 경로, `--lanes all`, 36 실행씩.
- **완주**: `arrived`, `lane_end`(스택이 서는 곳), 목적지 없는 경로의 `left_strip`. 목적지가 있는 자기 경로에서 `left_strip`은 경로를 벗어난 것이라 실패입니다. `summary`의 처음 판은 이것을 완주로 셌고, 고쳤습니다.

| 정책 | 실행 | 완주 | 충돌(실행) | 적색 통과(실행) | 교착 | 그 밖 | 달린 km | 세로 저크 p95 | 가로 가속 p95 / 최대 | 가로 저크 p95 |
|---|---|---|---|---|---|---|---|---|---|---|
| teacher | 36 | 34 | 1 (1) | 0 | 0 | 띠 벗어남 1(dijon, 충돌 직전) | 85.8 | 0.66 | 2.14 / 3.07 | 1.43 |
| route_cv | 36 | 0 | 2 (2) | 7 (5) | 22 | 차로 이탈 6, 띠 벗어남 4, 목적지 지남 2 | 35.3 | 0.18 | 0.99 / 1.65 | 1.08 |
| rule_stop | 36 | 2 | 19 (19) | 0 | 0 | 차로 이탈 8, 띠 벗어남 6, provider 1 | 32.1 | 1.54 | 1.29 / 1.64 | 1.26 |
| net(`single-100k`) | 36 | **0** | 6 (6) | 4 (4) | 3 | 띠 벗어남 27 | 36.5 | 0.90 | 1.38 / 1.85 | 1.39 |

- 교통 없는 `s91-red2`(띠 4개 × 시드 7·8)도 같은 모습입니다.
  - 교사: 8/8 완주.
  - 망: 1/8 완주, 7개는 띠를 벗어남. 적색 통과는 0입니다.
  - `rule_stop`(곡선 속도 넣은 판): 4/8 완주, 적색 통과 0.
  - `--ignore-lights`: 같은 4/8 완주, 적색 통과 10번(4 실행).
- **망은 열린 고리에서 기준선보다 4배 좋지만 닫힌 고리에서는 한 번도 완주하지 못했습니다.** 실패의 대부분(27/36)은 경로 밖으로 나간 것입니다.
  - 예: drive3-city 시드 8000. 한 차로 길에서 망의 궤적이 2 s부터 차로 중심 오른쪽 2.5 m로, 13 s 뒤 왼쪽 3.6 m로 갑니다. 그 자리에서 섰고, 띠를 벗어났습니다.
  - 따르기는 망의 옆 기준을 수 cm 안에서 따랐습니다(기록의 `lat` 옆 위치 = 기준). 그러니 하네스가 아니라 망의 궤적입니다.
  - 학습 자료는 교사가 늘 차로 중심 가까이에 있는 장면뿐입니다. 중심에서 벗어난 상태에서 돌아오는 예가 없으니, 열린 고리 모방의 분포 이동이 그대로 나타납니다 △(원인은 기록으로 본 것, 고쳐서 확인하지 않음).
  - 다음에 볼 것: DAgger식으로 망이 몬 상태에서 교사 라벨 모으기, 출발점 옆 흔들기(교사 궤적에 옆 오프셋을 준 장면), 경로 선 기준의 옆 출력. 이것들은 docs/46 Stage 3의 게이트("2b 하네스에서 규칙 교사 이상")를 넘기 위한 일입니다.
- 승차감 칸은 달린 구간이 짧은 정책일수록 고속·곡선 구간이 빠져 작게 나옵니다. 완주가 비슷할 때만 비교합니다.

### 차선 변경 동안 목표 차로 유지와 추종기 붙잡기·출발 (2026-12-08, `apps/sim/out/s107-eval`)

`f-100k`(`apps/learn/runs/traj/s94f`)와 교사, 시드 8–11의 72 기준 실행(`s94f-eval/base-89.json`, `base-1011.json`), provider 12bd984. 같은 스택(커밋 d673cd7의 L3)으로 빌드한 세 `sim_city`(`s107-eval/exe/`)를 견줍니다: 고침 없음(`neither/`), 차선 고침만(`fix1/`, 차선 변경 띠 32개), 둘 다(`s107-eval` 바로 밑).

| 빌드 | 정책 | 완주 | 충돌(실행) | 적색 통과(실행) | 교착 | 그 밖 |
|---|---|---|---|---|---|---|
| 고침 없음 | teacher | 63 | 4 (4) | 2 (2) | 4 | 띠 벗어남 1 |
| 둘 다 | teacher | 63 | 4 (4) | 2 (2) | 4 | 띠 벗어남 1 |
| 고침 없음 | f-100k | 29 | 10 (10) | 17 (13) | 8 | 띠 벗어남 25 |
| 둘 다 | f-100k | 27 | 12 (12) | 22 (17) | 11 | 띠 벗어남 22 |

- 교사는 두 빌드에서 72/72 실행이 끝·시간·거리·충돌·적색까지 같습니다(고친 곳은 정책 모드에서만 돕니다).
- `s94f-eval`의 교사(완주 67)와 다른 것은 그 뒤 들어온 L3 커밋 때문입니다. `s94f-eval`의 `sim_city`(10:57 빌드)로 교사 6개를 다시 돌리면 `s94f-eval`과 같습니다. 오늘 스택의 교사는 drive4-town 4개가 모두 `standing`입니다.
- **차선 고침**: 원인표의 "차선 변경을 끝내 하지 않음"이 19 → 0입니다. drive2-exit 8/12 → 12/12(차선 고침만으로도 12/12). koln은 고침 없이 중앙값 1,983 m에서 띠를 벗어났는데, 고친 뒤 2,939 m(경로 2,948 m)까지 가서 목적지 앞 7 m에 서거나(5) 마지막 교차로에서 벗어납니다(7). dijon 0/8 → 2/8(둘 다), 차선 고침만은 0/8이지만 달린 거리 중앙값 1,062 → 2,533 m.
- **추종기 고침**: 출발 못 함(drive3-city)과 정지 표지판 앞 교착(de-start 2)이 없어졌습니다. 기어 넘는 적색 10 → 4로 줄었지만, 약하게 줄여 넘는 적색이 7 → 18로 늘었습니다(같은 정지선에서 넘는 속도가 더 큼, 예: de-city s9000 t 15 s 5.9 m/s). 3 s 평균 가속도 피드포워드가 망의 제동 답(앞은 세게, 뒤는 기어감)을 고치기 전 법칙(0.4 s 뒤의 기울기)보다 약하게 따라 브레이크가 늦는 것으로 봅니다 △(기록에서 본 것, 따로 확인하지 않음). 다음 고칠 것: 출발(궤적 속도가 0.5 m/s 아래)에만 평균을 쓰고 달릴 때는 0.4 s 뒤의 기울기로 되돌리기(재지 않음). de-city 띠 끝의 6개는 고치기 전 `lane_end`(완주)였던 것이 0.15–0.3 m/s로 띠 끝을 기어 지나 `left_strip`이 됐습니다.
- 목적지 앞 서기(6–17 m 앞, 차로에서 약 2.5 m 옆)는 그대로입니다. 붙잡기가 아니라 망의 답이 거기서 섭니다.
- 원인표: `s107-eval/failures-f-100k.md`, `neither/failures-f-100k.md`.

### 달릴 때는 기울기, 출발할 때만 3 s 거리 맞춤 (2026-12-08, `apps/sim/out/s109-follow`, 72개 가운데 43개)

위 "둘 다" 빌드에서 추종기의 피드포워드만 바꿨습니다(위 "세로"의 법칙; 붙잡기는 그대로). 같은 계획(`s107-eval/plan-8-11.json`의 f-100k 72개), 같은 provider와 망입니다. 교사는 이 추종기를 쓰지 않아 다시 돌리지 않고 `s107-eval`의 72개를 복사했습니다.

- **배치가 43개에서 멈췄습니다.** 시스템 메모리가 모자라 실행기가 중단됐습니다(다른 작업의 배치와 겹침). 끝난 43개(`metrics.json` 있음)만 셉니다. 남은 29개에는 출발 못 함(drive3-city s10000)과 정지 표지판 교착(de-start s10000, s11000)이 있던 실행이 들어 있어, 출발·교착 개선이 남았는지는 아직 재지 않았습니다. 같은 `closed_loop.py run` 명령을 다시 주면 `metrics.json`이 없는 실행만 돕니다.
- 같은 43개 비교(`s109-follow/compare-partial.md`):

| 빌드 | 실행 | 완주 | 충돌(실행) | 적색 통과(실행) | 교착 | 띠 벗어남 |
|---|---|---|---|---|---|---|
| 고침 없음 | 43 | 18 | 7 (7) | 12 (9) | 3 | 15 |
| 둘 다(3 s 평균) | 43 | 17 | 8 (8) | 17 (13) | 7 | 11 |
| 새 추종기 | 43 | 17 | 7 (7) | 14 (12) | 7 | 12 |

| 원인 | 고침 없음 | 둘 다 | 새 추종기 |
|---|---|---|---|
| 적색: 약하게 줄여 넘음(1.6 m/s 이상) | 6 | 14 | 8 |
| 적색: 기어 넘음(1.6 m/s 아래) | 6 | 3 | 6 |
| 차선 변경을 끝내 하지 않음 | 12 | 0 | 2 |
| 경로 선에서 벗어남(교차로 안 포함) | 3 | 9 | 9 |
| 목적지 앞 서기 | 3 | 7 | 7 |
| 충돌(앞차, 그 밖) | 7 | 8 | 7 |

- 달릴 때의 적색은 고치기 전으로 돌아갔습니다: 새 추종기의 적색 사건 여럿이 고침 없음 빌드와 시각·자리까지 같습니다(de-city s9000 111.1 s, l1 s10000 100.2 s, l0 s10000 21.8 s). 약하게 넘던 것이 기어 넘음으로 바뀌어, 적색 통과 수 자체는 17 → 14로만 줄었습니다. 망의 답이 선을 넘어 끝나므로 남은 적색은 정책의 몫입니다.
- 새로 생긴 "차선 변경을 끝내 하지 않음" 2개(drive4-town s9000, dijon l1 s9000)는 원인을 보지 않았습니다 △.

## 입력 점검과 DAgger 자료 (S93, 2026-12-08)

S91의 망이 경로를 떠난 까닭이 하네스의 입력·좌표 잘못인지, 열린 고리 모방의 분포 이동인지를 먼저 가르고, 망이 몬 상태를 교사가 바로잡은 표본(DAgger)을 모읍니다.

### 점검 결과

- **좌표와 부호는 맞습니다.** 교사 장면에서 자차를 옆으로 옮긴 장면(`traj.drift`, S91 시험 그룹 1,500장면)에서 망의 궤적은 같은 쪽에서 출발해 경로 쪽으로 줄어듭니다(옮김 −2 m → 2 s에 −1.47 m, 4 s에 −0.66 m). 부호가 뒤집혔다면 거울처럼 나왔을 것입니다.
- **입력 잘못 하나를 찾아 고쳤습니다: 레버.** 교사의 `samples.jsonl`과, 같은 시드에서 `replay`가 하네스로 받은 장면을 같은 시각끼리 견줬습니다(drive3-city·drive4-town 시드 7000, 162·344장면, `apps/sim/out/s93-check`).
  - S91 하네스는 정책이 몰 때 planner의 레버를 트럭에 보내지 않아(`P.wanted=0`) 장면의 `ego.lever`가 늘 0이었습니다. 교사 표본에서는 회전·차선 변경 앞에서 ±1입니다. 다른 장면이 35/162, 92/344개였고, 같은 망의 출력 차이(8 s 안 가장 큰 위치 차)는 p90 2.2 / 3.4 m였습니다.
  - 이제 정책이 몰아도 planner의 레버가 트럭에 갑니다(`CityConfig::traj_lever`, 기본 켬). 레버로 차선 변경이 시작되면 planner의 차로가 바뀌지만, 옆 기준은 궤적을 그 차로에 투영한 것이라 트럭은 여전히 궤적을 따릅니다. `--traj-no-lever`가 S91 하네스입니다.
  - 고친 뒤 레버 차이는 0, 출력 차이는 p90 0.8 / 1.0 m입니다. 남은 차이는 cm 단위 입력 차(가속도, 요 각속도, 0.1 m 반올림)에 망이 크게 흔들리는 교차로 회전 앞 장면입니다(가장 큰 것 5.6 / 6.2 m). 하네스 잘못이 아니라 망의 민감도입니다.
- **닫힌 고리의 이탈은 방향 오차를 이어 가는 것입니다.** 망이 몬 시드 7 실행 18개(`apps/sim/out/s93-diag`, 장면 덤프)에서 망 궤적의 1 s 점은 자차가 이미 옆으로 움직이는 방향으로 0.25–1.1 m 더 나가 있습니다. 경로로 돌아오는 대신 지금 방향을 이어 갑니다. 저속(1–4 m/s) 교차로와 적색 정지 앞에서 3 s에 3 m씩 벗어났습니다. 교사 장면을 0.1 rad 돌린 점검에서도 2 s에 약 1 m 옆으로 갑니다. 교사 표본은 늘 차로 중심·차로 방향이라, 이런 상태에서 돌아오는 예가 없습니다(분포 이동). 결과는 S91과 같게 완주 0/18, 띠 벗어남 14입니다.

### DAgger 자료 모으기

- **넘겨받기**: 정책이 `{"stack": true}`로 답하면 다음 답까지 스택(교사)이 몹니다(`sim_city`). 이때 `--no-samples` 없이 돌리면, **미래 8 s 전체를 스택이 몬 표본만** `samples.jsonl`에 씁니다. 각 표본에는 그 시각까지 스택이 몬 시간 `stack_s`가 붙습니다. 망이 몰다가 넘긴 바로 그 장면(`stack_s` 0)이 망이 실제로 들어간 상태이고, 라벨은 교사가 그 상태에서 실제로 바로잡은 길입니다.
- **왜 이 라벨인가**: 교사는 궤적을 내지 않고 차로 중심·ACC로 몰기 때문에, 그 상태에서의 "교사 답"은 교사가 실제로 몰아 본 길밖에 없습니다. 시뮬레이터 상태를 복제해 갈래 실행을 하는 것은 C++ 일이 크고, 넘겨받기는 C++ 몇 줄(답의 `stack`, 기록의 주체 표시, 표본 거르기)로 됩니다. 대가는 표본이 적다는 것입니다(넘겨받은 9–12 s마다 깨끗한 표본 2–8개).
- **정책** `traj_policy.py dagger --seed <n> (--model <model.pt> | --shift)`: 망(또는 `--shift`: 경로 선을 지금 속도로 2 s에 걸쳐 0.3–1.5 m 옆으로 옮긴 DART식 흔들기)이 1–6 s, 스택이 9–12 s를 번갈아 몹니다(길이는 시드로 뽑음). `closed_loop.py plan --policies dagger=<model.pt>,shift`가 이 실행을 만들고, `plan --from-plan <city_batch 계획>`은 기존 배치의 실행을 그대로 씁니다. `--dump`는 정책이 받은 장면과 답을 `policy_scenes.jsonl.gz`로 남깁니다.
- 시험 실행(drive4-town 시드 1000): 망 번갈아 몰기는 도착 203.5 s, 표본 84개(넘겨받은 순간 `stack_s` 0–0.5의 경로에서 떨어진 거리 중앙값 0.40 m, 최대 1.81 m, 방향 오차 최대 0.19 rad). 교사가 2 s 안에 0.05 m로 되돌립니다.

### 1회차 (2026-12-08)

```powershell
# 학습 띠·시드(S91 학습 계획 345개, 시드 1–3)에서 망 번갈아 몰기, 시드 1(115개)에서 shift
pixi run python apps/sim/python/closed_loop.py plan --from-plan apps/sim/out/s93-dagger/base-all.json --policies dagger=apps/learn/runs/traj/s91/entries/single-100k/model.pt --out apps/sim/out/s93-dagger/plan-dagger.json
pixi run python apps/sim/python/closed_loop.py plan --from-plan apps/sim/out/s93-dagger/base-seed1.json --policies shift --out apps/sim/out/s93-dagger/plan-shift.json
pixi run python apps/sim/python/closed_loop.py run --plan apps/sim/out/s93-dagger/plan-dagger.json --out apps/sim/out/s93-dagger --jobs 10 --exe <빌드>/sim_city.exe
# 그다음 캐시(교사 + DAgger), S91과 같은 그룹 분할, 학습, 열린 고리·되돌아오기 점검, 시드 8·9 닫힌 고리: apps/sim/out/s93-round1.sh
```

- **자료**: 460 실행 모두 끝남(10:20–10:45). 캐시 `apps/learn/runs/traj/cache-s93` 115,450 표본 = 교사 `s91-train` 90,239(297 에피소드; S91 캐시를 만든 뒤 늘어 S91의 75,928보다 많음) + 망 번갈아 몰기 19,494(328) + shift 5,717(113). S91 분할의 그룹 그대로: 학습 86,811, 검증 8,167, 시험 20,472.
- 망 번갈아 몰기 345 실행의 끝: 띠 벗어남 144, 차로 이탈 124, 차로 끝 35, 도착 23, 충돌 18. 1–6 s 망 차례에서도 망이 LCC가 놓을 만큼(1 s) 벗어나 끝나는 실행이 많습니다. 이 끝 뒤의 상태는 표본이 되지 못합니다.
- **멈춘 곳**: `r1-100k`(S91과 같은 `100k` `single`) 학습 4 epoch째(검증 ADE 2.6 m, 섞인 검증이라 S91 수치와 견줄 수 없음)에 Claude Code가 시스템 메모리 부족으로 사슬을 멈췄습니다. 시드 8·9 기준선 재평가(교사, `route_cv`, `rule_stop`, `single-100k`; 고친 하네스)도 중간입니다. `s93-round1.sh`를 다시 돌리면 끝난 자료·캐시·실행은 건너뜁니다.
- **다시 돌림**(같은 날 11:00–11:10): 본 트리 `apps/sim/build`(`a912e50`)로 같은 사슬을 돌리되 기준선 평가를 학습과 나란히 두지 않고 순서대로 돌렸습니다(메모리 문제 없음). `r1-100k` 학습은 GPU에서 30 epoch 325 s(섞인 검증 ADE 1.195 m).
- **열린 고리**(S91 시험 그룹의 교사 표본 16,148개): `r1-100k` ADE 0.977 m, FDE@8 2.447 m, 옆 0.283 m. `single-100k`는 1.106 / 2.824 / 0.349 m.
- **되돌아오기**(`traj.drift`, 1,500장면): 장면을 ±0.1 rad 돌렸을 때 2 s 옆 벗어남 −0.80 / +0.81 m(`single-100k` −0.88 / +0.98 m). 옆으로 옮긴 장면은 거의 같습니다(−2 m → 2 s에 −1.47 m).
- **닫힌 고리**(`apps/sim/out/s93-eval/summary.md`, 모두 레버를 고친 하네스):

| 정책(고친 하네스, 시드 8·9, 36 실행씩) | 완주 | 충돌(실행) | 적색 통과(실행) | 교착 | 그 밖 | km | 시간 / 교사 |
|---|---|---|---|---|---|---|---|
| 교사 | 34 | 1 (1) | 0 | 0 | 띠 벗어남 1 | 85.8 | 1.00 |
| route_cv | 0 | 2 (2) | 8 (6) | 22 | 차로 이탈 6, 띠 벗어남 4, 목적지 지남 2 | 35.2 | - |
| rule_stop | 2 | 19 (19) | 0 | 0 | 차로 이탈 8, 띠 벗어남 6, provider 1 | 32.1 | 0.79 |
| `single-100k`(S91 망) | 0 | 14 (14) | 3 (3) | 2 | 띠 벗어남 20 | 32.3 | - |
| **`r1-100k`(DAgger 1회차)** | **7** | 12 (12) | 8 (6) | 3 | 띠 벗어남 9, 목적지 지남 5 | **56.4** | 1.04 (6) |

  - DAgger 1회차로 완주 0 → 7, 달린 거리 32 → 56 km, 띠 벗어남 20 → 9가 됐습니다. 완주한 6쌍의 시간은 교사의 1.04배입니다.
  - 아직 교사(34/36)에 크게 못 미칩니다. 충돌 12, 적색 통과 8(6 실행), 목적지에서 서지 않고 지나침 5가 남았습니다. 적색 통과와 목적지 지남은 S91 망보다 늘었습니다. 경로를 덜 떠나 신호와 목적지까지 가는 실행이 늘어서 생긴 실패입니다.
  - 레버 고침만으로 `single-100k`는 충돌 6 → 14, 띠 벗어남 27 → 20, 적색 4 → 3으로 바뀌었습니다(완주는 0 그대로).
- **다음 회차**: 망 차례를 0.5–3 s로 줄여 일찍 끝나는 실행을 줄이고, 넘겨받은 순간(`stack_s` 0–1)의 표본에 가중치를 더 주고, `r1-100k`가 몬 상태에서 다시 모읍니다. 적색 신호·목적지 앞 정지(세로 방향) 표본이 모자란지도 셉니다.

### 2회차 (S94, 2026-12-08)

바꾼 것과 까닭:

- **목적지에 서는 표본이 없었습니다(고침).** `samples.jsonl`은 미래 8 s가 다 있는 장면만 씁니다. `arrived`는 트럭이 목적지에 선 순간 끝나므로, 마지막 8 s, 곧 목적지 앞에서 서는 장면은 한 번도 표본이 되지 못했습니다. 1회차 캐시에서 목적지 80 m 안이고 라벨이 서는 표본은 115,450개 가운데 400개였습니다(그나마 대부분 다른 정지).
  - 이제 끝이 `arrived`이면 마지막 8 s의 장면도 쓰고, 그 미래는 목적지에 선 자세(속도 0)로 채웁니다. 도착 뒤 트럭은 실제로 거기 서 있으므로 지어낸 라벨이 아닙니다. 시험 `CityEgoArrives`가 끝 8 s의 표본(15개 이상)과 그 미래가 서서 끝나는지 봅니다.
  - 교사 표본에 이 끝을 넣으려고 학습 띠·시드의 자기 경로 54 실행만 교사로 다시 돌렸습니다(`s94-teacher`). 시뮬레이터가 결정적이라 앞부분 줄은 S91 표본과 바이트까지 같아 캐시가 버렸고(중복 줄 28,057), 새로 들어간 것은 끝 표본 3,237개뿐입니다.
- **망 차례**: `traj_policy.py dagger --drive-s 0.5,3 --handover offset=0.8,heading=0.15,decel=2.5,gap_s=1.0`. 망이 0.5–3 s 몰되, 경로 선에서 0.8 m, 방향이 0.15 rad 넘게 벗어나거나, 정지까지 2.5 m/s²보다 세게 서야 하거나, 앞차와의 틈(범퍼 기준 어림)이 2 m + 1.0 s × 속도보다 좁아지면 바로 스택에 넘깁니다. 스택 차례는 9–12 s 그대로입니다. 넘긴 까닭은 실행의 `policy.log` 끝 줄(`handovers:`)에 남습니다.
- **같은 실행의 다른 차례 뽑기**: 시험 띠가 모두 목적지 있는 자기 경로라서, 학습 띠의 자기 경로 54 실행에는 `--seed-offset 1`, `2`로 망 차례를 두 번 더 뽑아 돌렸습니다(`dagger2`, `dagger3`).
- **넘겨받은 직후 가중치**: 캐시에 `stack_s`를 넣고(옛 캐시는 −1로 읽음) `traj train --w-handover 2 --handover-s 1`이 `stack_s` 0–1 s 표본의 손실 가중치를 2로 둡니다(가중 평균). 효과를 가르려고 같은 자료로 가중치 없는 `r2u-100k`도 학습했습니다.
- 작업 트리에서 본 트리의 지도·provider·dotnet을 쓰려고 `closed_loop.py run --cwd <본 트리>`(시뮬레이터 작업 폴더), 다른 배치의 실행을 요약에 넣는 계획의 `dir` 칸, `plan --policy-args`를 더했습니다.

```powershell
# 사슬 전체(교사 다시 돌리기 → 망 번갈아 몰기 → 캐시 → 분할 → 학습 2개 → 열린 고리·되돌아오기 → 시드 8·9 닫힌 고리 → 요약): apps/sim/out/s94-round2.sh
pixi run python apps/sim/python/closed_loop.py plan --from-plan apps/sim/out/s93-dagger/base-all.json --policies dagger=apps/learn/runs/traj/s93/entries/r1-100k/model.pt "--policy-args=--drive-s 0.5,3 --handover offset=0.8,heading=0.15,decel=2.5,gap_s=1.0" --out apps/sim/out/s94-dagger/plan-a.json
pixi run python apps/sim/python/closed_loop.py run --plan apps/sim/out/s94-dagger/plan-a.json --out apps/sim/out/s94-dagger --jobs 10 --exe <빌드>/sim_city.exe --cwd <본 트리>
# apps/learn에서
.venv-cuda/Scripts/python -m traj cache --src ../sim/out/s91-train ../sim/out/s93-dagger ../sim/out/s94-teacher ../sim/out/s94-dagger --out runs/traj/cache-s94 --lane-chunks 64
.venv-cuda/Scripts/python -m traj train --run runs/traj/s94 --name r2-100k --size 100k --head single --plan check --minutes 12 --w-handover 2 --handover-s 1
```

- **자료**(11:23–12:05, 10개씩, 시뮬레이터·캐시·학습을 겹치지 않게 차례로): 교사 다시 54 실행, 망 번갈아 몰기 345 + 108 실행. 캐시 `apps/learn/runs/traj/cache-s94` 158,835 표본(1회차 115,450 + 2회차 망 번갈아 40,148 + 교사 끝 3,237). S91 분할의 그룹 그대로: 학습 121,179, 검증 10,069, 시험 27,587(옛 시험 그룹의 교사 표본만 16,148).
- **2회차 망 번갈아 몰기의 끝**(345 실행): 띠 벗어남 191(목적지 없는 회전 경로라 대부분 띠 끝), 차로 끝 92, 도착 45, 충돌 10, 차로 이탈 7. 1회차는 차로 이탈 124, 도착 23이었습니다. 넘긴 까닭은 시간 4,136, 방향 134, 옆 128, 앞차 틈 23, 감속 2입니다. 같은 345 실행에서 쓴 표본은 19,653 → 28,796개입니다. 자기 경로 108 실행은 도착 88.
- **세로 방향 표본 세기**(`cache-s94`, 표본 수):

| 상황 | 교사(S91) | 1회차 망 | 1회차 흔들기 | 2회차 망 | 2회차 자기 경로 둘 | 교사 끝 |
|---|---|---|---|---|---|---|
| 모두 | 90,239 | 19,494 | 5,717 | 28,194 | 11,954 | 3,237 |
| 적색 60 m 안, 2 m/s 넘게 움직임 | 4,883 | 919 | 215 | 1,559 | 510 | 54 |
| 그 가운데 라벨이 섬 | 2,342 | 438 | 38 | 698 | 273 | 24 |
| 목적지 80 m 안 | 887 | 127 | 29 | 662 | 1,179 | 789 |
| 그 가운데 라벨이 섬 | 356 | 35 | 9 | 494 | 856 | 669 |
| 앞차 50 m 안 | 24,061 | 5,237 | 998 | 6,755 | 3,042 | 495 |
| 그 가운데 라벨이 2 m/s 넘게 줄임 | 5,737 | 1,159 | 261 | 1,579 | 692 | 158 |

  - 목적지에 서는 라벨은 400 → 2,419개가 됐습니다. 적색 앞에서 서는 라벨은 1회차부터 2.4 %쯤 있었고, 앞차 때문에 줄이는 라벨도 교사에만 5,737개 있습니다. 적색·앞차는 표본 수보다 망이 그 라벨을 따르지 않는 것이 문제입니다(아래).
- **열린 고리**(S91 시험 그룹의 교사 표본 16,148개): `r2-100k` ADE 0.922 m, FDE@8 2.330 m, 옆 0.249 m. `r2u-100k` 0.902 / 2.259 / 0.253 m. `r1-100k` 0.977 / 2.447 / 0.283 m, `single-100k` 1.106 / 2.824 / 0.349 m. 학습은 둘 다 GPU 30 epoch(499 s, 539 s).
- **되돌아오기**(`traj.drift`, 1,500장면): 0.1 rad 돌린 장면의 2 s 옆 벗어남 `r2-100k` −0.69 / +0.73 m, `r2u-100k` −0.77 / +0.75 m(`r1-100k` −0.80 / +0.81 m). 1 m 옮긴 장면의 2 s 남음은 67–74 %로 1회차와 비슷합니다.
- **닫힌 고리**(`apps/sim/out/s94-eval/summary.md`; 교사·`route_cv`·`rule_stop`·`single-100k`·`r1-100k` 줄은 `s93-eval`의 같은 실행):

| 정책(고친 하네스, 시드 8·9, 36 실행씩) | 완주 | 충돌(실행) | 적색 통과(실행) | 교착 | 그 밖 | km | 시간 / 교사 |
|---|---|---|---|---|---|---|---|
| 교사 | 34 | 1 (1) | 0 | 0 | 띠 벗어남 1 | 85.8 | 1.00 |
| route_cv | 0 | 2 (2) | 8 (6) | 22 | 차로 이탈 6, 띠 벗어남 4, 목적지 지남 2 | 35.2 | - |
| rule_stop | 2 | 19 (19) | 0 | 0 | 차로 이탈 8, 띠 벗어남 6, provider 1 | 32.1 | 0.79 |
| `single-100k`(S91 망) | 0 | 14 (14) | 3 (3) | 2 | 띠 벗어남 20 | 32.3 | - |
| `r1-100k`(1회차) | 7 | 12 (12) | 8 (6) | 3 | 띠 벗어남 9, 목적지 지남 5 | 56.4 | 1.04 (6) |
| **`r2-100k`(2회차, 가중치 2)** | **8** | 21 (21) | 9 (6) | 2 | 띠 벗어남 5 | 60.5 | 1.08 (8) |
| `r2u-100k`(2회차, 가중치 없음) | 9 | 17 (17) | 5 (3) | 1 | 띠 벗어남 9 | 62.7 | 1.10 (9) |

  - **목적지 지남 5 → 0**(두 망 모두). 목적지에 서는 표본을 넣은 효과입니다. 띠 벗어남도 9 → 5(가중치), 9(없음)입니다.
  - **완주는 7 → 8, 9로 거의 그대로이고 충돌이 12 → 21, 17로 늘었습니다.** km당으로도 0.21 → 0.35, 0.27입니다. 덜 벗어나고 목적지까지 가는 실행이 늘면서, 남은 실패가 거의 다 앞차 추돌로 드러났습니다.
  - 넘겨받은 직후 가중치는 이 36 실행에서 나아 보이지 않습니다(완주 8 대 9, 충돌 21 대 17, 적색 9 대 5). 실행 수가 작아 차이를 가중치 탓이라고 말할 수는 없지만, 적어도 이득은 보이지 않습니다 △.
- **실패 장면**(`r2-100k`, `--dump`의 `policy_scenes.jsonl.gz`)
  - **충돌 21건 가운데 19건은 앞차 추돌입니다.** 끝나기 전 6 s 동안 경로 위 앞차까지의 거리가 고르게 줄어듭니다(예: sd-koln l2 s9000은 24 m/s에서 47.8 → 10.5 m, drive2-exit l0 s9000은 20.8 m/s에서 49.9 → 8.3 m, de-city l0 s8000은 적색에 선 앞차에게 45 → 8 m). 망의 궤적은 속도를 거의 줄이지 않거나(고속 도로의 v8이 지금 속도의 70–100 %), 서다가 다시 빨라집니다(de-city: v4 2.5 → v8 3.6–7.0 m/s). 앞차가 입력에 있는데(물체 속도 포함, 가까운 순 32개) 망이 앞차보다 경로·정지선·제한 속도를 따릅니다. 나머지 2건은 경로 위가 아닌 옆에서 들어온 차입니다.
  - **적색 통과**: 망은 적색 앞에서 줄이긴 하지만 늦고 약합니다(0.8–0.9 m/s²). 정지선 13 m 앞 4.8 m/s에서 8 s 궤적이 17.5 m를 가 정지선을 2–4 m 넘어 끝나고, 이것이 장면마다 이어져 1–3 m/s로 선을 넘습니다(de-city s9000, de-start s9000, drive4-road3 s9000).
  - 2회차 자료에서 앞차 틈으로 넘긴 것은 23번, 감속으로 넘긴 것은 2번뿐입니다. 망 차례가 0.5–3 s로 짧고 스택이 9–12 s 동안 틈과 속도를 다시 맞춰 두기 때문에, "망이 앞차·정지선에 너무 빨리 다가간 상태"는 거의 모이지 않았습니다.
- **다음 회차(3회차)**
  - 앞차에 다가가는 장면에서 망 차례를 길게 주고, 넘기는 조건을 시간 틈 대신 TTC(예: 4 s)와 정지 감속(예: 1.5 m/s²)으로 낮춰 "너무 빨리 다가간 상태"를 모읍니다.
  - 앞차 거리·상대 속도를 경로 기준으로 미리 계산한 입력(망이 32개 물체 가운데 앞차를 고르지 않아도 되게)을 넣을지 봅니다.
  - 열린 고리 지표에 앞차 상황(`following`)과 적색 정지 장면만의 세로 오차를 따로 내어, 닫힌 고리 전에 이 실패를 거를 수 있는지 봅니다.

## 통합 MPPI v1 닫힌 고리 (2026-12-09, `apps/sim/out/s112-mppi`)

`traj_policy.py mppi`가 `apps/learn/mppi/planner.py`(README "도로 일반 MPPI")를 0.1 s마다 풉니다. 그림자 모드 없이 같은 `sim_city`로 교사와 MPPI가 각각 72 실행(시드 8–11, s94 평가와 같은 띠)을 몹니다.

- **sim_city에 더한 것**: `--route-ahead`, `--lane-radius`, `--object-radius`(장면의 경로 선·차로·물체 범위; 기본 120/80/80, `--traj-policy`가 있으면 게임 planner의 MPPI 자식과 같은 250/150/120, `planning/mppi_scene.hpp`의 `policy_settings`). 답에 `"lever"`(-1, 0, 1)가 있으면 그것이 planner의 차선 변경 명령 대신 레버를 누르고, 0이면 교차로 회전 깜빡이(±2)는 그대로 갑니다. `"lever"`가 없는 답부터는 이전 규칙입니다.
- **정책**: `traj_policy.py mppi [--device cuda] [--samples 2048] [--log <run>/mppi.jsonl.gz] [--set name=value,...]`. 끝에 `policy.log`로 `mppi: {...}`(풀이 ms 중앙·p99·최대, 첫 호출, CUDA 할당·예약 최대 MiB)를 씁니다. `mppi.jsonl.gz`는 호출마다 고른 분기, 분기별 최소 비용, 비용 항, 시간입니다.
- **closed_loop**: `plan --policies teacher,mppi --mppi-args "<traj_policy 인자>" --policy-sim-args "--sample-every 0.1 --route-ahead 250 --lane-radius 150 --object-radius 120"`(교사 실행의 인자는 그대로).

```bash
O=apps/sim/out/s112-mppi
py -3 apps/sim/python/closed_loop.py run --plan $O/plan-teacher.json --out $O/runs --jobs 2 --exe <build>/sim_city.exe --provider <provider>/map_lane_provider.dll --python apps/learn/.venv-cuda/Scripts/python.exe --cwd .
py -3 apps/sim/python/closed_loop.py run --plan $O/plan-mppi.json --out $O/runs --jobs 3 ...   # 같은 인자
py -3 apps/sim/python/closed_loop.py summary --out $O/runs --plan $O/plan.json
py -3 apps/sim/python/closed_loop_failures.py events --out $O/runs --policy mppi --md $O/events-mppi.md
```

### 결과 ✔ (게임 꺼짐, 다른 배치가 함께 돎)

| 정책 | 실행 | 끝남 | 충돌(실행) | 적색 넘음(실행) | 교착 | 그 밖의 끝 | km |
|---|---|---|---|---|---|---|---|
| teacher | 72 | 67 | 4 (4) | 2 (2) | 0 | 띠 벗어남 1 | 172.1 |
| mppi | 72 | 8 | 2 (2) | 22 (12) | 7 | 띠 벗어남 50, 목적지 지남 5 | 105.6 |

| 띠 | teacher 끝남 | mppi 끝남 / 충돌 / 적색 / 교착 |
|---|---|---|
| de-city-2500 | 7/8 | 3/8, 1, 6, 0 |
| de-start | 4/4 | 0/4, 0, 1, 0 |
| drive2-exit | 12/12 | 2/12, 0, 0, 0 |
| drive3-city | 4/4 | 1/4, 0, 0, 0 |
| drive4-rb | 4/4 | 1/4, 0, 0, 0 |
| drive4-road1 | 4/4 | 0/4, 0, 0, 4 |
| drive4-road2 | 4/4 | 0/4, 0, 1, 0 |
| drive4-road3 | 4/4 | 0/4, 1, 2, 0 |
| drive4-town | 4/4 | 0/4, 0, 1, 0 |
| drive5-city | 4/4 | 0/4, 0, 0, 0 |
| sd-dijon | 4/8 | 0/8, 0, 0, 0 |
| sd-koln | 12/12 | 1/12, 0, 1, 3 |

- **풀이 시간**(실행 72개의 자식마다, 2,048 표본, 3개 동시): 중앙값의 중앙 66 ms(54–96), p99의 중앙 94 ms(79–220), 최대 118 ms(83–417), 첫 호출 0.69 s. CUDA 할당 최대 281 MiB, 예약 532 MiB(CUDA 문맥은 빠짐; WDDM에서 `nvidia-smi`의 프로세스별 값은 N/A).
- **고른 분기**: 차로·가기 64 %, 차로·서기 21 %, 차로·양보 13 %, 옆 차로 2 %.
- **실패 원인**(`mppi.jsonl.gz`·`episode`의 끝 앞 4 s로 나눔; `closed_loop_failures.py`의 원인 분류는 망 정책용이라 MPPI에는 맞지 않음):
  - 띠 벗어남 50: 끝 전 4 s 안에 차로에서 1.5 m 넘게 벗어나 있던 것 23(곡선·회전에서 흔들림·안쪽 자르기, drive5-city 4개는 모두 12.9 s 같은 곳), 3 m/s 아래로 차로 가까이에서 벗어남 14(sd-dijon 8개 모두 485 m, 물체 비용 큼), 차로 가까이 있다 갑자기 벗어남 8(drive2-exit의 15–21 m/s), 옆 분기를 고른 뒤 5.
  - 적색 넘음 22: 서기 분기를 고른 채 넘음 17(대부분 1.7–2.1 m/s로 정지선을 지나침), 1 m/s 아래로 기어 넘음 3, 장면에 신호가 있는데 가기·양보 2.
  - 교착 7: drive4-road1 4개는 출발 5 s에 양보 분기(교차로 충돌점 3 m 앞)에서 선 뒤, 물체가 없는데도 가기와 양보 비용이 거의 같아(776 대 774) 유지 문턱(30) 때문에 계속 섬. sd-koln 3개는 차로에서 3 m 옆에 선 뒤 물체 비용.
- **추종기 관찰**(△ 원인 추정): 답이 트럭 위치에서 시작하면 추종기의 옆 오차가 늘 0에 가깝고, 구동축의 방향 기준이 답의 첫 점(0.2 s 앞)보다 뒤라 쓰는 차로의 방향이 됩니다. 시험 실행에서 계획은 1 s 뒤 요 +0.08–0.21 rad을 말하는데 트럭은 −0.05 rad으로 갔습니다. 답 앞에 트럭 뒤 점을 붙인 뒤 drive4-road2 s8000은 12 s에서 끝까지(3,022 m) 갔습니다. 지난 답에 이어 붙이기(`stitch_m` 0.5)는 같은 두 실행에서 더 나빴습니다(12.4 s, 45.5 s 대 끔 239 s, 132 s).

## 통합 MPPI 2회차: 직접 제어 (2026-12-09, `apps/sim/out/s113-mppi2`)

- **`sim_city --direct-control`**: 답에 `"controls": {"dt": 0.1, "steer": [...], "accel": [...]}`가 있으면 그 제어로 트럭을 몹니다.
  - `steer`는 0, dt, 2 dt, …의 조향(applied 단위, 앞바퀴 각 ÷ 0.707)입니다. 사이는 선형으로 잇고, 그 기울기를 조향 속도로 씁니다.
  - `accel`은 단계마다의 가속 요청입니다.
  - 조향은 LCC MPC 출력과 같은 `VirtualEps`·측정 플랜트로 들어갑니다(LCC 상태와 관계없이). 가속 요청은 추종기와 같은 한계(−8.1 m/s² ~ 주행 성향의 가속)로 자른 뒤, 같은 0.4 s 지연 플랜트로 들어갑니다. 플랜트 한계는 새로 만들지 않았습니다.
  - 궤적(`traj`)은 그대로 받아 쓰는 차로·LCC 상태·차선 변경 유지에 씁니다. 그래서 `lane_departure`(LCC가 1 s 넘게 조향하지 않음), 충돌, 적색, 띠 벗어남, 끝 판정은 추종기 모드와 같습니다.
  - `controls`가 없는 답이나 이 옵션이 없으면 전처럼 추종기(`TrajFollow`)와 LCC가 따릅니다. 시험 `CityDirectControl`.
- **같은 결과로 줄인 것**: 정책 호출마다 장면 JSON을 통째로 복사하던 것(`pose`를 넣었다가 뺌), `traj_policy.py --dump`의 두 번째 `json.loads`(받은 줄을 그대로 씀). 시작 커밋 빌드와 교사 2개(표본), `route_cv` 2개(`--dump`)의 에피소드·결정·표본·장면·답이 같았습니다 ✔.
- **`closed_loop.py run`의 기본값**: provider는 `bridge/build/map_lane_provider/Release/net10.0/map_lane_provider.dll`, `--resident-provider`는 켬(`--no-resident-provider`로 끔; `provider-12bd984`처럼 `--serve`가 없는 빌드에 씀).
- **MPPI 실패 원인**(`closed_loop_failures.py events`): 실행 폴더에 `mppi.jsonl.gz`가 있으면 사건 앞 4 s의 MPPI 결정(고른 갈래, 갈래별 비용과 항, 목표, 정지선, 속도, 경로 선에서의 옆 위치)으로 원인을 정합니다. `mppi: off after a lateral branch`, `off the route line while driving (curve, turn)`, `slow off the strip[, object cost high]`, `off suddenly near the route line`, `stop branch, crossed at speed|slowly`, `light not in its lines`, `light in its lines, no stop branch`, `<go|yield> chosen over the stop branch`, `standing beside the route line`, `standing in yield[, nothing crossing]`, `standing at a stop target`, `go branch standing (<가장 큰 항> largest)`, `past the destination, no line for it`, `past the destination with its line known, <go|stop|yield> chosen at the line`(앞 30 s 안에서 그 선에 가장 가까웠던 결정). 근거는 사건의 `mppi` 칸에 있고, md에는 띠별 원인 표가 붙습니다.

```bash
# 작업 트리에서: pixi 환경의 DLL이 PATH에 있어야 sim_city가 뜹니다
export PATH="<본 트리>/.pixi/envs/default/Library/bin:$PATH"
O=apps/sim/out/s113-mppi2
py=apps/learn/.venv-cuda/Scripts/python.exe
# --provider의 기본값은 이 스크립트가 있는 트리 기준이라, git worktree에서는 본 트리의 provider를 줍니다
$py apps/sim/python/closed_loop.py run --plan $O/plan-<이름>.json --out $O/<폴더> --jobs 4 --exe <빌드>/sim_city.exe --python $py --cwd <본 트리> \
    --provider <본 트리>/bridge/build/map_lane_provider/Release/net10.0/map_lane_provider.dll
$py apps/sim/python/closed_loop.py summary --out $O/<폴더> --plan $O/plan-<이름>.json
$py apps/sim/python/closed_loop_failures.py events --out $O/<폴더> --policy mppi --md $O/<폴더>/events-mppi.md --json $O/<폴더>/events-mppi.json
```

- 계획: s112 계획의 MPPI 실행 인자(`--sample-every 0.1 --route-ahead 250 --lane-radius 150 --object-radius 120`)에 직접 제어는 `--direct-control`을 더합니다.

### 결과 (seed 8–11, 72개, 같은 sim_city 빌드 839c03c, 상주 provider, 5 job, MPPI 커밋 2893591) ✔

| | 끝냄 | 충돌(실행) | 적색(실행) | 교착 | 그 밖의 끝 | 시간/교사 | 저크 p95 | 횡가속 p95/최대 |
|---|---|---|---|---|---|---|---|---|
| 교사 | 67 | 4 (4) | 2 (2) | 0 | left_strip 1 | 1.00 | 0.65 | 2.19 / 3.11 |
| MPPI 2회차(직접 제어) | 67 | 0 | 0 | 0 | left_strip 4, passed_destination 1 | 1.02 | 0.85 | 1.42 / 1.86 |
| MPPI v1(추종기) | 8 | 2 (2) | 22 (12) | 7 | left_strip 50, passed_destination 5 | 1.01 | 0.96 | 1.59 / 2.66 |

- 띠별로 MPPI가 교사보다 적게 끝낸 곳은 drive2-exit(8/12, 교사 12/12)과 drive3-city(3/4)입니다. de-city(8/8, 교사 7/8), sd-dijon(8/8, 교사 4/8, 교사는 충돌 4)은 더 많이 끝냈습니다.
- 남은 5개: drive2-exit 4개는 같은 고속도로 출구(약 1290 m)를 놓쳤습니다. 경로가 오른쪽으로 두 번 차로를 바꿔야 하는데, 두 번째 오른쪽 차로는 앞 구간 안에서 갈라져 나가 오른쪽 분기가 만들어지지 않았고, 그 전에는 옆 분기의 차로 항(바꾸는 동안의 횡오차 2000–3000)이 경로 필요 항(1600)보다 컸습니다. drive3-city s11000은 교차로 바로 뒤 목적지에서 서는 표본이 교차 가설에 받히는 것으로 계산돼(물체 38000–56000) 가기 분기가 이겼습니다.
- 추종기와 직접 제어(부분 집합 12개, 같은 1회차 비용): 직접 제어 끝냄 5 + lane_end 1(교사와 같은 끝), 추종기 2 + lane_end 1. 추종기는 left_strip 5개와 충돌 1개를 냈고, drive4-road1·drive5-city에서는 회전 중 추종 오차가 2.5 m를 넘은 뒤 옆 분기로 넘어가 띠를 벗어났습니다. 그래서 2회차 기본은 직접 제어입니다.
- 풀이 시간(5 job이 한 GPU를 나눠 씀): 실행별 중앙값의 중앙값 89.8 ms, 최대 중앙값 99.5 ms, p99 중앙값 127 ms(최대 142 ms), 한 번 최대 419 ms, 첫 풀이 약 0.7 s. 자식마다 CUDA 예약 532 MiB.

## 실행 시간 측정 (`profile_chain.py`, docs/47 꾸러미 A)

- **기록되는 것**(결과 파일은 그대로이고, 시간만 따로 남습니다)
  - `sim_city`: `metrics.json`의 `phase_ms`(그래프 읽기, reset과 그 안의 provider 시작, 장면 만들기와 그 안의 정책 호출, 첫 정책 호출, 끝에 쓰는 표본)와 실행 로그의 `Time:` 줄. 단계 안의 비용은 전부터 있던 `cost_ms`입니다.
  - `traj_policy.py`: `policy.log` 끝의 `policy timing:` 줄(시작, 장면 기다림, 해석, 정책 안의 tensorize·forward·rows, 답 쓰기, dump; 초).
  - `closed_loop.py run`: `<out>/run_times.jsonl`(실행마다 시작·끝·시작 때 돌던 수·gzip)과 단계마다 한 줄.
  - `traj train --profile`: epoch마다 배치 만들기·forward·backward·optimizer·검증 초(단계마다 GPU 동기화, 그래서 느려짐). `traj cache`: `timing.json`(파일마다 읽기·해석·tensorize).
- **보기**: `py -3 apps/sim/python/profile_chain.py runs apps/sim/out/s94-dagger`(옛 배치는 로그 파일 시각으로 실행 시간을 잡고, 그래프·reset·표본 시간은 "outside"에 들어감), `… train <train.json>`, `… cache <캐시 폴더>`.
- **provider 시작**: 가장 큰 단일 비용이던 provider 시작(지도 읽기)은 provider의 정의 캐시와 지도 미리 열기로 줄었습니다(bridge/map_lane_provider/README.md "시작 시간과 정의 캐시"). 캐시는 provider DLL 옆에 생기고 빌드마다 첫 실행에서 다시 만들어지므로, 비교 배치 전에 새 provider로 한 번 띄워 두면 첫 실행들이 느려지지 않습니다.
- **상주 provider**(`closed_loop.py run --resident-provider`): 작업 칸마다 provider 하나(`--serve`)를 띄워 두고, 그 칸의 실행은 `sim_city --provider-pipe <이름>`으로 그 provider에 붙습니다. archive·정의는 남고 지도는 매번 새로 시작한 상태에서 엽니다. 칸마다 로그는 `<out>/provider-slot<n>.log`, 실행마다 provider 로그는 전처럼 `work/provider.log`입니다. `--serve`가 있는 provider 빌드가 필요합니다(`provider-12bd984`에는 없음).
  - ✔ 같은 provider 빌드로 실행마다 띄운 것과 상주시킨 것: 아래 14개 실행에서 End 줄, `metrics.json`(시간 칸 빼고), `episode.jsonl`, `decisions.jsonl`, 정책 장면이 모두 같았습니다. 14개 실행에 World는 칸마다 한 번(3번)만 만들어졌습니다.
- **상주 MPPI**는 Windows에서 `closed_loop.py run --resident-mppi --jobs 1 --exe apps/sim/build-resident/sim_city.exe`로 켭니다. 변경한 Python과 `pipe:`를 지원하는 새 실행 파일을 같이 씁니다. 이 옵션을 생략하면 주행마다 독립 프로세스를 실행합니다. 기본 상주 지도 제공자와 별개입니다.
  - 작업 슬롯 하나가 MPPI 프로세스 하나를 유지합니다. 같은 인수와 장면 저장 조건을 우선 실행합니다. 컴파일 결과와 모델은 남기고 난수 시드, 이전 궤적, 요청, 기록과 시간 집계는 주행마다 초기화합니다. 같은 경로의 체크포인트는 배치 도중 교체하지 마세요. 결과 폴더에는 한 드라이버만 씁니다. 주행별 `policy.log`와 슬롯별 `mppi-slot0.log`에서 확인할 수 있습니다.
  - 비교하는 두 방식에서 입력과 가중치, 컴파일 캐시를 같게 유지합니다. GPU 커널을 다시 컴파일한 경우 같은 시드에서도 나중에 궤적이 달라질 수 있습니다. `--dump`로 실제 응답과 상태를 비교합니다. 이 PC의 실험 빌드 방법과 측정 범위는 [56](../../docs/learning/56_interactive_policy.md#재현)에 있습니다.
- **전체 지도 교통**은 별도 빌드에서 `-DETS2_SIM_TRAFFIC_INDEX=ON`으로 주변 차량 검색 범위를 줄입니다. 수백 대가 달리는 13일 지도에서 검증한 `apps/sim/build-dense`를 사용합니다. 작은 지도나 교통 범위를 좁힌 실행은 효과가 작아 기본값을 끈 `build-resident`를 씁니다. 지도 범위와 교통량 설정은 두 빌드에서 동일하게 유지할 수 있습니다.
- **C2 수집**에서 `traj.options collect --visit`는 방문 주행과 첫 행동 및 후속 요청이 같은 경우에만 결과를 재사용합니다. 감속을 추가한 후보는 매번 따로 전개합니다. `ETS2_SIM_ACC_AVX2`는 ACC만 선택해 빌드합니다. `ETS2_SIM_ACC_LIBRARY`로 같은 생성 코드와 ABI로 만든 라이브러리를 연결할 수 있습니다.
- **배치 쪽 작은 낭비**: `run`은 실행 파일이 `<저장소>/apps/sim/<빌드 폴더>/`에 있으면 그 저장소의 커밋과 추적 파일 변경 여부를 배치에서 한 번 읽어 `--commit`, `--commit-dirty`로 넘깁니다(그 밖의 실행 파일은 전처럼 `sim_city`가 `git`을 부름). 끝난 실행의 `episode.jsonl` gzip은 스레드 둘에서 하고, `run_times.jsonl`의 줄은 gzip이 끝나면 씁니다.
- **같은 결과로 줄인 것**(`sim_city`): AI 교통 한 단계의 할당과 삼각함수 반복(`overlap`, `corridor`, 점유표), 트레일러의 그래프 밖 측정(`Graph::nearest_edge`: `near()`의 최솟값과 비트까지 같음, 시험 `CityGraphNearestEdge`).
- ✔ **동일성 확인**(2026-12-09): `s94f-eval/base-89.json`의 교사 12개(고속도로 출구, koln, dijon 둘, de-city, drive5·drive3 시내, 회전교차로, town, de-start, road1·road2; 시드 8·9)와 `f-100k` 정책 2개(`--dump`)를 3개씩 돌려 실행마다 비교했습니다. 같은 빌드를 두 번 돌리면 `counts.planner_lane_loads`(차로 파일을 시각으로 다시 읽은 횟수)만 2 차이가 나서 비교에서 뺐습니다. 시작 커밋 빌드와 바꾼 빌드(교통·측정·배치 변경)는 14개 모두 같았습니다.
- **배치 시간**(측정, 같은 14개, 3개씩, 다른 작업의 시뮬레이터 3–6개가 함께 돎): 시작 커밋 빌드 + `provider-12bd984` 187–195 s(실행당 provider 시작 7.4–7.9 s) → 바꾼 빌드 + `provider-12bd984` 183 s → 바꾼 빌드 + 지금 provider를 실행마다 167 s(시작 5.1 s) → 상주 132 s(시작 1.7 s).
- **provider 판을 바꾸면 결과가 바뀝니다.** 지금 provider(정의 캐시가 든 9c2907f 이후)는 `provider-12bd984`와 14개 중 5개가 달랐습니다(회전 기록의 `s`가 약 70 m 밀림, drive4-rb 정책 실행 도착 177.7 → 197.3 s, road1 도착 0.3 s 차이 등). 12bd984 뒤의 provider 수정(재설정 때 트럭이 있는 차로, `lane_lost`, 넓은 회전 path 유지)이 바꾼 것으로 봅니다(추정, 커밋별로 가려 보지 않음). 2026-12-09부터 `run`의 기본은 `bridge/build`의 provider와 상주 provider입니다(위 "통합 MPPI 2회차"). 옛 결과와 견줄 때는 `--provider apps/sim/out/provider-12bd984/map_lane_provider.dll --no-resident-provider`를 줍니다.
- **고정 작업량**(게임이 꺼져 있을 때만, 약 20–25분): plan-a 앞 20 실행을 10개씩·1개씩, `r2u-100k` 닫힌 고리 36 실행, r2u 학습 3 epoch 두 번(분할을 GPU에 올림·안 올림), 1개씩 돌린 실행의 캐시, 정책 망 배치 1·10·32 시간. 결과는 `<out>/report.md`입니다.

```bash
pixi run python apps/sim/python/profile_chain.py measure --exe <빌드>/sim_city.exe --out apps/sim/out/profile-a
```

## 파일 (실제 지도 시뮬레이터)

| 파일 | 내용 |
|---|---|
| `src/city/graph.*` | C1 읽기, 덤프의 우선권·교차 레코드, 기하 충돌 지점, 신호 키, 격자 찾기 |
| `src/city/signals.*` | 신호 시간표, 상태, SemaphoreState 항목 |
| `src/city/city_traffic.*` | AI 교통(S47: `no_vehicles` 길 안 씀, 자차 상자와 3 s 휩쓸 영역, 합류는 3 s 안에 올 자차 뒤로, 맞은편 자차에게 차로 안에서 비키기, 줄 뒤 차·먼저 기다린 차 규칙, 높이 차 3 m); S51: 놓는 차(`Injection`, `inject`), 자차 때문에 줄인 까닭(`for_ego`); S54: 게임식 자차 시각과 대기 풀기(`ego_game_timing`), 트럭 길 앞 정지(`stop_short`, `short_of_ego`, `ego_path_in_way`), 비키기 스위치(`ego_shift`) |
| `src/city/lane_source.*` | provider 자식 프로세스(stdin snapshot), 고정 차로 파일; S91: 한 줄 묻고 답하는 자식 프로세스(`LineProcess`, provider와 궤적 정책이 같이 씀); 상주 provider의 이름 있는 파이프(`LineProcess::connect`, `--provider-pipe`) |
| `src/city/traj_follow.*` | S91: 외부 궤적 따르기(`TrajFollow`: 세로 요청; 쓰는 차로에 대한 옆 기준은 스택의 `control/traj_reference.hpp`) |
| 스택과 함께 쓰는 것 | 게임 planner·`drive_speed`와 같은 코드: 장면 C7 v2 만들기 `ros2/src/ets2_autonomy/src/planning/mppi_scene.hpp`(`sample_scene`이 부름), 한 줄 묻고 답하는 자식 `planning/line_process.*`(`LineProcess`), 직접 제어 `control/direct_control.hpp`(`DirectControl`, `direct_steer`, `direct_accel`), 정책 레버로 planner 차선 변경 명령 바꾸기 `planning::lever_command`·`published_lever`(`Context::planner_lever`, 게임 planner의 `mppi:=drive`도 씀), 궤적을 쓰는 차로의 옆 기준으로 `control/traj_reference.hpp`(`TrajReference`, 차선 변경 중 두 차로 사이면 목표 차로 유지 `keeps_change_target`; 게임 drive_speed가 MPPI로 몰 때도 씀). 옮긴 뒤 같은 씨드 실행(s54-sd-origin t26n2, 63.5 s)의 `samples.jsonl`·`decisions.jsonl`이 옮기기 전 빌드와 바이트까지 같았습니다 ✔ |
| `src/city/city_sim.*` | 자차, planner, drive_speed 횡방향·종방향 사슬, 지표, 기록, 표본(C7 v2), `samples.meta.json`; S47: AI에게 넘기는 자차 상자와 휩쓸 영역 예측(`predict_sweep`), 충돌 기록(`metrics.json`의 `collision`); S51: 놓기, 회전 기록(`watch_turns`), AI 감속과 서로 기다림(`watch_ai_for_ego`), `--turn-conflicts`(C9); S54: 자차의 앞 경로(`predict_path`), 교착의 끝, C9의 모든 구간 시간과 `inside`, `--turn-predictor` |
| `src/city/truck_plant.hpp` | 자차 횡방향 플랜트(S36): 측정 조향 1차와 굴절차 운동학 |
| `src/city/city_main.cpp` | `sim_city` 명령 |
| `tests/city_test.cpp` | S91의 `CityTrajFollow`(곧은 차로에서 손으로 푼 값: 궤적 위 같은 속도면 요청 0, 2 m 뒤·1 m/s 느리면 2.5 m/s²와 그 상한, 1 m 옆 기준과 기울기 0.1의 방향 atan 0.1, 서 있는 궤적의 잡기, 점 하나인 답은 앞 궤적 유지)와 합성 교차로 시험 26개(S54의 `CityAiTimesTheTruckAsTheGame`, `CityAiStopsShortOfTheTruckPath`는 위 "S54" 절; S51의 `CityInjectedVehicle`, `CityTurnWaitsForOncoming`, `CityTurnGoesPastFarStandingCar`, `CityTurnBlockedByStandingVan`은 위 "좁은 회전과 맞은편 차"): `CityGraphLinks`, `CityGeometricConflicts`, `CitySignalPlan`, `CityAiStopsAtRed`, `CityAiYieldsToPriority`, `CityEgoStopsAtRedLight`, `CityEgoArrives`, `CityEgoYieldsToCrossTraffic`, P1-17의 `CityAiIntent`(AI 계획을 의도 칸으로), `CityEgoGoesWhenTheCarTurnsOff`(교차 전에 빠지는 차: off는 7.8 s 양보, on은 양보 없이 6.3 s 먼저 지남), `CityCompletePrefabs`, S36의 `CityPlantTurns`(플랜트만: 조향 1차의 정상값, 효과 축거의 요 각속도, 원 위의 연결각, 정지 상태의 상한), `CityEgoTracksTheLane`(0.6 m 옆에서 LCC 합류로 중심에 돌아옴, 2.4 m 옆은 1 s 뒤 `lane_departure`, snap은 차로 위), `CityEgoTurnsAtTheJunction`(반경 15 m 좌회전: 추적 오차 0.17 m, 트레일러가 안쪽으로 0.99 m 차로 밖, 연결각 0.52 rad), `CityEgoChangesLane`(경로 출구 event로 planner가 왼쪽 깜빡이, 3 s 뒤 `drive_speed`의 깜빡이 차선 변경이 왼쪽 차로 파일로 합류), `CitySamplesV2`(C7 v2의 모든 칸, 앞 궤적 0.1 s 간격 80점, 자차 좌표계, 물체 과거, meta, SHA-256), S47의 `CityAiKeepsOutOfTheEgoSweep`(차로 밖 자차의 트레일러가 가로놓인 곡선: 다가오는 차는 진입선에서 "ego"로, 교차로 안의 차는 트레일러 앞에서 섬; 진입선 바로 너머를 덮는 예측 상자가 있는 동안 기다리다 없어지면 지나감), `CityAiQueueHeadGoes`(직진 곡선을 가로지르는 회전 곡선의 줄 맨 앞 차가 바로 뒤 직진 차에게 양보하지 않음; S47 전 규칙으로는 26.7 s에 강제 진입), `CityAiMergesBehindTheEgo`(한 prefab 안에서 자차 차로로 합쳐지는 곡선의 느린 차가 3 s 안에 합류 지점에 올 20 m/s 자차 뒤로 들어감; S47 전 규칙으로는 예측 상자를 자차 속도의 앞차로 보고 트레일러 옆으로 들어감), `CityAiKeepsOffNoVehicleRoads`(`no_vehicles`로 표시한 남북 도로에는 처음 배치·진입 생성·다음 차로 고르기 모두 없음) |
| `python/city_signal_plans.py`, `python/city_render.py` | 기록의 신호 시간표, 그림(`apps/learn/.venv-cuda`의 mcap·matplotlib) |
| `python/city_strips.py` | S42: 경로 파일을 따라 띠 만들기(자르기, provider `--export-lane-graph --route`, 덤프, 차로별 출발 자세), 경로 없이 만든 띠의 경로 파일과 회전 이탈 경로(C1과 덤프로) |
| `python/city_batch.py` | S42: 띠·시드·옵션 목록(plan), 병렬 실행(run: 기본 2개, 낮은 우선순위, 끝난 것 건너뜀), 요약(summary: 끝 이유, 실시간 대비, 차선 변경 줄); S54: `plan --common-args`, `run --drop-samples` |
| `python/test_city_strips.py` | S42: 위 두 도구의 시험(합성 띠, 게임·provider 없음). ctest 이름 `StripTools` |
| `python/traj_policy.py`, `python/closed_loop.py` | S91: `--traj-policy`의 정책(replay, route_cv, rule_stop, net), 닫힌 고리 평가의 계획·실행·요약; S93–S94: `dagger`(`--handover`, `--seed-offset`), `plan --policy-args`, `run --cwd`, 계획의 `dir`; 정책·실행 시간 기록; `mppi`(도로 일반 MPPI, `--set`), `plan --mppi-args`, `--policy-sim-args` |
| `python/profile_chain.py`, `python/test_profile_chain.py` | 닫힌 고리·DAgger 사슬의 실행 시간 표(`runs`, `train`, `cache`, `forward`)와 고정 작업량 측정(`measure`, 게임이 꺼져 있을 때) |

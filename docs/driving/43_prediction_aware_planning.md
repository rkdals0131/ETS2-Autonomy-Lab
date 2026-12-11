[문서](../README.md) › [규칙 기반 주행](README.md)

# 43. 예측을 보고 정하는 판단 (계약 C9와 설계)

2026-12-04 설계, 12-05까지 구현. 사용자 결정을 규칙 스택(L3, `ros2/src/ets2_autonomy`)의 구조로 옮기고, 그 구조가 주고받는 형식(C9)과 옮기는 순서를 정합니다.

> "차가 없으면 크게 돈다가 아니라, 부딪힐것같으면 여유를 두고 행동하는게 맞잖아, 근데 차랑 부딪히면 안되니까 차를 보는게 당연한거고. 순서가 다르단말이지." (2026-12-04)

표시: ✔ 코드·기록·측정으로 확인, △ 게임에서 봐야 앎, "추론"은 확인한 사실에서 끌어낸 것.

## 왜

예전에는 행동마다 따로 문이 있었습니다. "공간이 비었으면 그 동작, 아니면 기본 동작"입니다.
- **크게 돌기**: 빈 공간 확인 뒤 크게 돌고, 막히면 차로 그대로 돕니다. 그런데 차로 그대로도 좁은 길 회전에서 견인차가 맞은편 차로로 0.9–2.4 m 들어갑니다(시뮬레이터 ✔). 그 사용은 계획에 없고 교통과 맞춰 보지 않았습니다. 후보 경로의 반경을 트럭이 낼 수 있는 반경과 비교하지도 않았습니다.
- **교차로 진입**: 서거나 가거나 둘뿐이고, 트럭 때문에 선 차를 "곧 출발"로 봐서 교착이 생깁니다(넷째 주행 41.5 s, [39](39_junction_conflicts.md) P1-13). 상대가 우리에게 반응한다는 것이 예측에 없습니다.
- **차선 변경**: 한 순간의 앞·뒤 간격 규칙이라 합류 경로를 지나는 동안의 점유를 시간으로 보지 않습니다.

사람의 순서: (1) 일에 필요한 경로를 정함(크게 돌기는 선택지가 아니라 기하가 요구하는 경로), (2) 그 경로로 언제 어디를 차지하는지 앎, (3) 다른 차가 그때 거기 올지 봄, (4) 여유를 두고 기다리거나 늦추거나 감. 실제 스택의 경로–속도 분해(경로 위 거리–시간 평면, ST 그래프)와 같습니다. 적색·정지선·우선권은 제약으로 그대로 지킵니다.

**예측·점유가 빠졌던 곳**(구분: 얻을 수 없음 / 추출 안 함 / 연결 안 함): 자차 점유에 시각이 없음(연결 안 함), 선 차가 트럭 때문에 섰는지 모름(E7 추출 안 함 → 지금은 추출함), 우선일 때의 방어 없음, 천천히 다가가기 없음, AI 앞길·깜빡이(E4, E5) 연결 안 함, 야드 실행 중 움직이는 차를 안 봄, 보행자 GT 없음, 트레일러 실제 길이는 SDK로 얻을 수 없음(스택은 정본 하나를 씀), 장면 차로의 진행 방향은 scene 자료에 없음.

## 구조

### 네 단계와 부품

| 단계 | 하는 일 | 헤더 | 실행 |
|---|---|---|---|
| 1 경로 | 트럭 기하(최소 반경, 곡률 변화율, 트레일러 tractrix)가 경로를 정함. 서 있는 차는 이 단계의 장애물. 움직이는 교통 때문에 경로를 바꾸지 않음 | `control/junction_path.hpp`, 차선 변경은 `plan_lane_change`, 야드는 C5 | drive_speed, 차로·scene 판이 바뀔 때 |
| 2 점유 | 경로를 기준점이 0.5 m씩 갈 때의 견인차·트레일러 외곽, 자기 차로 밖 양과 그곳의 종류, 처음 남의 공간에 드는 `leave_s`와 대기선. 시각은 4단계가 붙임 | `prediction/ego_sweep.hpp`(C9-1) | 경로가 바뀔 때 |
| 3 예측 | 다른 차가 언제 어디 있을지 가설 목록. 예측기를 바꿔 끼움: `velocity` → `line`(지도 선) → `intent`(E4 앞길) → `learned` | `prediction/predict.hpp`(C9-2) | drive_speed 0.1 s, planner 10 Hz |
| 4 속도·시점 | 거리–시간 평면에서 충돌 칸을 여유를 두고 피하는 윤곽: 감, 늦춤, 대기, 조금 나가기, 막힘 | `prediction/st_plan.hpp`(C9-3), `interaction.hpp`(C9-4) | drive_speed 0.1 s 계산·50 Hz 적용, planner 10 Hz |

- 헤더는 모두 ROS 없는 `src/prediction/`에 두고 시뮬레이터 교사가 같은 코드를 씁니다.
- **지키는 규칙**: 적색·적색 뒤 황색, 정지 표지 완전 정지, 차단기, 목적지는 planner StopPoint로 오고 4단계는 그 선을 넘는 윤곽을 만들지 않습니다. 상대가 우선인데 움직이는 차 앞으로 가는 윤곽은 고르지 않습니다(예외: 서서 트럭을 기다리는 차).
- **남의 공간 안에서 서지 않기**: `leave_s`를 지나 `back_s`까지는 계획상 서지 않고 위험은 ACC(EMERGENCY)에 맡깁니다. 그래서 판단은 들어가기 전 대기선에서 합니다.
- 경로는 옮김 시작 3 m 앞에서 고정, 시점은 `leave_s`까지 계속 다시 정합니다.

### 어느 노드가 무엇을

| 판단 | 노드 | 출력 |
|---|---|---|
| 회전(자기 차로 밖 공간) | drive_speed | 내부 대기선(planner 정지선과 가까운 쪽), 상한 `conflict` |
| 교차로 진입(충돌 지점) | planner | StopPoint 4(대기선; 조금 나가기는 s를 앞으로), `/ets2/planning/speed_cap` |
| 차선 변경·틈, 합류·차로 끝 | drive_speed(planner는 같은 함수로 섀도) | 시작 / 기다림 / 상한 |
| 야드 | drive_speed(maneuver) | 구간 앞에서 세움 / 감 |

### 단계별로 정한 것

- **1 경로**: 기준점 경로 최소 반경이 `R_min` + 여유보다 작은 후보는 버리고, 없으면 가장 큰 반경 후보에 속도 상한과 "the truck cannot follow this path"를 남깁니다. 차로 그대로도 대체 동작이 아니라 2–4단계를 거칩니다. 서 있는 차(주차, 또는 0.5 m/s 아래로 2 s)는 상자 + 0.3 m로 빼고, 견인차를 넣을 경로가 없으면 `Blocked`. 정지선이 옮김 구간 안이면 그 선에서 기다릴 때 차체가 자기 차로 띠 안에 남는 후보만 씁니다.
- **2 점유**: 시각과 무관한 정거장 목록(트럭은 운동학, 트레일러는 tractrix, 지금 꺾임각에서 시작). 곳의 종류: scene `centre` 너머 = 맞은편, 옆 차로 띠 안 = 같은 방향, 다른 `junction` 곡선 띠(반폭 2.25 m) 안 = 교차로, 그 밖 = 차로 밖(scene에 차로 방향이 없어 근사). 대기선: `leave_s` 앞에서 차체가 자기 차로 띠 안에 0.5 m 남는 가장 먼 자리(구현은 2 m), StopPoint와 같은 뜻의 provider s.
- **3 예측**: `velocity`는 지금 방향 등속 직선, `line`은 지도 선 위 지금 속도(갈림길은 갈래마다 가설), `intent`는 E4 앞길로 갈래를 하나로. 선 차(0.5 m/s 아래)는 `Standing`과 1.5 m/s² 출발 둘(적색 대기나 15 m 밖은 출발 가설 없음). 가설은 합집합이고 모든 가설에 여유가 지켜져야 갑니다. 예외는 상호작용 규칙이 만든 `yields`. 여유: 상대 상자 길이 2 m·옆 0.5 m, 시각 1.0 s + 0.2 s × t(등속 예측이 이르게 틀린 쪽 5백분위 ✔), 견인차 추종 오차 0.35 m.
- **4 속도·시점**: 가설 상자마다 겹치는 자차 정거장 범위 `[s_lo, s_hi]`와 시각 `[t_in, t_out]`을 칸 하나로 묶습니다. 후보 `Go`(그대로), `Slow`(0.5·1.0 m/s²로 지금의 75·50·25 %까지), `Wait`(대기선에 서고, 2.5 m/s² 넘게 필요하면 후보 아님, 0.25 s 격자의 가장 이른 출발)를 이 순서로 보고 모든 칸을 피하는 첫 것을 고릅니다. 30 s 안에 출발할 수 없으면 "no gap within 30 s". `Theirs` 칸은 우리 뒤끝이 `t_in − 여유` 전에 나갈 때만 앞으로 지나가고, `Ours` 칸은 상대가 2.5 m/s² 이하로 설 수 있으면 양보한다고 봅니다(설 수 없으면 `Theirs`, 방어). 대기는 칸이 사라지고 0.5 s 뒤 풉니다. 계산은 p99 2 ms 아래.

### 기록이 스스로 설명하게

수동 표시 없이 기록만으로 트럭이 왜 서 있었는지 알게 합니다. drive.log는 판단 `key`(숫자 뺀 판단)가 바뀔 때 한 줄(예: `turn 8a475262: wait at s 806 for vehicle 4711 (oncoming lane, velocity, in 3.1-6.4 s, margin 1.6 s; the truck there 2.0-9.5 s)`), planner 결정 문구에 양보 대상·예측기·시각, debug JSON에 C9-5 `prediction`, 해제 기록에 계획·결정한 차·기다린 시간·상호작용 단계를 넣습니다. HUD에는 더하지 않습니다.

## 계약 C9

예측과 점유를 주고받는 헤더 구조체와 기록 칸. 쓰는 쪽은 `prediction/`, 읽는 쪽은 drive_speed, planner, 시뮬레이터, 학습 분석. 형식을 바꾸면 이 문서를 먼저 고치고 `c9_version`(지금 2)을 올립니다. 좌표는 ROS world, 단위 m·s·rad·m/s. 기준점은 drive_speed의 기구학 뒤 기준점(`junction_path::Vehicle`과 같음). `s`는 그 경로의 호 길이, `path_s`는 provider 호 길이(차로 파일 event·StopPoint의 축).

### C9-1 자차 점유 (`prediction/ego_sweep.hpp`)

- `Space`: `Own` 0, `SameWay` 1, `Oncoming` 2, `Junction` 3, `OffRoad` 4, `Unknown` 9.
- `Station`: `s`(0.5 m 간격), `path_s`, `x, y, yaw`, `hitch`(트레일러 없으면 NaN), `tractor[4]`·`trailer[4]`(외곽 모서리, 여유 없이), `out_m`(자기 차로 띠 밖 최대 거리, 음수 = 안), `side`, `space`.
- `EgoSweep`: `path_id`, `revision`, `splice`, `step_m` 0.5, `tractor_margin_m` 0.35, `front_m`, `rear_m`, `stations`, `leave_s`(처음 SameWay·Oncoming·Junction에 드는 s), `back_s`(트레일러 뒤끝까지 다시 자기 차로 안인 첫 s), `wait_line_s`(provider s).
- `ego_sweep(path, vehicle, hitch_now, own_width, scene, from_s, to_s, step_m)`. 범위는 회전이면 junction 구간 끝 + 트레일러 뒤끝, 차선 변경이면 합류 길이 + 뒤끝. 야드는 C5 점을 경로로 쓰고 `s` = `s_m`.

### C9-2 예측 (`prediction/predict.hpp`)

- `Source`: `Velocity` 0, `Line` 1, `Intent` 2, `Learned` 3, `Standing` 4.
- `Actor`: `id`, `front`(연결 차량 맨 앞), `x, y, z, yaw, speed, accel, length, width, height`, `kind`(TrafficState).
- `Hypothesis`: `actor`, `source`, `yields`(상호작용 규칙만 만듦), `why`, `boxes[{t, x, y, yaw}]`.
- `Prediction`: `stamp_s`, `dt_s` 0.25, `horizon_s` 30(상한; 실제로는 자차 뒤끝이 마지막 칸을 나갈 때까지), `predictor`(`velocity`/`line`/`intent`/`learned:<sha 12자>`), `actors`, `hypotheses`.
- `PredictContext`(C3 흐름 선·scene 곡선, E4 의도, 다른 층 거르기), `PredictSettings`(`stopped_mps` 0.5, `standing_s` 2, `launch_mps2` 1.5, `waiting_m` 15, `grow_along_m` 2, `grow_side_m` 0.5, `margin_s` 1, `margin_per_s` 0.2). 예측기를 바꿔도 다른 단계는 그대로입니다.

### C9-3 거리–시간 판단 (`prediction/st_plan.hpp`)

- `Right`: `Ours`, `Theirs`, `Equal`. 회전의 SameWay·Oncoming은 늘 `Theirs`, 교차로 진입은 C3 우선권으로.
- `StConflict`: `actor`, `hypothesis`, `source`, `right`, `space`, `s_lo`·`s_hi`, `t_in`·`t_out`(끝까지 겹치면 ∞), `margin_s`.
- `Plan`: `Go`, `Slow`, `Wait`, `Creep`, `Blocked`. `SpeedDecision`: `plan`, `cap_mps`, `wait_line_s`, `go_in_s`, `profile[(s, v)]`, `deciding`, `ego_in`·`ego_out`, `conflicts`, `key`, `text`.
- `SpeedInputs`: `t, speed, accel`, `s_now`, `stop_line_s`(넘지 않음), `caps[(s, v)]`, 구현에서 더한 `what`, `right`, `stop_margin`, `must_stop`, `blocked_by`, `blocked_s`, `last`. `plan_speed(...)`는 `interaction.hpp`에 있습니다.
- drive_speed에서 `Slow`·`Creep`의 `cap_mps`는 상한 `conflict`, `Wait`·`Creep`·`Blocked`의 `wait_line_s`는 planner 정지선과 같은 길로 넣고 가까운 쪽을 씁니다.

### C9-4 상호작용 상태 (`prediction/interaction.hpp`)

`Interaction`: `phase`(`None`, `Waiting`, `Creeping`, `Confirming`, `Going`, `Deadlock`), `other`, `since`, `ego_waiting_since`, `other_standing_since`, `creeps`(회전마다 셈), `why`, `update(...)`. 규칙은 "상호작용".

### C9-5 기록 칸

`/ets2/drive/debug`·`/ets2/planning/debug`의 `prediction` 객체: `c9`, `predictor`, `plan`, `what`(`turn <uid>` / `junction <uid>` / `lane_change <side>` / `merge` / `yard`), `leave_s`, `back_s`, `wait_line_s`, `cap_mps`, `go_in_s`, `deciding{actor, source, right, space, s, t, margin_s, ego, why}`, `conflicts`, `hypotheses`, `interaction{phase, other, waited_s, other_standing_s, creeps}`, `cost_ms`. 교차로 진입은 경로 쓸기가 없어 칸이 다릅니다(`cells`, `change`, `approach`, `front_m`, `slack_s`, `yields`). drive.log 줄은 `key`가 바뀔 때만.

### C9-6 메시지

`ets2_msgs`는 바꾸지 않습니다. planner의 속도 창구는 `/ets2/planning/speed_cap`(`std_msgs/Float64`, m/s, NaN = 없음): drive_speed는 0.5 s 안의 값만 상한 `planner`로 걸고 끊기면 한 번 적고 풉니다. C2 `policy_actions`의 속도 창구([38](../learning/38_policy_contract.md))도 이것을 씁니다. 대기와 조금 나가기는 StopPoint `REASON_YIELD`로 냅니다.

## 상호작용

### 누가 먼저

| 상황 | 먼저 | 근거 |
|---|---|---|
| 신호가 있는 흐름 | 녹색 쪽. 적색·적색 뒤 황색 흐름은 비었다고 봄 | 기존 규칙 ✔ |
| 우선권 값이 다름 / 같음 | 큰 쪽 / 먼저 도착하는 쪽(양보 표지가 우리를 보면 상대를 높게) | [39](39_junction_conflicts.md) ✔ |
| 회전으로 자기 차로를 벗어남 | 그 차로에 있는 차 | 추론(벗어나는 쪽이 양보) |
| 우리가 우선인데 상대가 2.5 m/s² 넘게 줄여야 섬 | 상대(방어) | 시뮬레이터 충돌이 모두 이 종류 |
| 상대가 우선인데 서서 트럭을 기다림 | 조금 나가기로 확인한 뒤 우리 | 새 규칙 |

### 의도 보이기와 교착

- **깜빡이**: 구간 시작 max(30 m, 3 s × 속도) 전부터. 게임은 플레이어 깜빡이로 트럭의 칸을 고르므로 회전 전에 켜야 합니다(정적 ✔, 뜻 △).
- **조금 나가기**: 대기선에 4 s 서 있고, 상대가 0.5 m/s 아래로 2 s 서 있고, 상대 앞 10 m에 선 차가 없고, 우리에게 지킬 정지가 없을 때 1.0 m/s로 최대 3 m(회전은 `leave_s` 0.5 m 앞까지) 나갑니다. 끝에서 1.5 s 상대가 계속 서 있으면 `yields`를 주고 `Go`, 움직이면 서서 `Waiting`으로 돌아가 `creeps`를 셉니다. 3번 실패하면 `Deadlock`으로 적고 기다립니다(운전자가 페달로 출발 가능). ACC STOP 모드는 3 m 안에서 1 m/s 아래 스로틀을 주지 않으므로 `Creep`은 야드의 `CrawlSpeed`를 씁니다.
- **교착 판정**: 우리와 상대가 둘 다 6 s 넘게 서 있고 상대가 선 이유(앞차, 적색)가 보이지 않으면 "서로 기다림". E7("누가 누구를 기다리나")을 읽게 되면 그 근거로 바꿉니다.
- **반응은 가설로**: `yields`는 상호작용 규칙만 만들고, 그 밖에는 상대가 우리 때문에 바뀐다고 보지 않습니다. 합쳐짐의 "상대가 1 m/s² 이하로 따라올 수 있으면 양보 안 함"(넷째 주행 실측 0.8–1.2 m/s²)도 `yields`의 한 예입니다.

**게임 AI가 트럭에게 하는 일**(정적 분석 `research/ai_reaction/`과 기록)

| 항목 | 아는 것 |
|---|---|
| 우선권대로 양보하는지 | **예.** 플레이어도 같은 교차 칸 목록에서 우선 등급 → 우선값 → 도착 시각(상대 도착 ≤ 자기 통과 + 2.0 s면 겹침)으로 판정됨. AI가 보는 트럭 도착: 제동(−1 m/s² 아래)이면 d/v, 서 있으면 무한대, 아니면 가속 가정. 0.01 m/s 아래로 서 있고 칸에서 5 m 넘게 떨어진 차는 "오지 않는 차" ✔ |
| 길 위 트럭 때문에 섬·늦춤 | 회전교차로 18건 중 6건, 0.8–1.2 m/s². 4–5 s 서 있다 감 ✔ |
| 자기 차로로 들어오는 트럭 | 게임은 트럭을 한 차로에 맞추고(옆 2.7 m) AI는 차로 위 순서로 앞 장애물을 찾음. 모서리만 들어오면 못 볼 수 있음 △. 기록: 줄였으나 서지 않음(−4.2, −4.8 m/s²) |
| 조금 나가는 트럭 | 제동하지 않고 움직이는 트럭은 "곧 온다". 우선이 높은 AI는 우선대로 감 ✔ |
| 플레이어 깜빡이 | **봄.** 한쪽 깜빡이면 트럭 옆 ±4.5 m 막는 물체와 예상 경로를 다시 만듦 ✔(뜻 △) |
| 오래 막혔을 때 | 경적만, 강제로 지나가는 시간 초과 없음. 작은 길의 "양보 이벤트": 칸 맨 앞에서 20–30 s 기다린 차를 다가오는 AI가 35 m 안에 서서 들여보냄 ✔ |

## 옮기는 순서

| 번호 | 내용 | 상태 |
|---|---|---|
| 43-1 | 회전: C9 헤더 첫 판, `junction_path` 최소 반경·서 있는 차, `junction_turn` 판단 교체, 대기선·상한·저속 나가기·기록 | 끝(`turn_conflicts`, 런처 시험 스위치) |
| 43-1s | 시뮬레이터: 맞은편 차가 오는 좁은 회전 장면(`--inject`), 새 지표, `--turn-conflicts` | 끝 |
| 43-2 | 교차로 진입: `junction_yield`를 C9 위로(늦추기, 접근 상한, 조금 나가기, 교착 기록, 방어), `speed_cap` | 끝(`junction_c9`, 기본 꺼짐) |
| 43-2p | scene `junction` 선에 prefab uid와 곡선 번호(`intent`의 기하) | 끝 |
| 43-3 | 차선 변경·틈: 합류 경로의 거리–시간 판단, 틈 고르기와 속도 맞추기 | 남음 |
| 43-4 | 합류·차로 끝: 가속 차로와 `lane_end`를 마감 있는 차선 변경으로 | 남음(이른 합류 규칙은 따로 들어감, [45](../project/45_project_health.md)) |
| 43-5 | 야드 교통: 실행 중 C5 궤적의 점유와 움직이는 차 | 남음(야드 안 AI 움직임을 먼저 잼) |

### 43-1 회전

- 파일: 새 `src/prediction/` 헤더 넷, `junction_path.hpp`(최소 반경, 서 있는 차, 정지선 조건, 처음 꺾임각), `junction_turn.hpp`(빈 공간 확인과 차로 그대로 대체를 C9 판단으로), `drive_debug`, `disengage_log`, `gt_drive_node`. 매개변수 `turn_conflicts`(기본 꺼짐)를 켜면 따르는 경로가 무엇이든 점유와 시점 판단을 거칩니다. 끄면 바뀌는 것이 없습니다.
- 시뮬레이터 장면: 좁은 길 회전 6개(t27n0, t30n0, t8n0, t1n0, t34n0, t24n0)는 AI가 없는 길이라 맞은편 차를 정한 시각에 넣고, 연구 사례(몽펠리에, 하노버)와 같은 계획 114실행으로 봅니다. 지표 `encroach`, `ai_for_ego`, `ego_waits`, `deadlocks`, `cost_ms.prediction`.
- 볼 것(후): 반경 6 m 아래 추종 오차 0.4 m 아래, 실제 이탈이 계획 + 0.4 m 안, AI 상자가 여유 안에 있는 동안 이탈 0, 충돌 0, `ai_for_ego` 2 m/s² 넘음 0, 교착 0, 114 계획에서 도착·충돌·서 있음이 나빠지지 않음.
- 게임에서 볼 것(△): 차로를 벗어나기 전에 서는지(`wait at s … for vehicle …`), 맞은편 AI가 서는지·비키는지, 대기선 마지막 6 m를 3 m/s 아래로 가서 제자리에 서는지, `turn_predictor=line`, 계산 시간이 주행 루프를 흔드는지.

## 학습 planner에 미치는 것

- 교사가 바뀝니다. 본 수집은 `--junction-paths --turn-conflicts`로 합니다.
- 예측한 점유를 모델 입력으로 넣지 않습니다. 규칙 예측기의 상자를 주면 모델이 그 예측기의 오차에 묶입니다(추론). 대신 C7에 라벨 칸(`teacher.plan`·`deciding`·`wait_line_m`, `objects_future`, `objects_intent`)을 더하기로 했습니다([42](../learning/42_trajectory_yard_sample_contracts.md); `objects_future`는 C7 v3으로 들어감).
- `objects_future`로 `velocity`·`line`·`intent`·학습 예측기를 같은 표본에서 비교해 L3 예측기를 바꿀지 정합니다(3단계는 바꿔 끼우는 자리).
- 강화학습 보상의 "AI를 세우거나 강하게 줄이게 함"은 `ai_for_ego`로 셉니다. 시뮬레이터 AI 반응은 가정이므로 게임 기록과 맞춘 뒤 믿습니다.

## 정하지 않은 것

1. 트럭 최소 회전 반경 → **5.3 m로 정함**(MPC 조향 한계에서 약 4.4 m + 여유 0.9 m; 6 m 아래에서 조향이 한계에 닿음).
2. 게임 AI가 자기 차로로 들어오는 트럭, 조금 나가는 트럭에 어떻게 하는지(△).
3. E7로 교착 판정: 추출은 됨(core 0.72.0), 계획에는 연결 안 함.
4. 기본값: `turn_conflicts`, `junction_paths`, `junction_c9`, 회전 예측기(`line` 후보). 게임 확인 뒤 사용자가 정합니다.
5. 상호작용 초기값(`creep_after_s` 4, `standing_s` 2, `creep_mps` 1.0, `creep_confirm_s` 1.5, `max_creeps` 3, `deadlock_s` 6)은 시뮬레이터에서 정하고 게임 AI 반응을 본 뒤 다시 봅니다.
6. 3 m 길에서 1.25 m보다 큰 옮김이 필요할 때 provider 새 경로 시작 거리(차로 폭 0.75배)를 넓힐지(L2).
7. 가설을 합집합으로 둘지 확률로 둘지. 학습 예측기가 들어올 때 다시 봅니다.
8. 좁은 회전의 트레일러 안쪽 깎기(연석) 비용. 9. 야드 안 AI 움직임(△). 10. 대기 이유를 상황판에 보일지. 11. 보행자 GT 없음. 12. 다른 길이의 트레일러.

## 진행 기록

2026-12-04–05 결론(측정표와 실행 수는 git 이력과 `apps/sim/README.md`에 있음):
- **43-1·43-1s**: 첫 판은 켜면 나빴습니다. 원인은 대기 위치가 트럭을 따라 밀림, 공간 가장자리에 닿으면 Blocked도 안 봄, 줄 선 차에도 출발 가설, 조금 나가기 횟수가 상대가 바뀔 때마다 초기화. **43-1b**(`c9_version` 2)에서 대기 위치 고정, 대기선 6 m 안 `CrawlSpeed`, 늦게 정한 대기에도 다가가기 상한, 줄 선 차·뒤따르는 차 거르기, 감속 중인 차에 정지 가설을 넣어 세 장면 묶음 모두 충돌 0이 됐습니다.
- **43-2**: 늦추기는 우선권으로 양보하는 상대에게만 씁니다. 게임 AI는 −1 m/s²보다 약하게 감속하는 트럭을 가속 중으로 보기 때문입니다. 교착은 기록만 하고 밀고 들어가지 않습니다. 끄면 규칙만과 바이트까지 같습니다. `line`·`intent` 예측은 지나가지 않는 차의 칸을 없애 긴 대기를 없앴습니다(기본값은 게임 확인 뒤). E4 곡선 번호 = 서술자 순번 = scene `curve` ✔.
- **게임식 AI 시뮬레이터**(정적 분석의 AI 규칙을 넣은 뒤): C9를 켜면 충돌 0이지만 좁은 회전에서 교착이 생깁니다. 트럭이 돌 때 쓸 맞은편 공간 안에 AI가 트럭을 기다리며 서고, 게임 AI는 먼저 풀지 않습니다. planner 교착 규칙은 걸리지 않았고 교착은 drive_speed 회전 쪽에서 생깁니다.
- **사용자 결정(12-05)**: 게임 확인을 기다리지 않고 트럭 쪽에서 풉니다("안되면 후진을 하든 양보를 하든"). 채택: **자리 비키기 후진**(`control/make_room.hpp`, `make_room` 기본 켬; Blocked이거나 공간 안 대기에서 둘 다 5 s 넘게 서면 지나온 자세를 거꾸로 따라 한 번 8 m·한 회전 16 m까지, 뒤 확인, 무보슬립 운동학이라 지나온 자세가 곧 따라갈 수 있는 궤적)와 **공간 안 양보 기준**(공간 안 트럭은 3 m/s² 이하로 설 수 있는 차 때문에는 서지 않음). 폐기: 막혔을 때 더 멀리 서기(트럭이 이미 공간 안이라 효과 없음). 남은 교착은 모두 트럭 바로 뒤에 AI가 붙어 물러날 자리가 없는 경우로, "운전자 필요"로 서는 것이 맞고 줄이려면 처음부터 들어가지 않는 예방이 필요합니다.
- **12-08 주행 뒤**: 회전 대기를 줄였습니다. 끝없는 칸은 서 있는 상자에서만, 시간 여유 상한 3 s, 1 m/s²로 설 수 있는 차보다 먼저 칸에 들어가면 먼저 감. 크게 돌기는 옆 차로 사정에 따라 매 0.1 s 넓은 경로/자기 차로 경로를 고릅니다([45](../project/45_project_health.md)).
- **12-11 주행 뒤**:
  - 1 m/s²보다 세게 감속 중인 차는 지금 감속을 이어 가면 멈출 곳이 칸보다 앞이면 그 칸을 세지 않습니다(`st_plan.cpp`의 `past_its_stop`). 그 차가 멈추는 곳은 정지 가설이 맡습니다.
  - 이유: 01:19:11에 오른쪽 옆 차로의 뒤차(13.4 m/s, 1.6 m/s²로 5 s 감속 중) 때문에 회전이 13–19 m 앞 대기를 정했습니다. 트럭이 15 m/s로 달리던 중이라 ACC가 비상 감속에 들어갔습니다.
  - 그 차는 칸까지 74 m였지만 지금 감속으로는 56 m에서 멈출 차였고, 실제로 트럭 경로 오른쪽 4.6 m에서 멈췄습니다.
  - 맞바꾼 것: 감속을 풀고 다시 가는 차는 그때 칸이 다시 생겨 대기가 늦게 정해질 수 있습니다.
  - MPPI 장면의 교차로 충돌 지점에서도 트리의 양보가 지나가는 고속도로 합류(`on_ramp_merge`)를 뺐습니다. 01:04:49에 옆 차로에 머무는 세미트레일러 때문에 MPPI가 양보 갈래로 17.9 → 8.6 m/s까지 감속했습니다. 녹화 재생에서는 같은 구간이 가속을 유지합니다.
- **남은 L3 일**: 트럭 몸이 길을 막아 선 차의 출발 가설 없애기, 좁은 길 "inside the space" 막힘 기준, C9 쓸기에 차선 변경 옆 거리, 43-3–43-5, E7 연결. 게임에서: 대기선 정지, R↔D 전환과 후진 중 LCC·provider 추종, 게임 AI가 트럭 공간 안에 서는지.

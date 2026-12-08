[문서](../README.md) › [학습과 시뮬레이터](README.md)

# 38. 계약 C2: 전술 정책의 입력과 출력

[35](../project/35_remaining_work_plan.md)의 계약 C2입니다. 학습 쪽(`apps/sim`, `apps/learn/contract.py`)이 이 규격으로 모델을 내고 planner(P3-5)가 같은 규격으로 읽습니다. 바꾸려면 이 문서를 먼저 고치고 `contract_version`을 올립니다. 정책은 1초에 한 번 7개 행동 중 하나를 고르고, 실행은 차선 변경 상태기계·`drive_speed`·ACC가 합니다. 긴급, 보조 꺼짐, 운전자 깜빡이, 경로 출구, 신호·차단기·목적지 정지는 규칙으로 남고 정책보다 먼저입니다([32](../driving/32_behavior_planner.md)).

## 행동

`0 keep`, `1 change_left`, `2 change_right`, `3 speed_up`·`4 speed_down`(설정 속도 ±5 km/h, 상한과 40 km/h 사이), `5 gap_shorter`·`6 gap_longer`(시간 간격 ∓0.3 s, 1.0–3.0 s).

- **차선 변경은 "지금 원하는 쪽"입니다**(행동 트리의 `ChangeLane`과 같은 뜻). 상태기계가 깜빡이(3 s) → 간격 대기 → 옮기기로 가므로 하나를 끝내려면 같은 쪽을 이어서 골라야 합니다. 대안 "한 번 요청하고 10 s 기다림"은 모방 라벨이 너무 드물어 버렸습니다.
- `keep`이나 3–6번은 원하는 쪽을 없앱니다. 옮기기 전이면 취소, 옮기는 중이면 끝까지 갑니다. 끝난 뒤에도 같은 쪽을 쥐고 있으면 상태기계가 다시 깜빡이를 내므로, 차로 하나만 넘으려면 끝난 뒤 `keep`을 골라야 합니다(운전자 깜빡이만 예외).
- 모방 라벨은 그 1초 결정 구간의 planner tick 가운데 트리가 차선 변경을 원한 첫 tick의 쪽입니다. Signal·WaitGap은 넣고 Execute는 뺍니다(옮기기는 `keep`이어도 끝까지 가고, 끝에서 쥐고 있으면 다시 깜빡임). 없으면 `keep` 또는 학습 옵션에 따라 IDM+MOBIL 행동입니다.

## 마스크

`mask[i]` = 1이면 고를 수 있습니다. `keep`은 항상 1, 속도·간격 행동은 한계 안에서 바뀔 여지가 있을 때 1입니다. `change_left`·`change_right`는 모두 만족할 때 1입니다: 그쪽 차로가 있음, 상태기계와 실행기(`lane_change_active`)가 반대쪽으로 옮기는 중이 아님, 정지 지점이 80 m(`signal_no_change_m`) 안에 없음, 그쪽 간격이 비었거나(`gap_problem` 없음) 상태기계가 이미 그쪽으로 진행 중. 그쪽으로 옮기는 중이면 옆 차로 파일이 사라져도 1입니다.

- **기다림의 한계.** 간격 대기(WaitGap)가 10 s(`wait_max_s`)를 넘으면 그쪽 마스크가 0이 되어 차선 변경이 취소됩니다. 정책이 깜빡이를 켠 채 무한히 기다리는 것을 막습니다. 마스크와 상관없이 실행기는 간격이 막히면 옮기지 않습니다. **차선만 맡기는 방식**(`action_set` = `lane`, 먼저 내는 모델): 3–6번 마스크를 0으로 줍니다. 게임에서 설정 속도와 시간 간격은 운전자 크루즈와 제한속도가 정합니다.

## 관측

`float32` 118칸. 값이 없으면 0, 거리 칸(20, 21, 23)의 "없음"은 1입니다. NaN·Inf 입력도 "없음"으로 봅니다. 구현은 `planning/policy_io.hpp`(ROS 없음) 한 곳이고 시뮬레이터와 planner가 같이 씁니다.

| 칸 | 내용 | 나눔 | 게임에서의 출처 |
|---|---|---|---|
| 0–2 | 속도, 설정 속도(18칸 상한으로 자름), 시간 간격 | 25 m/s, 25 m/s, 3 s | GT ego, `AssistState`(0.5 s 안에 없으면 0), planner 파라미터 `policy_time_gap_s`(1.3 s) |
| 3–6 | 차로 번호(0 = 가장 오른쪽), 같은 방향 차로 수, 왼쪽·오른쪽 차로 있음 | 3, 4, 0/1 | 차로 파일 `lane_count − 1 − lane_rank`와 지난 `lanes` event(없으면 옆 차로 유무로 대체), 옆 차로 파일 유무 |
| 7, 8 | 실행기가 옮기는 중, 대기 중인 요청(−1 왼쪽, 0, 1 오른쪽) | | `AssistState` |
| 9–15 | 상태기계 Idle, Signal, WaitGap, Execute, Done, Abort(하나만 1), 향하는 쪽(−1, 0, 1) | | planner |
| 16 | 따라가는 차로 중심에서 벗어난 거리(왼쪽 +) | 4.5 m | 차로 파일 |
| 17, 18 | 제한속도(모르면 0), 설정 속도 상한 | 25 m/s | `PowertrainState.speed_limit_mps`(1 s 넘으면 0). 상한 = min(제한 × 1.09 − 0.3 m/s, 크루즈 최대 100 km/h), 40 km/h 이상 |
| 19, 20 | 경로가 원하는 쪽(`route_side`), 그 지점까지 거리. 따르는 차로의 순위가 그 지점까지 바뀌면 없음 | –, 1500 m | `route_lane_mismatch` event |
| 21 | 따라가는 차로 끝까지 거리(1000 m 안에 없으면 1) | 1000 m | 차로 파일 끝(`end_reason` ≠ `distance_limit`)과 `lane_end` event 중 가까운 쪽 |
| 22, 23 | 앞에 정지 있음, 정지선까지 거리 | 0/1, 250 m | planner 정지 판단 |
| 24–27 | 앞차: 있음, 범퍼 거리, 상대 속도, 1/TTC([0, 2], 가까워지지 않으면 0) | –, 100 m, 10 m/s | 교통 GT, `lead_selection` |
| 28–117 | 주변 차: 차로 3개(따라가는·왼쪽·오른쪽) × (앞 3대, 뒤 3대, 가까운 순) × 5칸: 있음, 차로 위 거리, 상대 속도, 상자 길이, 트레일러임(`towed_by` ≠ 0) | –, 100 m, 10 m/s, 20 m | 교통 GT, `lane_gap` |

- 세미트레일러는 상자 둘이라 자리 둘을 씁니다. 상자는 가장 가까운 차로(중심이 차로 폭/2 + 상자 폭/2 안, 차로를 따라 200 m 안)에 속하고, 같은 방향·같은 층의 차만 셉니다. 주차 차량도 차로 위면 들어갑니다. 크루즈 최대는 planner `policy_cruise_max_kmh`와 시뮬레이터 `set_speed_max_kmh`가 같아야 합니다. △ 16번에 자르는 규칙이 없어 낡은 차로 파일에서 아주 큰 값이 들어갑니다. 다음 재학습 때 범위를 정합니다.

## 모델 파일 (ONNX)

입력 `obs` float32 `[N, 118]`, `mask` float32 `[N, 7]`(1 = 고를 수 있음). 출력 `logits` float32 `[N, 7]`(마스크 0인 행동은 −1e9). 행동은 `argmax(logits)`이고, opset 17입니다. `metadata_props`: `contract` = `ets2-tactical-policy`, `contract_version` = `1`, `obs_size` = `118`, `actions` = `keep,change_left,change_right,speed_up,speed_down,gap_shorter,gap_longer`, `action_set` = `all`|`lane`, `decision_period_s` = `1.0`. planner는 `contract`·`contract_version`·`obs_size`가 다르면 이유를 알리고 쓰지 않습니다(게임 버전과 무관).

## planner에서 쓰는 방식

- 파라미터 `policy`(`off` 기본, `shadow`, `command`), `policy_model`, `policy_actions`(`lane` 기본, `all`). `action_set`과 달라도 거절하지 않고 알립니다. 구현은 `policy_io.hpp`, `policy_decision.hpp`, `policy_model.hpp`(ONNX Runtime, CPU)입니다.
- `shadow`(런처 "기록만"): 트리가 결정하고, 정책의 선택을 `/ets2/planning/policy`(JSON 한 줄: 관측, 마스크, logits, 행동, 트리가 원한 쪽, 일치 수)로 기록합니다. `command`(런처 "차선 변경에 적용"): 트리의 Overtake·Keep right 자리에 정책 가지가 들어가 이유 `policy`로 `ChangeLane`을 냅니다. 1초마다 결정하고 그 사이에는 유지합니다. 모델을 못 읽거나 추론이 실패하면 트리의 다음 가지(Keep lane)가 받습니다.

## 정하지 않은 것

- 속도·간격 행동의 게임 적용(`policy_actions` = `all`): `drive_speed`가 planner의 설정 속도·시간 간격을 받는 창구가 필요합니다. 교차로·신호 앞 정책은 지금 규칙이 맡습니다. 주변 차의 깜빡이·의도를 칸으로 더하면([34](../game/34_game_traffic_state.md)) `contract_version`을 올립니다.

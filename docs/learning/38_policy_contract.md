# C2 전술 ONNX 정책

기존 궤적 모델과 별개인 차로 정책이다. [Python 계약](../../apps/learn/contract.py)과 [공용 입력 구현](../../ros2/src/ets2_autonomy/src/planning/policy_io.hpp)이 관측 순서·정규화·마스크를 정한다.

## 행동

`0 keep`, `1 change_left`, `2 change_right`, `3 speed_up`·`4 speed_down`(설정 속도 ±5 km/h, 상한과 40 km/h 사이), `5 gap_shorter`·`6 gap_longer`(시간 간격 ∓0.3 s, 1.0–3.0 s).

차로 변경 의도를 같은 방향으로 유지하면 3초 점등과 간격 대기를 거친다. `keep`과 3~6번은 진입 전 요청을 취소한다. 이미 시작한 이동은 끝까지 진행하며 완료 후 `keep`으로 돌아간다.

## 관측과 마스크

관측 결측은 0, 거리 칸 20·21·23의 결측은 1이다. 같은 층·방향의 차량을 200 m 안에서 상자별로 센다. 크루즈 상한은 시뮬레이터와 planner에서 일치시킨다.

- 항상 허용하는 `keep` 외에 속도·간격은 조정 여지가 있을 때만 허용한다. `lane` 모드는 3~6번을 막는다.
- 변경 방향의 차로가 있고 반대쪽으로 이동 중이지 않으며 80 m 이내에 정지점이 없어야 한다. 간격이 비었거나 이미 같은 방향으로 진행 중이어야 한다. 변경 중 해당 차로 파일이 사라져도 마스크를 유지한다.
- 대기가 10초를 넘으면 취소한다. 실행기는 마스크와 별도로 간격을 확인한다.

## 모델 파일 (ONNX)

입력 `obs` float32 `[N, 118]`, `mask` float32 `[N, 7]`(1 = 고를 수 있음). 출력 `logits` float32 `[N, 7]`(마스크 0인 행동은 −1e9). 행동은 `argmax(logits)`이고, opset 17입니다. `metadata_props`: `contract` = `ets2-tactical-policy`, `contract_version` = `1`, `obs_size` = `118`, `actions` = `keep,change_left,change_right,speed_up,speed_down,gap_shorter,gap_longer`, `action_set` = `all`|`lane`, `decision_period_s` = `1.0`. planner는 `contract`·`contract_version`·`obs_size`가 다르면 이유를 알리고 쓰지 않습니다(게임 버전과 무관).

- 파라미터 `policy`(`off` 기본, `shadow`, `command`), `policy_model`, `policy_actions`(`lane` 기본, `all`). `action_set`과 달라도 거절하지 않고 알립니다. 구현은 `policy_io.hpp`, `policy_decision.hpp`, `policy_model.hpp`(ONNX Runtime, CPU)입니다.
- `shadow`(런처 "기록만"): 트리가 결정하고, 정책의 선택을 `/ets2/planning/policy`(JSON 한 줄: 관측, 마스크, logits, 행동, 트리가 원한 쪽, 일치 수)로 기록합니다. `command`(런처 "차선 변경에 적용"): 트리의 Overtake·Keep right 자리에 정책 가지가 들어가 이유 `policy`로 `ChangeLane`을 냅니다. 1초마다 결정하고 그 사이에는 유지합니다. 모델을 못 읽거나 추론이 실패하면 트리의 다음 가지(Keep lane)가 받습니다.

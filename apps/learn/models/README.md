# 게임에 주는 모델

런처가 선택할 수 있는 [C2 전술 정책](../../../docs/learning/38_policy_contract.md)이다. 설정 기본값은 꺼짐이다. `policy=shadow`는 결정만 기록하고 `command`는 자발적 차로 변경에 적용한다.

## 파일

| 항목 | 값 |
|---|---|
| 파일 | `policy-lane.onnx`, 232,648 바이트, SHA-256 `f3d3799589a738ea34425991a3d124e69650f7a64d7c2cc075a7bcd2c60415d5` |
| 메타데이터 | `contract`=`ets2-tactical-policy`, `contract_version`=`1`, `obs_size`=`118`, `actions`=`keep,change_left,change_right,speed_up,speed_down,gap_shorter,gap_longer`, `action_set`=`lane`, `decision_period_s`=`1.0` |
| 입출력 | `obs` float32 [N, 118], `mask` float32 [N, 7] → `logits` float32 [N, 7] (마스크된 행동 −1e9), opset 17 |
| 대조 | PyTorch와 onnxruntime: 허용된 로짓 최대 차이 2.9e-6, argmax 464/464 일치 |
| planner에서 | `policy_test`의 `PolicyModel.TheGameModelLoads`가 `planning/policy_model.hpp`로 읽고(메타데이터 통과) planner의 관측·마스크로 결정을 하나 냅니다 |

이 파일은 과거 PyTorch 모방학습으로 만든 정책이다. 재현 명령과 당시 합성 도로 평가는 `git show 8c7553e:apps/learn/models/README.md`에 있다. 궤적 계획과 게임 도착률을 보장하지 않는다.

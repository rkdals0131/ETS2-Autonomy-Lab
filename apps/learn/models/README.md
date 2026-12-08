# 게임에 주는 모델

`policy-lane.onnx`는 런처가 `planner`에 주는 전술 정책입니다(`policy:=shadow|command`, [docs/38](../../../docs/learning/38_policy_contract.md)). 게임의 첫 섀도 모드 실행(런처 표기 "기록만(섀도 모드)")용입니다.

## 파일

| 항목 | 값 |
|---|---|
| 파일 | `policy-lane.onnx`, 232,648 바이트, SHA-256 `f3d3799589a738ea34425991a3d124e69650f7a64d7c2cc075a7bcd2c60415d5` |
| 메타데이터 | `contract`=`ets2-tactical-policy`, `contract_version`=`1`, `obs_size`=`118`, `actions`=`keep,change_left,change_right,speed_up,speed_down,gap_shorter,gap_longer`, `action_set`=`lane`, `decision_period_s`=`1.0` |
| 입출력 | `obs` float32 [N, 118], `mask` float32 [N, 7] → `logits` float32 [N, 7](마스크된 행동 −1e9), opset 17 |
| 대조 | PyTorch와 onnxruntime: 허용된 로짓 최대 차이 2.9e-6, argmax 464/464 일치 |
| planner에서 | `policy_test`의 `PolicyModel.TheGameModelLoads`가 `planning/policy_model.hpp`로 읽고(메타데이터 통과) planner의 관측·마스크로 결정을 하나 냅니다 |

## 어떻게 만들었나 (2026-12-01)

- 코드: 커밋 `624c080` 위에, 시뮬레이터가 planner의 `planning/policy_io.hpp`(관측·마스크)를 그대로 부르도록 바꾸고 기다림의 한계(WaitGap 10 s 넘으면 그쪽 마스크 0)와 1칸의 상한 자르기를 넣은 작업 트리(아직 커밋 전). 바꾼 뒤 트리 주행의 관측·마스크는 바꾸기 전과 비트 단위로 같았습니다.
- 실행 `apps/learn/runs/c2u/`(git 제외), 게임이 켜진 PC에서 작업 프로세스 4개, 우선순위 보통 미만:
  1. 시범 6만 결정(`bc.py collect --decisions 60000 --workers 4 --actions lane`, 시나리오 0·1·2·4, 섞은 라벨): keep 54,875, change_left 1,684, change_right 3,441.
  2. 모방(`bc.py train --epochs 20`): 검증 정확도 0.982, change_left 재현율 0.92·정밀도 0.75, change_right 0.96·0.86.
  3. PPO 4분, 모방에서 시작(`ppo.py --init runs/c2u/bc.pt --actions lane --minutes 4 --episode-s 120`): 3.7만 결정.
  4. 평가(`evaluate.py --seeds 2 --scenarios 0,1,2,3,4 --minutes 3 --actions lane`)에서 보상이 더 높은 PPO 정책을 골랐습니다.

| 정책 | 거리 km | km/h | 차선 변경 | 오른쪽 차로 밖 % | 오른쪽 유지 벌점 s | 깜빡이만 켠 s | 최소 TTC s | 충돌 | 이탈 | 보상 |
|---|---|---|---|---|---|---|---|---|---|---|
| tree | 4.02 | 80.3 | 1.4 | 44 | 2 | 5 | 8.0 | 0 | 0 | 172.4 |
| **이 파일 (ppo_bc)** | 4.07 | 81.3 | 1.1 | 57 | 11 | 7 | 7.6 | 0 | 0 | 172.7 |
| bc | 3.87 | 77.3 | 0.8 | 18 | 0 | 6 | 7.6 | 0 | 0 | 167.4 |

시나리오 0–4 × 시드 1000·1001, 3분씩의 평균입니다(최소 TTC는 전체의 최소).

## 어떻게 운전하나

같은 10개 에피소드를 이 파일 자체(onnxruntime, argmax)로 다시 달려 본 결과입니다.

- **앞차를 앞지르러 왼쪽으로는 갑니다.** 10개 중 8개 에피소드에서 왼쪽으로 옮겼습니다(빈 도로 2개는 늘 keep). 충돌·이탈은 없습니다.
- **오른쪽으로는 거의 돌아오지 않습니다.** 왼쪽으로 간 8개 중 1개만 오른쪽으로 돌아왔고, 7개는 끝날 때 맨 오른쪽 차로 밖에 있습니다. 오른쪽을 원한 결정은 그 한 에피소드의 9개뿐입니다. 트리는 앞지른 뒤 오른쪽으로 돌아오므로, 섀도 모드 실행에서는 앞지른 뒤의 결정이 트리와 갈릴 것입니다. 비교용 모방 정책(`runs/c2u/bc_policy.onnx`)은 왼쪽으로 간 5개 중 3개에서 돌아오지만 앞지르기를 덜 해서 느립니다.
- **움직이지 않고 깜빡이만 켜는 시간:** 한 번에 가장 길게 14 s입니다(깜빡이 3 s + 간격 대기 약 11 s). 간격 대기가 10 s를 넘으면 마스크가 그쪽을 막아 정책이 keep을 고르고 차선 변경이 취소됩니다. 이 한계가 실제로 막은 것은 2개 에피소드에서 한 번씩입니다. 에피소드(3분)당 깜빡이만 켠 시간은 0–23 s, 평균 7 s입니다. 한계가 없던 지난 짧은 학습의 정책은 한 번에 138 s를 기다렸습니다.
- 설정 속도와 시간 간격은 정하지 않습니다(`action_set`=`lane`, 3–6번은 늘 마스크).
- 4분 학습입니다. 게임의 섀도 모드 실행으로 입력 칸과 마스크가 게임에서도 시뮬레이터와 같은 범위인지, 트리와 어디서 갈리는지 보는 데 씁니다. 적용 모드(런처 표기 "차선 변경에 적용")로 운전을 맡길 모델은 아닙니다.

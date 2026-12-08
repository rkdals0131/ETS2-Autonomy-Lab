[문서](../README.md) › [학습과 시뮬레이터](README.md)

# 33. 학습형 판단 계층 조사

2026-11-30 조사입니다. 판단 계층([32](../driving/32_behavior_planner.md))을 학습형으로 바꾸기로 한 결정([01](../base/01_requirements_and_decisions.md) G4)에 맞는 구성을 문헌과 저장소 여건으로 골랐습니다. 이후 방향(궤적 출력, 교사 넘기, 세계 모델)은 [40](40_learned_planner_study.md), [46](46_learning_direction_v2.md), 작업 순서는 [35](../project/35_remaining_work_plan.md)입니다.

## 결론(추천)

- 학습 정책은 **이산 전술 판단**(약 1 Hz: 차로 유지, 좌·우 차선 변경, 설정 속도·시간 간격 조정)만 냅니다. 실행은 ACC·LCC MPC와 `drive_speed`의 차선 변경이 그대로 맡습니다.
- 학습은 **게임 없는 차로 기반 시뮬레이터**에서 강화학습으로 하고, 게임은 섀도 비교와 마지막 확인에만 씁니다.
- 궤적을 직접 내는 플래너는 그다음 단계입니다.

## 선택지와 판단 근거

| 출력 수준 | 대표 연구 | 필요한 것 | 판단 |
|---|---|---|---|
| 이산 전술 판단, 기존 제어기가 실행 | Hoel 2018·2020, Pathare 2024 | 시뮬레이터 결정 100만–500만 번, 작은 신경망 | 채택. 지금 출력(`turn_signal`)과 맞고 트레일러 기하는 MPC와 간격 검사가 처리 |
| 궤적(약 8 s) | PlanTF, PLUTO, Diffusion Planner, Plan-R1 | 주행 기록 수십–수백 시간, 궤적 추종 입력, 규칙 후처리 | 보류. 기록이 25분뿐이고 `drive_speed`에 궤적 입력이 없음 |
| 페달·조향 직접 | CaRL, GIGAFLOW, TerraZero | 10⁸–10¹² 스텝, 데이터센터 GPU 8–16대 | 폐기. MPC를 버리게 되고 트레일러 사례가 없음 |

- 트럭 전술 판단: 학습 정책이 상위 행동만 고르고 기존 제어기가 실행하는 계층 구조가 직접 제어보다 목표 도달·충돌 모두 낫고(Pathare 2024), 주변 차량마다 같은 가중치를 쓰는 망이 완전연결망보다 낫습니다(Hoel 2018). 이 논문들은 트레일러를 긴 강체 상자로 다루고, 쓸고 가는 폭을 검사한 학습 플래너는 찾지 못했습니다.
- nuPlan 폐루프: 모방학습만으로는 규칙 기반(PDM-Closed)을 넘지 못했고, 최고 점수는 학습 후보 + 규칙 점수의 혼합형이거나 큰 규모 강화학습입니다. 모방학습은 자차 과거 궤적을 입력에 넣으면 그것을 베낍니다(PlanTF, 대책은 자차 상태를 무작위로 가리기).
- 데이터: 주변 차량 궤적을 시범으로 더하면 적은 장면으로도 점수가 오릅니다(Sonmez 2025). 게임 AI 차량 궤적을 시범으로 쓸 근거입니다.
- 게임 안 강화학습은 불가합니다. 실시간 게임에서 1 Hz 결정 100만 번이 278시간이고, 성공 사례(GT Sophy, Assetto Corsa)는 여러 대를 썼습니다. 한 대로 통한 것은 규칙 제어기 위의 보정 정책뿐입니다. 장비는 RTX 3060 Ti 8 GB 한 대입니다.

## 추천 구성

1. **게임 없는 시뮬레이터**: `planning::World`를 채우는 또 하나의 어댑터. 지도는 provider·SD 지도 캐시, 자차는 ACC 플랜트와 생성 MPC, 차선 변경은 `lane_gap`·`lane_change_request`를 그대로 쓰고, 교통은 IDM+MOBIL과 기록 재생으로 채웁니다. 지금 행동 트리가 같은 시뮬레이터의 기준선입니다. 학습과 게임이 같은 `World`·실행기 코드를 쓰므로 차이가 교통·플랜트 모델 오차로 좁혀집니다.
2. **정책 학습**: 관측은 `World`에서, 주변 차량마다 같은 가중치의 인코더 + max-pool. 행동은 차로 유지·좌·우 + 설정 속도·시간 간격 조정, `lane_gap`으로 허용되지 않는 행동을 막음(action masking). 행동 트리 모방으로 초기화한 뒤 PPO. 보상은 경로 진행, 출구 성공, 충돌·근접, 차선 변경 비용.
3. **게임 섀도 모드**: planner에서 CPU로 추론해 행동 트리와 나란히 비교한 뒤 적용으로 넘깁니다. 긴급·보조 꺼짐·운전자 깜빡이 가지는 규칙으로 남깁니다([32의 트리](../driving/32_behavior_planner.md#트리-behaviorxml)).
4. **궤적 플래너**(선택): PlanTF류 + AI 차량 궤적 시범 + 규칙 점수, 1번 시뮬레이터에서 강화학습으로 미세 조정.

설계 규칙: 주변 차량마다 같은 가중치의 인코더(Hoel 2018). 정책 여러 개의 판단이 갈리면 규칙 행동으로 물러남(Hoel 2020 앙상블). 차량 크기·교통 행동·보상 가중치를 무작위로 바꿈(GIGAFLOW가 다른 시뮬레이터로 그대로 옮겨진 이유).

## 시뮬레이터 후보

| 후보 | 판단 |
|---|---|
| 자체 차로 기반(채택) | `World`·실행기 코드를 그대로 쓰고 지도 형상이 게임과 같음. 교통 모델과 교차로 양보는 직접 만듦 |
| SUMO | 트럭 논문들의 환경이고 교차로·신호가 있지만 게임 지도를 SUMO 망으로 바꾸는 일이 큼 |
| PufferDrive | 빠르지만 차로 연결 그래프·입체교차·신호등이 없고 저수준 제어를 배우는 구조 |
| MetaDrive, highway-env | 단일 환경으로 느리고 트레일러 모델 없음 |
| GIGAFLOW | 코드 비공개 |

## 정해진 것

사용자 결정 2026-11-30: 이산 전술 판단부터(궤적은 그 뒤), 자체 시뮬레이터(SUMO 안 씀), 고속도로와 중앙분리 도로부터. 이유: 기존 ACC·LCC MPC, 간격 검사, 트레일러 기하를 그대로 쓰면서 RTX 3060 Ti 한 대로 학습과 실행까지 갈 수 있고, 나머지 선택은 범위가 몇 배로 커집니다.

## 출처

- 트럭 전술 판단: [Hoel 2018](https://arxiv.org/abs/1803.10056), [Hoel 2020 탐색 + 신경망](https://arxiv.org/abs/1905.02680), [Hoel 2020 앙상블](https://arxiv.org/abs/2004.10439), [Pathare 2024](https://arxiv.org/abs/2403.06524)
- nuPlan 플래너: [PDM-Closed](https://arxiv.org/abs/2306.07962), [PlanTF](https://arxiv.org/abs/2309.10443), [PLUTO](https://arxiv.org/abs/2404.14327), [Diffusion Planner](https://github.com/ZhengYinan-AIR/Diffusion-Planner), [Plan-R1](https://arxiv.org/abs/2505.17659), [CaRL](https://arxiv.org/abs/2504.17838), [Look 2026](https://arxiv.org/abs/2611.25138), 데이터 양 [Sonmez 2025](https://arxiv.org/abs/2503.05997)
- 자기 대전·실시간 게임: [GIGAFLOW](https://arxiv.org/abs/2502.03349), [TerraZero](https://arxiv.org/abs/2607.13028), [PufferDrive 2.0](https://emerge-lab.github.io/PufferDrive/pufferdrive-2.0.html), [GT Sophy](https://www.cs.utexas.edu/~pstone/Papers/bib2html-links/nature22.pdf), [Assetto Corsa Gym](https://arxiv.org/abs/2407.16680), [F1TENTH 보정 정책](https://arxiv.org/abs/2505.07321)

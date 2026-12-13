[문서](../README.md) › 학습과 시뮬레이터

# 학습과 시뮬레이터

GT 인지로 주변 차량의 반응을 고려하는 정책을 학습하고 고정한 규칙·MPPI와 비교합니다. 현재 판단과 다음 실험은 56에 있습니다.

- [56 상호작용 정책](56_interactive_policy.md)에서 오프라인 행동 최적화, 주변 교통 학습, 미학습 배송과 폐루프 비교를 다룹니다.

- [55 이중 트레일러 주행 회귀평가](55_recorded_regression.md)에서 실제 개입을 재현하고, 판단 재생·차체 운동·학습 모델 결과를 분리합니다.
- [51 PlanT 2.0과 폐루프 비교](51_plant2_closed_loop.md)에서 공개 가중치, RTX 3060 Ti 실측과 여섯 주행 방식의 결과를 설명합니다.
- [52 PDM-Closed](52_pdm_closed.md)에서 15개 후보와 트레일러 추종을 다룹니다.
- [53 Hydra-MDP 방식의 다중 점수 학습](53_hydra.md)에서 기록 교통과 현재 관측을 분리해 후보를 평가합니다.
- [54 Waymax와 CaRL 방식의 실험](54_waymax_carl.md)에서 교통 재생과 반응 모델, 폐루프 강화학습을 비교합니다.
- [49 학습 궤적과 MPPI](49_student_mppi.md)에서 상호작용 교사, 모방학습과 폐루프 강화학습 결과를 비교합니다.
- [50 공개 플래너와 비교](50_planner_baselines.md)에서 PDM-Closed의 종방향 후보를 게임 녹화로 비교합니다.
- [46 학습 방향 v2](46_learning_direction_v2.md): 지금 시점 공간(BEV)과 동역학(토큰)을 나누는 단계와 게이트.
- [47 GPU 상주 파이프라인](47_gpu_resident_pipeline.md): 학습·예측·샘플링·시뮬레이션을 GPU 안에서 끝내는 축, 후보 헤드·채점기, GPU MPPI.
- [42 궤적·야드 파일·장면 표본 계약 (C5–C8)](42_trajectory_yard_sample_contracts.md)
- [44 의미 BEV 세계 모델 (C10, C7 v3)](44_semantic_bev_world_model.md): 격자 계약. 픽셀 미래 점유 학습은 접었습니다.
- [40 신경망 판단 모듈 비교 계획](40_learned_planner_study.md): 교사를 넘는 시뮬레이터 강화학습까지의 단계.
- [33 학습형 판단 계층 조사](33_learned_planner_research.md): 처음 고른 구성과 문헌 근거.
- [38 전술 정책 계약 (C2)](38_policy_contract.md): 이산 전술 정책의 관측·행동·마스크·ONNX.

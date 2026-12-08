# 문서

ETS2 안에서 트럭 일 하나(트레일러 연결 → 야드 나가기 → 목적지 주행 → 주차)를 자율로 하는 프로젝트의 설계·결정·계약입니다. 게임 GT 위의 규칙 스택을 먼저 끝내고, 그 판단을 궤적을 내는 학습 플래너로 바꿉니다.

처음이면 [01 요구사항과 결정](base/01_requirements_and_decisions.md) → [35 문제·방향·현재 상태](project/35_remaining_work_plan.md) 순서로 읽습니다. 사용·설치는 [브리지와 런처](../bridge/README.md), [DLL 개발 도구](../ot/README.md), [ROS 패키지](../ros2/README.md)에 있습니다.

## 구역

| 폴더 | 내용 |
|---|---|
| [기준과 구조](base/README.md) | 요구사항과 결정 표, 시스템 구조, 좌표·시각·데이터, ROS 2 토픽 |
| [차량과 제어](vehicle/README.md) | 레퍼런스 트럭 동역학 식별, CAN에 해당하는 신호, 플랜트 파라미터 |
| [게임에서 읽는 것](game/README.md) | 게임 메모리의 교통·신호 상태, 차로 그래프 파일, GT 전체 목록 |
| [규칙 기반 주행](driving/README.md) | 판단 계층, 교차로 회전 경로와 양보, 예측을 보고 정하는 판단 |
| [학습과 시뮬레이터](learning/README.md) | 학습 방향, GPU 파이프라인, 궤적·장면·BEV 계약, 초기 조사 |
| [계획과 운영](project/README.md) | 현재 상태와 다음 단계, 일하는 규칙, 체질개선, 시행착오 |
| [레거시](legacy/README.md) | 끝난 포팅·초기 분석·보류한 연구 |

## 계약

한 쪽이 내고 다른 쪽이 읽는 형식입니다. 바꾸려면 문서를 먼저 고칩니다.

| 계약 | 내용 | 문서 |
|---|---|---|
| C1 | 차로 그래프 파일(중심선, 연결, 옆 차로, 신호 키, 좌표계) | [37](game/37_lane_graph_file.md) |
| C2 | 전술 정책 입출력(관측, 행동, 마스크, ONNX 텐서) | [38](learning/38_policy_contract.md) |
| C3 | 교차로 `junction`·`conflict` event | [39](driving/39_junction_conflicts.md) |
| C4 | 제한속도·정지·양보 표지판 event | [32](driving/32_behavior_planner.md) |
| C5–C8 | 궤적, 야드 파일, 장면 표본, 야드 라이브러리 | [42](learning/42_trajectory_yard_sample_contracts.md) |
| C9 | 예측 판단 공통 형식 | [43](driving/43_prediction_aware_planning.md) |
| C10 | 의미 BEV 격자(장면 표본 C7 v3 포함) | [44](learning/44_semantic_bev_world_model.md) |

## 번호

문서 번호는 폴더를 옮겨도 바꾸지 않습니다. 코드 주석과 커밋은 `docs/35`처럼 번호로 가리키므로, 번호로 찾을 때는 `docs/*/35_*`입니다.

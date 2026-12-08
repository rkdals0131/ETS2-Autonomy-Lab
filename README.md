# 유로파일럿 — ETS2 자율주행 연구

ETS2(1.62.3.3, DX11 64-bit) 안에서 Windows 네이티브 ROS 2 Jazzy 스택으로 트럭을 자율주행시키는 프로젝트입니다.

현재 방향은 **게임 메모리·지도 GT 기반의 목적지 자율주행(고속도로·국도·시내·신호·톨게이트)을 먼저 완성하고, 그 위의 전술 판단을 학습 정책(ONNX)으로 바꾸는 것**입니다([01 G4](docs/01_requirements_and_decisions.md), [35](docs/35_remaining_work_plan.md)). 카메라·라이다 센서 수집 경로는 그대로 유지하되, 인지 기반 주행 전환([G2](docs/01_requirements_and_decisions.md))은 PC 교체와 게임 DX12 렌더러 안정화 이후로 미뤄 두었습니다.

## 실행

1. Steam에서 **DirectX11 (64-bit)**로 게임을 실행하고 지도(M)에서 목적지를 지정합니다.
2. [apps/launch.cmd](apps/launch.cmd)를 열고 **시작**을 누릅니다(카메라·라이다는 기본 꺼짐).
3. 주행 중 게임 크루즈 버튼(**LB+RT**)으로 주행 보조를 켭니다. 필요하면 런처의 **판단** 스위치(신호·차단기·목적지 정지, 자동 추월·복귀, 학습 정책)와 **차량 상태 기록**을 켭니다.
4. 시각화: Windows Foxglove에서 `ws://127.0.0.1:8765`로 연결합니다.

최초 설치(VS 2022 Build Tools, pixi)·빌드는 [브리지 사용법](bridge/README.md#최초-준비)에 있습니다. 릴레이만 띄우려면 `apps/launch.cmd --host-only`([앱 사용법](apps/README.md)).

## 현재 상태 — 2026-12-01

| 구성 | 현재 상태 |
| --- | --- |
| 게임·어댑터 | ✔ ETS2 1.62.3.3 + snowymoon v2.5.15. **`ot_core 0.66.0`** 게임 내 핫스왑 설치 완료(상주 `ot_loader 0.48.0`). `OT_State ABI 2`(256 KiB 슬롯). 렌더 패스 동시 기록(parallel_passes)은 런처가 릴레이 시작 전에 먼저 켬 |
| GT 관측 | ✔ 자차·트레일러 물리 자세, 구동계 CAN 유사 신호([30](docs/30_can_like_signals.md)), AI 차량 + **AI 트레일러** + **주차 차량/트레일러**(`/ets2/ground_truth/traffic`), 신호등·차단기 실시간 상태와 전체 시간표(`/ets2/ground_truth/semaphores`, [34](docs/34_game_traffic_state.md)). △ 주차 항목의 주행 중 수신 확인과 AI 차량 의도(경로·깜빡이) 조사 진행 중 |
| 지도·경로 | ✔ `map_lane_provider`: 1.62.3.3 게임 GPS 경로 읽기 복구(항목 크기 `0x38` 자동 판별), 차로 번호·수(`lane_rank`/`lane_count`)·차로 소멸·톨게이트 칸 정보·신호/차단기 키(`prefab`, `semaphore`, `semaphore_type`), 실제 지도 차로 그래프 내보내기([37](docs/37_lane_graph_file.md)). △ 교차로 충돌 지점·우선권(`junction`/`conflict`, [39](docs/39_junction_conflicts.md))과 앞쪽 제한속도 예고 작업 중 |
| 제어 (`drive_speed`) | ✔ Simulink 생성 ACC·LCC MPC(Scania S 6x2 기준, [29](docs/29_reference_truck_dynamics.md), [31](docs/31_plant_parameters.md)). 1.62.3.3 첫 주행(2026-12-01, 392초)에서 차로 유지(오차 수 mm–5 cm)·제한속도 추종·운전자 깜빡이 차선 변경 4회(80 m) 확인. 정지선 가상 선행차 제동(차선 변경 직후에도 유지) 포함 |
| 판단 (`planner`) | ✔ BehaviorTree.CPP + 차선 변경 상태기계(10 Hz, [32](docs/32_behavior_planner.md)). 신호등·차단기·목적지 정지, 없는 신호 무시, 자동 추월·오른쪽 복귀, **ONNX Runtime 학습 정책 추론(그림자/지휘 모드, [38](docs/38_policy_contract.md))** 구현·단위 시험 통과. △ 신호·차단기·목적지 정지 및 GPS 출구 추종의 실주행 검증 전 |
| 시뮬레이터·학습 | ✔ `apps/sim`(게임 없는 C++ 시뮬레이터 + Python 바인딩) 및 `apps/learn`(행동 트리 모방 + 마스크 PPO + ONNX 내보내기, [33](docs/33_learned_planner_research.md), [38](docs/38_policy_contract.md)). △ 관측/마스크 공용 헤더 통합 및 긴 학습·실제 지도 연결 예정 |
| 런처·기록 | ✔ `apps/launcher`: 릴레이·Foxglove·provider·주행 스택·MCAP 기록(`차량 상태 기록` / `센서 포함 기록`) 소유, Fast DDS stale SHM 정리, 판단 스위치 UI |
| 센서·인지 (보류) | 카메라 4뷰·깊이 라이다 3개·IMU·휠·GNSS·`ets2_sensor_degradation`·`occupancy` 경로 유지. G4 결정에 따라 주행 입력 전환은 보류 |

## 소스와 실행 위치

| 위치 | 역할·실행 환경 |
| --- | --- |
| [ot/](ot/README.md) | Windows 게임 어댑터: 상주 loader, `ot_core`(SDK·물리·교통/신호 메모리 읽기·렌더 훅·HUD 데칼), Python API |
| [bridge/](bridge/README.md) | Windows 릴레이 노드(`windows/`), 토픽 표(`common/topics.hpp`), `map_lane_provider`(C# .NET 10, GPL-2.0), DDS·Foxglove 설정 |
| [ros2/src/](ros2/README.md) | ROS 2 Jazzy 패키지(`ets2_msgs`, `ets2_relay`, `ets2_autonomy`, `ets2_sensor_degradation`). Windows pixi 환경 빌드 |
| apps/control/matlab | ACC·LCC Simulink 모델과 생성 C++([ACC](apps/control/matlab/acc/README.md), [LCC](apps/control/matlab/lcc/README.md)) |
| [apps/launcher/](apps/launcher/README.md) | Windows UI 런처, Job Object 수명 관리, MCAP 기록, CPU 배치 |
| [apps/sim/](apps/sim/README.md) | 게임 없는 고속도로 시뮬레이터(기존 C++ ACC·차선 변경·행동 트리 코드 재사용) |
| [apps/learn/](apps/learn/README.md) | 이산 전술 판단 학습 파이프라인(별도 `.venv`, PyTorch CPU, BC + 마스크 PPO → ONNX) |
| [research/](research/README.md) | 외부 읽기 전용 프로브(`world_probe.py`), 지도·신호 대조 도구, 주소 이식 도구, .NET/TruckLib 의존성 |

## 문서

현재 유효한 문서만 `docs/` 루트에 둡니다. 완료된 포팅·초기 분석·보류된 센서/CPU 최적화 기록은 [docs/legacy](docs/legacy/README.md)로 옮겼습니다.

| 분류 | 문서 |
| --- | --- |
| 사용·설치 | [브리지와 런처](bridge/README.md), [런처 상세](apps/launcher/README.md), [DLL 개발 도구](ot/README.md), [ROS 패키지](ros2/README.md) |
| 기준·구조 | [01 요구사항과 결정](docs/01_requirements_and_decisions.md), [03 시스템 구조](docs/03_system_design.md), [04 좌표·시각·데이터](docs/04_sensors_and_data.md), [16 ROS 2 토픽 계약](docs/16_ros2_bridge.md) |
| 차량·제어 | [29 트럭 동역학 식별](docs/29_reference_truck_dynamics.md), [30 CAN 유사 신호](docs/30_can_like_signals.md), [31 플랜트 파라미터](docs/31_plant_parameters.md) |
| 판단·자율주행 | [32 판단 계층](docs/32_behavior_planner.md), [34 게임 메모리 교통·신호 GT](docs/34_game_traffic_state.md), [35 남은 작업과 진행 현황](docs/35_remaining_work_plan.md), [36 교차로 회전 경로](docs/36_junction_turn_path.md), [39 교차로 충돌 지점과 양보](docs/39_junction_conflicts.md), [41 게임 GT 전체 목록](docs/41_gt_inventory.md), [43 예측을 보고 정하는 판단(C9)](docs/43_prediction_aware_planning.md) |
| 학습·시뮬레이터 | [33 학습형 판단 조사](docs/33_learned_planner_research.md), [37 차로 그래프 형식](docs/37_lane_graph_file.md), [38 전술 정책 계약(C2)](docs/38_policy_contract.md), [40 신경망 판단 모듈 비교](docs/40_learned_planner_study.md), [42 궤적·야드 파일·장면 표본 계약(C5–C7)](docs/42_trajectory_yard_sample_contracts.md), [44 의미 BEV 세계 모델(C10, C7 v3)](docs/44_semantic_bev_world_model.md), [46 학습 방향 v2(지금 공간 BEV와 동역학 토큰)](docs/46_learning_direction_v2.md), [47 GPU 상주 파이프라인](docs/47_gpu_resident_pipeline.md) |
| 개선 | [45 프로젝트 체질개선(빌드·실행 지연·학습 속도·디스크)](docs/45_project_health.md) |
| 이력·참고 | [시행착오와 재발 조건](docs/history/lessons.md), [레거시 문서 목록](docs/legacy/README.md), [의존성·라이선스](ot/THIRD_PARTY.md) |

게임 파일·SDK 원본·추출 자산·기록·로컬 설정(`bridge/config/bridge.local.json`)은 Git에서 제외합니다. 소용량 차량 상태 기록은 `bridge/recordings/`, 영상·라이다 기록은 별도 지정 폴더를 사용합니다.

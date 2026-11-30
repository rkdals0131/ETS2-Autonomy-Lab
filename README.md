# 유로파일럿 — ETS2 자율주행 연구

ETS2 트럭(Volvo FH4·Scania S 2016 프리셋)에 독립 카메라 4개와 깊이 기반 라이다 3개를 배치하고 Windows 네이티브 ROS 2 Jazzy로 실시간 발행합니다. IMU·바퀴·휠 오도메트리·가상 GNSS도 연결돼 있습니다. Phase 1 목표는 고속도로 ACC·차로 유지·사각지대 감시이고, 최종 목표는 게임 GT 없이 센서만으로 달리는 것입니다([G2](docs/01_requirements_and_decisions.md)). 지금 단계의 주행 스택(`ets2_autonomy`)은 게임 GT를 입력으로 씁니다. Simulink에서 생성한 MPC로 ACC·LCC를 돌리고, 행동 트리와 차선 변경 상태기계가 방향지시등 차로 변경과 게임 GPS 경로 추종을 정합니다. 제어와 판단 계층을 먼저 만들고 입력을 인지로 하나씩 옮기는 순서입니다([G3](docs/01_requirements_and_decisions.md)). 게임은 2026-11-19에 1.62.3.3으로 올라갔고, 이 빌드에 맞춘 core 0.63.0은 설치했지만 게임에서 아직 실행하지 않았습니다.

## 실행

1. Steam에서 **DirectX11 (64-bit)**로 게임을 실행합니다.
2. [apps/launch.cmd](apps/launch.cmd)를 열고 **시작**을 누릅니다.
3. Windows Foxglove에서 `ws://127.0.0.1:8765`로 연결합니다.

런처는 pixi 환경(`pixi run launcher`)에서 릴레이 노드·Foxglove 서버·GT 주행·기록을 함께 관리합니다. 중복 실행은 기존 창으로 돌아가며, 중지·창 닫기는 해당 실행의 프로세스를 정리합니다. 실행 시간과 센서 설정은 `bridge/config/bridge.local.json`을 공유합니다. 최초 설치(VS 2022 Build Tools, pixi)·빌드는 [브리지 사용법](bridge/README.md#최초-준비)에 있습니다. 릴레이만 띄우려면 `apps/launch.cmd --host-only`([사용법](apps/README.md)).

## 현재 상태 — 2026-11-22

| 구성 | 구현 |
| --- | --- |
| 게임 | ETS2 1.62.3.3(2026-11-19 실행 파일), DX11, 제3자 dxgi 프록시 snowymoon v2.5.15(2026-11-21). 설치 core 0.63.0(1.62.3.3용, 2026-11-22 게임을 끈 상태에서 설치, 게임 실행 전)·상주 loader 0.48.0. 이전 core 0.61.5는 `ot/backup/2026-11-22-core-0.61.5` |
| 1.62 포팅 | △ 사용 주소 125개를 새 빌드의 디컴파일 없이 명령어 단위 정렬로 옮김(자동 확정 35, 근거를 적고 손으로 받아들임 75, 미룸 15). 게임에서 다시 볼 오프셋은 [research](research/README.md#게임-업데이트-뒤-주소-옮기기). 렌더 패스 동시 기록([28](docs/28_render_pass_parallel_prototype.md))은 옮기지 않아 꺼져 있고, snowymoon v2.5.15의 새 배치는 프록시 공존 코드에 아직 넣지 않음 |
| 운전 API | ✔ 단일 owner·ACC/LCC 축 분리·200 ms 만료, 운전자 개입 계약(loader 0.44.0, 2026-10-21 게임 확인), Windows 네이티브 릴레이 armed 안전 시험 9개([21](docs/21_safety_checklist.md)). △ 방향지시등 레버(loader 0.48.0)와 2026-11-22 릴레이 변경(전달 직전 명령 나이 재확인·수신 시각 기준 200 ms 창, `OT_State` reader 잠금, 1 ms 상태 읽기)은 게임 시험 전. 2026-10-12의 330 ms publish 정지가 다시 나는지는 미확인 |
| 카메라 | C_FN·C_FW 1288×720, C_RL·C_RR 968×540(메인 뷰의 렌더 타깃 크기를 피해 snowymoon 화면 깨짐을 막는 크기), 기본 30 Hz 요청 |
| 배치 | FH4 4x2·Scania S 2016 프리셋, stock 공통 캐빈·미러 외곽 기준의 캐빈 부착 |
| 출력 | RGB8, 미터 광축 깊이, CameraInfo, JPEG, TF, 차량 GT |
| 라이다 | 전방 1개·좌우 2개, 10 Hz GPU 깊이 샘플링, XYZ·range·결측 상태 |
| 추가 센서 | 이상적 IMU·바퀴 측정·휠 오도메트리·가상 GNSS, ROS 실제 수신 확인 |
| 전달 | 공유 GPU 텍스처·펜스 → 릴레이 노드(Windows C++, rclcpp)가 CDR을 직접 발행 → Fast DDS SHM. 중간 전송 프로세스 없음 |
| 조작 관측 | 운전자 입력·게임에 적용된 조향/페달·실제/표시 기어를 같은 SDK 프레임으로 발행 |
| 조작 명령 | GT 기반 `drive_speed`: ACC(생성 MPC, 질량 적응)·LCC(생성 MPC), 게임 크루즈 버튼(LB+RT)으로 켬, 방향지시등 차로 변경, GPS 경로 추종, 제한속도 상한. ✔ ACC·LCC 실도로 주행(2026-10-21, 게임 1.61.1.9, [LCC](apps/control/matlab/lcc/README.md#게임-주행-1-2026-10-21)). △ 차로 변경·경로 추종·제한속도와 2026-11-22 변경(오래된 상태에서 조향각 유지·0.2 s 뒤 스로틀 끊기, planner가 멈추면 보조의 방향지시등 끄기, `acc_fault` 종료 사유)은 게임 시험 전 |
| 판단 계층 | `planner`: BehaviorTree.CPP 행동 트리 + 차선 변경 상태기계(10 Hz), 런처가 지휘 모드(`command:=true`)로 띄움. `occupancy`: 라이다 + GT 점유 격자. ✔ 단위 시험, △ 게임 주행 중 판단은 미확인([32](docs/32_behavior_planner.md)) |
| 기록 | 런처에서 차량 상태 / 영상·라이다 기록 시작·종료, MCAP 재생·일시정지 시계 정합 확인 |
| 복구 | 수집 소유권·lease, F11, 기능 DLL 교체, 연결 단절 복구 |
| 성능 | 1.62.3.3에서는 측정 전. 1.61.1.9(2026-10)에서는 게임 메인 스레드가 병목이었고([18](docs/18_performance.md#cpu-병목-분석), [계획](docs/26_cpu_optimization_plan.md)), 렌더 패스 동시 기록이 도심·센서 켬에서 CPU busy −4.64 ms·fps +22%였음([28 §11.20](docs/28_render_pass_parallel_prototype.md)). 동시 기록은 1.62.3.3에서 꺼져 있음 |

센서 뷰는 게임 미러가 쓰지 않는 엔진 미러 칸에서만 렌더하고, 빈 칸보다 뷰가 많으면 묶어서 차례로 렌더합니다(core 0.61, [28 §11.22](docs/28_render_pass_parallel_prototype.md)). stock 캐빈·미러의 공통 외곽에서 장착점을 정했습니다. 이전 장착 수정과 FPS 실측은 [시행착오](docs/history/lessons.md)와 [성능 진단](docs/18_performance.md)에 있습니다.

평상시에는 필요한 인지용 축소 RGB와 JPEG·표시용 라이다를 구독합니다. JPEG 기본 주기는 10 Hz이며 인지용 영상은 카메라 주기를 따릅니다. Foxglove의 기존 점군 패널은 `/ets2/lidar/{name}/preview/points`를 선택해야 표시용 점군을 사용합니다. 원본 RGB·depth는 구독할 때 pack·readback·전송하며, 라이다용 깊이는 GPU에서 사용합니다.

상태 센서 계산·렌더 수집·ROS 직렬화·통신 수명을 분리했습니다. 영상 수집을 꺼도 IMU·휠·GNSS가 유지되고, 오도메트리·가상 GNSS 기준점은 릴레이 실행 동안 이어집니다. 런처는 주행 보조와 센서를 함께 띄우고 카메라·라이다 렌더링만 체크로 켭니다. rig 보정이 없는 트럭에서는 센서 없이 SDK 바퀴 기준의 상태·입력으로 돕니다. 보정된 프리셋은 Volvo FH4와 Scania S 2016이며 다른 차량에는 해당 외형의 보정이 필요합니다. [런처 GT 자동 주행](bridge/README.md#gt-도로-자동-주행), [현재 구조](docs/03_system_design.md), [진행 이력](docs/legacy/13_game_operating_table.md).

## 소스와 실행 위치

| 위치 | 역할·실행 환경 |
| --- | --- |
| ot/ | Windows 게임 어댑터: 상주 loader, SDK 입력·관측, 엔진 hook, 센서 리그·GPU 자원, Python API |
| bridge/ | 릴레이 노드 소스(`windows/`)·토픽 표(`common/topics.hpp`), DDS·Foxglove 설정, 로컬 설정·기록 |
| [ros2/src](ros2/README.md) | 메시지·릴레이 노드·센서 열화·GT 기반 주행 스택 패키지. Windows pixi 환경에서 빌드·실행 |
| apps/control/matlab | ACC·LCC Simulink 모델과 생성 C++([ACC](apps/control/matlab/acc/README.md), [LCC](apps/control/matlab/lcc/README.md)) |
| [apps/launcher](apps/launcher/README.md) | Windows UI, Job Object로 릴레이·Foxglove·GT 주행·기록 소유 |
| [apps/sim](apps/sim/README.md) | 게임 없는 시뮬레이터: 판단 계층의 세계 모델을 채우고, 저장소의 차선 변경·간격 검사·ACC 코드로 자차를 굴림. 학습형 판단 계층의 학습·비교용([35](docs/35_remaining_work_plan.md)) |
| research/ | 분석 도구·원본 자료. 현재 지도 provider가 쓰는 로컬 .NET/TruckLib 의존성도 보존 |

편집 원본과 실행 환경은 Windows 저장소 하나입니다. ROS 빌드 결과는 `ros2/build·install·log`(Git 제외)에 둡니다. 주행 스택에는 GT 기반 제어(ACC·LCC MPC)·판단 계층(행동 트리·차선 변경 상태기계)·라이다 점유 격자가 있고, 인지·위치 추정 노드는 아직 없습니다. `/sensing/*`를 구독하는 노드도 없습니다. 인지로 옮기는 경계는 [시스템 구조](docs/03_system_design.md#다음-모듈-경계)와 [센서 스택 설계](docs/25_sensor_stack_design.md)에 정리했습니다.

## 문서

| 목적 | 문서 |
| --- | --- |
| 사용·설치 | [브리지와 런처](bridge/README.md), [DLL 개발 도구](ot/README.md) |
| 범위·결정 | [요구사항과 결정](docs/01_requirements_and_decisions.md) |
| 차량·제어 | [레퍼런스 트럭 동역학 식별](docs/29_reference_truck_dynamics.md), [실차 CAN에 해당하는 신호](docs/30_can_like_signals.md), [플랜트 파라미터](docs/31_plant_parameters.md), [판단 계층](docs/32_behavior_planner.md), [학습형 판단 계층 조사](docs/33_learned_planner_research.md), [게임 메모리의 교통 상태 읽기](docs/34_game_traffic_state.md), [남은 작업과 서브에이전트 배분](docs/35_remaining_work_plan.md), [교차로 회전 경로 설계](docs/36_junction_turn_path.md), [차로 그래프 파일 형식](docs/37_lane_graph_file.md), [전술 정책의 입력과 출력](docs/38_policy_contract.md), [교차로의 충돌 지점과 양보](docs/39_junction_conflicts.md) |
| 설계 | [구조](docs/03_system_design.md), [좌표·시각·데이터](docs/04_sensors_and_data.md), [FH4 센서 리그](docs/14_phase1_highway_sensors.md) |
| 센서·ROS | [라이다](docs/15_virtual_sensors.md), [ROS 토픽 계약](docs/16_ros2_bridge.md), [센서 확장](docs/17_sensor_expansion.md) |
| 다음 개발 | [Windows 네이티브 계획](docs/20_windows_native_port_plan.md), [성능 진단](docs/18_performance.md), [CPU 최적화 계획](docs/26_cpu_optimization_plan.md), [메인 스레드 병렬화 연구](docs/27_main_thread_parallel_research.md), [렌더 패스 병렬 기록 시제품](docs/28_render_pass_parallel_prototype.md) |
| 포팅 상세 | [안전 체크리스트](docs/21_safety_checklist.md), [P0 실행서](docs/22_p0_spike_runbook.md), [릴레이 노드](docs/23_relay_node_design.md), [HUD 데칼](docs/24_hud_overlay_design.md), [센서 스택](docs/25_sensor_stack_design.md) |
| 레거시 | [옮긴 문서와 이유](docs/legacy/README.md): 마일스톤 표, Autoware adapter 계획, GT 폐루프 순서 |
| 엔진 참조 | [설치 분석](docs/10_installed_game_static_analysis.md), [SDK·물리 상태](docs/11_idle_memory_and_telemetry.md), [DX11·가시성](docs/12_dx11_mirror_render_path.md) |
| 시행착오 | [해결 과정과 재발 조건](docs/history/lessons.md) |

게임 파일·SDK 원본·추출 자산·기록·로컬 설정은 Git에서 제외합니다. 의존 코드와 라이선스는 [THIRD_PARTY](ot/THIRD_PARTY.md), 연구 도구는 [research](research/README.md)에 있습니다. 소용량 차량 상태 기록은 기본 `bridge/recordings/`, 영상·라이다 기록은 저장 공간을 확인해 지정한 폴더를 사용합니다.

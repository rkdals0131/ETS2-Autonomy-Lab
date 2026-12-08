# 레거시·보관 문서

완료된 포팅·초기 엔진 분석·보류된 센서/성능 연구 문서를 보관하는 폴더입니다.

- 현재 결정은 [01 요구사항과 결정](../base/01_requirements_and_decisions.md), 시스템 구조는 [03 시스템 구조](../base/03_system_design.md), 토픽 계약은 [16 ROS 2 토픽 계약](../base/16_ros2_bridge.md), 현재 작업과 진행 현황은 [35 남은 작업과 서브에이전트 배분](../project/35_remaining_work_plan.md)을 봅니다.
- 이 폴더로 옮긴 문서는 상대 링크 경로만 위치에 맞게 고쳤고 본문은 보존했습니다. 코드와 설명이 다르면 코드가 맞습니다.

## 2026-12-01 보관 (완료된 포팅·초기 분석·G4 보류 센서/CPU 연구)

| 문서 | 당시 역할 | 보관 이유 | 아직 참고할 부분 |
| --- | --- | --- | --- |
| [10 설치 게임과 정적 분석](10_installed_game_static_analysis.md) | ETS2 1.61.1.1 초기 바이너리 정적 분석 | 초기 1.61 분석 완료(현재 1.62.3.3) | 실행 파일·SDK 초기 조사 배경 |
| [11 SDK와 물리 상태](11_idle_memory_and_telemetry.md) | 1.61.1.1 SDK 채널·물리 자세 분석 | 완료·구버전(현행은 [30](../vehicle/30_can_like_signals.md), [34](../game/34_game_traffic_state.md)) | PhysX `origin_shift`·셀 좌표 원리 |
| [12 DX11 렌더·카메라·가시성](12_dx11_mirror_render_path.md) | 미러 렌더 경로·DSV 깊이·차량 모델 자세 | 구현 완료, G4로 센서 후킹 동결 | DX11 깊이 복원·가시성 참조 |
| [14 Phase 1 고속도로 센서 리그](14_phase1_highway_sensors.md) | FH4/Scania 4뷰 카메라 장착 좌표 | 구현 완료, G4로 인지 보류 | 차량별 카메라 리그 프리셋 근거 |
| [15 깊이 기반 가상 라이다](15_virtual_sensors.md) | 3개 가상 라이다 빔 구성·GPU 샘플링 | 구현 완료, G4로 인지 보류 | 라이다 FOV·해상도·필드 사양 |
| [17 추가 센서와 확장 계획](17_sensor_expansion.md) | IMU·휠·오도메트리·GNSS 확장 기록 | 구현 완료(core 0.24 시절) | 상태 센서 단위·기준점 계산식 |
| [18 성능과 병목](18_performance.md) | 1.61.1.1 센서 FPS·CPU 병목 실측 | 구버전 실측 완료 | Ryzen 3700X / RTX 3060 Ti 병목 근거 |
| [20 Windows 네이티브 포팅 계획](20_windows_native_port_plan.md) | WSL→Windows 네이티브 P0–P3 포팅 계획 | 포팅 완료 | 포팅 당시 실측·설계 결정 이력 |
| [21 armed 안전 시험 체크리스트](21_safety_checklist.md) | W02 armed 해제 경로 9개 게임 시험표 | 시험 완료 | 안전 시험 항목·재검증 기준 |
| [22 P0 스파이크 기록](22_p0_spike_runbook.md) | Windows RoboStack Jazzy P0 검증 기록 | 완료 | QPC/`perf_counter_ns` 시계 실측(§8) |
| [23 릴레이 노드 설계](23_relay_node_design.md) | `ets2_relay` C++ 포팅 설계 | 구현 완료(현행 구조는 [03](../base/03_system_design.md)) | 릴레이 스레드·큐 상세 근거 |
| [24 HUD 데칼 설계](24_hud_overlay_design.md) | `Local\OT_Overlay`·`overlay_decal` 설계 | 구현 완료 | 깊이 범위 가림·공유메모리 ABI 근거 |
| [25 센서 스택 설계](25_sensor_stack_design.md) | `/sensing/*`·인지·위치 추정 스택 설계 | G4로 PC 교체·DX12 이후로 보류 | 향후 인지 전환 시 경계 설계 |
| [26 CPU 최적화 계획](26_cpu_optimization_plan.md) | 1.61.1.9 게임 메인 스레드 최적화(C1–C10) | 주요 항목 구현 완료 | CPU 배치·게임 미러 끄기 실측 |
| [27 메인 스레드 병렬화 연구](27_main_thread_parallel_research.md) | 엔진 렌더 패스 병렬화 정적 분석 | 28로 이어져 완료 | Ghidra 분석·엔진 태스크 구조 |
| [28 렌더 패스 병렬 기록 시제품](28_render_pass_parallel_prototype.md) | M3a–M3d·snowymoon 공존 구현 일지(156 KB) | 1.62.3.3(0.64.0) 포팅·구현 완료 | `parallel_passes`·프록시 공존 상세 이력 |

## 2026-10-12 보관 (WSL Ubuntu·Autoware 시절)

| 문서 | 당시 역할 | 옮긴 이유 | 아직 유효한 부분 |
| --- | --- | --- | --- |
| [01 요구사항과 결정](01_requirements_and_decisions.md) | Phase 1 범위·실행 환경 결정 | 실행 환경(WSL)과 "실차 스택" 전제가 바뀜 | 센서·차량·기록 결정은 새 01에 반영 |
| [03 시스템 구조](03_system_design.md) | WSL ROS 포함 전체 구조·소유권·코드 경계 | 전송 계층(TCP·세션·WSL) 삭제 | 내부 소유권과 렌더·전송 불변식은 새 03에 반영 |
| [07 인지·제어](07_learning_and_control.md) | GT 폐루프와 플랜트 식별 순서 | Autoware adapter 경로 폐기 | 플랜트 식별 절차 배경 |
| [08 남은 작업](08_open_questions.md) | 초기 열린 문제 표 | 이후 계획 문서에 통합 | 초기 이슈 이력 |
| [13 진행 상태](13_game_operating_table.md) | M0–M10 마일스톤 표 | M9 이후 순서 변경 | M0–M8 완료 이력 |
| [16 ROS 2 센서 계약](16_ros2_bridge.md) | TCP·eth0·XCDRv1 프레이밍 계약 | TCP 전송 삭제 | 초기 검증 수치 |
| [19 실차 스택 인터페이스 계획](19_real_stack_interface_plan.md) | Autoware adapter와 W01–W21 | 대부분 무효 | W01·W02·D2·D5·D7 근거 |

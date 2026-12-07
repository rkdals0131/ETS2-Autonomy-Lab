# 요구사항과 결정

2026-10-12 기준, 2026-11-22에 G2·G3과 게임 버전을 고침, 2026-11-30에 G4·S4를 더함, 2026-12-01에 현재 작업 우선순위(목적지 주행 먼저)와 레거시 링크를 정리함. 이전 판은 [legacy/01](legacy/01_requirements_and_decisions.md)입니다.

## 목표

장기 목표는 ETS2 안에서 트럭이 **게임 ground truth 없이** 센서만으로 스스로 달리는 것입니다(실차 적용·제품화 없음).

현재 단계([G4](#결정))는 **게임 메모리·지도 GT 입력으로 목적지까지(고속도로·국도·시내·신호·톨게이트) 자율주행하는 스택과 학습형 전술 판단 계층을 완성**하면서, 2026-12-07부터 지도 데이터가 모자란 저속 구역(톨게이트·보안검색대·야드·회사·항만 출입)에서는 깊이 기반 라이다 점유를 인지로 씁니다. 카메라와 mapless는 그 다음 단계입니다. 운전 중 메인 시점의 추가 화면 요소는 도로 위 반투명 계획 궤적 데칼입니다.

## 결정

| ID | 항목 | 결정 | 이유 |
| --- | --- | --- | --- |
| G1 | 목표 | 게임 내 자율주행만. 실차·창업 없음 | 사용자 확인 2026-10-12 |
| G2 | GT 사용 | 장기 목표 스택의 입력은 `/sensing/*`와 `/ets2/camera\|lidar\|imu\|wheels\|gnss`이고, `/ets2/ground_truth/*`·`world→base_link`(GT)는 평가 기준이다. 현재는 G3·G4에 따라 GT를 입력으로 쓴다 | 목표 G1 |
| G3 | 개발 순서 | GT 기반 제어(ACC·LCC)와 판단 계층(행동 트리·차선 변경 상태기계)을 먼저 만들고, 인지로 단계적으로 옮긴다. 판단 계층은 세계 모델(`planning/world.hpp`)만 보므로 입력 어댑터만 바꾸면 된다([32](32_behavior_planner.md)) | 사용자 결정 2026-10-20, 2026-10-22 |
| G4 | 현재 방향(판단·목적지 주행, 저속 구역 인지) | 도로 주행(고속도로·국도·시내)은 게임 메모리·지도 GT 입력의 규칙 기반 스택을 유지하고, 전술 판단은 학습 정책으로 교체한다([33](33_learned_planner_research.md), 작업 순서는 [35](35_remaining_work_plan.md)). **2026-12-07부터 저속 구역(톨게이트·보안검색대·야드·회사·항만 출입)에서는 인지를 지금 쓴다**: 깊이 버퍼로 만든 라이다 점유로 지도에 없는 장애물에서 서고(1단계), AI 곡선을 참고선으로만 두고 관측된 빈 공간 안에서 트럭·트레일러가 들어가는 국소 경로를 고른다(2단계). 카메라는 깊이로 펼친 노면 사진(유도선·노면 표시)을 센서 녹화가 쌓이는 대로 연구하고(3단계), 세계 모델 인코더 B로 합친다([44](44_semantic_bev_world_model.md)). 완전한 mapless 전환(G2)은 그 뒤이고, 지도 GT는 학습 정답과 평가 기준으로 남는다 | 사용자 결정 2026-11-30, 2026-12-07 고침("g4 고치고, 꾸러미 띄워줘"). 계기: 2026-12-07 15:08 항만 입구 충돌(라이다 점유가 8 s 전에 봤지만 정지로 연결되지 않았음)과 사용자 관찰 "지도데이터에 없는 장애물 감지를 못하고 … ai가 다니는 미리 설정된 route만 인지 … 결국 언젠간 mapless 자율주행으로 가야하니까" |
| S5 | 판단 구조(예측 기반) | 규칙 스택의 행동은 "비었으면 한다, 아니면 기본 동작"이 아니라 경로(기하가 요구하는 것) → 자차의 공간·시간 점유 → 다른 차의 예측 점유 → 여유를 둔 속도·시점(감, 늦춤, 대기, 조금 나가기) 순으로 정한다. 적색·정지선·우선권은 제약으로 지킨다. 회전부터 교차로 진입, 차선 변경, 합류, 야드 순으로 옮긴다([43](43_prediction_aware_planning.md), 계약 C9) | 사용자 결정 2026-12-04. 크게 돌기를 끈 "차로 그대로"도 트랙터가 맞은편으로 0.89–2.35 m 들어감(S49), 넷째 주행 41.5 s 교착 |
| S6 | 학습 플래너가 교사를 넘는 법 | 규칙 스택 모방(BC)은 출발점일 뿐이다. 상대 예측은 실제 미래로 따로 학습하고, 시뮬레이터를 게임에 맞춰 키운 뒤 온갖 경우에서 강화학습으로 다듬는다. 보상·벌점은 시간 낭비, 안전, 교통 위반, 승차감, 동역학으로 나누고 초 단위로 맞춘다. 규칙 검사는 마지막 확인으로 남긴다([40](40_learned_planner_study.md) C단계 보강) | 사용자 결정 2026-12-05 |
| S7 | 학습 플래너의 세계 모델 | 학습 플래너의 중간 표현을 의미 BEV 점유 격자(계약 C10)로 두고, 단독 벡터 B단계 본 학습은 C단계로 통합한다(`traj/`는 벡터 기준선 유지). `apps/learn/bev/world_model.py` 골격대로 GT 인코더 A(C7 v3, S62 `bf3b881` 8주행 11,857표본 완료)와 LiDAR 높이 띠 인코더 B(잠재 공간 증류)가 공유 BEV 특징을 내고, 차량·경로 토큰 교차 주의를 거쳐 0.5–6 s 미래 점유·흐름과 METEOR2/UniAD/VAD 방식 K-모드 쿼리 궤적을 출력한 뒤 C5·C9 규칙 확인과 MPC로 실행한다. 센서 녹화는 지금부터 모은다 | 사용자 결정 2026-12-07, [44](44_semantic_bev_world_model.md) |
| P1 | 실행 환경 | **Windows 네이티브 ROS 2 Jazzy(RoboStack/pixi)**. ✔ WSL 경로 삭제 완료 | Ubuntu·Autoware 의존이 G1으로 사라짐. [포팅 기록](legacy/20_windows_native_port_plan.md) |
| P2 | pixi 환경 공유 | ETS2와 AC-Autonomy-Lab은 각자 `pixi.toml`을 두되 python·icu·mkl을 같은 버전으로 고정해 같은 패키지를 rattler 캐시에서 하드링크로 쓴다. 폴더 이동이나 매니페스트 합치기는 하지 않는다. 한쪽의 고정을 바꾸면 다른 쪽도 같이 맞춘다 | 사용자 결정 2026-12-05(디스크 부족). 측정: 맞추기 전 공유 0.37 GB, 맞춘 뒤 435/457 패키지 같음 |
| P2 | ROS 범위 | 메시지 버스·rosbag2·Foxglove·Python 경계만. 알고리즘은 rclcpp 비의존 헤더/라이브러리 + 얇은 노드 래퍼 | 시뮬레이터(`apps/sim`)와 게임 스택이 같은 C++ 판단·제어 코드를 공유 |
| P3 | Autoware | 메시지 패키지는 선택. 알고리즘 패키지 의존 없음 | win-64 빌드 없음 |
| P4 | 릴레이 | Windows 릴레이가 단일 ROS 노드(`ets2_relay`)로 XCDRv1 CDR을 직접 발행 | 중간 TCP/전송 프로세스 제거 |
| P5 | 프로세스 경계 | 자율주행 스택은 릴레이와 **별도 프로세스**. 공유메모리 소비자는 릴레이 하나(`Local\OT_State_Reader`, `Local\OT_Bundles_Reader` mutex로 단일 소유 강제) | 알고리즘 크래시와 게임 수집/복구를 분리 |
| P6 | HUD | 스택은 궤적을 `base_link`+센서 stamp로 내고, **릴레이**가 SDK 자세 이력으로 `world`로 바꿔 `Local\OT_Overlay` 공유메모리로 core에 넘긴다. core는 `main0/composition_out` 블릿 직전에 외부 깊이 범위 비교로 데칼을 그린다 | 단일 인스턴스 제어 pipe에 표시 데이터를 태우지 않음([legacy/24](legacy/24_hud_overlay_design.md)) |
| P7 | 후퇴 경로 | ROS 경로 실패 시 공유메모리 + C++ 단일 프로세스 + Foxglove SDK(P0 완료로 미사용) | 초기 위험 완화 |
| S1 | 조향 명령 | 프로필 상대 조향 유지 + 가상 EPS로 바퀴각을 조향 입력으로 변환 | `c_relatsteer`는 프로필 전역, 토크 텔레메트리 없음 |
| S2 | TF | `world→gt/base_link` 항상, `world→base_link`는 `gt_localization_tf`(기본 true)일 때 | localization 추가 시 false로 전환 |
| S3 | 안전·업데이트 대비 | 프로필 파서(`profile_supported`), 게임 업데이트 대비(EXE SHA 게이트), armed 안전 시험 완료([legacy/21](legacy/21_safety_checklist.md)) | EXE SHA 변경 시 core는 안전하게 SDK 전용으로 닫힘 |
| S4 | 외부 도구 버전·오프셋 | 게임 밖 읽기 전용 도구(`research/world_probe.py`, `GameRoute.cs` 등)는 게임 버전·해시가 달라도 거절하지 않고 패턴·값 검사로 다시 찾는다. **게임 안 `ot_core`의 해시 게이트(S3)는 유지한다.** core 내부 읽기도 항목별 값 검사로 실패 항목만 제외한다 | 사용자 결정 2026-11-30. core는 프로세스 내 후킹·패치를 하므로 오프셋 불일치 시 크래시 방지 |
| P8 | ROS 전송 | 모든 ROS 프로세스(런처 자식, `pixi run`, colcon gtest, `ros2 bag play`, replay)가 127.0.0.1 UDP만 쓴다(`bridge/config/fastdds.xml`, 소켓 버퍼 8 MiB, `ROS_AUTOMATIC_DISCOVERY_RANGE=SYSTEM_DEFAULT`, `FASTDDS_BUILTIN_TRANSPORTS=UDPv4`). Fast DDS 공유메모리는 쓰지 않는다 | 사용자 결정 2026-12-08("실제라면 라이다에서 udp로 센서 데이터가 올거니까 a + c"). Fast DDS 2.14의 Windows 공유메모리는 `ProgramData`의 파일로 디스크에 계속 쓰고 강제 종료 뒤에도 남음. 런처 자식은 S77, 나머지는 [45](45_project_health.md) |
| L1 | 라이선스 | 루트 Apache-2.0, `map_lane_provider`는 GPL-2.0 별도 프로세스 | [legacy/19 D5·D7](legacy/19_real_stack_interface_plan.md) |

## 유지하는 전제

| 항목 | 결정 |
| --- | --- |
| 게임·렌더러 | ETS2 1.62.3.3(2026-11-19 실행 파일), DX11 64-bit, snowymoon v2.5.15 프록시 공존 |
| 사용자 화면 | FHD 운전석 POV와 기본 미러 유지 |
| 차량·플랜트 | 센서 리그 기본 FH4 4x2 / Scania S 2016. ACC·LCC 플랜트 식별과 제어기는 Scania S 2016 6x2 태그리프트 기준([29](29_reference_truck_dynamics.md), [31](31_plant_parameters.md)) |
| 입력 API | 단일 소유권·200 ms 만료·수동 개입 해제·F11 패닉 |
| 상태 센서 | 영상 수집을 꺼도 IMU·휠·GNSS·GT 토픽 유지 |
| 설정·기록 | `bridge/config/bridge.local.json`, 차량 상태 기록 `bridge/recordings/`, 영상·라이다는 지정 폴더(Git 제외) |
| 장비 | Ryzen 7 3700X(8코어), RTX 3060 Ti 8 GiB, RAM 24 GiB([성능 참고](legacy/18_performance.md)) |

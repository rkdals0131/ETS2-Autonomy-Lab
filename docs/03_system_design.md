# 시스템 구조

2026-11-22 기준. 이날 바뀐 릴레이·주행 노드·도구 코드는 게임 시험 전입니다. 단계별 변경은 [Windows 네이티브 계획](20_windows_native_port_plan.md), 이전 구조는 [legacy/03](legacy/03_system_design.md)에 있습니다.

## 목표 구조

```text
ETS2 / Windows (게임 프로세스)
  ot_loader → ot_core
  ├─ SDK·물리 상태 → OT_State 링
  ├─ 독립 센서 pass → GPU pack → 공유 텍스처·fence + OT_Bundles
  ├─ 운전 명령 pipe → 상주 loader의 SDK 가상 3축
  └─ HUD 궤적 데칼 (main0/composition_out, 블릿 직전, overlay_decal.cpp)

ets2_relay (Windows, ROS 2 노드)
  ├─ StateSource → MotionSensors → 상태 CDR → GenericPublisher
  ├─ RenderCapture → GPU readback → 영상·라이다 CDR·JPEG → GenericPublisher
  ├─ 구독 수 → 수집 요구 / /ets2/capture 서비스
  ├─ /ets2/drive/* 구독·서비스 → core pipe
  └─ /ets2/hud/markers(road/*)·/ets2/overlay/path 구독 → SDK 자세 이력으로 world 변환 → 공유메모리 OT_Overlay

Fast DDS SHM (같은 PC)
  ├─ foxglove_bridge → Foxglove
  ├─ rosbag2 (MCAP)
  ├─ ets2_sensor_degradation: /ets2/* → /sensing/*
  ├─ 인지 노드 (Python, 같은 pixi 환경)
  └─ 자율주행 스택 프로세스 (C++): localization → planning → control
       → /ets2/drive/command, /ets2/overlay/path

Windows 지도 provider → 설치 지도 Road·현재 SDK 위치 → 차로 JSON (평가·baseline)
Windows 런처(pixi 환경) → Job Object로 릴레이·foxglove_bridge·provider·GT 노드·기록기(·스택) 소유
```

## 실행과 소유권

- 메타로더가 SDK 플러그인으로 상주하고 기능 DLL을 교체합니다. DLL의 lease는 한 클라이언트가 내부 읽기·리그·수집을 소유하게 하며, 소유자가 사라지면 5초 뒤 Tier 0으로 복귀합니다. F11은 lease를 취소합니다. lease 없는 mutating 명령은 거절합니다.
- 운전은 별도 단일 owner/arm epoch를 씁니다. 명령은 발행 프로세스의 steady 시각(Windows QPC)을 싣고, 릴레이 노드는 받을 때와 pipe로 보내기 직전에 나이를 재서 50 ms보다 오래된 명령을 버리고, 최신 명령에 수신 시각부터 센 200 ms 유효창을 부여합니다(전달 전에 슬롯에서 기다린 시간만큼 줄어듦). ACC는 페달, LCC는 조향을 소유하며 소유하지 않는 축의 사람 입력은 유지합니다. 소유 축의 수동 입력·pause·F11·연결 단절은 owner를 해제하고 자동으로 다시 arm하지 않습니다.
- 공유메모리 번들 reader는 한 프로세스만 소유합니다(`Local\OT_Bundles_Reader`). 릴레이가 그 하나이며, 다른 소비자는 ROS 토픽으로 받습니다.
- SDK 상태 링 `Local\OT_State`는 읽으면 소비되는 링이라 reader를 하나만 둡니다(`Local\OT_State_Reader`). 릴레이와 Python `StateReader`(`ot.cmd watch`, sysid 스크립트)가 같은 이름 있는 mutex를 잡고, 이미 잡혀 있으면 시작을 거절합니다.
- 게임 pipe는 단일 인스턴스이며 lease heartbeat·운전 명령 같은 제어 채널입니다. 표시용 궤적은 별도 공유메모리 블록(`Local\OT_Overlay`)으로 전달하고 pipe에는 태우지 않습니다.
- 런처는 Windows Job Object로 자신이 띄운 프로세스를 소유합니다. 정상 종료는 이름 있는 stop event(릴레이·GT 노드)와 CTRL_C(기록기)로 하고, 창 종료·오류 시 Job이 남은 프로세스를 정리합니다.
- 설정은 `bridge/config/bridge.local.json` 한 곳에서 읽고 센서 프리셋을 상대 경로로 참조합니다.

## 렌더와 전송

- 캡처 요청 하나를 다음 센서 선택 호출이 가져갑니다. 4뷰 구성에서는 선택된 네 pass의 실제 Present ID를 대조하고 완성된 묶음만 발행합니다. 구독 요구와 라이다 주기에 따라 필요한 뷰·출력을 선택합니다.
- private 센서는 유휴 뒤 수집 직전에 같은 뷰를 한 프레임 더 렌더하고, 바로 다음 프레임에서 수집합니다. 수집 직전 렌더 없이 요청 프레임만 렌더하면 나무·가로등이 사라집니다([lessons](history/lessons.md#센서-렌더-생략과-정적-물체-깜빡임)).
- 이미지는 공유 D3D11 텍스처에 pack합니다. 게임이 fence를 signal하고 릴레이가 별도 device에서 staging으로 복사해 읽습니다. 소비 완료 전 슬롯은 재사용하지 않고, 혼잡 시 오래된 묶음을 통째로 버립니다.
- 릴레이는 XCDRv1 little-endian 바이트를 직접 만듭니다. 영상·라이다는 best-effort, 상태는 reliable, 정적 구성은 transient-local입니다. Fast DDS SHM participant 세그먼트 128 MiB, 최대 메시지 8 MiB 설정(`bridge/config/fastdds.xml`)을 pixi activation이 모든 프로세스에 적용합니다(✔ 2026-10-12 P1 게임 시험에서 전체 점군 L_F·L_PL·L_PR 각각 약 10 Hz, [20](20_windows_native_port_plan.md)).
- pixi activation은 `ROS_DOMAIN_ID=42`와 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`도 모든 프로세스에 줍니다. colcon 시험(`ets2_relay`·`ets2_sensor_degradation`·`ets2_autonomy`)은 시험마다 61–71번 도메인을 따로 씁니다(각 패키지 `CMakeLists.txt`의 `ament_add_gtest(... ENV ...)`). 같은 PC에서 릴레이가 돌고 있어도 시험이 내는 `/ets2/drive/command`·`/ets2/overlay/path`가 그 릴레이에 닿지 않게 하기 위해서입니다. `ros_endpoint_test`는 도메인이 61이 아니면 실행하지 않고 실패합니다.
- 센서 계산은 ROS 직렬화·구독 수·소켓 상태를 참조하지 않습니다. `MotionSample`을 만든 뒤 전송 쪽이 구독된 측정만 직렬화합니다.

## 코드 경계

| 위치 | 책임 | 다음 변경 |
| --- | --- | --- |
| ot/native | SDK·물리 읽기, 리그, GPU pack·공유 자원, 운전 입력(상주 loader의 controls 파서 포함), HUD 궤적 데칼(`overlay_decal.*`, `Local\OT_Overlay`) | △ 데칼의 남은 게임 시험 T2·T3·T5·T6([24 §0](24_hud_overlay_design.md#0-구현-상태)) |
| ot/include | core·릴레이·Python IPC가 공유하는 슬롯 소유권·좌표·장착 원점 | |
| ot/native/pass_commands.* / render_sample.* | 렌더 자세·차량 관측, 불변 표본, 데칼이 쓰는 main0 카메라(`scene defattr`·`composition_out`·`blit_to_target` 표본) | |
| bridge/windows/vehicle_profile.*, state_source.*, motion_sensors.* | 바퀴 기하·프리셋, SDK 표본 읽기, IMU·휠 오도메트리·GNSS | |
| bridge/windows/render_capture.*, gpu_readback.* | 구독 → GPU 출력 요구, 공유 텍스처 소비, core에 overlay 켜기·끄기 요청 | |
| bridge/windows/state_messages.cpp / image_messages.cpp | 상태·영상의 CDR·JPEG 변환 | |
| bridge/windows/ros_endpoint.*, overlay_writer.hpp | rclcpp 노드: 발행, 구독→demand, `/ets2/capture`, 운전 서비스·명령 전달, `/ets2/hud/markers`(`road/*`)·`/ets2/overlay/path` 구독 → world 변환 → `Local\OT_Overlay` | |
| bridge/windows/main.cpp / relay_workers.hpp | 프로세스 소유권(lease·reader mutex), worker·큐, 1 Hz 상태 출력 | |
| bridge/windows/game_ipc.* | 명령 pipe와 공유메모리 슬롯 | |
| bridge/common/topics.hpp | 토픽 목록·QoS 분류·`msgs_version` | |
| bridge/config/ | DDS 프로필(`fastdds.xml`)·Foxglove 설정, 로컬 `bridge.local.json` | |
| ros2/src/ets2_msgs | 메시지·서비스 계약 | |
| ros2/src/ets2_relay | 릴레이 노드 빌드(ament)와 endpoint gtest | |
| ros2/src/ets2_sensor_degradation | `/ets2/*` → `/sensing/*` 잡음·지연·드롭 | |
| ros2/src/ets2_autonomy | GT 기반 주행 스택: `drive_speed`(ACC·LCC 생성 MPC, 크루즈 버튼 켜기, 방향지시등 차로 변경, GPS 경로 추종, 제한속도 상한), `planner`(BehaviorTree.CPP + 차선 변경 상태기계), `occupancy`(라이다 + GT 점유 격자), `hud`(HUD 궤적), `drive_hold` 안전 시험 발행기. 입력은 `/ets2/ground_truth/*` | 세계 모델 입력을 인지 결과로 교체([01 G3](01_requirements_and_decisions.md)) |
| bridge/map_lane_provider | 설치 지도 차로 JSON | 평가·baseline·HUD 시험 입력 |
| apps/launcher/launcher.py, bag_recording.py | Windows UI·Job Object·기록기 | |
| tests/ | 게임·ROS 없는 단위 테스트: MSVC(`pixi run test-portable`, `ot/`의 게임 없는 시험 포함)와 `tests/python`(`pixi run test-python`). `pixi run test`가 둘과 colcon gtest를 함께 돌림 | |
| research/ | 분석 도구·원본, provider용 .NET/TruckLib | |

## 수명과 구성

릴레이가 lease·Tier 1 물리 읽기·StateSource를 소유합니다. RenderCapture는 렌더 hook과 GPU stream만 소유하며 수집 중지·구독 해제 때 해제합니다. 영상 수집을 꺼도 상태 계산·적분은 계속됩니다.

`/ets2/sensors/config`의 `sensor_session`은 릴레이 실행 동안 유지됩니다. 중지·재시작은 새 오도메트리 원점·가상 GNSS 기준점을 만듭니다. 게임 시각 초기화·차량 구성 변경·F11은 명시적 재시작을 요구합니다.

`slots: []`는 카메라·라이다 없이 상태 센서만 실행합니다. 카메라 ID C_FN·C_FW·C_RL·C_RR과 라이다 ID L_F·L_PL·L_PR은 고정이며, 장착·기준 축은 차량 프리셋으로 바꿉니다. 센서 기본은 FH4입니다. [차량 보정](14_phase1_highway_sensors.md).

GPU 생성·readback은 DX11 API를 직접 사용합니다. DX12 이식 시 교체할 범위는 렌더 후킹·GPU 자원 경로이며 센서 측정·메시지는 유지합니다.

## 다음 모듈 경계

지금 있는 주행 경로는 GT 기반입니다([01 G3](01_requirements_and_decisions.md)). 런처 주행 보조 모드가 아래 노드를 함께 띄웁니다.

```text
지도 provider (--follow --game-route) → 차로·경로 JSON (path_file)
/ets2/ground_truth/{ego,trailer}/pose·traffic + /ets2/vehicle/*
  ├─ occupancy: + /ets2/lidar/*/points → /ets2/perception/{occupancy,obstacles,blocked_m}
  ├─ planner (10 Hz): 세계 모델 → 행동 트리 → 차선 변경 상태기계 → /ets2/planning/{behavior,turn_signal}
  └─ drive_speed (50 Hz): ACC MPC·LCC MPC → /ets2/drive/command → 릴레이 → core
       └→ /ets2/drive/{assist,plan,mpc_plan,lane} → hud → /ets2/hud/markers → 릴레이 → OT_Overlay
```

인지·위치 추정 노드는 아직 없습니다. 옮길 때는 planner·drive_speed·occupancy가 받는 GT 자세·교통을 위치 추정·인지 결과로 바꿉니다. 판단 계층은 세계 모델(`planning/world.hpp`)만 보므로 그 구조체를 채우는 쪽만 바꿉니다([32](32_behavior_planner.md)). 입력이 될 `/sensing/*`(`ets2_sensor_degradation`, 잡음·지연·드롭)는 빌드·시험되지만 지금은 실행하는 노드도 구독하는 노드도 없습니다.

`world`(SCS X,-Z)와 세션 원점의 `wheel_odom`은 별도 좌표계이므로 위치 추정 연결 때 변환을 명시합니다. 인지로 바꾼 입력의 GT(`/ets2/ground_truth/*`, `world→base_link`)는 센서 기반 결과와 비교할 기준으로 남깁니다. 제어 알고리즘을 바꿔도 DLL·릴레이 계약은 유지합니다.

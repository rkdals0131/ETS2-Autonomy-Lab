# 시스템 구조

2026-12-01 기준(`ot_core 0.66.0`, `ot_loader 0.48.0`, ETS2 1.62.3.3). 이전 WSL 구조는 [legacy/03](legacy/03_system_design.md), 포팅 경과는 [legacy/20](legacy/20_windows_native_port_plan.md)에 있습니다.

## 전체 데이터 흐름

```text
ETS2 1.62.3.3 / Windows (게임 프로세스)
  ot_loader (0.48.0, 상주) → ot_core (0.66.0, 핫스왑 가능)
  ├─ SDK·자차 물리·구동계·교통(AI+트레일러+주차)·세마포어(신호/차단기)
  │    → Local\OT_State 링 (ABI 2, 256 KiB 슬롯 × 8)
  ├─ 독립 센서 pass (선택, 기본 꺼짐) → GPU pack → 공유 텍스처 + Local\OT_Bundles
  ├─ 렌더 패스 동시 기록 (parallel_passes, 런처가 릴레이 시작 전에 활성화)
  ├─ 운전 명령 pipe (\\.\pipe\ot, 단일 인스턴스) → 상주 loader의 가상 축·깜빡이
  └─ HUD 궤적 데칼 (main0/composition_out 블릿 직전, Local\OT_Overlay)

ets2_relay (Windows C++, ROS 2 노드)
  ├─ StateSource → MotionSensors → 차량·GT·교통·신호 CDR → GenericPublisher
  ├─ RenderCapture → GPU readback → 영상·라이다 CDR·JPEG (구독 시에만)
  ├─ /ets2/drive/* 구독·서비스 → core pipe
  └─ /ets2/hud/road(road/*)·/ets2/overlay/path → world 변환 → Local\OT_Overlay

map_lane_provider (Windows C# .NET 10, GPL-2.0 별도 프로세스)
  ├─ 설치 지도(.mbd/.ppd) + 게임 메모리 GPS 경로(--game-route, 0x38 항목)
  └─ follow-lane.json (+ .left / .right / .scene / .route)
       : 차로 형상, lane_rank/lane_count, 신호·차단기 키, 차로 소멸, 톨게이트 칸, 교차로 출구

Fast DDS UDP 127.0.0.1 (ROS_DOMAIN_ID=42)
  ├─ foxglove_bridge (ws://127.0.0.1:8765) · rosbag2 (MCAP)
  └─ ets2_autonomy (C++ 주행 스택)
       ├─ planner (10 Hz): 세계 모델 → 행동 트리 / ONNX 전술 정책(그림자·지휘)
       │    → /ets2/planning/{behavior,turn_signal,stop}
       ├─ drive_speed (50 Hz): ACC·LCC 생성 MPC + 정지선 가상 선행차 + 차선 변경
       │    → /ets2/drive/command, /ets2/drive/{assist,lane,plan,mpc_plan}
       ├─ hud: 궤적·도로 표시 → /ets2/hud/road (노면), /ets2/hud/markers (Foxglove)
       └─ occupancy: 라이다+GT 점유 격자 (라이다 켤 때 활성)

오프라인 시뮬레이터·학습 (게임·ROS 비의존)
  ├─ apps/sim: planning/world.hpp + ACC·차선 변경·행동 트리 C++ 코드 재사용
  └─ apps/learn: PyTorch CPU(.venv), BC + 마스크 PPO → ONNX (계약 C2, docs/38)

Windows 런처 (apps/launcher/launcher.py, pixi 환경)
  └─ Job Object로 릴레이·Foxglove·provider·주행 스택·MCAP 기록기 소유, CPU 배치
```

## 실행과 소유권

- **상주 loader와 기능 DLL 분리**: `ot_loader`가 게임에 상주하고 `ot_core.dll`을 게임 실행 중 `unload/load`로 교체합니다. `ot_core`의 lease는 한 클라이언트가 Tier 1 읽기·수집을 소유하게 하며, 소유자가 사라지면 5초 뒤 Tier 0으로 복귀합니다. F11은 즉시 패닉 해제합니다.
- **운전 소유권과 안전 창**: 명령은 발행 프로세스의 QPC steady 시각을 싣고, 릴레이가 수신 시와 pipe 전달 직전에 나이를 재서 50 ms 초과 명령을 버립니다. 최신 명령에 200 ms 유효창을 부여하며, 수동 입력·일시정지·F11·연결 단절 시 즉시 해제하고 자동 재arm하지 않습니다.
- **단일 reader 잠금**: `Local\OT_State`(ABI 2, 256 KiB)는 `Local\OT_State_Reader` mutex, `Local\OT_Bundles`는 `Local\OT_Bundles_Reader` mutex로 단일 소비자만 허용합니다.
- **단일 제어 pipe 주의**: `\\.\pipe\ot`는 단일 인스턴스입니다. `parallel_passes` 초기 `.text` 스캔(~2.4초)과 훅 설치가 릴레이의 3초 하트비트를 막지 않도록, 런처가 **릴레이 시작 전에** `parallel_passes`를 먼저 켭니다. 표시 데이터는 별도 공유메모리(`Local\OT_Overlay`)를 씁니다.
- **DDS 격리**: 평상시는 `ROS_DOMAIN_ID=42`를 쓰고, colcon gtest는 61–74번 도메인을 별도로 써서 실행 중인 릴레이에 닿지 않게 합니다. 전송은 모든 프로세스가 127.0.0.1 UDP만 씁니다(`bridge/config/fastdds.xml`, 소켓 버퍼 8 MiB, `ROS_AUTOMATIC_DISCOVERY_RANGE=SYSTEM_DEFAULT`, `FASTDDS_BUILTIN_TRANSPORTS=UDPv4`). Fast DDS 2.14의 Windows 공유메모리는 `C:\ProgramData\eprosima\fastrtps_interprocess`의 파일로 디스크에 계속 쓰고 강제 종료 뒤에도 남아서, 2026-12-08부터 쓰지 않습니다(docs/45). 런처는 시작할 때 예전에 남은 공유메모리 파일을 정리합니다.

## 코드 경계

| 위치 | 책임 |
| --- | --- |
| `ot/native/` | `loader.cpp`(상주 입력·프로필 파서), `core.cpp`, `world_read.hpp`(AI 차량·트레일러·주차 차량·세마포어 읽기), `vehicle.cpp`, `render_probe.*`, `parallel_passes.*`, `overlay_decal.*` |
| `ot/include/` | core·릴레이·Python이 공유하는 IPC 레이아웃(`ipc_layout.hpp`), 좌표·장착 원점 |
| `bridge/windows/` | `ets2_relay` 구현: `state_source.*`, `motion_sensors.*`, `state_messages.cpp`, `render_capture.*`, `image_messages.cpp`, `ros_endpoint.*`, `overlay_writer.hpp` |
| `bridge/common/topics.hpp` | 토픽 목록·QoS·`msgs_version` |
| `bridge/map_lane_provider/` | 차로 추적(`Program.cs`), 게임 GPS 경로(`GameRoute.cs`), SD 경로(`SdMap.cs`, `RoutePlanner.cs`), 차로 그래프 내보내기(`LaneGraph.cs`), 세마포어 덤프(`SemaphoreDump.cs`) |
| `ros2/src/ets2_msgs/` | ROS 메시지·서비스 정의(`TrafficState`, `SemaphoreState`, `StopPoint`, `BehaviorStatus`, `AssistState` 등) |
| `ros2/src/ets2_autonomy/` | `drive_speed`(ACC·LCC MPC, 차선 변경, 정지선 제동), `planner`(행동 트리 + ONNX 전술 정책 추론), `hud`, `occupancy` |
| `ros2/src/ets2_sensor_degradation/` | `/ets2/*` → `/sensing/*` 잡음·지연·드롭(현재 미실행, G4 보류) |
| `apps/launcher/` | Windows UI, Job Object, 판단 스위치, MCAP 기록(`bag_recording.py`), CPU 배치(`cpu_layout.py`) |
| `apps/sim/`, `apps/learn/` | 게임 없는 시뮬레이터(C++/Python)와 이산 전술 정책 학습(BC/PPO → ONNX) |
| `tests/`, `research/` | 게임·ROS 없는 단위 테스트(`pixi run test`), 외부 읽기 전용 프로브(`world_probe.py`)·분석 도구 |

## 모듈 경계와 향후 인지 전환

현재 주행 스택의 입력은 게임 GT(`/ets2/ground_truth/*`, `map_lane_provider` 차로 JSON)입니다([01 G4](01_requirements_and_decisions.md)).

- `planner`는 `planning/world.hpp` 구조체만 읽고, `apps/sim`과 `planner_node.cpp`가 같은 `planning/policy_io.hpp`(관측·마스크)와 `planning/behavior.hpp`(행동 트리)를 공유합니다.
- 추후 인지·위치 추정 노드를 붙일 때는 `planning::World`와 제어기 입력을 채우는 어댑터만 `/sensing/*`·인지 출력으로 바꾸며, 기존 `/ets2/ground_truth/*`는 평가 기준으로 남깁니다.
- 센서 렌더(카메라 4뷰·깊이 라이다 3개)는 DX11 훅에 의존하므로, DX12 전환 시 교체 범위는 `ot/native/` 렌더 훅·GPU 자원 경로에 한정됩니다([legacy/14](legacy/14_phase1_highway_sensors.md), [legacy/25](legacy/25_sensor_stack_design.md)).

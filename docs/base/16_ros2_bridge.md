# ROS 2 토픽 계약

Windows 릴레이(`bridge/windows`)가 XCDRv1 메시지를 직접 발행한다. 상세 필드의 기준은 [ets2_msgs](../../ros2/src/ets2_msgs/msg)다.

## 릴레이 토픽

아래 경로는 `/ets2/` 기준이다. R은 reliable, BE는 best effort, TL은 transient local이다.

| 경로 | 메시지와 용도 | QoS |
|---|---|---|
| `vehicle/{state,actuation,powertrain}` | SDK 상태·속도, 입력·적용값, [구동계](../vehicle/30_can_like_signals.md) | R |
| `drive/state` | `DriveState` 제어권·epoch·sequence·arm·유효창·적용값 | R |
| `drive/command` | 릴레이가 구독하는 `DriveCommand` 정규화 3축 | BE depth 1 |
| `ground_truth/{ego,trailer}/pose` | 물리 자세 `PoseStamped`, 트레일러는 연결 시만 | R |
| `game/job_target` | [하차 자리·트레일러·HUD](../../research/job_target/README.md) 변경 즉시, 자세 500 ms | R TL |
| `ground_truth/{traffic,semaphores}` | [차량·신호·차단기](../game/34_game_traffic_state.md), 가까운 AI 48대의 경로·깜빡이·교차로 정보 | R |
| `imu/data_raw`, `gnss/fix` | 섀시 비력·각속도, 가상 WGS84 10 Hz | R |
| `wheels/{state,odometry}` | 바퀴 회전·조향·반지름·접지, 구름 적분(`wheel_odom`, TF 없음) | R |
| `sensors/config` | 세션·단위·모델·장착·기하 JSON | R TL |
| `camera/{camera}/{image_raw,depth/image_raw,camera_info}` | RGB8·32FC1·실제 투영 보정값. C_FN·C_FW·C_RL·C_RR | BE |
| `camera/{camera}/preview/{image/compressed,camera_info}` | 축소 JPEG와 보정값 | BE |
| `camera/{camera}/perception/{image_raw,camera_info}` | 인지용 축소 RGB와 보정값 | BE |
| `lidar/{name}/{points,preview/points}` | L_F·L_PL·L_PR의 PointCloud2, 미리보기는 수평 4빔마다 한 점 | BE |
| `ground_truth/{camera}/{objects,markers}` | 카메라별 3D 차량 GT | BE |
| `frame_info`, `frame_info/exposure` | 세션·렌더 프레임·노출 | BE |
| `/clock`, `/tf`, `/tf_static`, `/diagnostics` | 시뮬레이션 시각·좌표·진단 | R, R, R TL, R |

## 주행 스택 토픽 (`ets2_autonomy`)

| 토픽 | 발행 노드 | 타입·의미 |
| --- | --- | --- |
| `/ets2/planning/behavior` | `planner` | 행동 트리 상태·차선 변경 FSM·결정 문자열·정책 상태 `BehaviorStatus` |
| `/ets2/planning/turn_signal` | `planner` | 차선 변경 깜빡이 지시 `Int8` (−1 좌, 0 끔, +1 우, 교차로는 ±2) |
| `/ets2/planning/stop` | `planner` | 정지선 위치·이유(신호/차단기/목적지/양보/정지 표지판/장애물)·옆 차로 대응 `StopPoint` |
| `/ets2/planning/neural` | `planner` | 신경망의 계획 시각, 조향·가속과 궤적 응답(JSON String) |
| `/ets2/planning/neural_samples` | `planner` | 구독 시 발행하는 신경망의 후보(JSON String, best effort) |
| `/ets2/planning/policy` | `planner` | 전술 모델 선택 로그(JSON String) |
| `/ets2/drive/debug` | `drive_speed` | 실제 제어 경로와 요청(JSON String) |
| `/ets2/planning/activate` | `planner` | 수동 요금소 결제 누름 요청 수 `UInt32`(`drive_speed`가 `DriveCommand.activate_presses`로 넘김) |
| `/ets2/drive/assist` | `drive_speed` | ACC·LCC·선행차·차선 변경·정지 지점 상태 `AssistState` |
| `/ets2/drive/junction_wait` | `drive_speed` | 회전 판단이 만든 대기선 `StopPoint`(대기가 없으면 `s`가 NaN). 계획기가 정책의 장면에 넣는다 |
| `/ets2/drive/{lane,plan,mpc_plan}` | `drive_speed` | 추종 차로·계획 경로·MPC 예측 궤적 `Path` |
| `/ets2/planning/yard_path` | `drive_speed` | 야드 모드의 연결·나가기·주차 궤적 `Trajectory`(C5, reliable + transient_local, [42](../learning/42_trajectory_yard_sample_contracts.md)). 나가기는 `SOURCE_YARD_EXIT` |
| `/ets2/planning/yard_status` | `drive_speed` | 야드 상태·계획 결과·도착 JSON. `path`는 남은 경로를 막은 것, 기다리는 중인지, 새 경로를 계산 중인지, 멈출 곳까지의 거리다 |
| `/ets2/hud/{road,markers}` | `hud` | 릴레이용 도로 데칼과 Foxglove 표시 |
| `/ets2/overlay/{path,style}` | `hud` / 스택 | 게임 내 HUD 데칼용 `base_link` 궤적·스타일 |
| `/ets2/perception/{occupancy,obstacles,blocked_m}` | `occupancy` | 라이다+GT 점유 격자·장애물·전방 차단 거리(라이다 켤 때) |
| `/ets2/perception/occupancy_near` | `occupancy` | 차 주변의 촘촘한 점유 격자(구독자가 있을 때). 트레일러가 있으면 트레일러 뒤 20 m까지 포함한다 |

서비스: `/ets2/drive/control`(`ets2_msgs/srv/DriveControl`, arm/disarm/axes), `/ets2/capture`(`std_srvs/srv/SetBool`).

## TF·시계·복구

- [TF와 센서 시각](04_sensors_and_data.md)은 `paused_simulation_time_us`를 따른다. 동적 TF는 reliable이다.
- **운전 명령 시계**: `DriveCommand.sent_steady_ns`는 Windows QPC 기반 steady 시각이어야 합니다(C++ `std::chrono::steady_clock`, Python `time.perf_counter_ns()`; `time.monotonic` 금지). 릴레이는 50 ms보다 오래된 명령을 버립니다.
- **수집과 복구**: 카메라·라이다 출력은 실제 구독자가 있을 때만 렌더 훅·GPU 스트림을 켭니다. lease 만료(5초)나 F11은 Tier 0으로 복귀하며, 게임 세션 변경(세이브 로드 등) 시 릴레이가 코드 3으로 종료하고 런처가 자동 재연결합니다.
- **기록**: 런처의 **차량 상태 기록**은 카메라·라이다를 제외한 위 상태·GT·신호·판단·제어 토픽 전체(`apps/launcher/bag_recording.py`의 `STATE_TOPICS`)를 MCAP으로 저장합니다.

[실행과 데이터 흐름](../README.md)

# ROS 2 토픽 계약

Windows 릴레이(`bridge/windows`)가 XCDRv1 메시지를 직접 발행한다. 상세 필드의 기준은 [ets2_msgs](../../ros2/src/ets2_msgs/msg)다.

## 릴레이 발행 토픽

| 토픽 | 타입·의미 | QoS |
| --- | --- | --- |
| `/ets2/vehicle/state` | SDK 시각·속도·입력·벡터 상태 `VehicleState` | R |
| `/ets2/vehicle/actuation` | 운전자 입력·적용 조향/페달·기어 `ActuationState` | R |
| `/ets2/vehicle/powertrain` | 엔진·변속·제동 `PowertrainState`(SDK + Tier 1 구동계, [30](../vehicle/30_can_like_signals.md)) | R |
| `/ets2/drive/state` | owner·epoch·sequence·arm·유효창·적용값 `DriveState` | R |
| `/ets2/drive/command` | 역방향 normalized 3축 `DriveCommand`, `sent_steady_ns` 필수 (릴레이 구독) | BE depth 1 |
| `/ets2/ground_truth/ego/pose` | SDK 시각 자차 물리 자세 `PoseStamped` | R |
| `/ets2/ground_truth/trailer/pose` | 연결된 자차 트레일러 자세 `PoseStamped` (연결 시에만) | R |
| `/ets2/game/job_target` | 지금 일의 하차 자리 넷(쉬움·보통·어려움·단차)과 출발 자리, 고른 자리 `selected_target`, 회사 id, 일 트레일러(연결, 자세, 판정점), HUD 상태·받아들인 자리, 연결 상태·지지대·연결/분리 금지, 일의 플래그(`auto_park_used` 등)·`delivered_spot` `JobTarget`(Tier 1 메모리 읽기, 상태가 바뀌면 곧바로, 자세는 500 ms마다, [research/job_target](../../research/job_target/README.md), [42](../learning/42_trajectory_yard_sample_contracts.md) C6) | R + transient_local |
| `/ets2/ground_truth/traffic` | world 교통 GT `TrafficState`: AI 차량 + AI 트레일러 + 주차 차량/트레일러(`accel_mps2`, `towed_by`, `model`, `kind`, [34](../game/34_game_traffic_state.md)). 가까운 AI 48대의 앞길 `path_*`(앞 구간 8개: 도로 차로나 prefab 부분, in/out 지도 node 번호와 곡선 번호), 깜빡이 구간 `blinker_*`, 지날 교차 칸 `slot_*` | R |
| `/ets2/ground_truth/semaphores` | 주변 신호등·차단기 상태 및 신호 시간표 `SemaphoreState`(`prefab_uid`, `number`, `kind`, `state`, `time_remaining_s`, 주기·오프셋, [34](../game/34_game_traffic_state.md)) | R |
| `/ets2/imu/data_raw` | 섀시 고정 IMU, specific force·각속도 | R |
| `/ets2/wheels/state` | 바퀴 index·rad/s·실제 조향 rad·반지름·접지 `WheelState` | R |
| `/ets2/wheels/odometry` | 바퀴 구름 적분 `Odometry`(`wheel_odom` 기준, TF 미발행) | R |
| `/ets2/gnss/fix` | 가상 WGS84 `NavSatFix`, 10 Hz | R |
| `/ets2/sensors/config` | 세션 ID·단위·모델·장착·차량 기하 JSON `String` | R TL |
| `/ets2/camera/{C_FN,C_FW,C_RL,C_RR}/image_raw` | RGB8 `Image` (구독 시) | BE |
| `/ets2/camera/{camera}/depth/image_raw` | 미터 광축 깊이 32FC1 `Image` (구독 시) | BE |
| `/ets2/camera/{camera}/camera_info` | 실제 projection·viewport 기반 `CameraInfo` | BE |
| `/ets2/camera/{camera}/preview/image/compressed` | 절반 크기 JPEG, 기본 10 Hz | BE |
| `/ets2/camera/{camera}/preview/camera_info` | JPEG 크기의 `CameraInfo` | BE |
| `/ets2/camera/{camera}/perception/{image_raw,camera_info}` | 절반 크기 RGB8 인지용 | BE |
| `/ets2/lidar/{L_F,L_PL,L_PR}/points` | XYZ·range·status·소스 `PointCloud2`, 10 Hz | BE |
| `/ets2/lidar/{name}/preview/points` | 표시용, 수평 빔 4개마다 1개, 10 Hz | BE |
| `/ets2/ground_truth/{camera}/{objects,markers}` | 카메라별 차량 3D GT `Detection3DArray` / `MarkerArray` | BE |
| `/ets2/frame_info`, `/ets2/frame_info/exposure` | 세션·`render_frame_id`·센서 대응, 노출 gain | BE |
| `/clock`, `/tf`, `/tf_static`, `/diagnostics` | 시뮬레이션 시각·좌표·진단 | R, R, R TL, R |

## 주행 스택 토픽 (`ets2_autonomy`)

| 토픽 | 발행 노드 | 타입·의미 |
| --- | --- | --- |
| `/ets2/planning/behavior` | `planner` | 행동 트리 상태·차선 변경 FSM·결정 문자열·정책 상태 `BehaviorStatus` |
| `/ets2/planning/turn_signal` | `planner` | 차선 변경 깜빡이 지시 `Int8` (−1 좌, 0 끔, +1 우, 교차로는 ±2) |
| `/ets2/planning/stop` | `planner` | 정지선 위치·이유(신호/차단기/목적지/양보/정지 표지판/장애물)·옆 차로 대응 `StopPoint` |
| `/ets2/planning/mppi` | `planner` | 계획 시각, 조향·가속과 궤적 응답(JSON String) |
| `/ets2/planning/mppi_samples` | `planner` | 구독 시 발행하는 후보(JSON String, best effort) |
| `/ets2/planning/policy` | `planner` | 전술 모델 선택 로그(JSON String) |
| `/ets2/drive/debug` | `drive_speed` | 실제 제어 경로와 요청(JSON String) |
| `/ets2/planning/activate` | `planner` | 수동 요금소 결제 누름 요청 수 `UInt32`(`drive_speed`가 `DriveCommand.activate_presses`로 넘김) |
| `/ets2/drive/assist` | `drive_speed` | ACC·LCC·선행차·차선 변경·정지 지점 상태 `AssistState` |
| `/ets2/drive/{lane,plan,mpc_plan}` | `drive_speed` | 추종 차로·계획 경로·MPC 예측 궤적 `Path` |
| `/ets2/planning/yard_path` | `drive_speed` | 야드 모드의 연결·나가기·주차 궤적 `Trajectory`(C5, reliable + transient_local, [42](../learning/42_trajectory_yard_sample_contracts.md)). 나가기는 `SOURCE_YARD_EXIT` |
| `/ets2/planning/yard_status` | `drive_speed` | 야드 세션 상태 JSON `String`: 상태·작업·이유, 계획 결과(`plan.why`에 "start in collision"·"goal in collision" 등), `drive`(켬, 도는 중, 라이브러리와 판, 차로 위, 야드 안, 도착) |
| `/ets2/hud/road` | `hud` | 도로 데칼(`road/*`만) `MarkerArray`, 릴레이가 구독 |
| `/ets2/hud/markers` | `hud` | Foxglove 표시 `MarkerArray`(`road/*`·`scene/*`·`debug/*`), 구독자가 있을 때만 만듦 |
| `/ets2/overlay/{path,style}` | `hud` / 스택 | 게임 내 HUD 데칼용 `base_link` 궤적·스타일 |
| `/ets2/perception/{occupancy,obstacles,blocked_m}` | `occupancy` | 라이다+GT 점유 격자·장애물·전방 차단 거리(라이다 켤 때) |

서비스: `/ets2/drive/control`(`ets2_msgs/srv/DriveControl`, arm/disarm/axes), `/ets2/capture`(`std_srvs/srv/SetBool`).

## TF·시계·복구

- **TF**: `base_link → cabin → sensors`, `base_link → imu_link / gnss_link`, `world → gt/base_link`(항상), `world → base_link`(`gt_localization_tf`일 때). 동적 TF는 SDK 프레임마다 상태 경로에서 reliable로 발행합니다.
- **시계**: `/clock`과 센서·상태 stamp는 `paused_simulation_time_us`입니다. pause 동안 `/clock`은 정지하고 상태 전송은 유지됩니다.
- **운전 명령 시계**: `DriveCommand.sent_steady_ns`는 Windows QPC 기반 steady 시각이어야 합니다(C++ `std::chrono::steady_clock`, Python `time.perf_counter_ns()`; `time.monotonic` 금지). 릴레이는 50 ms보다 오래된 명령을 버립니다.
- **수집과 복구**: 카메라·라이다 출력은 실제 구독자가 있을 때만 렌더 훅·GPU 스트림을 켭니다. lease 만료(5초)나 F11은 Tier 0으로 복귀하며, 게임 세션 변경(세이브 로드 등) 시 릴레이가 코드 3으로 종료하고 런처가 자동 재연결합니다.
- **기록**: 런처의 **차량 상태 기록**은 카메라·라이다를 제외한 위 상태·GT·신호·판단·제어 토픽 전체(`apps/launcher/bag_recording.py`의 `STATE_TOPICS`)를 MCAP으로 저장합니다.

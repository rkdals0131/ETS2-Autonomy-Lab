# 41. 게임 GT 전체 목록: 트레일러 연결부터 주차까지

2026-12-01에 만든 목록입니다. 사용자가 규칙 기반이 끝났다는 기준을 "e2e로 트레일러 장착부터 주차까지 전부 다 될 때"로 정했고, 그래서 게임에서 얻을 수 있는 GT를 모두 받아오기로 했습니다([35](35_remaining_work_plan.md)의 "정해진 것 (2026-12-01)"). 조사는 서브에이전트 S15가 읽기만 하며 했습니다(게임은 켜지 않음, Ghidra는 읽기 전용 참조 질의만). 사용자가 붙여 넣은 외부 검토의 주장 다섯 가지도 같은 조사에서 확인했습니다(아래 "외부 검토 주장 확인").

조사에서 새로 확인한 것(모두 게임 없이):
- 1.62.3.3 실행 파일(디스크)의 유닛 속성 표에서 `player_job`·`player`의 칸 이름과 오프셋.
- 사용자 프로필 `controls.sii`의 `semantical.*` mix 목록, `config.cfg`의 게임 설정 cvar.
- 설치된 게임 아카이브의 prefab 서술자 5,631개(회사 자리, 곡선, trigger).
- 최근 세이브 14개의 칸 이름(진행 중인 일이 있는 세이브는 없었음).

관련 문서: [34](34_game_traffic_state.md)(교통·신호 GT), [04](04_sensors_and_data.md), [16](16_ros2_bridge.md), [37](37_lane_graph_file.md), [39](39_junction_conflicts.md).

## 표기

- 상태: **T** 토픽으로 나감(토픽·칸) / **F** 파일로 나감(provider 파일, 토픽 아님) / **R** 읽지만 토픽·파일에 안 나감 / **K** 출처(위치)는 알지만 안 읽음 / **?** 모름 / **X** 얻을 수 없음
- 1.62.3.3: **✔** 게임에서 확인 / **정적✔** 실행 파일·지도 파일·세이브로만 확인 / **△** 미확인
- 단계: ① 지금의 목적지 주행을 튼튼하게, ② 회사 진입과 주차, ③ 트레일러 연결, ④ 주유·휴식·페리 등
- 크기 S·M·L. "loader 바꿈"은 게임을 껐다 켜야 설치됩니다. "core만"은 게임을 켠 채 교체할 수 있습니다.

## A. 자차

| # | 무엇 | 출처 | 상태 | 1.62.3.3 | 얻는 방법·크기·위험 | 단계 |
|---|---|---|---|---|---|---|
| A1 | 위치·자세(물리) | Tier 1 물리 자세(`schema vehicle_physics`) | T `/ets2/ground_truth/ego/pose`, TF `world→gt/base_link` | ✔ | — | ①②③ |
| A2 | SDK 위치 | `truck.world.placement` | R(provider가 파이프로 읽음) | ✔ | — | ① |
| A3 | 속도·각속도·가속도 | SDK `truck.speed`, `truck.local.velocity.*`, `truck.local.acceleration.linear` | T `VehicleState`(speed_mps, velocity_base_mps, angular_velocity_base_radps, acceleration_base_mps2), `/ets2/imu/data_raw` | ✔ | 각가속도 `truck.local.acceleration.angular`는 R. S | ① |
| A4 | 바퀴 | SDK `truck.wheel.*` | T `WheelState`(index, angular_velocity, steering_angle, radius, on_ground). R: `suspension.deflection`, `rotation`, `substance`(노면 종류), `lift` | ✔(T 칸) | 릴레이·메시지 S | ①②③ |
| A5 | 조향·페달 입력과 적용값 | SDK `input.*`, `effective.*` | T `ActuationState`, `VehicleState`, `DriveState` | ✔ | — | ①②③ |
| A6 | 기어(후진 포함) | SDK `engine.gear`, `displayed.gear` | T `ActuationState.engine_gear`·`displayed_gear`(음수 후진) | 전진 ✔, 후진 값 △ | — | ②③ |
| A7 | 변속 방식 | SDK 구성 `controls`의 `shifter.type` | R(파이프 `configs`) | 1.61 ✔(docs/30), 1.62 △ | 토픽 S. 후진 입력 방식을 정하는 값 | ②③ |
| A8 | 엔진·전기 켜짐 | `truck.engine.enabled`, `truck.electric.enabled` | R | 등록 ✔, 값 △ | S | ③④ |
| A9 | 연료·AdBlue | `truck.fuel.amount`, `adblue`, `fuel.consumption.average`, `fuel.range` | T `PowertrainState.fuel_l`·`adblue_l`·`fuel_consumption_average_lpkm`. R `fuel.range`. K `fuel.warning`, `adblue.warning`, `adblue.consumption.average`(core 미등록) | ✔(T) | core 채널 추가 S(core만) | ④ |
| A10 | 구동계 내부 | Tier 1 drivetrain | T `PowertrainState`(엔진·출력 토크, 기어비, 리타더·엔진브레이크 비율, 바퀴 브레이크 토크) | ✔ | — | ① |
| A11 | 손상·마모 | SDK `truck.wear.engine/transmission/cabin/chassis/wheels`, `trailer.wear.body/chassis/wheels` | K(SDK에 있음, core 미등록) | △ | core 등록 S(core만) + 메시지 S. 충돌 기록에 씀 | ①④ |
| A12 | 화물 손상 | `trailer.0.cargo.damage`(R), `job.cargo.damage`(K) | R/K | 등록 ✔, 값 △ | S | ①② |
| A13 | 등화 | `truck.light.parking/beam.low/beam.high/brake/reverse`, `truck.hazard.warning`(R). `truck.light.lblinker/rblinker`(실제 램프), `aux.*`, `beacon`(K) | R/K | 등록 ✔, 값 △ | S. 등화 입력(G8)의 피드백 | ①② |
| A14 | 깜빡이 레버 | `truck.lblinker`/`rblinker` | T `PowertrainState.turn_signal_left/right`, `AssistState.turn_signal_by` | ✔ | — | ①② |
| A15 | 크루즈 | `truck.cruise_control` | T `PowertrainState.cruise_control_mps` | ✔ | — | ① |
| A16 | 주차 브레이크 | `truck.brake.parking` | T `PowertrainState.parking_brake` | ✔ | — | ②③ |
| A17 | 리타더·엔진브레이크 | SDK + Tier 1 | T `PowertrainState.retarder_step`·`engine_brake_active`·`retarder_level`·`engine_brake_level` | ✔ | — | ① |
| A18 | 공기압·브레이크 온도 | SDK | T `air_pressure_psi`, `brake_temperature_c`. R `air.pressure.warning/emergency` | ✔ | — | ① |
| A19 | 들어 올린 축 | `truck.lift_axle` | T `lift_axle_raised`. K `lift_axle.indicator`, `truck.trailer.lift_axle(.indicator)`, `wheel.lift.offset` | ✔ | S | ②③ |
| A20 | 차동 잠금·와이퍼·주행거리계 | `differential_lock`, `wipers`, `odometer` | R | 등록 ✔ | S. 와이퍼는 비의 간접 근거(레인 센서) | ① |
| A21 | 차량 기하 | SDK 트럭 구성(바퀴 위치·조향·구동·리프트, cabin/head/hook position) | T `/ets2/sensors/config`의 `vehicle.wheels`. R `hook.position`(5륜, core `truck_config` 파이프) | ✔(바퀴) | 릴레이 S | ②③ |
| A22 | 트레일러 연결 여부 | `trailer.0.connected` | R. 토픽에는 연결일 때만 트레일러 자세가 나오는 것으로 간접 | 등록 ✔ | Bool 칸 S | ③ |
| A23 | 트레일러 자세 | `trailer.0.world.placement` | T `/ets2/ground_truth/trailer/pose`(yaw만, 연결일 때만) | ✔ | 피치·롤, 미연결 때도 내기 S | ①②③ |
| A24 | 꺾임각 | A1과 A23에서 계산 | 소비자가 계산(drive_speed) | ✔ | — | ②③ |
| A25 | 트레일러 속도·가속도·바퀴 | `trailer.0.velocity.*`, `acceleration.linear`, `wheel.*` | R. 트레일러 바퀴 브레이크 토크는 T `PowertrainState.trailer_wheel_brake_torque_nm` | 등록 ✔ | S | ② |
| A26 | 트레일러 구성(킹핀 위치, 바퀴, 차체) | SDK 구성 `trailer.0`(`hook_position`, 바퀴 offset, `body.type`, `chain.type`) | R(파이프 `configs`) | 1.61 ✔(docs/30), 1.62 △ | 토픽 S | ②③ |
| A27 | 여러 트레일러(더블·B-더블) | `trailer.1`–`trailer.9` 채널·구성 | K(core는 `trailer.0`만 등록) | △ | core S | ②③ |
| A28 | 일시정지·게임 시각 | SDK paused, `game.time` | T `VehicleState.paused`. R `game.time`(이벤트 문맥에만 실림) | paused ✔, game.time △(core 0.67.0) | 토픽 S | ①④ |
| A29 | 지도 축척 | `local.scale` | K | △ | core S | ④ |

## B. 일(job)

| # | 무엇 | 출처 | 상태 | 1.62.3.3 | 얻는 방법·크기·위험 | 단계 |
|---|---|---|---|---|---|---|
| B1 | 일 정보 | SDK 구성 `job`: cargo(id), cargo.mass, source/destination city·company(id), income, delivery.time, planned_distance.km, cargo.loaded, job.market, is.special.job | R(core `configs`, 파이프. provider `--plan-route`가 파이프로 읽어 회사까지 경로를 냄) | △(일이 있는 상태로 본 적 없음) | latched 토픽 S | ②③④ |
| B2 | 일 완료·취소 | gameplay `job.delivered`(revenue, earned.xp, cargo.damage, distance.km, delivery.time, auto.park.used, auto.load.used), `job.cancelled` | T `/ets2/game/events`(코드) | △(설치만) | — | ② |
| B3 | **배정된 하차 자리** | 메모리 `player_job` 유닛: `target_placement` +0x68, `target_placement_medium` +0x88, `target_placement_hard` +0xA8, `target_placement_rigid` +0xC8, `selected_target` +0xEC(u32), `source_placement` +0xF0, `company_truck` +0x58, `company_trailer` +0x60, `time_lower_limit` +0x110, `time_upper_limit` +0x114, `job_distance` +0x118, `fuel_consumed` +0x11C, `total_fines` +0x128, `is_trailer_loaded` +0x13C (위치 하나 0x20바이트) | K(오프셋은 정적으로 앎). 인스턴스로 가는 길은 모름 | 정적✔(실행 파일의 속성 표 RVA 0x2DC9EC8–0x2DCA1B0) | M: `player` 유닛(아래 B5)을 찾는 길이 필요. `player.current_job` +0x28이 이 유닛. 표는 이름으로 찾으므로 업데이트 뒤 다시 찾기 쉬움. 위험은 중간(인스턴스 포인터를 못 찾을 수 있음) | ② |
| B3+ | **배정된 하차 자리와 일 트레일러(2026-12-04)** | core 0.70.0 `job_target`: economy `[exe+0x30AA900]`(실행 파일의 두 코드 자리에서 찾음) → player → `current_job`의 자리 넷·출발 자리·`selected_target`·회사 sort name·기한, 일 트레일러 actor `[[exe+0x3714FB0]+0x31B0]+0xC8`의 PhysX 자세·연결·판정점(`[actor+0x2C]`) | T `/ets2/game/job_target`(`JobTarget`, 바뀔 때만, Tier 1) | 정적✔, 가짜 메모리 일곱 장면에서 `job_probe.py`와 같은 값✔, 게임 △(2026-12-04 설치, 게임에서 아직 안 돎) | 설치는 core만 교체(loader 0.50.1 그대로) + `ros2/install` 다시 빌드(ets2_msgs 0.9.0). 게임 확인 절차는 [research/job_target](../research/job_target/README.md) 6절 1–5단계 | ②③ |
| B3a | **주차 판정·배달·연결 기준**(2026-12-04) | 정적 분석(S41): 주차 0x5FE770(마지막 트레일러 뒤 끝 수평 1.2 m, 모든 트레일러 10°, 같은 방향만), 배달 0x92C160 분기(회사 트레일러는 자리 안에서 분리가 끝날 때), 연결 0x62D500·0x62D7F0·0x967A90(수평 1.0 m, 108°, 1 km/h) | 값으로 스택 매개변수에 씀 | 정적✔, 게임 △([research/job_target](../research/job_target/README.md) 9.8) | 난이도별 허용치 없음 | ② |
| B3b | HUD 활성 종류(선택 화면 0xE, 도우미 자동 주차 0xD), 연결 상태(3→4→5), 배달 HUD 상태, `auto.park.used`(job+0x131) | 메모리(S41이 주소를 찾음, `job_probe.py --watch`의 `delivery_state`) | ✔ 뽑음(2026-12-04, S46, core 0.71.0 → `JobTarget` ets2_msgs 0.10.0, 커밋 전): `hud_activation`·`hud_job_state`·`hud_parked_spot`, `parking_marker`(+RGBA), `coupling_state`·`legs_fraction`·`attach_disabled`·`detach_disabled`, `trailer_attached`, `auto_load_used`·`auto_park_used`·`auto_park_not_placed`·`delivered_spot`, 무리마다 `*_read`. 100 ms마다 읽고 상태가 바뀌면 곧바로 냄(자세·지지대는 500 ms). 회사 트레일러 일에서는 `hud_job_state`가 움직이지 않음(정적, 그 경로에서는 얻을 수 없음). 선택 화면이 열려 있는지는 뽑지 않음(활성 14와 Enter 뒤 `selected_target`으로 대신). 스택 연결 ✔(S48, `cfd26a9`: 야드 세션이 건너뛰기·연결·분리·분리 전 녹색·배달 판단에 씀, 상태 JSON `judged`). 뜻은 모두 정적 분석, 게임 △ | 정적✔, 게임 △ | `auto.park.used`는 SDK `job.delivered` 속성으로도 옴 | ②③ |
| B3c | 선택 화면 표시점(회사 prefab 자세 ∘ .pmg locator `comp_off`) | 지도 prefab 모델 | ✔ 뽑음(2026-12-04, S45): C6 `marker`. `comp_off`가 있는 모델은 `ika_01_fr` 하나(9곳, 모델에서 꺼낸 값), 나머지 798곳은 회사 item 위치(locator가 없으면 오프셋 0이라는 정적 분석, △). 입구 있는 755곳 모두 윤곽 안, 가장 가까운 입구까지 중앙값 6.5 m | 구조✔, 좌표✔, 게임 △ | 야드 trigger·`company_point`와 다른 점 | ② |
| B4 | 하차 자리 후보(지도) | 지도 `Company` item의 SpawnPoints(Load/Unload, 난이도 Easy/Medium/Hard, 트레일러 길이 14–28 m, 트레일러 종류), prefab 서술자 SpawnPoints(`UnloadEasy`=2, `UnloadMedium`=19, `UnloadHard`=20, `UnloadRigid`=21, `CompanyUnload`=23, 위치·회전) | K(provider SD 캐시는 회사·도시·prefab uid·node 위치만) | 정적✔(클래스와 enum. 값은 안 봄) | M: provider 덤프와 event. 위험 낮음 | ② |
| B5 | 연결할 트레일러의 위치 | (a) SDK `trailer.0.world.placement`: 분리된 소유 트레일러는 실시간으로 나옴 ✔(2026-12-01 S26, [29](29_reference_truck_dynamics.md)의 "저속 페달과 연결"). 일을 받은 직후 처음 연결하기 전의 일 트레일러도 나오는지 △ (b) 메모리 `player` 유닛 `assigned_trailer` +0x360, `trailer_placement` +0x368, `assigned_trailer_connected` +0x3B0(저장 때만 갱신될 수 있음), 트레일러 물리 actor (c) 지도 company SpawnPoints `Trailer`=1, `TrailerSpawn`=24, `LongTrailer`=25와 `job_offer_data.trailer_place`(세이브에 칸 있음) | ?(a), K(b·c) | 정적✔(b 오프셋, c 칸 이름) | (a) 게임 측정 S → 되면 가장 쌈. (b) M. (c) 자리 번호와 서술자 순서의 대응 △ | ③ |
| B6 | 일 선택 상태·제안 목록 | `player.selected_job` +0x40, `company.job_offer[]`(`job_offer_data`: target, cargo, trailer_definition, trailer_variant, trailer_place, urgency, expiration) | K | 정적✔(세이브·실행 파일 표) | M | ③(일 선택을 자동화할 때) |
| B7 | 마감·남은 시간 | SDK job `delivery.time`(게임 분) + `game.time`, `player_job.time_*_limit` | R/K | △ | S | ② |
| B8 | 화물 적재 여부 | SDK job `cargo.loaded`, `player_job.is_trailer_loaded` | R/K | △ | S | ③ |
| B9 | 운전 시간·수면 | `player.driving_time` +0x50, `last_sleep_time` +0x54, `time_since_mandatory_break` +0x58, `on_break_time` +0x5C; SDK `rest.stop`, `mandatory.break` | K | 정적✔ | SDK 쪽 core S | ④ |

## C. 길 안내

| # | 무엇 | 출처 | 상태 | 1.62.3.3 | 얻는 방법·크기·위험 | 단계 |
|---|---|---|---|---|---|---|
| C1 | 게임 GPS 경로 | 메모리 gps_manager → route task(ETS2LA 패턴, 항목 0x38) | F provider `follow-lane.route.json`(items, polyline, goal, game_distance/time) | ✔ | 토픽 S(기록에 남기려면) | ① |
| C2 | 경로가 바뀌는 시점 | route task 머리 변화 → `revision` | F `route-history.jsonl`(2026-12-01) | ✔(revision), history는 새 코드 | 토픽 S. △ 같은 배열·크기로 고쳐 쓰면 못 알아챔 | ① |
| C3 | 남은 거리·시간 | SDK `truck.navigation.distance`/`time` | R | 등록 ✔(1.61에서 경로와 대조 ✔) | S | ①② |
| C4 | 목적지 점 | route.json `goal` | F | ✔ | 일이 있을 때 goal이 배정 자리(B3)인지 △ | ①② |
| C5 | 차로 단위 안내 | route advisor 차로 화살표(`lane_routing_task`) | ?(이름만 앎) | △ | M | ① |
| C6 | 경유지 | 세이브 `gps_waypoint_storage`(메모리 위치 모름) | ? | 정적✔(세이브) | M | ① |
| C7 | SD 지도 자체 경로 | provider `--plan-route` | F | ✔(오프라인) | — | ① |

## D. 지도(고정된 것)

| # | 무엇 | 출처 | 상태 | 1.62.3.3 | 얻는 방법·크기·위험 | 단계 |
|---|---|---|---|---|---|---|
| D1 | 도로·prefab·차로 | 지도 파일(TruckLib) | F 차로 파일(points, lane_rank, lane_count, lanes, lane_end) → T `/ets2/drive/lane` | ✔ | — | ① |
| D2 | 제한속도(지금, 앞쪽) | SDK 지금 값. 지도 표지판 규칙, `speed_limits.sii`, TrafficArea, 곡선 TrafficRule | T `PowertrainState.speed_limit_mps`; F `speed_limit` event | ✔(셋째 주행 예고) | — | ① |
| D3 | 정지·양보 표지판 | 지도 표지판 item | F `junction.stop_sign/give_way_sign` | 오프라인 ✔, 게임 정지 △ | — | ① |
| D4 | 정지선·충돌 지점·우선권·회전 깜빡이 | ppd Intersections, PriorityModifier, Blinker, TrafficRule | F `junction`·`conflict` | ✔(셋째 주행 양보) | — | ① |
| D5 | 신호·차단기 위치와 키 | ppd Semaphores + profile | F `traffic_light`·`toll_gate`(prefab, semaphore, s_locator) | ✔ | — | ① |
| D6 | 요금소 칸 | ppd 곡선·세마포어 | F 차로 파일 요금소 칸 | 오프라인 ✔, 트럭의 자동 칸 사용 △ | — | ① |
| D7 | **플레이어에게 막힌 길** | 지도 `Buildings` item 중 scheme이 `player_limiter: true`(1.62.3.3: scheme18 "dead end", scheme29 "invisible wall", scheme30 "direction blocker") | F(S13이 작업 트리에 넣는 중: `PlayerLimiters.cs`, `through_closed`, `player_blocked`) | 지도 ✔, 셋째 주행 충돌 위치와 맞음(오프라인) | — (아래 별도 절) | ① |
| D8 | 도로·prefab·node·곡선 플래그 | Road `GpsAvoid`·`Secret`·`AiVehicles`·`IsCityRoad`; Prefab `IsTunnel`·`IsStateBorder`·`IsFerryEntrance`·`Secret`; Node `FwdTruck/Bus/Car`·`BwdTruck/Bus/Car`·`PlayerVehicleTypeChange`·`IsCountryBorder`; 곡선 `AllowedVehicles`(PlayerOnly/Small/Large/All)·`LowProbability` | K(provider는 소형차 전용 곡선과 페리만 씀) | 정적✔(클래스) | S | ① |
| D9 | 고정 물체의 충돌 형상(벽·기둥·차단물) | 지도 `Model`·`Buildings` item(`Collision` 플래그), prefab 모델(.pmg 렌더, .pmc 충돌) | K(.pmc 파서 없음. TruckLib.Models 0.4.2는 Model·Piece·Triangle·Locator만) | △ | L. 라이다 점유(`/ets2/perception/*`)가 당장의 대안 | ② |
| D10 | 회사 부지 | `Company` item(회사·도시·prefab, SpawnPoints), ppd SpawnPoints `CompanyPoint`=13, ppd `MapPoints`(UI 지도 윤곽: RoadSize·RoadOffset·이웃), `TriggerPoints`(Action, Range, ManualActivation) | F provider `--export-yard`(야드 파일 C6, [42](42_trajectory_yard_sample_contracts.md)), `--export-yard-catalog`(S33, 2026-12-04) | 정적✔: 회사 item 807, 입구 찾음 755곳(못 찾은 52곳: 서술자에 마당이 없는 custom depot 15, 바닥 다각형이 None 색 14, 바닥 다각형 없음 10, 후보가 윤곽에서 멂 11, 도로에 이어지지 않은 node 2), 내비 곡선 있는 회사 57곳. 게임 안 확인 △ | — | ②③ |
| D11 | 부지 출입문 | 지도 `Gate` item(model, Type TriggerActivated/AlwaysOpen/AlwaysClosed, ActivationPoints), prefab 모델의 문; 메모리 세마포어 actor(종류 7, prefab uid 0) | 상태 T `SemaphoreState`(kind 2, prefab_uid 0). 지도는 F: 회사 윤곽 30 m 안의 Gate item 70개가 야드 파일 `gates`에 들어감(S33, 계획에는 아직 안 씀) | 닫힘 6개 ✔. 지도 Gate와 짝짓기는 실패(그 구역에 Gate item 없음) | M | ② |
| D12 | 주유소·정비소·휴게소·호텔·주차장·계량소 | ppd SpawnPoints `GasStation`=3, `ServiceStation`=4, `TruckStop`=5, `WeighStation`=6, `Hotel`=8, `Parking`=10, `WeighStationCat`=22; 지도 `FuelPump`·`Service`(ServiceType) item; `Trigger` item, ppd TriggerPoints | K | 정적✔(클래스) | M | ④ |
| D13 | 차고·판매점 | `Garage` item(TrailerSpawnPoints, BuyPoint) | K | 정적✔ | S | ④ |
| D14 | 페리·기차 | `Ferry` item(Port, 기차 여부, UnloadOffset, prefab), Prefab `IsFerryEntrance` | F 차로 `end_reason: ferry`, 경로 `gap` | 1.61 ✔(gap) | M | ④ |
| D15 | 건널목 | ppd barrier semaphore(profile `id_map`) | F `toll_gate` event; 상태 T | 지도 ✔, 번호 규칙 △ | — | ① |
| D16 | 교통 구역 규칙 | `TrafficArea`(Rule) | F(제한속도 모델에 씀) | ✔ | — | ① |
| D17 | AI 궤적 | `Trajectory` item(ParkingSpot, AccessRule, Spawning, ForceThisWay) | K | 정적✔ | S | ② |
| D18 | 보행자·움직이는 장식 | `Walker`·`Mover` item | K(주행에 쓸 근거 없음) | — | — | — |
| D19 | 국경 | Node `IsCountryBorder`, Prefab `IsStateBorder`, 메모리 `country_border` 규칙 | K | 정적✔ | S | ④ |

## E. 움직이는 것

| # | 무엇 | 출처 | 상태 | 1.62.3.3 | 얻는 방법·크기·위험 | 단계 |
|---|---|---|---|---|---|---|
| E1 | AI 차량(상자·속도·가속도·이름·차종) | 교통 관리자 스폰 배열 | T `TrafficState`(id, x, y, z, yaw, speed_mps, length/width/height, accel_mps2, model, kind) | ✔ | — | ① |
| E2 | AI 트레일러 | `+0x418`, slave `+0x2F8` | T(`towed_by`) | ✔ | — | ① |
| E3 | 주차 차량·트레일러 | 교통 객체 배열 `+0x1E8` 종류 5·6 | T `kind` parked_vehicle/parked_trailer | 5 ✔(둘째 주행 토픽), 6 △ | — | ①② |
| E4 | AI가 앞으로 지날 차로 | `path_items` `+0xF0`(공유 차로 객체, 길이 +0x70, node +0x76) | T(core 0.69.0, `TrafficState` 0.8.0 `path_*`·`slot_*`, 게임 설치 전) | ✔(덤프·지도 대조. prefab 부분의 in/out node 번호와 곡선 번호 99/99) | 교통 item의 지도 uid는 정적 분석만 △, node uid와 구간 0 진행 거리 △(프로브 한 번 더) | ① |
| E5 | AI 깜빡이 의도 구간 | `path_rules` `vehicle_lights_modifier`(+0x38: 2 왼쪽, 3 오른쪽) | T(core 0.69.0 `blinker_*`, 게임 설치 전) | ✔(지도 Blinker와 19개 일치) | — | ① |
| E6 | AI 실제 깜빡이 점등·브레이크등 | 깜빡이: AI 차량의 모델 객체(`veh+0x210`, vtable `0x2416BE8` 확인) +0x1B8 u32의 bit 20 왼쪽, bit 21 오른쪽(깜빡이는 동안 변하지 않는 요청 비트; vfunc +0x80 `0x12EB310`이 켜고 +0x88 `0x12EB370`이 끔; 점멸 위상은 +0x1C0의 0x40/0x80). S56이 적은 `veh+0x4C0` 50·51비트(`left_blink_on`·`right_blink_on`)는 S57이 보니 `0x1299BA0`(비상등·특수 운송 쪽)에 들어가는 입력이라 쓰지 않음(어느 쪽이 실제 램프인지 게임 확인 △). 브레이크등: 못 찾음(+0x1C0 mask 0x20 추정 △) | 깜빡이 ✔ 정적, 게임 값 △ | **core 0.72.0**(S57, `ea6a744`): `engine.traffic.vehicles[].blinker` → `TrafficState.blinker_state`(0 꺼짐, 1 왼쪽, 2 오른쪽, 3 둘 다, 128 모름). 브레이크등은 추출 안 함 | 차마다 읽기 3번 | ① [research/ai_reaction](../research/ai_reaction/README.md) |
| E7 | AI 교차로 점유 | slot = `intersection_slot` 규칙(형 0x10000, 0x78바이트: +0x40 junction, +0x48 곡선, +0x4C start, +0x50 r, +0x58 다가오는 항목 목록, +0x68 수). junction(형 0x5000: slot 목록 +0x18–+0x28, 안에 들어온 목록 +0x38/+0x48, 종류 +0x68). 항목 0x58바이트(vtable `0x24180C0`): +0x08 행위자(플레이어 포함), +0x18 다음, +0x28 **이 차가 기다리는 상대 항목**, +0x38 위치, +0x3C/+0x40 도착·통과 시각, +0x44/+0x48 기본·쓰는 우선순위(bit 16–19 등급, 하위 16 값), +0x4C 대기 시간, +0x50 플래그(1 맨 앞 정지, 2 시작선 넘음, 8 해제). 칸까지 거리 = 위치 − r − start. 플레이어는 교통 manager +0x210의 형 2 차량, 그 +0x198 규칙. 등록 `0x12FD010`, 갱신 `0x12FDC20`, 판정 `0x12FB380`(1.62.3.3, S56·S57 ✔) | ✔ 정적, 게임 값 △ | **core 0.72.0**(S57, `ea6a744`): `engine.traffic.junctions`·`slot_entries` → `TrafficState` `junction_*`(prefab uid, 종류, 칸 수)·`slot_entry_*`(교차로·칸·곡선, 접근/안, 행위자와 종류, 기다리는 상대 줄·행위자·상태, 거리, 도착·통과, 우선 등급·값, 대기, 플래그). 트럭 경로와 가까운 AI 48대 경로의 150 m 안, 교차로 16개·줄 48개·읽기 2,048번 상한. 종류와 우선 등급의 뜻은 추출 안 함 | 가짜 메모리에서 교차로 16개 74 µs | ① [research/ai_reaction](../research/ai_reaction/README.md) |
| E8 | 신호등 상태·남은 시간·시간표 | `traffic_light_t` | T `SemaphoreState` | ✔ | — | ① |
| E9 | 차단기 상태(톨·건널목·부지 문) | `traffic_semaphore_actor` +0x108 | T `SemaphoreState`(kind 2) | ✔(셋째 주행 수동 요금소에서 열림 판단) | — | ①② |
| E10 | 게임이 목록에 올리는 거리 | 주변 item 배열 | 측정 중(S14) | △ | — | ① |
| E11 | 열차 | `crossing_object_barrier` 등 | ? | △ | M | ① |
| E12 | 도로 차단·공사·사고(무작위 사건) | 교통 객체 종류 `road_block` 0xF000, `actor_block` 0xC000, `traffic_light_roadwork` 0x19000, `stopper`, `dangerous_actor` | ?(종류 번호만 앎) | △ | M–L | ① |
| E13 | 날씨·비·노면 | 실시간 날씨 객체 ?; SDK `wipers`(R), `wheel.substance`(R) + `substances` 구성; 세이브 `economy.stored_current_weather`·`stored_rain_wetness`(저장용 칸) | R/?/K | 정적✔(칸 이름) | M | ① |
| E14 | 시각 | SDK `game.time` | R | △ | S | ①④ |
| E15 | 경찰·검사 | 메모리 `police_ctrl` | ? | △ | — | ④ |

## F. 게임 이벤트

| # | 무엇 | 출처 | 상태 | 1.62.3.3 | 단계 |
|---|---|---|---|---|---|
| F1 | 벌금 14종(crash, wrong_way, red_signal, speeding, speeding_camera, no_lights, avoid_sleeping, avoid_weighing, illegal_trailer, avoid_inspection, illegal_border_crossing, hard_shoulder_violation, damaged_vehicle_usage, generic) | gameplay `player.fined`(fine.offence, fine.amount) | T `/ets2/game/events`(코드) | △(설치만) | ① |
| F2 | 통행료 | `player.tollgate.paid` | T(코드) | △ | ① |
| F3 | 페리·기차 | `player.use.ferry`/`train`(pay, source/target name·id) | T(코드) | △ | ④ |
| F4 | 일 완료·취소 | `job.delivered`/`job.cancelled` | T(코드) | △ | ② |
| F5 | 주유 | 이벤트 없음. `fuel_l` 증가, `player.gas_pump_money_debt` +0x24 | 간접 T | △ | ④ |
| F6 | 충돌 | 이벤트 없음. `player.fined`의 crash(경찰이 있을 때로 보임, 추정), wear 증가(A11, 미등록), IMU 급변(T), 화물 손상(R), `economy.ai_crash_count`(K) | 간접 | △ | ① |
| F7 | 휴식·수면 | 이벤트 없음. B9 | K | △ | ④ |
| F8 | 세션 바뀜 | SDK configuration 이벤트, 릴레이 종료 코드 3 | ✔ | ✔ | ① |
| F9 | 메뉴·로딩 상태 | base_ctrl 유닛 이름(provider `not driving`) | F | ✔ | ③④ |

## G. 스택이 게임에 보내는 입력

모두 loader의 SDK input 장치(semantical)로 갑니다. 사용자 프로필(48336E…) `controls.sii`의 mix에 `semantical.<이름>?0`이 이미 들어 있어 바인딩은 바꾸지 않아도 됩니다(정적✔). 새 입력은 loader에 등록해야 하고, SDK가 input init 때만 장치를 받으므로 게임을 껐다 켜야 합니다. 입력은 게임 창이 전경일 때만 먹습니다(bridge README).

| # | 무엇 | mix 이름 | 상태 | 피드백(GT) | 단계 |
|---|---|---|---|---|---|
| G1 | 조향·가속·제동 | steering, aforward, abackward | 있음 ✔ | A5 | 전부 |
| G2 | 리타더·엔진브레이크 | retarder0–5, motorbrake | 있음(loader 0.42). 단 선택 동작 △ | A17 | ① |
| G3 | 깜빡이 | lblinker, rblinker | 있음 ✔(둘째·셋째 주행) | A14 | ①② |
| G4 | activate(Enter) | activate | 코드·설치 ✔(loader 0.49.0), 게임 동작 △ | 이벤트, 차단기 상태 | ①②④ |
| G5 | 트레일러 연결·분리 | attach(T) | 경로 있음, loader 등록 필요 S | A22, A23 | ③② |
| G6 | 주차 브레이크 | parkingbrake(Space, 토글), handbrake | 등록 필요 S | A16 | ②③ |
| G7 | 후진·전진 | drive, reverse, gearreverse, gear0, gearup/down (자동 변속의 드라이브·후진 mix는 키 바인딩 없이 semantical만 있음) | 등록 필요 S. 단순 자동이면 정지 중 브레이크로 후진(△) | A6, A7 | ②③ |
| G8 | 등화·비상등 | light, lighton, lightoff, lightpark, hblight, flasher4way, beacon | 등록 필요 S | A13 | ①② |
| G9 | 경적 | horn, airhorn, lighthorn | 등록 필요 S | — | ① |
| G10 | 축 올림 | liftaxle, liftaxlet(트레일러) | 등록 필요 S | A19 | ②③ |
| G11 | 서스펜션 높이 | frontsuspup/dwn, rearsuspup/dwn, suspreset, trlrsuspup/dwn | 등록 필요 S | A4 deflection(R) | ③ |
| G12 | 시동 | engine, engineelect, ignitionon/off/strt | 등록 필요 S | A8 | ④ |
| G13 | 크루즈 | cruiectrl, cruiectrlinc/dec/res, accmode | 등록 필요 S(지금은 사람이 켬) | A15 | ① |
| G14 | 주유·수면·페리·서비스 대화 | activate + selectfcs, back, menu, j_left/right/up/down, services(F7), quicksel1–8 | 입력 경로는 있음. 지금 열린 화면이 무엇인지 알 GT가 없음(?) | ? | ④ L |
| G15 | 일 선택 | 화물 시장 UI(G14와 같은 입력) | 같음 | ? | ③ L(수동 권장) |
| G16 | quickpark(Q), assistact1–6(숫자 1–6), trailerbrake, diflock, parking_cams | 등록 필요. quickpark·assistact의 뜻 △ | — | ② |
| G17 | 메모리 쓰기 | — | 쓰지 않음(core `field_writes: false` 원칙) | — | — |

## 외부 검토 주장 확인 (주 세션 추가 지시, 2026-12-01)

확인 수단: 설치된 1.62.3.3 게임 아카이브의 prefab 서술자 전체를 TruckLib.Models로 읽음(scratch `ppd_survey.ps1`·`ppd_check.ps1`, 읽기만). 실행 파일 문자열과 Ghidra 읽기 전용 참조 질의(`ghidra\refs2.csv`). 추출해 둔 def(`research/extracted/def`, **1.61.1.1**). 사용자 프로필 `config.cfg`(Steam 클라우드, 읽기만). 셋째 주행 `follow.log`와 기록의 첫 자차 위치(`first_pose.py`).

| # | 주장 | 판정 | 근거 |
|---|---|---|---|
| 1a | 회사 야드 안에는 내비 곡선이 없다 | **대체로 맞음** | 1.62.3.3 서술자 5,631개 중 CompanyPoint가 있는 회사 서술자 210개에서 194개는 곡선 0개, 16개는 곡선이 있음(예: `ika_01_de` 14개 중 PlayerOnly 11, `farm_family_01_at` 24개 중 PlayerOnly 18, `underground_warehouse_01_gr` 3개 모두 PlayerOnly, `ikea_sc` 4개). `logistic_company_sc_02`: 곡선 0, MapPoints 27 |
| 1b | 셋째 주행 follow.log의 "30.6 m outside nearest mapped lane"이 그 때문 | **장소가 틀림, 원인 종류는 맞음** | 그 줄은 11:08:09(주행 시작)입니다. 기록의 첫 자차 위치 (-29862.4, -35863.5)는 회사가 아니라 정비소 prefab `/prefab/service/service_sc.ppd`의 node에서 12.3 m인 곳입니다. 이 서술자도 곡선 0개(ServiceStation·Parking 자리, `hud_parking` trigger 4개)라 차로가 없는 이유는 같습니다 |
| 1c | `Company.Node` = 회사 입구 활성화 점 | **그럴듯함, 뜻은 확인 못 함** | TruckLib: CompanyPoint 자리에 놓이는 prefab 종속 item. `logistic_company_sc_02`에서 CompanyPoint가 입구 쪽 node(28.8, −60)에서 10.7 m 안쪽(28.7, −49.3)에 있음. "활성화 점"인지는 근거 없음 |
| 1d | `Company.SpawnPoints`: 상차·하차·트레일러 자리, 노드 위치·회전·UID, 난이도, 트레일러 길이 | **맞음(한 가지 보탬)** | `CompanySpawnPoint.cs`(DepotType, 난이도 비트 0–1, 길이 비트 4–7 = 14–28 m 또는 무제한, 트레일러 종류 비트 16–19), `PrefabCreator.cs` 147–197. 보탬: `Trailer`·`LongTrailer` 자리가 DepotType **Load**(트레일러를 집는 곳), `UnloadEasy/Medium/Hard`가 **Unload**입니다. 210개 회사 서술자 집계: Trailer 487, LongTrailer 133, UnloadEasy 205, UnloadMedium 241, UnloadHard 205, Custom 160, UnloadRigid 0 |
| 1e | `Gate` item: 회사·국경·철도 게이트와 ActivationPoints | **일부 맞음** | `Gate.cs`(model, TriggerActivated/AlwaysOpen/AlwaysClosed, ActivationPoints) ✔. gate_model 이름은 차단봉·미닫이·회전·차고 문(`barrier_01_*`, `slide_*`, `garage_*`). 철도 건널목·국경·요금소 차단기는 대부분 prefab 세마포어입니다(SD 캐시: 건널목 387, docs/34: 국경·계량소). docs/34의 차고·회사 앞 차단기 6개 근처에는 Gate item이 없었음 |
| 1f | `Trigger`: 주유소·휴게소·계근대·페리·국경의 활성화 폴리곤 | **일부 틀림** | `Trigger.cs`(폴리곤 또는 구, Actions) ✔. 그러나 trigger action 87개(1.61.1.1 def)는 요금(`toll_*`, `pay_toll`, `tollgate_fin`), 계근(`weigh`, `weight_check`), 주차(`hud_parking`, `park_check`, `park_toll`, `parking_bus`), `gate`, `offence`, `no_trl_disc`, `slow_time`, 튜토리얼·HUD 등이고 주유·수면·페리·국경 action은 없습니다. 주유·정비는 prefab 자리(GasStation·ServiceStation → `FuelPump`·`Service` item), 페리는 `Ferry` item입니다. 서술자 TriggerPoints는 `hud_parking` 871, `sv_unlock` 176, `cam7_on_off` 48뿐입니다 |
| 1g | provider는 이것들을 내보내지 않는다 | **맞음** | provider는 Company의 회사·도시·prefab uid·node 위치만 SD 캐시에 둠(`SdMap.cs` 376–377). Gate는 디버그 덤프(`SemaphoreDump.cs` 95–107)뿐. SpawnPoints·Trigger·MapPoints는 읽지 않음 |
| 2a | 어느 칸에 대야 하는지는 SDK에 없고 메모리에만 있다 | **맞음** | SDK job 구성(`scssdk_telemetry_common_configs.h` 122–146)은 화물·질량·출발/도착 도시와 회사·수입·기한·적재 여부·시장·특수 여부·계획 거리. 자리는 없음. 메모리는 위 B3(`player_job.target_placement*`, 속성 표 정적✔) |
| 2b | `.rdata`에 `job_parking_state_u`, `parking_point_node_uid`, `unload_offset`, `target_depot`, `job_info_u`가 있다 | **문자열은 맞음** | 모두 1.62.3.3 exe `.rdata`에 있음(RVA 0x2430250, 0x2376628, 0x22FD0A0, 0x2357060, 0x230F188) |
| 2c | 그래서 게임이 SpawnPoints 중 하나를 노드 UID와 오프셋으로 관리한다 | **근거가 틀림** | `parking_point_node_uid`는 `portal_def_override`(`/home/portal_overrides.sii`, `traffic.parked.truck`·`traffic.parked.truck.trailer`)의 칸입니다(+0x18, 이웃 칸 `item_uid`, `parking_point_node_only`, `node_additional_rotation_deg`, `node_additional_offset`). 주차된 교통 트럭의 생성 지점 덮어쓰기로 보이고 일의 주차 자리가 아닙니다. `unload_offset`은 함수 하나(0x7A2110)에서만 쓰이며 뜻 모름(페리 item에도 같은 이름의 칸이 있음). `target_depot`은 참조 0개. `job_parking_state_u`는 코드 참조 1개뿐이고 속성 표를 찾지 못함. `job_info_u`는 세이브에서 배달 기록용(cargo, source/target_company, planned_distance) 유닛입니다. 게임이 고른 자리는 `player_job`의 `target_placement*`·`selected_target`에서 읽는 것이 맞습니다 |
| 2d | cvar `g_parking_difficulty`, `g_trailer_advanced_coupling`, `g_cargo_load_require_park_brake`, `g_cargo_load_require_engine_off` | **맞음** | exe 문자열 ✔. 사용자 프로필 값: `g_parking_difficulty "0"`(뜻 확인 못 함), `g_trailer_advanced_coupling "0"`(고급 연결 끔), `g_cargo_load_require_park_brake "0"`, `g_cargo_load_require_engine_off "1"`(상차에 엔진 끄기 필요). 같이 본 값: `g_adviser_auto_parking "1"`, `g_simple_parking_doubles "1"`, `g_automatic_headlights "1"`, `g_fatigue "1"`, `g_mandatory_break "0"`, `g_fuel_simulation "1"`, `g_police "1"` |
| 3a | core가 truck, trailer.0..9, job, controls 구성을 받아 둔다 | **맞음** | `core.cpp` 349–386: truck은 `truck_config_`(일부 속성만, `hook.position` 포함), 나머지 id(trailer.N, job, controls, hshifter, substances 등)는 속성 전부를 `configs_store_`에. 바퀴 채널은 trailer.0만 등록 |
| 3b | 릴레이가 job 구성, `truck.hook_position`, `trailer.0.hook_position`을 넘기지 않는다 | **맞음** | `state_messages.cpp` 95–230에 없음. `/ets2/sensors/config`의 `vehicle`은 바퀴만(`vehicle_profile.cpp` 21–33). 파이프 `configs`·`truck_config`로만 읽힘 |
| 3c | `trailer.0.world.placement`는 연결됐을 때만 발행 | **맞음** | `state_messages.cpp` 158–164(`connected`가 true일 때만, yaw만) |
| 3d | 다중 트레일러: fields.json이 trailer.0만 구독 | **맞음** | `ot/schema/1.62.3.3/fields.json` `sdk_fields`·`sdk_trailer_wheel_fields`가 trailer.0뿐 |
| 4a | 공사·사고·출구 폐쇄가 런타임에 생겨 정적 지도에 없다 | **맞음(def는 1.61.1.1)** | `journey_road_event.sii`: 305개(사고 `acc_*`, 공사 `r*`; `traffic_block: true` 5개, `outer_lane_allowed`, `slow_down_passing`, `centerline_displacement`). master: 일반 사건 최대 100개·최소 간격 1,000 m·확률 0.02, 지역 사건 확률 0.6. `journey_detour.sii`: 28개(`road_block_left` 10, `road_block_right` 10, `closed_road` 4, `border_prefab_node` 4, 각각 `j_cut.*` cutscene). detour master: 게임 시간 2,400–4,800분 지연, `minimal_level: 2`. 1.62.3.3 exe에 `journey_events_manager_u`(14곳), `g_road_events`, `g_detours` 있음. 사용자 값 `g_road_events "1.0"`, `g_detours "1.0"`(켜짐) |
| 4b | `mod_scene_15` "event wall"에는 `player_limiter`가 없다 | **맞음(1.61.1.1 def)** | `building_scheme.sii` 4235–4240. 1.62.3.3에서 limiter가 셋뿐이라는 S13의 결과와도 맞음. 지도에 몇 개 놓였는지, 충돌이 있는지는 확인 못 함 |
| 5 | 입력 장치에 조향·가속·브레이크·리타더·엔진브레이크·깜빡이·activate만 있다 | **맞음** | `input_device.cpp` 101–105(13개) |
| 5b | 빠진 키: attach, parkingbrake, drive/reverse(gearup/geardown), light, hlight, hblinker, wipers, engine | **이름 둘이 틀림** | 프로필에 있는 mix: `attach`, `parkingbrake`, `drive`, `reverse`, `gearreverse`, `gearup`, `geardown`, `light`, `wipers`, `engine` ✔. `hlight`과 `hblinker`라는 mix는 없습니다. 상향등은 `hblight`, 비상등은 `flasher4way`이고 `lblinkerh`·`rblinkerh`(누르고 있는 깜빡이)도 있습니다 |

**이 확인으로 표에서 바뀐 것**
- B4: Load = 트레일러 집는 자리(`Trailer`·`LongTrailer`), Unload = 하차 자리. B5(c)의 출처는 Load 자리입니다.
- D10: 회사 서술자의 92%(194/210)는 곡선 없음. 16개는 PlayerOnly 곡선이 있어 부지 안 경로에 쓸 수 있음.
- D12: 지도 Trigger는 요금·계근·주차·문 용도. 주유·정비·페리의 활성화는 prefab 자리와 FuelPump·Service·Ferry item.
- E12: 도로 사건·우회는 def로 확인했고 사용자 설정에서 켜져 있습니다. 상태 ? → **K(정의)/?(실시간 위치)**. 실시간 위치는 `journey_events_manager_u`(구조 모름)나 `road_block`·`actor_block`·`traffic_lane_modifier` 교통 객체에서 찾아야 합니다.
- 새 칸 A30 **게임 설정 cvar**: 프로필 `config.cfg`(F, 파일 읽기). 연결·상차·주차의 규칙을 정합니다(고급 연결 끔, 상차에 엔진 끄기 필요, 자동 주차 안내 켬). 1.62.3.3 프로필 정적✔. 단계 ②③.
- G7·G8·G12: 정확한 mix 이름(`hblight`, `flasher4way`, `engine`), `gearup`·`geardown`.

## 단계별로 가장 먼저 필요한 것 5개

### ① 목적지 주행을 튼튼하게
1. **플레이어에게 막힌 길(D7).** 셋째 주행의 충돌 원인입니다. S13이 provider에서 처리 중입니다. 같은 지도 자료로 막힌 길 전부를 경로 고르기에서 뺄 수 있습니다.
2. **AI가 앞으로 지날 차로와 깜빡이 구간(E4, E5).** 양보 판단이 상대 차를 중심선에 투영하지 않고 실제 경로로 볼 수 있습니다. uid·곡선 번호를 얻는 길(P4-2b)이 남았습니다.
3. **도로 차단·공사·사고와 우회(E12).** 지도에 없는 막힘입니다. def(`journey_road_event`·`journey_detour`)로 런타임에 생기는 것을 확인했고 사용자 설정에서 켜져 있습니다(`g_road_events`, `g_detours` 1.0). 실시간 위치는 `journey_events_manager_u`나 `road_block`·`actor_block` 교통 객체에서 찾아야 하며 구조는 모릅니다. 사건 현장에서 프로브의 `rule_types`부터 봅니다. "event wall"(`mod_scene_15`)은 limiter가 아니라서 D7의 처리로는 걸러지지 않습니다.
4. **읽고 있지만 안 내는 SDK 값을 토픽으로(A11, A13, A28, C3).** 마모(충돌 기록), 등화·비상등, 게임 시각, 남은 거리·시간. 사용자 결정 5("개입 이유를 기록만으로")에 필요하고, 마모만 core 등록이 필요하며 나머지는 릴레이와 메시지뿐입니다.
5. **경로와 경로 바뀜을 토픽으로(C1, C2).** 지금은 파일이라 기록(bag)에 남지 않습니다. 셋째 주행에서 마지막 revision만 남아 원인을 가리기 어려웠던 문제의 나머지 절반입니다.

### ② 회사 진입과 주차
1. **배정된 하차 자리(B3).** `player_job.target_placement*`의 오프셋을 실행 파일의 속성 표에서 찾았습니다. `player` 유닛 인스턴스로 가는 포인터만 찾으면 됩니다. 지도 후보(B4)보다 정확합니다(게임이 고른 자리).
2. **지도의 자리 후보와 부지 형상(B4, D10).** B3의 검증과 대체 수단입니다. 회사 서술자의 92%(194/210)에 내비 곡선이 없어 차로 파일이 부지 입구에서 끝납니다. 부지 안 경로는 자리(Unload 위치·회전), CompanyPoint, MapPoints(윤곽)로 따로 만들어야 합니다. 16개 서술자는 PlayerOnly 곡선이 있어 그대로 쓸 수 있습니다.
3. **부지 안 고정 물체(D9).** 벽·기둥·주차된 트레일러. 주차된 차·트레일러는 교통 토픽에 있고(E3, 종류 6은 △), 벽·기둥은 충돌 형상 파서가 없어 당분간 라이다 점유로 메꿉니다.
4. **후진 입력과 변속 방식(G7, A7, A6).** 후진 기어를 넣는 방법이 변속 방식에 따라 다릅니다. 피드백 칸은 이미 있습니다.
5. **주차 완료 조건, 이벤트, 게임 설정(B2, F4, A30).** 어느 정도 맞으면 완료되는지(허용 오차), `job.delivered`의 `auto.park.used`. 사람이 한 번 주차하는 것을 기록해 정합니다. 사용자 설정에 자동 주차 안내가 켜져 있어(`g_adviser_auto_parking 1`) 그 안내가 무엇을 하는지도 같이 봅니다(`g_parking_difficulty 0`의 뜻은 모름).

### ③ 트레일러 연결
1. **연결할 트레일러의 위치·자세(B5).** SDK가 미연결 트레일러의 위치를 주면 가장 쉽습니다. 아니면 메모리, 또는 지도의 Load 자리(`Trailer`·`LongTrailer`)와 `job_offer_data.trailer_place`.
2. **킹핀과 5륜의 위치(A26, A21).** 둘 다 SDK 구성에 있고 core가 갖고 있으며 토픽만 없습니다(S).
3. **입력: `attach`와 `engine`(G5, G12).** 프로필에 mix가 있습니다. 고급 연결이 꺼져 있어(`g_trailer_advanced_coupling 0`) 연결은 T 한 번으로 보입니다(허용 오차는 측정). 상차에는 엔진을 꺼야 합니다(`g_cargo_load_require_engine_off 1`, 주차 브레이크는 요구 안 함). loader에 등록하고 게임을 껐다 켜야 합니다.
4. **연결 성공 여부(A22).** `trailer.0.connected`를 칸으로 냅니다.
5. **일 정보(B1).** 어느 트레일러가 배정됐는지, 화물·목적지 회사. 토픽만 없습니다.

### ④ 주유·휴식·페리 등
1. **연료·휴식 상태(A9, B9).** 연료는 있음. `fuel.range`·`fuel.warning`, `rest.stop`·`mandatory.break`를 core에 더합니다.
2. **서비스 지점 위치(D12).** 주유소·휴게소·호텔·주차장 자리와 그 trigger 범위(지도).
3. **상호작용 입력과 화면 상태(G4, G14).** activate는 있음. 주유·수면·페리는 대화 화면이 있어 UI 입력과 "지금 무슨 화면인지"가 필요합니다. 화면 상태 GT는 모릅니다(가장 위험).
4. **페리·기차(D14, F3).** 지도 Ferry item과 이벤트는 있음. 승선 절차(입력 순서)를 게임에서 봐야 합니다.
5. **계량소·국경·검사(D12, D19, F1).** 벌금 종류로 결과는 알 수 있음. 서야 하는지와 절차는 게임에서 봅니다.

## "플레이어에게 막힌 도로"

**지금 가장 유력한 것(S13 확인).** 지도의 `Buildings` item 가운데 scheme이 `player_limiter: true`인 것입니다(1.62.3.3 `/def/world/building_scheme*.sii`: scheme18 "dead end", scheme29 "invisible wall", scheme30 "direction blocker"). 플레이어 트럭만 부딪히고 AI는 지나갑니다. 게임 GPS도 이 길을 피합니다(셋째 주행에서 남은 두 출구가 막혀 GPS가 U턴 경로를 냄). 셋째 주행의 작은 회전교차로(`40c8c804960f1f8b`) 남쪽 출구에서 트럭이 3.3 m/s에서 0.4 s 만에 멈춘 곳이 "direction blocker"(`40f8ca84354f0000`) 위치였고, 같은 시간에 AI 11대가 그 출구를 지났습니다. 지도 플래그(`AiVehicles`, `GpsAvoid`, `Secret`, node의 `PlayerVehicleTypeChange`)는 그 길에서 다른 길과 같았다고 S13이 보고했습니다. 즉 **정적 지도 item(차단용 건물)**이고, 도로 플래그도 동적 item도 아닙니다.

**그 밖에 막힘이 될 수 있는 것(셋째 주행과는 무관할 수 있음).**
- node의 차종·방향 플래그(`FwdTruck`·`BwdTruck` 등), 곡선의 `AllowedVehicles`. provider는 소형차 전용 곡선만 뺍니다.
- `Gate` item의 `AlwaysClosed`, 닫힌 부지 문(세마포어 actor).
- 지도 `Model` item(충돌 있는 차단물·볼라드) — AI는 차로를 따라가므로 모델과 부딪히지 않습니다(추정).
- 동적: `road_block`·`actor_block`·`traffic_light_roadwork` 교통 객체(무작위 사건·공사). 구조 모름.
- 설치하지 않은 지도 DLC(`map_unresolved`), 페리(`ferry`).

**확인 방법.**
- 게임 없이: S13의 수정 빌드로 셋째 주행을 재생해 `player_blocked`·`through_closed`가 충돌 지점에서 나오는지. 셋째 주행 구역(그리고 첫·둘째 주행 경로) 안의 limiter 건물을 모두 나열하고, 그 앞을 지난 AI·트럭 궤적과 대조. `building_scheme*.sii`에서 세 scheme의 모델(보이지 않는 충돌 모델인지)을 확인.
- 게임에서(충돌 무료): "direction blocker"에 양쪽에서 천천히 들어가 한쪽은 통과하는지(지금 provider는 양방향 모두 막힘으로 봄). 그 근처에서 게임 GPS가 그 길을 쓰는지(경로 파일). 막힘 앞에서 프로브 `--once`로 그 자리에 교통 객체(`road_block` 등)가 따로 있는지.

## 게임에서 확인할 것(주 세션이 게임을 켰을 때 읽기 전용으로)

| # | 무엇 | 도구 | 상태(게임 쪽) | 단계 |
|---|---|---|---|---|
| 1 | loader 0.49.0·core 0.67.0, gameplay 이벤트 등록, `sdk["game.time"]` | `ot.cmd loader status`, `ot.cmd version`, `ot.cmd snapshot` | 아무 상태 | 공통 |
| 2 | 일 구성이 오는지: `configs.job`(화물·목적지 회사·도시·delivery.time·cargo.loaded), `configs.trailer.0`(hook_position·바퀴) | `ot.cmd configs` | 화물 시장(또는 운송 회사) 일을 받은 직후, 트레일러 연결 전 | ③ |
| 3 | 미연결 트레일러의 SDK 값: `trailer.0.connected` false일 때 `trailer.0.world.placement`가 available인지, 값이 트레일러 자리와 맞는지 | `ot.cmd snapshot`(두세 번) | 2와 같은 때. 이어서 사람이 연결한 직후 | ③ |
| 4 | 연결 순간의 기하: 5륜(truck `hook.position`)과 킹핀(trailer `hook_position`)의 world 거리와 높이 차, 그때 `connected` 바뀜 | 런처 기록 + snapshot 연속 읽기(연결 직전·직후) | 사람이 T로 연결 | ③ |
| 5 | 게임 GPS 목표가 무엇인지: 연결 전에는 트레일러, 연결 뒤에는 배정 자리인지 | provider `--game-route`(런처) route.json `goal`과 route-history | 일을 받은 뒤 연결 전·후, 목적지 회사 앞 | ②③ |
| 6 | `player_job` 칸 검증(게임 없이 가능한 방법): 일이 있는 상태로 사용자가 저장 → scratch에서 `research/savedec`로 풀어 `target_placement*`·`selected_target`과 지도 Company 자리 비교 | savedec(파일만) | 일 진행 중 저장 | ② |
| 7 | 부지 진입: 부지 문(prefab uid 0 차단기)의 열림·닫힘 변화, 부지 안 주차 트레일러(종류 6)가 교통 토픽에 나오는지, 몇 m에서 잡히는지 | 런처 기록(`/ets2/ground_truth/semaphores`·`traffic`), `world_probe.py --once` | 목적지 회사 부지 들어가기 전·안 | ② |
| 8 | 주차 완료 조건: 사람이 주차할 때 트레일러 자세와 배정 자리의 차이, 완료에 필요한 조작(분리 T인지 Enter인지), `job.delivered`(auto.park.used) | 런처 기록 + `/ets2/game/events` | 사람이 주차 | ② |
| 9 | 후진: 변속 방식(`configs.controls.shifter.type`)과 정지 중 후진 진입 방법, `engine_gear` 음수 값 | `ot.cmd configs`, 기록 | 사람이 후진 | ②③ |
| 10 | 수동·자동 요금소: `activate` 한 번으로 결제되는지, `player.tollgate.paid` | 런처(교통 규칙 켬) 기록 | 주행 | ① |
| 11 | 주유·수면·페리 절차: 어느 trigger에서 어떤 프롬프트가 뜨고 어떤 키로 끝나는지, 연료 증가·이벤트 | 기록 + 사람이 조작, 화면 확인 | 사람이 각각 한 번 | ④ |
| 12 | 공사·사고 지점의 교통 객체: `road_block`·`actor_block`·`traffic_light_roadwork`가 보이는지와 위치 | `world_probe.py --once`(`rule_types`) | 공사 현장 앞 정차 | ① |
| 13 | AI 깜빡이·브레이크등 바이트(P4-2) | `world_probe.py --once --paths --vehicles 16`, `--watch-raw 60` → `ai_intent_analysis.py` | 신호 교차로, 일시정지 해제 | ① |
| 14 | 건널목: 차단기 번호 규칙과 열차 객체 | `world_probe.py --watch` | 건널목 앞 | ① |
| 15 | 막힌 길(direction blocker 양방향) | 사람이 천천히 진입 + 기록 | 셋째 주행 회전교차로 | ① |

## 근거가 약한 칸(추정과 확인의 구분)

- **B3의 오프셋은 정적 추정입니다.** 속성 표의 한 레코드를 {오프셋, 종류, 보조, 이름, 처리 함수} 0x28바이트로 읽었습니다. 이렇게 읽어야 위치 넷이 0x20 간격으로 이어지고(0x68, 0x88, 0xA8, 0xC8), u32 하나(0xEC) 뒤에 위치(0xF0–0x110)가 오며, `player` 유닛도 0x1A, 0x1B(bool) 0x1C, 0x20(u32) 0x28(link)처럼 빈틈 없이 맞습니다. 레코드 경계를 하나 밀어 읽는 해석은 겹침이 생겨 버렸습니다. 종류 번호의 뜻(0x19 위치, 0x27 u32, 0x05 float, 0x39 bool, 0x3D·0x3F link, 0x3E link 배열, 0x31 s64)도 추정입니다. 실제 인스턴스에서 읽은 적은 없습니다.
- **`player` 유닛으로 가는 포인터는 모릅니다.** 세이브의 `economy`가 `player`를 가리키지만 `economy` 인스턴스의 전역 포인터를 찾지 않았습니다(다음 조사: Ghidra 읽기 전용으로 economy 관련 전역 참조 찾기, M).
- **`player.trailer_placement` 등은 저장 때만 갱신될 수 있습니다.** 실시간 값인지 모릅니다.
- **`job_offer_data.trailer_place`가 company 서술자의 트레일러 자리 몇 번째를 뜻하는지는 추정입니다.**
- **미연결 트레일러의 SDK 위치(B5 a)는 모릅니다.** SDK 헤더에는 연결 여부와 상관없다는 말도, 연결일 때만이라는 말도 없습니다. (2026-12-03 덧붙임: 분리된 소유 트레일러는 실시간으로 나오는 것을 S26이 확인했습니다([29](29_reference_truck_dynamics.md)). 남은 것은 일을 받은 직후의 일 트레일러입니다.)
- **quickpark(Q)와 assistact1–6의 뜻은 모릅니다.** 프로필에 mix가 있다는 것만 확인했습니다.
- **E12(공사·사고)는 교통 객체 종류 이름만 압니다.** 실제로 그 객체가 무작위 사건에 쓰이는지는 추정입니다.
- **D11 부지 문.** docs/34의 차단기 6개는 그 구역의 지도 `Gate` item과 짝이 없었습니다. 차고·회사 prefab 모델에 딸린 문이라는 것은 docs/34의 추론 그대로입니다.
- **F6 `player.fined` crash가 언제 나오는지(경찰이 있을 때만인지)는 추정입니다.**
- SDK 채널 가운데 "등록 ✔, 값 △"는 core가 1.62.3.3에서 등록에 성공했다는 뜻이지 값을 대조했다는 뜻이 아닙니다.

## 이 조사에서 쓴 근거 위치

- SDK 헤더: `research/sdk/include/common/*.h`(SDK 1.20, 패치 1.61 표시). 채널·구성·gameplay 이벤트 목록.
- core 등록 채널: `ot/schema/1.62.3.3/fields.json`의 `sdk_fields`·`sdk_wheel_fields`·`sdk_trailer_wheel_fields`; 구성 처리 `ot/native/core.cpp` 347–387; `configs`·`truck_config` 파이프 664–672.
- 릴레이가 내는 칸: `bridge/windows/state_messages.cpp` 95–230, `bridge/windows/vehicle_profile.cpp`.
- 입력 장치: `ot/native/input_device.cpp` 98–110(13개 입력). 프로필 mix: `Documents/Euro Truck Simulator 2/steam_profiles/48336E…/controls.sii`(attach 351행, parkingbrake 396, gearreverse 491, drive 495, reverse 496, quickpark 436, activate 344 등).
- 지도 클래스: `research/sources/sk-zk_TruckLib-c42dbe4f2d6b/TruckLib/ScsMap/`(Company.cs, CompanySpawnPoint.cs, Enums.cs 385–428, Gate.cs, Ferry.cs, Service.cs, FuelPump.cs, Garage.cs, Trigger.cs, TrafficArea.cs, Trajectory.cs, Road.cs, Prefab.cs, Node.cs). prefab 서술자: NuGet `trucklib.models` 0.4.2를 리플렉션으로 열어 `Ppd.SpawnPointType`(0–25), `Ppd.TriggerPoint`, `Ppd.MapPoint`, `Ppd.NavCurve.AllowedVehicles`.
- 막힌 길: `bridge/map_lane_provider/PlayerLimiters.cs`(S13 작업 트리), `bridge/map_lane_provider/README.md` 36, 405–422.
- 속성 표: 1.62.3.3 `eurotrucks2.exe`, 문자열 RVA `player_job` 0x22B52E0 → 참조 0x2DC9EC8, `target_placement` 0x22B5298 → 0x2DC9F50, `current_job` 0x22BDB40 → 0x2DCB898, `assigned_trailer_connected` 0x22BD908 → 0x2DCBC58(Ghidra `ListReferences`, `-readOnly`). 표 덤프: scratchpad `player_table.txt`, `dump_table.py`, `find_strings.py`.
- 세이브 칸: scratchpad `autosave-game.sii`(복호본). `job_offer_data`(trailer_place), `player`(truck/trailer_placement, assigned_trailer_connected, current_job null), `economy`(stored_current_weather, stored_rain_wetness, ai_crash_count).

## 진행 기록

- **2026-12-01**: 목록을 만들었습니다(S15). 외부 검토의 주장 가운데 `parking_point_node_uid`는 일의 주차 자리가 아니라 주차된 교통 트럭을 놓는 정의(`portal_def_override`)의 칸이었습니다. 게임이 고른 하차 자리는 `player_job`의 `target_placement*`·`selected_target`에서 읽어야 합니다. 사용자 설정에서 `g_road_events`와 `g_detours`는 켜져 있습니다(1.0).
- **2026-12-01**: loader 0.50.0·core 0.68.0·`ets2_msgs` 0.7.0(S19, 커밋 `27d92fb`, 16:35 설치)으로 위 표의 다음 칸이 **T**가 됐습니다. 게임에서 값을 대조하기 전이라 1.62.3.3 칸은 아직 △입니다.
  - `/ets2/game/job`(JobInfo, latched): B1, B7(기한), B8(적재 여부).
  - `/ets2/vehicle/configuration`(latched): A7 변속 방식, A21 5륜 `hook_base_m`, A26 트레일러 구성(킹핀, 바퀴, 차체).
  - `/ets2/vehicle/trailers`: A22 연결 여부, A23 트레일러 자세(연결 여부와 상관없이 SDK가 주는 값), A25 첫 트레일러의 속도·가속도, A27 trailer.1–9, 트레일러 마모와 화물 손상.
  - `/ets2/vehicle/status`: A8, A9(남은 거리·경고), A11 마모, A12 화물 손상, A13 등화·비상등·실제 깜빡이 램프, A28 game.time, A29 지도 축척, B9의 휴식 시간, C3 남은 거리·시간, A20 와이퍼·차동 잠금·주행거리.
  - `WheelState`: A4의 서스펜션 변위, 노면 종류, 리프트.
  - 입력: G5 attach, G6 parkingbrake, G7 변속 mix 일곱(`gearup`, `geardown`, `gear0`, `geardrive`, `gearreverse`, `drive`, `reverse`), G8 `light`·`hblight`·`flasher4way`, G9 `horn`, G10 `liftaxle`·`liftaxlet`, G12 `engine`, G13 크루즈 넷이 loader에 등록됐습니다. 주차 브레이크·변속·엔진·크루즈는 그 epoch이 페달을 가질 때만 받습니다. G11 서스펜션 높이, `lighton`·`lightoff`·`lightpark`·`handbrake`·`airhorn`·`quickpark`는 넣지 않았습니다(다음 loader 변경 때).
- **2026-12-01**: 목표 주차 칸으로 가는 메모리 사슬을 찾았습니다(S23, `research/job_target/`, 커밋 `10211b3`). 실행 파일 정적 분석과 세이브·지도 대조로 찾았고, 게임 메모리는 아직 읽지 않았습니다(게임 △). 위 표에서 바뀐 것:
  - **B3:** 사슬은 economy 전역 `[exe+0x30AA900]` → +0x18 `player` → +0x28 `current_job`(`player_job`)입니다.
    - `target_placement`(쉬움) +0x68, `_medium` +0x88, `_hard` +0xA8, `_rigid` +0xC8는 각각 0x20바이트 placement입니다(512 m 칸 안의 위치, 칸 번호 int16 둘, 쿼터니언). 그 일에 없는 자리는 y = 1e20입니다.
    - `selected_target` +0xEC: 0xFFFFFFFF는 고르지 않음, 0 쉬움, 1 보통, 2 어려움, 3 단차입니다.
    - 보통과 어려움은 한 일에 하나만 남습니다.
    - 자리는 도착 회사 지도 Company item의 Unload node를 그대로 복사한 것이라 지도 자리와 1/256 m까지 같아야 합니다.
  - **B5(b) 바로잡음:** `player.assigned_trailer` +0x360, `trailer_placement` +0x368, `assigned_trailer_connected` +0x3B0은 옛 세이브용 칸입니다(추정, 강함). 일 트레일러 actor는 `[[exe+0x3714FB0]+0x31B0]+0xC8`이고, 자세는 트럭 vehicle과 같은 PhysX 경로로 읽힙니다. 연결 전에도 이 칸에 있는지는 추정입니다.
  - **B5(c) 바로잡음:** 세이브의 `trailer_place`는 자리 번호가 아니라 placement 배열입니다. 1.61 세이브의 일 제안 3개가 1.62.3.3 지도의 Load 자리와 1 cm 안에서 맞았습니다. 앞뒤 차이(3축 박스 −7.045 m, 로베드 −9.506 m)는 트레일러 기준점 거리(`[트레일러+0x2C]`)로 보입니다.
  - **2d:** `g_parking_difficulty` 0은 도착 화면에서 고름, 1은 쉬움, 2는 어려운 쪽, 3은 둘 중 무작위입니다(사용자 값 0, 매번 고르기로 정함). 도착 화면의 "건너뛰기"(autopark)도 `selected_target`을 보통 0으로 둡니다. 쉬움과 구별하는 것은 `job.delivered`의 `auto.park.used`뿐입니다.
  - **②-5 주차 완료 조건(후보):** 판정 함수 0x5FE770은 마지막 트레일러의 기준점이 고른 자리에서 수평 1.2 m 안, 방향 10° 안(더블이면 앞 트레일러들도 10°)인지 봅니다. 수치는 코드에서 읽었고, 이것이 완료 조건이라는 뜻은 추정입니다.
  - 게임에서 확인할 순서는 `research/job_target/README.md` 6절에 있습니다. 일 받기 전 `economy.game_time`과 SDK `game.time`이 같은지부터 봅니다.
- 2026-12-02: E4·E5를 core 0.69.0과 `ets2_msgs` 0.8.0이 냅니다(P4-2, 커밋 `87d59a5`). 가까운 AI 48대마다 앞 구간 8개, 깜빡이 구간 4개, 지날 교차 칸(구간, 곡선) 8개가 나갑니다. 해독은 주 세션이 00:24에 읽기 전용으로 뜬 프로브 자료와 provider 지도 덤프로 했습니다(prefab 부분의 node와 곡선 99/99). 남은 것: 교통 item의 지도 uid(정적 분석만), node uid, 구간 0의 진행 거리. 게임 설치와 회전교차로 출구 대조(`ai_intent_analysis.py --check-exits`)가 다음입니다.
- 2026-12-02: planner가 E4의 교차 칸으로 교차로 양보에서 AI 출구 의도를 판정합니다(P1-17, 기본 섀도). 판정 규칙과 시뮬레이터 결과는 [39](39_junction_conflicts.md) "AI 출구 의도를 양보에 쓰기"에 있습니다. 게임 기록 대조는 다음 주행 뒤입니다(`--check-yield-intent`).
- 2026-12-05: E6·E7을 core 0.72.0과 `ets2_msgs` 0.11.0이 냅니다(S57, 커밋 `ea6a744`, DLL 해시 `F7D0255B…`, 설치함). 위 E6·E7 행이 읽는 자리와 메시지 칸입니다. 게임 없는 시험만 했습니다(portable 16/17, 샘플러는 원래 건너뜀; relay 26). 게임에서 확인할 것:
  1. +0x1B8 bit 20/21이 보이는 램프와 맞는지, 깜빡이는 동안 고정인지, 비상등이 3인지. S56의 `veh+0x4C0` 50·51비트와 어느 쪽이 맞는지.
  2. 플레이어 교통 차량의 규칙에 교차 칸이 있고 플레이어 항목(행위자 종류 2)이 실제로 등록되는지.
  3. 원형·신호 교차로에서 "기다리는 상대" 연결이 프레임 끝에 남아 있는지(갱신 `0x12FDC20`이 지우고 판정이 다시 씀; 읽는 순간과의 순서는 정적으로 못 정함).
  4. 교차로 종류 0–5와 우선 등급 값의 뜻.
  5. 거리가 정지선까지 거리와 맞는지, 시각 단위, FLT_MAX가 null로 나오는지.
  6. prefab uid와 곡선 번호가 provider의 prefab·conflict 곡선 번호와 맞는지.
  7. 실제 비용(`ot.cmd sdk_timing`의 `junction_slots`, `*_reads_last_frame`).

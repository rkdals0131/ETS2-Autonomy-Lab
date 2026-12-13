[문서](../README.md) › [게임에서 읽는 것](README.md)

# 41. 게임 GT 전체 목록: 트레일러 연결부터 주차까지

규칙 기반이 끝났다는 기준은 "e2e로 트레일러 장착부터 주차까지"(2026-12-01 사용자)이고, 그래서 게임에서 얻을 수 있는 GT를 모두 받아옵니다. 출처는 1.62.3.3 실행 파일의 유닛 속성 표(Ghidra 읽기 전용), SDK 헤더, prefab 서술자 5,631개, 세이브, 프로필 `config.cfg`·`controls.sii`입니다. 관련: [34](34_game_traffic_state.md)(교통·신호), [04](../base/04_sensors_and_data.md), [16](../base/16_ros2_bridge.md), [37](37_lane_graph_file.md), [39](../driving/39_junction_conflicts.md).

**표기**
- 상태: **T** 토픽 / **F** 파일(provider, 토픽 아님) / **R** 읽지만 안 냄 / **K** 위치는 알지만 안 읽음 / **?** 모름 / **X** 얻을 수 없음.
- 1.62.3.3: **✔** 게임에서 확인 / **정적✔** 실행 파일·지도·세이브로만 / **△** 미확인. "등록 ✔, 값 △"는 core 등록 성공이지 값 대조가 아닙니다.
- 단계: ① 목적지 주행 ② 회사 진입·주차 ③ 트레일러 연결 ④ 주유·휴식·페리.

## A. 자차

| # | 무엇 | 출처 | 상태 · 1.62.3.3 | 단계 |
|---|---|---|---|---|
| A1 | 위치·자세(물리) | Tier 1 `vehicle_physics` | T `/ets2/ground_truth/ego/pose`, TF `world→gt/base_link` ✔ | ①②③ |
| A2 | SDK 위치 | `truck.world.placement` | R(provider 파이프) ✔ | ① |
| A3 | 속도·각속도·가속도 | SDK `truck.speed`, `local.velocity/acceleration` | T `VehicleState`, `/ets2/imu/data_raw` ✔ | ① |
| A4 | 바퀴(변위·노면·lift 포함) | SDK `truck.wheel.*` | T `WheelState` ✔ | ①②③ |
| A5, A6 | 조향·페달 입력과 적용값, 기어 | SDK `input.*`, `effective.*`, `engine.gear` | T `ActuationState`·`VehicleState`·`DriveState`. 후진(음수) 값 △ | ①②③ |
| A7, A21, A26 | 변속 방식, 차량 기하(바퀴·5륜 `hook`), 트레일러 구성(킹핀·바퀴·차체) | SDK 구성 `controls`·`truck`·`trailer.0` | T `/ets2/vehicle/configuration`(latched), 바퀴는 `/ets2/sensors/config`. 1.62 값 △ | ②③ |
| A8, A9, A11–A13, A20, A28, A29 | 엔진·전기, 연료·AdBlue, 마모, 화물 손상, 등화·실제 깜빡이 램프, 와이퍼·차동·주행거리, `game.time`, 지도 축척 | SDK 채널 | T `/ets2/vehicle/status`. 값 △ | ①②④ |
| A10, A17, A18 | 구동계 내부, 리타더·엔진브레이크, 공기압·브레이크 온도 | Tier 1 drivetrain + SDK | T `PowertrainState` ✔ | ① |
| A14–A16, A19 | 깜빡이 레버, 크루즈, 주차 브레이크, 들어 올린 축 | SDK | T `PowertrainState`·`AssistState` ✔ | ①②③ |
| A22, A23, A25, A27 | 트레일러 연결, 자세, 속도·가속도, `trailer.1–9` | SDK `trailer.N.*` | T `/ets2/vehicle/trailers`(연결과 상관없이). `/ets2/ground_truth/trailer/pose`는 연결일 때만 yaw | ①②③ |
| A24 | 꺾임각 | A1·A23 | drive_speed가 계산 ✔ | ②③ |
| A30 | 게임 설정 cvar | 프로필 `config.cfg` | F 정적✔. 고급 연결 끔, 상차에 엔진 끄기 필요, 자동 주차 안내 켬, `g_parking_difficulty` 0 = 도착 화면에서 고름(사용자는 매번 고름) | ②③ |

## B. 일(job)

| # | 무엇 | 출처 | 상태 · 1.62.3.3 | 단계 |
|---|---|---|---|---|
| B1, B7, B8 | 일 정보, 기한, 적재 여부 | SDK 구성 `job` | T `/ets2/game/job`(latched). 값 △ | ②③④ |
| B2 | 일 완료·취소 | gameplay `job.delivered`(`auto.park.used`)·`job.cancelled` | T `/ets2/game/events` △ | ② |
| B3 | **배정된 하차 자리** | economy `[exe+0x30AA900]` → +0x18 `player` → +0x28 `current_job`. `target_placement` +0x68, `_medium` +0x88, `_hard` +0xA8, `_rigid` +0xC8(각 0x20바이트 placement, 없는 자리 y = 1e20), `selected_target` +0xEC(0xFFFFFFFF 안 고름, 0–3 쉬움·보통·어려움·단차) | T `/ets2/game/job_target`(`JobTarget`, core 0.70.0). 정적✔, 가짜 메모리 대조✔, 게임 △([research/job_target](../../research/job_target/README.md)) | ②③ |
| B3a | 주차·연결 판정 | 정적 분석: 주차 `0x5FE770`(마지막 트레일러 판정점 수평 1.2 m, 모든 트레일러 10°, 같은 방향만, 난이도 무관), 연결(5륜–킹핀 수평 1.0 m, 108°, 1 km/h) | 스택은 이보다 좁게 씀. 정적✔, 게임 △ | ②③ |
| B3b | HUD 활성·연결 상태·자동 주차 여부 | 메모리 | T `JobTarget`(`hud_*`, `coupling_state`, `auto_park_used` 등, core 0.71.0), 야드 세션이 씀. 뜻은 정적, 게임 △ | ②③ |
| B3c | 선택 화면 표시점 | 회사 prefab 자세 ∘ .pmg locator `comp_off` | F C6 `marker`(locator 없는 곳은 회사 item 위치 △) | ② |
| B4 | 하차 자리 후보(지도) | `Company` SpawnPoints: Load = 트레일러 집는 자리(`Trailer`·`LongTrailer`), Unload = 하차(난이도, 길이 14–28 m) | F C6 `spots`. 게임 목표는 Unload node의 복사(1/256 m 일치) | ②③ |
| B5 | 연결할 트레일러 | (a) SDK `trailer.0.world.placement` (b) 일 트레일러 actor `[[exe+0x3714FB0]+0x31B0]+0xC8` | (a) T, 분리된 소유 트레일러 실시간 ✔ (b) T `JobTarget`. 일 받은 직후 첫 연결 전 △ | ③ |
| B6 | 일 제안 목록 | `company.job_offer[]` | K 정적✔ | ③ |
| B9 | 운전 시간·휴식 | `player.driving_time` 등, SDK `rest.stop` | 휴식 시간 T(status), 나머지 K | ④ |

## C. 길 안내

| # | 무엇 | 출처 | 상태 · 1.62.3.3 | 단계 |
|---|---|---|---|---|
| C1, C2 | 게임 GPS 경로와 바뀌는 시점 | 메모리 route task | F `follow-lane.route.json`, `route-history.jsonl` ✔. 토픽 아님(bag에 안 남음). 같은 크기로 고쳐 쓰면 못 알아챔 △ | ① |
| C3 | 남은 거리·시간 | SDK `truck.navigation.*` | T status | ①② |
| C4 | 목적지 점 | route.json `goal` | F ✔. 일이 있을 때 goal = 배정 자리(B3)인지 △ | ①② |
| C5, C6 | 차로 단위 안내, 경유지 | `lane_routing_task`, 세이브 `gps_waypoint_storage` | ? | ① |
| C7 | SD 지도 자체 경로 | provider `--plan-route` | F ✔ | ① |

## D. 지도(고정된 것)

| # | 무엇 | 출처 | 상태 · 1.62.3.3 | 단계 |
|---|---|---|---|---|
| D1–D6, D15, D16 | 차로, 제한속도, 정지·양보 표지, 정지선·충돌 지점·우선권, 신호·차단기·요금소 칸, 건널목, 교통 구역 | 지도(TruckLib), ppd | F 차로 파일·event → T `/ets2/drive/lane` ✔ | ① |
| D7 | 플레이어에게 막힌 길 | `Buildings` scheme `player_limiter: true`(dead end, invisible wall, direction blocker). AI는 지나가고 게임 GPS는 피함 | F provider `player_blocked`·`through_closed` ✔(셋째 주행 충돌 위치와 맞음) | ① |
| D8 | 도로·prefab·node·곡선 플래그 | `GpsAvoid`, `FwdTruck`…, `AllowedVehicles` | K(provider는 소형차 전용 곡선·페리만 씀) | ① |
| D9 | 고정 물체 충돌 형상(벽·기둥) | `Model`·`Buildings`, prefab .pmc | K. .pmc 파서 없음 → 라이다 점유로 메꿈 | ② |
| D10 | 회사 부지 | `Company`, ppd `CompanyPoint`·`MapPoints`(윤곽)·`TriggerPoints` | F 야드 파일 C6·라이브러리 C8([42](../learning/42_trajectory_yard_sample_contracts.md)). 회사 807곳, 입구 755곳. 서술자의 92 %에 내비 곡선이 없어 부지 안 경로는 따로 계획 | ②③ |
| D11 | 부지 출입문 | `Gate` item, 세마포어 actor(kind 2, prefab uid 0) | 상태 T `SemaphoreState`, 지도 F C6 `gates`(계획에 안 씀). 지도 Gate와 짝짓기 실패 | ② |
| D12, D13 | 주유·정비·휴게·호텔·주차·계량소, 차고 | ppd SpawnPoints, `FuelPump`·`Service`·`Garage` | K. 지도 Trigger는 요금·계근·주차·문 용도뿐 | ④ |
| D14 | 페리·기차 | `Ferry` item | F `end_reason: ferry`, 경로 `gap` | ④ |
| D17–D19 | AI 궤적 item, 보행자·장식, 국경 | 지도 | K | ④ |

## E. 움직이는 것

| # | 무엇 | 출처 | 상태 · 1.62.3.3 | 단계 |
|---|---|---|---|---|
| E1–E3 | AI 차량, AI 트레일러, 주차 차량·트레일러 | 교통 관리자 배열 | T `TrafficState`(`kind`, `towed_by`) ✔. 주차 트레일러(종류 6) △ | ①② |
| E4 | AI가 앞으로 지날 차로 | `path_items` +0xF0 | T `TrafficState` `path_*`·`slot_*`(core 0.69.0). prefab 부분 node·곡선 번호 ✔, 교통 item 지도 uid △ | ① |
| E5 | AI 깜빡이 의도 구간 | `path_rules` `vehicle_lights_modifier`(+0x38: 2 왼, 3 오른) | T `blinker_*`(core 0.69.0) ✔ | ① |
| E6 | AI 실제 깜빡이 | 모델 객체 `veh+0x210`의 +0x1B8 u32 bit 20 왼·21 오른 | T `TrafficState.blinker_state`(0 꺼짐, 1 왼, 2 오른, 3 둘 다, 128 모름; core 0.72.0). 좌우 요청과 램프 비트 점멸 확인(2026-12-13). 비상등·화면 미확인. 브레이크등 못 찾음 | ① |
| E7 | AI 교차로 칸 점유 | `intersection_slot` 규칙. 항목 0x58바이트: +0x08 행위자(플레이어 포함), +0x28 **기다리는 상대**, +0x3C/+0x40 도착·통과, +0x44/+0x48 우선, +0x4C 대기, +0x50 플래그 | T `junction_*`·`slot_entry_*`(core 0.72.0; 교차로 16개·줄 48개 상한). AI와 플레이어 양방향 대기 관계 확인(2026-12-13). 우선 등급 의미 미확인 | ① |
| E8, E9 | 신호·차단기 상태 | `traffic_light_t`, `traffic_semaphore_actor` | T `SemaphoreState` ✔ | ①② |
| E10, E11, E15 | 게임 목록 거리, 열차, 경찰 | 메모리 | ?·△ | ①④ |
| E12 | 도로 차단·공사·사고 | def `journey_road_event`·`journey_detour`(런타임 생성), 교통 객체 `road_block`·`actor_block` | K(정의)/?(실시간 위치). dev 프로필에서는 끔 | ① |
| E13, E14 | 날씨·노면, 시각 | SDK `wipers`·`wheel.substance`, `game.time` | R/T | ① |

## F. 게임 이벤트 · G. 스택이 보내는 입력

- F1–F4(벌금 14종, 통행료, 페리·기차, 일 완료·취소): T `/ets2/game/events` △. F5–F7(주유, 충돌, 휴식)은 이벤트가 없어 간접(연료 증가, 마모·IMU, B9). F8 세션 바뀜 ✔, F9 메뉴·로딩(provider `not driving`) ✔.
- 입력은 loader의 SDK input 장치(semantical)로 갑니다. 프로필 mix에 `semantical.*`이 있어 바인딩은 그대로이고, 새 입력은 loader 등록 + 게임 재시작이 필요합니다. 게임 창이 전경일 때만 먹습니다.
- G1 조향·페달, G2 리타더·엔진브레이크, G3 깜빡이, G4 `activate`: 있음.
- G5 `attach`, G6 `parkingbrake`, G7 변속(`gearup`, `geardown`, `gear0`, `geardrive`, `gearreverse`, `drive`, `reverse`), G8 `light`·`hblight`·`flasher4way`, G9 `horn`, G10 `liftaxle`·`liftaxlet`, G12 `engine`, G13 크루즈: loader 0.50.0에 등록. G11 서스펜션은 안 넣음.
- G14 주유·수면·페리 대화, G15 일 선택: 입력 경로는 있으나 지금 열린 화면을 알 GT가 없음(?). G16 `quickpark`·`assistact1–6`: 뜻 모름. G17 메모리 쓰기: 쓰지 않음(core `field_writes: false`).

## 외부 검토 주장 확인 (2026-12-01) 결론

- 회사 서술자 210개 중 194개는 내비 곡선이 없음(16개는 PlayerOnly 곡선). 그래서 차로 파일은 부지 입구에서 끝납니다.
- 자리는 SDK에 없고 메모리 `player_job.target_placement*`·`selected_target`에만 있습니다. `parking_point_node_uid`는 주차된 교통 트럭 정의(`portal_def_override`)의 칸이라 일의 자리가 아닙니다.
- 지도 Trigger action에 주유·수면·페리·국경은 없습니다(요금·계근·주차·문). 주유·정비는 prefab 자리, 페리는 `Ferry` item.
- 입력 mix 이름: 상향등 `hblight`, 비상등 `flasher4way`(`hlight`·`hblinker`는 없음).

## 남은 확인(게임, 읽기 전용)

- `JobTarget` 값(B3, B3b): 일 받기 전 `economy.game_time`과 SDK `game.time`, 선택 뒤 `selected_spot` = route `goal`인지(C4). 순서는 [research/job_target](../../research/job_target/README.md) 6절.
- 일 받은 직후 미연결 일 트레일러의 SDK 위치(B5), 연결 순간 5륜–킹핀 거리, 후진 기어 진입과 `engine_gear` 음수(A6, A7).
- E6: +0x1B8 bit가 보이는 램프와 맞는지, 비상등이 3인지. E7: 플레이어 항목(행위자 종류 2)이 등록되는지, "기다리는 상대" 연결이 프레임 끝에 남는지, 교차로 종류와 우선 등급의 뜻, 거리·시각 단위, 실제 비용.
- E12 공사 현장의 교통 객체, 건널목 차단기 번호 규칙, direction blocker의 양방향 여부(D7, 지금 provider는 양방향 막힘으로 봄).
- 주차 완료 조건(사람 주차 기록), 수동·자동 요금소 `activate`, 주유·수면·페리 절차(④).

**근거가 약한 칸**: 속성 표 종류 번호의 뜻, `job_offer_data.trailer_place`(placement 배열; 앞뒤 차이는 트레일러 기준점 거리로 추정), quickpark·assistact의 뜻, E12 객체가 무작위 사건에 쓰이는지, D11 문이 prefab 모델의 문이라는 것, F6 crash 벌금이 경찰 있을 때만인지는 추정입니다. 근거 파일: SDK `research/sdk/include/common/*.h`, `ot/schema/1.62.3.3/fields.json`, TruckLib `ScsMap/`·`trucklib.models` 0.4.2, `research/job_target/`, `research/ai_reaction/`.

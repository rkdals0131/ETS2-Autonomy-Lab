[문서](../README.md) › [차량과 제어](README.md)

# 30. 실차 CAN에 해당하는 신호

실제 트럭 CAN(J1939)의 엔진·변속·제동 신호를 게임에서 얻는 곳입니다. 출처는 셋입니다: ① SDK 채널(Tier 0), ② 차량 물리 메모리(Tier 1, 읽기만: SDK에 없는 실제 엔진 토크, 변속기 출력 토크·회전, 바퀴별 브레이크 토크), ③ def 파일(정적 사양, [research/truck_spec.py](../../research/truck_spec.py)). ROS `/ets2/vehicle/powertrain`(`ets2_msgs/PowertrainState`)이 ①②를 함께 냅니다. ②는 릴레이가 Tier 1일 때만 채워지고(`drivetrain_available`) 없으면 NaN입니다. 끝의 `speed_limit_mps`(SDK `truck.navigation.speed.limit`, 0이면 제한 없음)는 ACC 설정 속도 상한입니다. 측정 트럭은 [29](29_reference_truck_dynamics.md)의 Scania S 6x2, 값 표는 [31](31_plant_parameters.md)입니다.

## 신호 대응

| J1939 | 신호 | 출처 | 비고 |
|---|---|---|---|
| EEC1 | 엔진 회전수 | SDK `truck.engine.rpm`, Tier 1 `engine_speed_radps` | 같은 값 |
| EEC1 | 실제 엔진 토크 | Tier 1 `engine_torque_nm` | Nm. 음수는 마찰(약 −270)·엔진브레이크(약 −3,000) |
| EEC1/EEC2 | 운전자 요구 토크·가속 페달 | SDK `truck.input.throttle`·`truck.effective.throttle` × def 토크 곡선 | 계산값 |
| ETC1 | 변속기 출력축 회전·출력 토크 | Tier 1 `output_shaft_speed_radps`·`output_torque_nm` | 회전 = 구동 바퀴 각속도 × 2.59. 토크는 리타더 포함 보고값 |
| ETC1, ETC2 | 클러치, 현재·선택 기어, 기어비 | SDK `truck.effective.clutch`·`truck.engine.gear`·`truck.displayed.gear`, Tier 1 `clutch`·`gear_ratio` | 기어비는 def와 일치, 중립 0 |
| ERC1 | 엔진브레이크, 리타더 단·비율 | SDK `truck.brake.motor`·`truck.brake.retarder`, Tier 1 `engine_brake`·`retarder_level` | 0/1, 단 / 0–1 |
| ERC1 | 리타더 실제 토크 | 출력 토크 − 0.933·기어비·(엔진 토크 − 5.75·엔진 각가속도) | 계산값(아래) |
| EBC1 | 브레이크 페달·적용 | SDK `truck.input.brake`·`truck.effective.brake` | |
| EBC2/EBC5 | 바퀴별 브레이크 토크 | Tier 1 `wheel_brake_torque_nm[]`, `trailer_wheel_brake_torque_nm[]`(core 0.41.0) | Nm, SDK 바퀴 순서. 들린 바퀴에도 값이 있어 접지 플래그와 같이 씀. 트레일러가 없으면 빈 배열 |
| EBC2, CCVS | 바퀴 속도, 차속·크루즈·주차 브레이크 | SDK `truck.wheel.angular_velocity[i]`, `truck.speed`·`truck.cruise_control`·`truck.brake.parking` | |
| AIR1, ET1, EFL/P1, VEP1, LFE, — | 공기압, 냉각수·오일 온도, 오일 압력, 배터리, 연료량·평균 소비, 브레이크 온도, 리프트 액슬 | SDK `truck.brake.air.pressure`, `truck.water/oil.temperature`, `truck.oil.pressure`, `truck.battery.voltage`, `truck.fuel.amount`·`truck.fuel.consumption.average`, `truck.brake.temperature`, `truck.lift_axle`·`truck.wheel.lift[i]` | psi, °C, V. 차량 중량(CVW)은 def 정적값(약 12.0 t) |

트레일러(core 0.40.0): SDK `trailer.0.*` 채널(연결, 자세, 속도·가속도, 바퀴별 접지·각속도·서스펜션·리프트)로 히치 각을 직접 구할 수 있습니다(실차라면 추정할 값). `ot.cmd configs`(파이프 `configs`)가 트럭 밖 SDK 구성을 id별로 돌려줍니다: `trailer.0`(바퀴·히치·차체), `job`(화물 id·질량), `controls`(`shifter.type`: 자동 `automatic`, 시퀀셜 `manual`), `hshifter`, `substances`.

## 메모리 위치와 찾은 방법

플레이어 actor(스키마 controller → player actor)와 그 vehicle(actor+0x18)에서 시작합니다. 오프셋은 빌드마다 `ot/schema/<버전>/fields.json`의 `vehicle_drivetrain`, 읽는 코드는 `ot/native/vehicle.cpp`의 `read_vehicle_drivetrain`입니다.

| 값 | 1.62.3.3 (core 0.64.0부터) | 1.61.1.9 (core 0.39.0–0.62.x) |
|---|---|---|
| 구동계 물리 객체 P | vehicle+0x150 → | 같음 |
| 엔진 각속도, 출력축 각속도 (rad/s) | P+0x2e0, P+0x2ec | 같음 |
| 엔진 토크, 출력 토크 (Nm), 기어비 | P+0x2f4, P+0x2d4, P+0x2c4 | 같음 |
| 클러치 | **P+0x338** | P+0x330 |
| 바퀴별 브레이크 토크 | P+0x260 → float[바퀴 수] | 같음 |
| 리타더 비율, 엔진브레이크 | **플레이어 actor+0x3f0, +0x3f8**(`instruments_object: "actor"`) | vehicle+0x1820 → +0x3e8, +0x3f0 |
| 첫 트레일러 차량 객체 | **vehicle+0x1580** →(트럭과 같은 구조: +0x150 → +0x260) | vehicle+0x15a8 → |

- 근거(Ghidra): 1.62.3.3 리타더·엔진브레이크 설정 함수 `0x5E66C0`·`0x5E6880`(1.61.1.9 `0x5E7D10`·`0x5E7ED0`)이 actor에 씁니다. 1.61.1.9의 vehicle+0x1820은 플레이어 actor(`[controller+0x31B0]`)로 돌아가는 포인터였습니다. 구동계 물리 생성자 `0x8E4310`(1.61.1.9 `0x905670`)이 0x2FC에 8바이트를 끼워 클러치만 옮겼습니다(쓰는 곳 `0x8E6AB0`, 1.61.1.9 `0x907FD5`). 트레일러 포인터는 그것을 읽는 함수 4개에서 확인했습니다.
- 1.62.3.3 게임 확인은 정차 공회전뿐입니다. 엔진 회전·엔진 토크·출력축 회전(× 2.59 = 뒤 바퀴 각속도)은 SDK와 맞고, 클러치·기어비·리타더·엔진브레이크는 0이 아닌 값으로 확인하지 못했습니다 △. 시동 끔 정차 중에는 뒤 차축 바퀴 브레이크 토크가 1.6만–2.6만 Nm로 나옵니다 △.
- 1.61.1.9에서 처음 찾은 방법: [can_scan.py](../../research/can_scan.py)가 vehicle과 포인터 대상 2단계를 5 Hz로 읽으며 SDK 채널과 상관을 누적하고, [can_probe.py](../../research/can_probe.py)가 후보를 30 Hz로 대조했습니다(`PROCESS_VM_READ | PROCESS_QUERY_INFORMATION`만). 이 오프셋은 `rebase_rvas.py`가 옮기지 않으므로 업데이트 때는 필드를 쓰는 함수를 두 빌드에서 디컴파일해 비교합니다.

## 물리 검증

- 출력 토크: `output_torque × 2.59 / 0.506 − 3.0·v² = m·a + c·m·g`로 트럭 단독 m 11,967 kg, c 0.0072가 나와 def 축 kerb·캐빈·연료와 타이어 구름 저항에 맞습니다. 다만 출력 토크 채널은 보고용 계산이라 동역학에는 엔진 토크 × 기어비를 씁니다([31 변속기](31_plant_parameters.md#변속기)).
- 엔진 토크: 전부하가 def `2700 × torque_curve`와 1 % 안에서 같습니다. 마찰은 약 −217 − 0.05·rpm Nm, 엔진브레이크는 1,100–2,200 rpm에서 약 −3,000 Nm로 평평합니다(**기어 고정 맵**, `gear-20261020-151650`, [gear_test.py](../../apps/sysid/gear_test.py)).
- 리타더: def `auxiliary_brakes`가 단별 (비율, 엔진브레이크 여부, 뜻 모를 셋째 값)을 정합니다. G33CM-R은 0.2·0.4·0.6·0.8과 1.0 + 엔진브레이크입니다. 출력축 리타더 토크는 관성 항을 넣은 위 식으로 계산하면 기어와 무관하게 출력축 회전에 거의 비례합니다. 관성 항 없이 효율 0.905(타력 비율)로 계산한 옛 표는 저단에서 관성 몫이 섞입니다.
- **브레이크와 리타더 다시 보기**: 바퀴 브레이크 토크는 명령 다음 프레임에 목표값이 되어 압력 지연이 없습니다. 바퀴 0–5 rad/s에서 같은 입력의 토크가 약 1.6배(def `braking_curve_peak_rel 1.5`)입니다. 자동 엔진브레이크(`g_motor_brake_auto 1`)는 브레이크 0.5·1.0에서 `truck.brake.motor` 플래그 없이 엔진 토크를 약 −3,000 Nm로 만듭니다. 바퀴 토크 채널로는 감속의 힘 수지가 닫히지 않습니다([31 ACC용 측정](31_plant_parameters.md#acc용-측정-2026-10-20-밤)).

## 정적 사양(EC1에 해당)

`py -3 research/truck_spec.py`가 최신 세이브를 복호해 SDK 트럭 구성과 맞는 소유 트럭을 고르고 def를 모드 우선 순서로 읽습니다. 레퍼런스 트럭: DC16 520(2,700 Nm), G33CM-R(14+8단, 종감속 2.59, 변속 0.7 s, 리타더 5단), 6x2 롱 태그리프트(축 kerb 합 9,820 kg), 타이어 구름 저항 앞 6.5·뒤 7.5 kg/t, 젖은 노면 접지 0.9. 전역 물리는 RTP 9.2가 덮어씁니다(공기 저항 3.0·v², 브레이크 최대 온도 200 °C, 브레이크 균형 1.1). 값 목록은 [31](31_plant_parameters.md)입니다.

## 남은 것

순간 연료율, ABS·ESC 플래그(슬립은 바퀴 각속도와 차속으로 계산), 엔진 부하율(EEC2)은 찾지 못했습니다. 1.62.3.3의 클러치·기어비·리타더·엔진브레이크 오프셋은 주행 중 값으로 확인해야 합니다.

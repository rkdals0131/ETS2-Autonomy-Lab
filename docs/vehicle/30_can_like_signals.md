# 30. 실차 CAN에 해당하는 신호

`/ets2/vehicle/powertrain`은 SDK와 읽기 전용 Tier 1 신호를 합친다. `drivetrain_available`이 거짓이면 구동계 측정값은 NaN이다. `speed_limit_mps`가 0이면 제한이 없다. [정적 사양](../../research/truck_spec.py)과 [측정 차량](29_reference_truck_dynamics.md)을 함께 확인한다.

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
- 1.62.3.3 게임 확인은 정차 공회전뿐입니다. 엔진 회전·엔진 토크·출력축 회전(× 2.59 = 뒤 바퀴 각속도)은 SDK와 맞고, 클러치·기어비·리타더·엔진브레이크는 0이 아닌 값으로 확인하지 못했습니다 △. 시동 끔 정차 중에는 뒤 차축 바퀴 브레이크 토크가 1.6만–2.6만 Nm로 나옵니다 △.

## 물리 검증
- 출력 토크: `output_torque × 2.59 / 0.506 − 3.0·v² = m·a + c·m·g`로 트럭 단독 m 11,967 kg, c 0.0072가 나와 def 축 kerb·캐빈·연료와 타이어 구름 저항에 맞습니다. 다만 출력 토크 채널은 보고용 계산이라 동역학에는 엔진 토크 × 기어비를 씁니다([31 변속기](31_plant_parameters.md#변속기)).
- 자동 엔진브레이크는 플래그 변화 없이 토크에 나타날 수 있다. 바퀴 토크만으로 감속을 복원하지 않는다. [ACC 측정](31_plant_parameters.md#acc용-측정-2026-10-20-밤)을 참고한다.

이전 기록은 `git show d83ecea:docs/vehicle/30_can_like_signals.md`에서 확인한다.

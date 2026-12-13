[문서](../README.md) › [게임에서 읽는 것](README.md)

# 34. 게임 메모리의 교통 상태 읽기

판단 계층이 쓸 바뀌는 게임 상태(신호등·차단기, AI 차량의 트레일러·차종·앞길)를 게임 메모리에서 읽어 GT 토픽으로 냅니다. 배경은 [01 G4](../base/01_requirements_and_decisions.md)와 [33](../learning/33_learned_planner_research.md)입니다. 표시: ✔ 게임 1.62.3.3 실측, △ 미확인, "정적"은 실행 파일 디스어셈블.

## 방향

- 바뀌지 않는 것(위치, 걸린 차로 곡선)은 provider가 차로 파일 event로, 바뀌는 것(상태, 남은 시간)은 core가 SDK 프레임 끝에 메모리에서 읽어 토픽으로 냅니다. 둘은 (prefab uid, 세마포어 번호)로 잇습니다.
- 버린 대안: 전부 메모리에서 읽기(교통 그래프·규칙 객체 구조가 풀려 있지 않고 업데이트마다 다시 찾아야 함. 지도 읽기는 지도 전체에서 검증되고 게임 없이 시험됨), 상태를 provider 파일로 보내기(0.5 s마다 쓰여 신호에는 늦음).
- 현재: core 0.65.0이 교통 GT에 AI 트레일러·가속도·차종을, `/ets2/ground_truth/semaphores`에 신호·차단기를 냅니다. 0.66.0이 주차 차량, 0.69.0이 AI 앞길·깜빡이 의도를 더했습니다. 토픽을 프로브와 대조했습니다 ✔.
- 오프셋은 `ot/schema/<버전>/fields.json`의 힌트이고 읽을 때마다 값을 검사합니다. 걸린 항목만 빼고 `error`에 이유를 남깁니다([01 S4](../base/01_requirements_and_decisions.md)).

## 게임 메모리에 있는 것

출발점은 ETS2LA 플러그인 헤더(`research/sources/ETS2LA_plugin-3b01d90b5be2/src/prism`, 게임 1.60)이고, 아래 값은 1.62.3.3 기준입니다.

| 항목 | 위치 | 확인 |
|---|---|---|
| 뿌리 포인터 | base_ctrl RVA `0x3714FB0`(주변 지도 item 배열 `+0x650`), 교통 관리자 RVA `0x3715000` | 정적 ✔ |
| 교통 관리자 배열(머리 0x28바이트: vtable, 자료, 크기, 용량, 할당자) | `+0xF0` 첫 스폰 배열(항목 16바이트), `+0x120` 둘째 스폰 배열, `+0x1E8` 객체 포인터 배열(주차 차량 5, 주차 트레일러 6, 세마포어 actor), `+0x210` 플레이어 차량 | ✔ |
| 신호등 규칙 `traffic_light_t` | 상태 `+0x70`, 남은 시간 f32 `+0xB8`. 가상 함수 RVA `0x1301910`이 상태 1·2·4·8일 때 `+0xB8`을 돌려줌 | ✔ |
| 신호 시간표(같은 객체) | `+0x80`부터 8바이트씩 녹색·황색·적색·적색 뒤 황색(µs), `+0xA0` 주기, `+0xA8` 신호별 시작 차이, `+0xB0`·`+0xB4` 휴면 시작·끝(하루의 분) | ✔ |
| 차단기 `traffic_semaphore_actor_t` | 상태 `+0x108`(1바이트), 여닫는 시간 `+0x118`·`+0x128`, 진행 시간 `+0x13C`, 규칙 포인터 `+0x100` | 닫힘만 ✔ |
| 종류 판별 | 신호등 규칙 `0x2000`, 세마포어 actor 7 | 정적 ✔ |
| AI 트럭의 트레일러 | `traffic_ai_vehicle_t::trailer` `+0x418`, 이어진 트레일러 `slave_trailer` `+0x2F8` | ✔ |
| AI 가속도 | 물리 객체의 속도 다음 칸 `+0x74` | 대조 △ |
| AI 차종 이름 | `vehicle_id_name` `+0x518`, `vehicle_type_name` `+0x538` | ✔ |
| AI 앞길·규칙 | `path_items` `+0xF0`, `path_rules` `+0x198`([아래](#ai-차량의-앞길과-의도-ai-intent)) | ✔ |
| 주차 차량 | vtable RVA `0x2413B40`, 자세 `+0x28`, 상자 `+0x48`(최소·최대 xyz, 원점은 중심이 아님) | 종류 5 ✔, 6 △ |

- 상태 값. 신호등: 0 꺼짐, 1 황색(적색으로), 2 적색, 4 적색 뒤 황색, 8 녹색, 32 휴면(밤의 황색 점멸, 남은 시간 0). 차단기: 0 닫히는 중, 1 닫힘, 2 열리는 중, 3 열림, 4 생성 때 값(뜻 모름).
- 1.62.3.3에서 교통 관리자 `+0x118`에 8바이트 멤버가 끼어 그 뒤가 밀렸고(1.60 값 `0x118`·`0x1E0`), AI 차량 이름도 1.60 헤더보다 8바이트 밀렸습니다. 옛 값이면 교통 GT와 카메라용 객체 GT가 통째로 빠지므로, 배열 머리가 그럴듯하지 않으면 그 배열만 뺍니다.
- 트레일러(종류 3)는 스폰 배열에 없고 견인차의 트레일러 포인터로만 닿습니다. 그래서 0.65.0 전 교통 GT는 세미트레일러를 견인차 상자 하나로 냈고, 트레일러가 ACC 앞차 거리·차선 변경 간격·점유에서 빠졌습니다.

## 신호 시간표

- 순서는 녹색 → 황색 → 적색입니다. 한 교차로의 신호는 같은 주기를 쓰고 주기 안의 위치는 `(공통 시각 + 시작 차이) mod 주기`입니다 ✔. 그래서 한 번 읽은 상태·남은 시간과 시간표로 이후 변화를 계산할 수 있습니다.
- 잰 예: `057be2c3c76b0001` 녹 16·황 3·적 24 s(주기 43 s, 시작 차이 0·22 s), `04ba11321f870001` 주기 51 s(차이 0·30 s), 적색 뒤 황색은 길이 0. 휴면은 본 신호 모두 1410–270분(23:30–04:30).
- 신호 actor `+0xCC`는 켜진 등으로 보입니다(적 `0x21210`, 녹 `0x84210`, 황 `0x12210`) △.

## 신호등·차단기: 지도와 메모리 잇기

### 지도 쪽(바뀌지 않는 것)

- 서술자의 내비 곡선마다 걸린 `SemaphoreId`가 있고 세마포어 목록에 종류가 있습니다. provider는 경로 위 (prefab, `SemaphoreId`)마다 event를 냅니다: `type`(`traffic_light`·`toll_gate`), `s`(곡선 시작, 정지선 부근), `s_locator`(기둥·차단기 위치를 경로에 내린 거리), `prefab`, `semaphore`, `semaphore_type`, `descriptor_type`, `profile`. 규칙은 [provider 문서](../../bridge/map_lane_provider/README.md)의 "신호 event의 지도 키"입니다.
- `UseProfile`이면 프로필 칸에서 실제 종류를 먼저 구합니다. 차단기 종류(`BarrierManualTimed`, `BarrierDistanceActivated`, `BarrierGas`, `BarrierAutomatic`)는 `toll_gate`, 모델뿐인 것과 논리 전용 신호는 뺍니다. 같은 번호를 맞은편 진입로와 나눠 쓰는 교차로가 있어 신호등 `s_locator`는 진행 방향 60° 안의 위치만 봅니다.
- SD 지도 캐시(형식 5)는 신호등과 차단기를 구분합니다. 경로 비용: 신호등 10 s, 톨게이트·주유소 차단기 20 s, 철도 건널목 0 s.
- 톨게이트(지도 기준): 칸 선택은 차로 추종 규칙이 정하고 `lanes_ok`는 칸 종류를 구분하지 않습니다. △ 트럭 곡선이 프로필에 칸 없는 번호에만 걸리는 톨게이트가 많고(`tollgate_small_01_fr`, 발칸·덴마크·베네룩스 대부분), 이런 곳은 `traffic_light`(`UseProfile`)로 나가 신호 정지를 켜면 "상태 모름"으로 섭니다([32](../driving/32_behavior_planner.md)).
- 차고·회사 부지 출입문 차단기는 서술자 세마포어와 맞지 않아 키가 없습니다(추론).

### 메모리 쪽(바뀌는 것)

base_ctrl 주변 item 배열에서 prefab(종류 4) → uid `+0x40`, segment `+0x48` → segment 세마포어 배열 `+0x80`(항목 16바이트: 번호, `type_raw`, actor) → actor(종류 7)의 규칙 `+0x100` → 신호등(`0x2000`)이면 규칙의 상태·남은 시간·시간표, 아니면 actor의 차단기 상태.

### 잇는 키

- 키는 (prefab uid, 세마포어 번호)이고 **메모리의 번호는 서술자의 `SemaphoreId`입니다** ✔(신호 18개가 위치 0.01 m 안에서 일치). 배열 순서는 서술자 목록 순서에서 게임에 없는 항목을 뺀 것이라 번호와 다릅니다.
- `type_raw`는 프로필 칸의 종류 값입니다(TruckLib `SemaphoreType`: 3 부도로 신호, 4 주도로 신호). 게임은 모델뿐인 칸을 배열에 넣지 않는 것으로 보입니다(추론).
- △ `TrafficLightVirtual`·`ModelOnly`가 직접 적힌 서술자(북유럽 주·부도로 교차로), 톨게이트·건널목(`id_map`)·주유소의 번호 규칙.

## 메시지 설계

core 0.65.0, `ets2_msgs` 0.6.0, 읽기 코드 `ot/native/world_read.hpp`.

**`ets2_msgs/TrafficState`에 더한 칸**

| 칸 | 내용 |
|---|---|
| `accel_mps2[]` | 가속도 |
| `towed_by[]` | 0이면 차량. 트레일러면 그것을 끄는 차량이나 앞 트레일러의 id |
| `model[]` | 차량 이름(예: `traffic.daf.2021.xg_6x2`). 트레일러는 빈 문자열 |
| `kind[]` | 차종(예: `truck_semi`). 트레일러 `trailer`, 주차 `parked_vehicle`·`parked_trailer`(속도 0, id는 객체 주소) |

- 트레일러는 차량과 같은 배열에 상자로 들어가, 상자를 쓰는 소비자(앞차 선택, 간격 판정, 점유)가 코드 변경 없이 봅니다. 앞차가 견인차에서 트레일러로 바뀌어도 앞차 추적은 이어 갑니다(`control/lane_gap.hpp`의 `combination_of`).
- 교통 항목은 자차에서 가까운 순 256개, 신호는 64개까지이고 차량과 그 트레일러는 함께 남거나 빠집니다. 잘린 개수는 `error`에 남습니다.

**`ets2_msgs/SemaphoreState`, 토픽 `/ets2/ground_truth/semaphores`**(릴레이가 구독자가 있을 때만 켬)

| 칸 | 내용 |
|---|---|
| `header`, `sdk_frame`, `available`, `error` | `TrafficState`와 같은 뜻 |
| `prefab_uid[]`, `number[]`, `type_raw[]` | 잇는 키(prefab 없이 찾은 actor는 uid 0)와 배열 항목의 둘째 값 |
| `kind[]` | 1 신호등, 2 차단기 |
| `x[]`, `y[]`, `z[]`, `yaw[]` | ROS world |
| `state[]`, `time_remaining_s[]` | 게임 값 그대로([상태 값](#게임-메모리에-있는-것)), 신호등의 남은 시간(차단기 NaN) |
| `green_s[]`, `amber_s[]`, `red_s[]`, `red_amber_s[]`, `cycle_s[]`, `offset_s[]` | 신호 시간표(차단기 NaN) |
| `sleep_from_min[]`, `sleep_to_min[]` | 휴면 시간대(`int32`, 모르면 −1) |

**상태 링 `Local\OT_State`**: 형식 2, 칸 262,144바이트(`ot/native/ipc_layout.hpp`의 `slot_bytes`). 예산은 교통 256 × 512 B + 신호 64 × 384 B + 나머지 106,496 B(`static_assert`)이고, 그래도 넘으면 두 목록을 비우고 한 번만 다시 직렬화해 `cuts`에 셉니다. 옛 64 KiB 칸은 넘으면 자차 자세까지 그 프레임을 통째로 버렸고 붐비는 도시에서 넘을 수 있었습니다. 릴레이와 `otpy`는 형식 번호가 다르면 분명한 오류로 끝납니다. C++끼리도 JSON으로 주고받는 비용이 게임에서 보이면 교통·신호만 이진으로 싣거나 신호를 10 Hz로 낮춥니다.

**프레임마다 처음부터 훑기**: prefab·actor 포인터를 프레임 사이에 기억하는 설계는 버렸습니다. 게임이 구역을 내리거나 원소를 바꾸면 해제된 메모리를 읽게 되고, SEH로 감싼 `copy_memory`는 크래시만 막습니다. 기억하는 것은 해제될 수 없는 vtable 종류 판별뿐입니다.

## 목적지 주행에 아직 없는 GT (2026-12-01)

사용자가 정한 순서입니다. 꾸러미 번호는 [35](../project/35_remaining_work_plan.md)의 것입니다.

| 순서 | 무엇 | 출처 | 상태 |
|---|---|---|---|
| 1 | 주차 차량·트레일러 | 메모리, 교통 관리자 `+0x1E8` | core 0.66.0(P4-1) |
| 2a | 교차로 충돌 지점과 우선권 | 지도, 서술자 `Intersections`·`PriorityModifier`·`Blinker` | [39](../driving/39_junction_conflicts.md) |
| 2b | 앞쪽 제한속도 변화 | 지도, 표지판 `traffic_rule`, `speed_limits.sii`, prefab `TrafficRule` | provider `speed_limit` event(P2-8). 플레이어의 경로 목록은 지금·다음 구간뿐이라 메모리로는 못 읽음 |
| 2c | 앞쪽 차로 증감, 톨게이트 칸 정보 | 지도, [37](37_lane_graph_file.md)의 `next`·`prev` | P2-9 |
| 3 | AI 의도(앞길, 회전, 깜빡이) | 메모리, `path_items`·`path_rules` | core 0.69.0(P4-2). 실제 점등 △ |
| 4 | 벌금·통행료·페리 이벤트, 결제 키 | SDK gameplay 이벤트, 입력 `activate` | [아래](#벌금-이벤트) |

## AI 차량의 앞길과 의도 (AI intent)

게임은 AI의 길을 1 km 넘게 앞까지 정해 둡니다. 경로 항목은 공유되는 게임의 차로 객체이고 항목 0이 지금 차로입니다. core 스키마 `traffic_intent`와 [41](41_gt_inventory.md) E4·E5가 같은 내용을 씁니다.

| 경로 항목 칸 | 내용 |
|---|---|
| `+0x00` | vtable: 도로 차로 RVA `0x24141E0`(종류 `0x500000`), prefab 곡선 묶음 `0x2414CA0`(`0x600000`) |
| `+0x70` f32, `+0x78` | 길이(m), 교통 item 객체(도로 `0x100000`, prefab `0x200000`) |
| `+0x74` 비트 16–19·20–23 | 들어오는·나가는 지도 node 번호 + 1(prefab 안에서 시작하면 0) |
| `+0x77`, `+0x80`·`+0x84` | 지도 prefab 번호, 내비 곡선 첫·끝 번호 |
| `+0x48` 배열 | 그 항목 위의 규칙 목록(가능성 높음) |
| 교통 item `+0x250`·`+0x258` | 지도 uid, 지도 item 목록(정적만 △) |

규칙 객체 공통 칸: `+0x18` 놓인 경로 항목, `+0x20` 항목 시작부터 거리(m), `+0x28` 구간 길이(`FLT_MAX`면 끝이 열림). 목록은 항목 순·위치 순이고 지나간 규칙은 빠집니다.

| 종류 | 푼 칸 |
|---|---|
| `0x1000 speed_limit` | `+0x38` f32 m/s(표지판 자리 값) |
| `0xd000 priority_modifier` | `+0x38` i32 = 지도 `PriorityModifier`, 구간은 곡선 전체 |
| `0x6000 vehicle_lights_modifier` | `+0x38` 2 왼쪽, 3 오른쪽(지도 `Blinker`는 왼쪽 4, 오른쪽 2), 구간은 깜빡이 곡선 |
| `0x10000 intersection_slot` | 크기 0x78. `+0x48` 곡선 번호, `+0x4C` 곡선 위 시작 = max(0, 위치 − 반경), `+0x50` 반경. `+0x58`–`+0x70`은 점유 목록으로 보임 △ |
| `0x14000 traffic_semaphore_stop_point` | `+0x38` 차단기·신호 규칙 객체 |
| `0x13000 traffic_curvature`, `0x9000 traffic_item_property` | 모름 △ |

- 아직 들어가지 않은 부분의 곡선 위 교차 레코드에는 모두 칸이 있습니다. 지난 칸이 언제 빠지는지는 △입니다. planner가 이것으로 출구 의도를 판정합니다([39](../driving/39_junction_conflicts.md)).
- core 0.72.0은 교차로 칸 점유와 대기 상대, 깜빡이 작동 요청을 읽습니다([41 E6·E7](41_gt_inventory.md)). 상대 주소가 0이면 `WAITS_NONE`, 0이 아닌데 항목을 읽지 못하면 `WAITS_UNREADABLE`입니다. 게임 메모리에서 AI 사이 대기 관계와 방향지시등 요청에 따른 램프 비트 점멸을 확인했습니다. 프레임 끝의 대기 관계와 화면 표시는 미확인입니다.
- AI 차량의 현재 항목 포인터 `+0x88`과 그 위의 거리 `+0x90`은 [정적 분석](../../research/ai_reaction/README.md#ai-차량의-현재-구간과-감속)에서 확인했습니다. [게임 대조](../../research/ai_reaction/README.md#2026-12-13-게임-대조-16233)에서 4,550건 중 602건은 현재 항목이 첫 항목과 달랐습니다. `path_progress_m`는 첫 항목 기준이라 현재 스키마에서는 NaN으로 둡니다. 첫 항목과 현재 항목이 같은 경우에만 거리를 직접 쓸 수 있습니다.

## 벌금 이벤트

loader 0.49.0·core 0.67.0이 SDK gameplay 이벤트(`player.fined`, `player.tollgate.paid`, `player.use.ferry`·`train`, `job.delivered`·`cancelled` 등)를 `/ets2/game/events`(JSON 한 줄, 속성은 SDK 헤더 이름)로 냅니다. 수동 요금소 결제 키는 `DriveCommand.activate_presses`(게임 제어 `activate`)입니다. 판단 평가와 학습 보상에 씁니다.

## 프로브

`research/world_probe.py`는 게임을 조회·읽기 권한으로만 열고 결과를 `research/live/<날짜>-world-probe/`(Git 제외)에 JSON으로 남깁니다. 게임 업데이트 뒤 오프셋을 다시 찾아 스키마 힌트를 고치는 도구입니다. 옵션: `--static-only`(게임 없이 패턴 대조), `--once`(한 번 읽기, `--paths`로 AI 경로 덤프), `--watch 60 --hz 10`(신호·차단기 반복).

- 버전은 힌트입니다. 다르면 경고하고, 포인터는 패턴 후보를 모두 따라가 고르고, 검사에 걸린 오프셋은 힌트 ±0x80을 훑어 `search.discovered`에, 못 찾은 것은 `search.not_found`에 남깁니다. 멈추는 것은 프로세스를 못 열거나 두 뿌리 포인터를 못 찾을 때뿐입니다. 미확인 오프셋은 `LAYOUT` 한 곳에 있습니다.

## 진행 기록

- 2026-11-30: 1.62.3.3에서 신호·차단기·AI 트레일러·차종을 읽고 키를 지도와 대조해 확정. core 0.65.0의 두 토픽이 프로브와 위치·키·시간표까지 일치(`cuts`·`dropped` 0). 2026-12-01: 주차 차량(0.66.0), AI 경로 항목·규칙 해독. 2026-12-02: AI 의도(0.69.0).
- 남은 확인: 차단기 여닫힘 변화, 톨게이트의 번호 규칙과 주변 item 목록에 잡히는 거리, 직접 적힌 논리 전용 신호, 교통이 많을 때의 프레임 끝 처리 시간.

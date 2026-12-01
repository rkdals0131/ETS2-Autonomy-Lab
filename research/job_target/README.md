# 지금 배달의 목표 주차 칸과 연결할 트레일러 (P5-1)

1.62.3.3 `eurotrucks2.exe`(sha256 `055ec534…`)를 정적으로 분석한 결과와, 게임에서 읽기 전용으로 확인할 도구입니다. 2026-12-01에 게임 없이 조사했습니다. 메모리 값은 아직 한 번도 읽지 않았습니다.

- 표기: **정적✔** = 실행 파일의 코드·표로 둘 이상의 근거가 맞음. **오프라인✔** = 세이브·지도 파일로 맞춰 봄. **추정** = 한 근거뿐이거나 함수의 뜻을 짐작함. **게임 △** = 게임에서 확인할 것.
- 함수와 전역은 이미지 RVA(base 0x140000000 기준)입니다. Ghidra 1.62.3.3 프로젝트를 `-readOnly`로 열어 디컴파일했습니다(`research/ghidra/scripts/DecompileFunctions.java`, 출력은 scratch에만 둠).

## 1. 사슬

| 단계 | 값 | 근거 | 등급 |
|---|---|---|---|
| economy 인스턴스 | `[exe + 0x30AA900]` | (a) "Economy not present." 앞의 `cmp qword [0x30AA900],0`(0x3FDE45). (b) economy 메서드 0x4A2E10이 `mov [0x30AA900],rcx`로 자신을 저장한 뒤 SDK 채널 `game.time`(economy+0x19C), `multiplayer.time.offset`, `rest.stop`, `mandatory.break`를 등록. (c) 소멸자 0x4A5740이 0으로 비움. (d) 코드 참조 1,047곳 중 `[G]+0x18`이 464곳, `[G]+0x18 → +0x28`이 49곳. (e) 은행 `[G]+0x10 → +0x10`(0x1187443)이 SPF 프레임워크의 economy→bank 오프셋과 같음 | 정적✔ |
| economy 클래스 | 서술자 0x1E4AAC0, 크기 0x1DF0, vtable 0x229D3D8 | 속성 표 0x2DB71E0. `[G]+0x1D40`, `+0x1DD8` 같은 접근이 크기 안 | 정적✔ |
| economy → player | `+0x18` (link) | 속성 표 `player` +0x18. 세이브의 `economy { bank, player, … }` 순서와 같음 | 정적✔ |
| player 클래스 | 서술자 0x1E4C170, 크기 0x440, vtable 0x22D4220 | 속성 표 0x2DCB5D0 | 정적✔ |
| player → current_job | `+0x28` (link, 없으면 0) | 일을 받는 함수 0x7890F0이 player_job을 만들고 0x5FF430이 `player+0x28`에 넣음. 주차 화면 0x10A6FC0, 주차 판정 0x5FE770 등이 `[G]+0x18 → +0x28`로 읽음 | 정적✔ |
| player_job 클래스 | 서술자 0x1E4BB00, 크기 0x1F0, 부모 `job_info`(0x1E50100, 0x58) | 서술자 +0x18 부모 포인터 | 정적✔ |
| 일 트레일러 actor | `[[exe + 0x3714FB0] + 0x31B0] + 0xC8` (`game_trailer_actor`) | 0x7890F0이 회사에서 꺼낸 트레일러 actor를 0x5F7850에 넘기고, 0x5F7850이 플레이어 actor+0xC8에 넣음(연결 전). 0x5FE770이 같은 칸을 트레일러로 씀 | 정적✔(연결 전에도 들어 있다는 것은 추정) |

base_ctrl(0x3714FB0)과 플레이어 actor(+0x31B0)는 core와 provider가 이미 쓰는 값입니다.

### 쓰지 말 칸
`player.assigned_trailer`(+0x360), `trailer_placement`(+0x368), `assigned_trailer_connected`(+0x3B0), `assigned_truck`(+0x338), `truck_placement`(+0x340), `my_trailer`(+0x3E8)는 1.62의 `player_vehicles` 구조 이전 칸입니다. 이 칸을 건드리는 코드는 생성자(0x5F5860), 소멸자(0x5F3C50), 세이브를 읽은 뒤 이 값을 `player_vehicles` 유닛으로 옮기는 함수(0x5F61A0) 셋과 0x5FA410 한 곳뿐입니다. 1.62 세이브에서도 모두 0과 null이었습니다. 실시간 값이 아닙니다(추정, 강함). 지금 트레일러 데이터 유닛은 `player.assigned_vehicles`(+0xA0) → `player_vehicles.trailer`(+0x48)이고, 물리 actor는 위 표의 actor+0xC8입니다.

## 2. 칸 형식

### placement_t (0x20바이트)
`float x, y, z` (512 m 칸 안의 좌표) + `int16 cell_x, cell_z` + `float qw, qx, qy, qz`.
세계 좌표 = (x + 512·cell_x, y, z + 512·cell_z). 회전은 쿼터니언(w, x, y, z), 앞쪽은 지역 −Z입니다.

- 근거: 빈 자리 검사 0x5A7340(`(float)int16[+0xC]·512 + x`, `int16[+0xE]` 로 z, 길이 0이고 `qw == 1`이면 빈 것), 0x5FCD20·0x5FE770의 같은 계산, 자리를 채우는 0x787130(지도 node의 int32 고정소수 좌표 `/256`을 `x & 0x1FFFF`, `>>17`로 나눠 넣음). `research/read_live_memory.py`의 `placement()`(ETS2LA)와 같은 배치입니다. 정적✔
- 없는 자리: 0x787130이 고를 자리가 없으면 `y = 1e20`, 회전 (1,0,0,0)을 씁니다. 게임은 `y < 1e20`일 때만 유효로 봅니다. 정적✔
- 세이브 텍스트는 세계 좌표로 씁니다(`(x, y, z) (w; x, y, z)`, `&8자리`는 float 비트). 오프라인✔(아래 4절)

### player_job 칸 (부모 job_info 포함)

| 칸 | 오프셋 | 형식 | 뜻 |
|---|---|---|---|
| cargo | +0x10 | named link | 화물 def 유닛 |
| source_company / target_company | +0x28 / +0x30 | named link | 회사 유닛(`company`). `+0x68 permanent_data` → `company_permanent`, 그 `+0x30 sort_name` 문자열(`{vtable, char*, u32, u32}`, char*는 +8)이 회사 id |
| start_time | +0x3C | u32 | 일을 받은 게임 시각(분). 0x7890F0이 `economy.game_time`을 복사 |
| planned_distance_km / urgency | +0x40 / +0x46 | u16 | |
| company_truck / company_trailer | +0x58 / +0x60 | link | 회사 트레일러 일이면 트레일러 데이터 유닛 |
| **target_placement** | +0x68 | placement | **쉬움** 자리 |
| **target_placement_medium** | +0x88 | placement | **보통** 자리 |
| **target_placement_hard** | +0xA8 | placement | **어려움** 자리 |
| target_placement_rigid | +0xC8 | placement | 단차(트레일러 없는 트럭)용. 트레일러 일의 채우기 경로(0x787130)는 쓰지 않음. 1.62.3.3 회사 서술자 210개에 UnloadRigid 자리 0개(docs/41) |
| (이름 없음) | +0xE8 | byte | 쉬움과 보통·어려움 중 하나가 함께 있으면 1(0x5A5590). 선택 함수를 고름 |
| **selected_target** | +0xEC | u32 | 0xFFFFFFFF 고르지 않음, 0 쉬움, 1 보통, 2 어려움, 3 단차 |
| source_placement | +0xF0 | placement | 출발 회사의 상차 자리(동적 화물 상차가 씀, 0x5FCD20). 회사 트레일러 일에서 채워지는지는 게임 △ |
| time_lower_limit / time_upper_limit | +0x110 / +0x114 | u32 | 기한(게임 분) |
| job_distance, fuel_consumed | +0x118, +0x11C | float | |
| total_fines | +0x128 | s64 | |
| autoload_used / is_trailer_loaded | +0x130 / +0x13C | bool | |
| online_job_id | +0x1A0 | u64 | 0xFFFF…이면 오프라인 일 |

이 오프셋은 속성 표(S15, docs/41 B3)와 코드의 접근이 모두 맞습니다. 정적✔

## 3. 주차 난이도를 고르는 흐름 (`selected_target`)

**선택 결과를 돌려주는 함수 0x5A5810**: `selected_target` 0 → +0x68, 1 → +0x88, 2 → +0xA8, 그 밖(0xFFFFFFFF, 3) → 없음. 주차 판정 0x5FE770은 [+0x68, +0x88, +0xA8, +0xC8]을 `selected_target`으로 고르고, 0xFFFFFFFF이면 판정하지 않습니다. HUD 코드 0x92C160의 로그 문구도 0xFFFFFFFF인 경우를 "no job target was selected"라고 부릅니다. 정적✔

**일을 받을 때 무엇이 정해지나** (0x7890F0 화물 시장. 0x7899F0·0x78A030·0x78BE30·0x81C840도 같은 두 함수를 부름):
1. 0x787130이 도착 회사의 지도 Company item에서 자리를 골라 쉬움·보통·어려움 칸을 채웁니다(4절).
2. `g_parking_difficulty`(cvar 객체 0x2D9ACC0) 값을 모드로 넘겨 `selected_target`을 정합니다(0x5A56E0 / 0x5A5610).

| `g_parking_difficulty` | 설정 화면 문구(0x104E5F0의 순서) | 일을 받을 때 `selected_target` |
|---|---|---|
| 0 (사용자 값) | `@@trailer_parking_diff_dialog@@` | 0xFFFFFFFF. 도착해서 고름 |
| 1 | `@@trailer_parking_diff_easy@@` | 0 (쉬운 자리가 없으면 0xFFFFFFFF) |
| 2 | `@@trailer_parking_diff_hard@@` | 보통이 있으면 1, 없으면 어려움 2, 둘 다 없으면 0 |
| 3 | `@@trailer_parking_diff_random@@` | economy 난수(0x4B10F0)로 1 또는 2의 규칙을 반반 |

모드 2에서 일의 트레일러(`company_trailer`, 없으면 `player_vehicles.trailer`, 0x5A71D0)가 더블(`trailer.slave_trailer` +0x1B8이 있음)이고 `g_simple_parking_doubles`(0x2D9AB80, 사용자 값 1)가 켜져 있으면 쉬움으로 갑니다. 정적✔(모드 값과 문구의 짝은 설정 화면의 순서로 판단)

**보통과 어려움은 한 일에 하나만 남습니다.** 0x6E72D0이 보통(난이도 2)과 어려움(3) 자리를 하나씩 고른 뒤, 둘 다 있으면 트레일러 종류가 더 잘 맞는 쪽을, 같으면 반반 난수로 하나를 남기고 다른 하나를 지웁니다(y = 1e20). 그래서 `target_placement_medium`과 `_hard` 중 유효한 것은 많아야 하나입니다. 정적✔, 게임 △

**도착했을 때의 선택 화면** (0x10A6FC0 그리기, 0x10A6C30 입력, 0x10A7D90 버튼 처리):

| 버튼 id | 표시 | 켜지는 조건 | 누르면 |
|---|---|---|---|
| 210 (0xD2) | `easy` / `@@parking_diff_easy@@` | 쉬운 자리가 비어 있지 않고 y < 1e20 | `selected_target = 0` |
| 200 | 보통 자리가 있으면 `medium`, 없으면 `hard` / `@@parking_diff_tough@@` | 보통이나 어려움 자리가 유효 | 보통이 유효하면 1, 아니면 2 (더블·`g_simple_parking_doubles`이면 0) |
| 220 (0xDC) | `autopark` / `@@parking_diff_autopark@@` | base_ctrl 쪽 자동 주차 가능 조건 | 쉬운 자리가 유효하면 0, 아니면 1 또는 2를 넣고, `[base_ctrl+0x2B30]`의 가상 함수(+0x150)를 부름 |

화면에 처음 강조되는 버튼은 `selected_target`이 0이면 쉬움, 1·2이면 보통·어려움 쪽, 0xFFFFFFFF이면 없음입니다. 동적 화물(dynamic cargo) 일이면 문구가 `_d` 판으로 바뀝니다.

즉 사용자가 고르는 것은 "쉬움 / 보통·어려움 중 그 일에 있는 하나 / 건너뛰기(자동 주차)" 셋입니다. **건너뛰기를 눌러도 `selected_target`은 보통 0(쉬움)이 됩니다.** 건너뛰기와 쉬움은 이 칸으로 구별되지 않고, 배달 이벤트 `job.delivered`의 `auto.park.used`로 구별합니다. 버튼 처리 함수의 뜻은 구조로 판단했습니다(추정, 강함). 자동 주차가 트레일러를 그 자리로 옮기는지는 게임 △입니다.

**주차 성공 판정으로 보이는 것** (0x5FE770, 둘째 인자 0): 트레일러 사슬의 마지막 트레일러(더블이면 뒤 트레일러, +0x1058을 따라감)의 자세에 지역점 (0, 0, `[트레일러 actor + 0x2C]`)을 더한 점이 고른 자리에서 **수평 1.2 m 안**(거리² < 1.44)이고, 앞쪽 벡터가 **10° 안**(cos ≥ 0.9848)이면 맞음(1부터 시작하는 자리 번호)을 돌려줍니다. 더블은 앞 트레일러들도 10° 안이어야 합니다. 둘째 인자 1은 트럭이 회사 영역 상자 안이고 고른 자리에서 35 m 안인지 봅니다. 수치는 정적✔, "주차 완료 조건"이라는 뜻은 추정, 게임 △

## 4. 지도의 회사 자리와 짝짓기

0x787130 → 0x6E6D50은 도착 회사의 **지도 Company item**에서 자리를 고릅니다. 메모리의 Company item은 자리 node 포인터 배열(+0x68/+0x70/+0x78)과 u32 플래그 배열(+0x90/+0x98/+0xA0)을 갖고, 플래그는 TruckLib `CompanySpawnPoint`와 같습니다: 비트 2 = 상차(Load), 비트 0–1 = 난이도(1 쉬움, 2 보통, 3 어려움), 비트 4–7 = 트레일러 길이(값+14 m, 15는 제한 없음), 비트 16–19 = 트레일러 종류.

- 쉬움 = 하차(Unload)이고 난이도 1, 트레일러 길이 ≤ 자리 길이(또는 제한 없음)인 자리 중 트레일러 종류가 맞는 것을 우선해 난수로 하나. 보통·어려움도 같은 조건으로 난이도 2·3. 정적✔
- 고른 node의 위치(int32 고정소수 /256)와 회전(쿼터니언)을 **그대로** 복사합니다. 그래서 `target_placement*`의 세계 좌표는 지도 Company item의 Unload 자리 node 좌표와 1/256 m까지 같고 회전도 같아야 합니다. 정적✔, 게임 △

**오프라인 확인(같은 규칙의 Load 쪽)**: 2026-10-20 `autosave_job` 세이브(1.61 시절, scratch 복사본)의 fle.frankfurt 일 제안 3개의 `trailer_place`(트레일러가 놓인 자리)를 1.62.3.3 지도의 fle.frankfurt Company item(Load 4개, unload_easy·medium·hard 각 1개)과 `company_spots`로 맞춰 보았습니다.

| 제안의 트레일러 | 짝지은 지도 자리 | 자리 축 기준 차이(가로, 높이, 앞뒤) | 회전 차 |
|---|---|---|---|
| box single_3 insulated | Load #0 (길이 24 m) | (−0.001, −0.001, **−7.045**) m | 0.22° |
| box single_3 dryvan | Load #1 | (0.000, −0.002, **−7.045**) m | 0.22° |
| lowbed single_41 long | Load #2 | (0.001, 0.011, **−9.506**) m | 0.07° |

트레일러 위치는 자리 node에서 자리의 앞쪽(−Z)으로 트레일러마다 정해진 거리만큼 떨어져 있고, 가로·높이 차는 1 cm 안입니다. 이 거리는 0x5FE770이 쓰는 `[트레일러 actor + 0x2C]`와 같은 양으로 보입니다: 트레일러 자세에 (0, 0, +7.045)를 더하면 자리 node가 됩니다. 이 트레일러들에서 그 값이 +7.045, +9.506일 것으로 예상합니다(추정, 게임 △). 같은 세이브의 tradeaux.rostock `delivered_pos`는 1.62.3.3 지도에서 300 m 안에 그 회사 item이 없어 짝짓지 못했습니다(지도 변경으로 보임, 추정).

짝짓는 방법:
1. 일의 자리를 얻는다: 게임에서 `job_probe.py --once --places places.json`, 또는 세이브에서 `save_job.py --places places.json`.
2. `company_spots places.json`: 그 좌표 둘레 지도 sector를 열고 Company item의 자리를 모두 나열한 뒤 가장 가까운 자리, 거리, 회전 차를 냅니다. 맞음 = 거리 ≲ 0.01 m, 회전 차 ≲ 0.1°, 종류가 `unload_easy`/`medium`/`hard`와 칸 이름이 같음.
3. 부지 안 경로는 그 자리의 node 위치·앞쪽 방향과 트레일러 기준점 거리(위의 +0x2C)로 만듭니다(docs/41 D10).

## 5. 세이브로 확인하는 방법

`player_job`은 세이브 텍스트에 그대로 저장됩니다(속성 표가 직렬화 목록이므로). 일을 받은 채로 저장한 세이브에서 볼 것:

- `player : … { current_job: _nameless… }`가 null이 아님. 그 이름의 `player_job : … { … }` 블록.
- `target_placement`, `target_placement_medium`, `target_placement_hard`, `target_placement_rigid`, `source_placement`: `(x, y, z) (w; x, y, z)`. 없는 자리는 y가 1e20(`&60ad78ec`)일 것으로 예상.
- `selected_target`: 고르기 전에는 `nil`(0xFFFFFFFF, company의 `reserved_trailer_slot: nil`과 같은 표기)일 것으로 예상, 고른 뒤 0/1/2.
- `company_trailer`, `target_company`, `start_time`, `time_upper_limit`.

비교할 것: (1) 세이브와 같은 순간의 `job_probe.py --once` 값(세계 좌표 차 ≲ 0.01 m, 회전 차 ≲ 0.1°, `selected_target` 같음). (2) `company_spots`로 지도 Unload 자리와 짝(4절). (3) 보통·어려움 중 많아야 하나만 유효.

순서(원본 세이브는 건드리지 않음):
```powershell
# 사용자가 일을 받은 채로 저장한 뒤. 프로필 save 폴더에서 scratch로 복사만 함
Copy-Item "<Steam>\userdata\<id>\227300\remote\profiles\<profile>\save\<slot>\game.sii" <scratch>\job-save\game.sii
py -3 research/job_target/save_job.py <scratch>\job-save\game.sii --places <scratch>\job-save\places.json --probe <scratch>\probe-after-take.json --out <scratch>\job-save\job.json
research\tools\dotnet10\dotnet.exe build research/job_target/company_spots -c Release   # 출력은 %TEMP%\ets2_job_target\
research\tools\dotnet10\dotnet.exe "$env:TEMP\ets2_job_target\company_spots\bin\Release\net10.0\company_spots.dll" <scratch>\job-save\places.json --out <scratch>\job-save\spots.json
```
암호화(ScsC) 세이브는 `save_job.py`가 `research/savedec`로 풀어 옆에 `.txt`로 둡니다. 이진(BSII) 세이브는 읽지 않습니다(이 프로필의 2026-10월 수동 세이브 일부가 BSII였습니다).

2026-12-01에 두 프로필의 세이브 30여 개(autosave, autosave_drive·_job, 번호 세이브)를 scratch로 복사해 풀어 보았지만 `current_job`이 있는 것은 없었습니다. `autosave_job`은 배달을 마친 뒤의 자동 저장으로 보이고(`selected_job`이 `job_info`), 진행 중인 일이 없습니다.

## 6. 게임에서 확인할 절차

주 세션이 사용자에게 알린 뒤 읽기 전용으로 합니다. 프로브는 `PROCESS_VM_READ | PROCESS_QUERY_INFORMATION`만 쓰고 게임 함수를 부르지 않습니다. 각 단계에서 SDK 값은 `ot.cmd snapshot`/`ot.cmd configs`로 같이 봅니다.

```powershell
py -3 research/job_target/job_probe.py --static-only            # 게임 없이: economy 0x30AA900(두 패턴 일치), 오프셋, 경고 없음
py -3 research/job_target/job_probe.py --once --label <상태> --out <scratch>\probe-<상태>.json [--places <scratch>\places.json]
py -3 research/job_target/job_probe.py --watch 120 --hz 5 --label <상태> --out <scratch>\watch-<상태>.jsonl
```

| # | 게임 상태 | 볼 것 | 맞으면 확인 |
|---|---|---|---|
| 1 | 일 받기 전, 운전 화면 | `economy.class == economy`, `player.class == player`, `job == null`, `base_ctrl.class == game_ctrl`. `economy.game_time_min`과 SDK `game.time`. `truck.pose`와 SDK 트럭 위치. `player.legacy_*`가 0 | game_time이 같음(사슬 뿌리 확인). 트럭 위치 차 수 cm 이하(자세 경로 확인) |
| 2 | 화물 시장에서 일을 받은 직후, 연결 전 | `job.class == player_job`, `start_time == game_time`(받은 순간), `target_company.sort_name` = SDK `job.destination.company.id`, `planned_distance_km`·`time_upper_limit`과 SDK 값. `selected_target_name == none`. 쉬움 유효, 보통·어려움 중 많아야 하나 유효. `trailer.class == game_trailer_actor`, `is_coupled_trailer == false`, `trailer.pose`가 회사 안. `trailer.parking_reference_local_z`(3축 박스 약 +7.05 예상). `--places`로 `company_spots` | 일 칸이 SDK와 같음. 목표 자리가 도착 회사의 `unload_easy`·`medium`/`hard` node와 거리 ≲ 0.01 m. 트레일러 기준점이 출발 회사 Load node와 ≲ 0.1 m |
| 2b | 같은 상태에서 사용자가 저장 | 5절의 세이브 비교 | 세이브와 메모리 값이 같음 |
| 3 | 사람이 트레일러를 연결한 직후 | `is_coupled_trailer == true`(트럭 vehicle+0x1580 == actor+0xC8), SDK `trailer.0.connected`. `trailer.pose`와 SDK `trailer.0` 위치의 차(SDK가 같은 원점인지). 일 칸은 그대로 | 연결 판정이 SDK와 같음 |
| 4 | 도착 회사, 선택 화면이 떠 있고 고르기 전 | `selected_target_name == none`. 화면의 두 번째 버튼 글자(medium/hard)가 메모리에서 유효한 칸과 같은지. 꺼진 버튼이 유효하지 않은 칸과 맞는지. 다가가는 동안 `--watch`로 `truck.to_selected_spot_m` | 버튼과 칸이 맞음 |
| 5 | 쉬움을 고른 뒤 | `selected_target == 0`, `selected_spot == target_placement`. provider route.json `goal`이 이 자리로 바뀌는지(docs/41 C4). 사람이 주차하는 동안 `--watch 120 --hz 5`로 `trailer.to_spots.easy` | 게임이 주차를 받아들인 순간 `horizontal_m < 1.2`, `heading_deg < 10`이면 판정 조건 확인. 받아들이지 않은 동안 그 밖이면 더 확실 |
| 6 | 건너뛰기(자동 주차)를 누른 뒤 | 누르기 전부터 `--watch`. `selected_target`(쉬움 유효면 0 예상), 트레일러 자세가 한 번에 바뀌는지, 바뀐 뒤 `to_spots.easy`. `/ets2/game/events`의 `job.delivered`와 `auto.park.used`. 배달 뒤 `job == null` | 자동 주차 뒤 기준점이 자리와 ≲ 0.05 m, ≲ 0.5°이면 기준점 정의(+0x2C) 확인 |
| 7 | (다른 일에서) 보통·어려움 버튼을 고른 뒤 | `selected_target`이 유효한 쪽의 1 또는 2 | 3절 표와 같음 |

## 7. 도구

| 파일 | 하는 일 |
|---|---|
| `job_probe.py` | 실행 파일에서 economy 전역(두 패턴이 같아야 함)과 base_ctrl, 유닛 서술자의 칸 오프셋을 이름으로 찾고(1.62.3.3 값은 힌트, 다르면 경고), 게임 메모리에서 economy → player → current_job의 칸, 자리, 선택, 트레일러 자세(core와 같은 PhysX 경로, `ot/schema/<버전>/fields.json`의 `vehicle_physics`), 트레일러 기준점과 각 자리의 거리·각도를 읽습니다. `--static-only`, `--once`, `--watch`. 유닛 클래스 이름은 vtable 5번 getter를 해석해 확인합니다(호출하지 않음) |
| `save_job.py` | 세이브 복사본에서 `player_job`, 일 제안의 `trailer_place`, 회사 `delivered_pos`를 읽고 `--places`(company_spots 입력), `--probe`(같은 순간의 프로브와 비교)를 냅니다 |
| `company_spots/` | TruckLib(provider와 같은 방식)으로 좌표 둘레 지도 sector를 열어 Company item 자리(Load/Unload, 난이도, 길이, 종류, node 위치·회전)를 나열하고 가장 가까운 자리를 냅니다. 빌드 출력은 `%TEMP%\ets2_job_target\`(저장소 밖) |

`job_probe.py --static-only`는 2026-12-01에 1.62.3.3에서 경고 없이 economy 0x30AA900(두 패턴), base_ctrl 0x3714FB0, 모든 칸 오프셋을 냈습니다. `reading()`은 가짜 메모리로만 돌려 보았습니다(게임 △).

## 8. 남은 것과 위험

- 메모리에서 읽은 값은 아직 없습니다. 특히 actor+0xC8이 연결 전에도 일 트레일러인지, 트레일러 자세 경로가 트레일러에도 맞는지, `[트레일러+0x2C]`의 값은 게임 △입니다.
- 선택 화면 버튼의 뜻과 0x5FE770이 "주차 완료" 판정이라는 것은 함수 구조로 판단했습니다.
- 자동 주차가 트레일러를 옮기는지, 옮긴다면 기준점이 자리와 정확히 맞는지 모릅니다.
- `source_placement`이 회사 트레일러 일에서 채워지는지 모릅니다.
- GPS 목적지가 고른 자리로 바뀌는지 모릅니다(provider route.json `goal`로 봄).
- economy는 프로필을 불러온 뒤에만 있습니다(메뉴에서는 0). 다른 빌드에서는 프로브가 오프셋을 다시 찾지만 두 패턴이 어긋나면 경고합니다.

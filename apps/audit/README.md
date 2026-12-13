# 주행 기록 자동 감사 (`apps/audit`, P1-9)

`stats.json`의 `manual_overrides`는 도로 자동화 중 각 축에 들어온 수동 입력입니다. `control_variation`은 수동 입력이 없는 시간에 조향·가속 페달·브레이크의 명령과 적용값 변화를 각각의 기록 시각으로 집계합니다. [13일 회귀 주행](../../docs/learning/55_recorded_regression.md)에서처럼 운전권 전환이나 기록 공백을 한 번의 큰 제어 변화로 세지 않습니다.

주행 기록(bag)과 런처 로그만으로 주행 중의 이상을 빠짐없이 찾아 목록으로 내고, 해제마다 가장 그럴듯한 이유를 근거와 함께 추정합니다. ROS도 게임도 쓰지 않습니다. 주행이 끝나면 이 도구를 먼저 돌립니다.

> 쓰는 범위(2026-12-09): 신호 정렬, 그림, 해제 앞뒤 로그, GT 사실(차단기 번호·상태·거리, 교통 상자)을 모으는 데 씁니다. "추정 원인" 문장과 문턱(`audit_detect.py` `TH`)은 판정이 아니라 참고이고, 늘리거나 고치지 않습니다. 문제는 원시 신호·그림·로그를 보고 찾습니다([docs/35](../../docs/project/35_remaining_work_plan.md) "자동 판정").

```
apps/learn/.venv-cuda/Scripts/python apps/audit/audit.py bridge/recordings/20261201-110804-0631f3b5 --out apps/audit/out/drive3
apps/learn/.venv-cuda/Scripts/python apps/audit/audit.py bridge/recordings/20261201-010731-6e11b4e7 --out apps/audit/out/drive1 --replay apps/replay/out/drive1-rules
```

- `<기록 폴더>`: `bag/*.mcap`가 있는 폴더(또는 `.mcap` 파일).
- `--logs`: 런처 로그 폴더. 없으면 기록 이름의 시각으로 `bridge/recordings/logs/`에서 찾습니다(기록 시작 2분 안쪽 앞의 가장 늦은 폴더).
- `--out`: 출력 폴더. 없으면 `apps/audit/out/<기록 이름>`.
- `--replay`: planner 재생(`apps/replay`)의 출력 폴더. 그 재생의 정지·깜빡이·판단도 같은 탐지기로 감사해 `[재생]`을 붙여 목록에 더합니다(재생의 차로 파일 사본으로 정지선까지 거리를 잽니다).
- `--no-cache`: bag을 다시 읽습니다. 보통은 출력 폴더의 `signals.npz`를 다시 씁니다.
- `--figures N`: 그림 수(기본 20, 해제 먼저).
- `--map-objects`: 지도 물체 발자국 파일. 없으면 `research/map_objects/out/<기록 이름>/map_objects.json`을 찾고, 그것도 없으면 손상의 지도 물체 후보를 건너뜁니다(만드는 법: `research/map_objects/README.md`).

bag 읽기는 `mcap`·`mcap-ros2-support`(`apps/learn/.venv-cuda`)가 필요합니다. 986 s 기록이 약 80 s, 캐시가 있으면 전체가 30–40 s입니다. 시험은 `pixi run test-python`(`tests/python/test_audit_lib.py`, `mcap`·matplotlib 없이 돕니다).

## 출력

| 파일 | 내용 |
|---|---|
| `summary.md` | 머리말(거리, 보조 주행 거리·시간의 비율, 전체 해제와 운전자 해제 수, 기록 구간 밖이라 뺀 해제·항목 수, 야드 모드 수), 도로 보조 중 운전자 입력 구간, 야드 모드 세션마다 요약, 지난 요금소마다 원시 자료(아래 "요금소"), 해제마다 추정 원인(확신, 다른 가능성, 앞뒤 맥락, 관련 로그 줄, 그림), 심각도 순 목록(종류별로 근거가 큰 것 6개, 나머지는 개수), 종류별 개수, 토픽별 기록 크기 |
| `anomalies.csv` | 모든 항목: 순위, 심각도, 종류, 시작·끝 시각(한국 시각, 기록 시작부터 s), 위치(ROS world x, y), 무엇, 근거 숫자, 추정 원인, 확신, 그림, 관련 로그 줄. UTF-8(BOM) |
| `figures/*.png` | 해제(일시정지 빼고) 전부와 심각도 1–2 상위 항목: 왼쪽은 지도(그때 따르던 차로, 트럭 경로 이전·이후, 그때의 교통 상자, 트럭·트레일러 외곽), 오른쪽은 시간에 따른 속도(제한, ACC 목표), 차로 옆 오프셋, 방향 오차, 운전자 입력. 회색 띠는 어시스트가 켜진 때 |
| `where/where-NN-HHMMSS.png` | 어디를 달렸나: 기록 전체를 10분 쪽으로(아래 "어디를 달렸나와 카메라") |
| `cameras/sNNN.jpg` | 카메라 왼쪽 \| 앞 \| 오른쪽 접촉 인화(contact sheet), 한 장에 16칸(아래) |
| `stats.json` | 통계, 종류별 개수, 해제마다 추정 원인과 규칙 이름, 야드 세션 요약(`yard`). 확신은 코드 값(`high`·`medium`·`low`)이고 `summary.md`·CSV를 쓸 때만 높음·중간·낮음으로 바꿈 |
| `signals.npz` | bag에서 뽑은 배열(캐시) |

심각도: 1 충돌·개입 원인, 2 안전, 3 편안함, 4 자료·소프트웨어, 5 참고(이상 아님: 목적지·페리 입구 같은 차로 끝, P1-16). 같은 심각도 안에서는 근거 크기(`score`) 순입니다. 머리말의 "찾은 이상" 수에 5는 넣지 않고 따로 적습니다.

## 구조

| 파일 | 하는 일 |
|---|---|
| `audit.py` | 명령줄. 캐시·로그 찾기, 탐지기 실행, 교차 확인(겹침과 급감속이 1 s 안이면 하나의 접촉, Abort와 "withdrawn" 줄의 중복 제거), 출력 쓰기 |
| `audit_bag.py` | `mcap`을 쓰는 유일한 모듈. 한 번 훑어 토픽마다 기록 시각·크기를 모으고 필요한 토픽만 디코드(교통 GT 0.1 s, 신호 0.5 s 간격으로 솎음) |
| `audit_lib.py` | 순수 함수: 로그 파서, provider 걸음 판정, 구간(run)·깜빡임, 물리 시간 미분, 상자 간격, 폴리라인 투영, 고리 찾기 |
| `audit_detect.py` | 탐지기와 기준값 `TH` |
| `audit_link.py` | 여러 신호를 잇는 판정: 게임 손상과 급정지·겹침(충돌인지 급제동인지), 교통·차단기가 아닌 손상과 가장 가까운 지도 물체 발자국, 라이다 장애물 정지와 운전자 개입·그 뒤 트럭이 그 자리를 지났는지, 게임 경로 revision(이탈인지 게임·사용자의 경로 변경인지) |
| `audit_disengage.py` | 세션·해제, 해제 맥락, 원인 규칙 |
| `audit_report.py` | 통계, 순위, `summary.md`, CSV |
| `audit_plots.py` | 그림(matplotlib Agg, 맑은 고딕) |
| `audit_where.py` | 어디를 달렸나 그림: 옆 오프셋, provider의 차로 밖 거리, 트럭 자리의 GT 교통 방향, 반대 방향 차량이 지난 쪽 |
| `audit_toll.py` | 지난 요금소: provider 칸, 게임 차단기 상태, 결제 누름과 게임 event(아래 "요금소") |
| `audit_camera.py` | 카메라 접촉 인화: 프레임 고르기, 머리줄, 장 쓰기(Pillow). 고른 메시지만 `audit_bag.read_frames`로 읽음 |

읽는 토픽: `/ets2/vehicle/{state,powertrain,actuation}`, `/ets2/ground_truth/{ego/pose,trailer/pose,traffic,semaphores}`, `/ets2/drive/{state,assist,lane,command}`(command는 `activate_presses`만), `/ets2/planning/{behavior,stop,turn_signal,activate,policy,yard_status}`, `/ets2/map/lane_file/main`(provider의 `lane_lost`·`no_lane` 거리), `/ets2/game/events`, `/ets2/imu/data_raw`, `/diagnostics`, 그리고 모든 토픽의 기록 시각·크기. 카메라 `/ets2/camera/{C_RL,C_FW,C_RR}/preview/image/compressed`는 캐시에 넣지 않고 접촉 인화에 고른 메시지만 매번 bag에서 읽습니다. 없는 토픽은 그 탐지기만 건너뜁니다(첫 주행에는 `stop`·`trailer/pose`·`policy`가 없음). 로그: `drive.log`, `follow.log`, `planner.log`, `disengage.jsonl`, `relay.log`, `param.log`.

## 기록 구간과 야드 모드

- **기록 구간**: 한 런처 로그 폴더가 기록 여러 개를 덮을 수 있습니다(2026-12-07의 `20261207-025734`는 02:57 기록과 03:08 기록). 해제는 끝 시각이 이 기록의 첫·끝 메시지 사이에 있는 것만 세고, 로그에서 나온 항목은 기록 구간(±1 s, `bag_pad_s`)과 겹치는 것만 둡니다. 기록이 끝난 뒤에 해제된 세션은 "켜진 채 기록 끝"입니다. 뺀 해제·항목 수는 머리말 한 줄에 적습니다. 켜진 시간은 기록 시작 앞의 몫을 뺍니다.
- **야드 모드**: "Yard mode armed;"로 시작했거나 해제 이유가 `yard_*`인 세션입니다. 그 안(앞뒤 2 s, `yard_pad_s`)에 들어가는 항목 중 도로 주행 검사(차로·경로·차선 유지·교차로·판단·후진 등)는 빼고, `collision`·`damage`·`emergency_brake`·`contact`·`near`·`hard_decel`·`hitch`·`blocked`, 타이어 한계를 넘는 `lateral_accel`, 자료 검사(`topic_gap`·`record_gap`·`pause`·`teleport`·`relay_counter`·`log_error`·`state_age`)만 둡니다. 세션마다 `summary.md`의 "야드 모드" 절에: 작업(armed 줄의 task, 계획 줄의 kind: park, couple → exit), 야드(`yard_status`의 company·city), 계획("Yard: plan N (kind) ready ...: 라벨, 길이, 방향 바꿈"), 시간, 거리(자세), 후진 시간·거리·최대 속도(VehicleState 속도 −0.3 m/s 아래), 마지막 위치(`yard_status`의 `parking.distance_m`·`yaw_deg`, 계획 끝 `exec.end_lat_m`·`end_long_m`·`end_yaw_rad`, drive.log "attach pressed ...; the check point ..."), 결과(해제 이유와 detail, 끝난 뒤 15 s 안 게임 `job.delivered` 이벤트의 화물 손상), 그 안의 안전 항목, 뺀 도로 검사의 종류별 수. 야드 세션의 해제는 도로 규칙(후진·갈라짐 등)을 쓰지 않습니다.

## 도로 보조 중 운전자 입력

`stats.json`의 기존 `interventions`와 `interventions_per_km`는 운전자 입력이나 버튼 조작으로 보조가 해제된 횟수와 거리당 횟수입니다. 가속·조향·제동을 바꿔도 보조가 유지된 동안의 입력은 `manual_overrides`에 기록합니다.

도로 보조 세션에서 `/ets2/drive/state`의 `armed`가 켜져 있고 해당 축을 보조가 소유할 때, 물리 입력 `throttle_manual`·`steering_manual`·`brake_manual`이 각각 0이 아닌 연속 구간을 셉니다. 로그가 없으면 `/ets2/drive/assist`로 도로 보조 중인 때를 찾습니다. 기록된 첫 입력부터 다음 0 표본까지를 표시하고, 표본이 없거나 공백이 0.5 s를 넘으면 마지막 입력 표본에서 끊습니다. JSON의 `start_s`, `end_s`는 Unix 초입니다. `null`은 그 축을 측정할 수 있는 표본이 없다는 뜻이고, 빈 배열은 측정한 구간에서 입력이 없었다는 뜻입니다. 같은 상황에서 여러 입력 구간이 생길 수 있으며, 각 구간의 원인은 이 집계로 판단하지 않습니다.

## 어디를 달렸나와 카메라

사람이 기록 전체를 훑어보는 원시 자료입니다. 판정·문턱·경고를 내지 않고 `anomalies.csv`에 종류를 더하지 않습니다. 감사를 돌릴 때마다 만들고 `summary.md`의 "어디를 달렸나와 카메라" 절이 링크합니다. 2026-12-10 02:36 주행의 반대 차로 주행(로스토크 02:41:12–02:42:16)은 목록에 없었고 이 두 자료로 찾았습니다.

**누가 몰았나**(그림의 바탕색, 인화의 머리줄): 게임 일시정지(VehicleState `paused`)면 `off`, 어시스트가 armed가 아니면 `driver`, armed이고 drive.log의 마지막 MPPI 줄이 "MPPI drives:"면 `MPPI`, 아니면 `rules`(ACC·LCC). "MPPI does not drive", "MPPI handed back", 세션의 armed 줄과 "Disengaged:" 줄은 MPPI 끝으로 봅니다.

**어디를 달렸나 `where/*.png`**: 기록 시작부터 10분 쪽, 쪽마다 위에서부터

1. drive_speed가 따르던 차로에서 트럭의 옆 오프셋(`/ets2/drive/assist` `lateral_offset_m`, 뒷차축 기준점, 왼쪽 +). 기록된 표본 그대로(약 40 Hz), 0.5 s 넘는 공백은 잇지 않음. 차선 변경 중에는 기준 차로가 옆 차로로 바뀌어 값이 뜁니다.
2. provider가 "outside the nearest mapped lane"이라고 할 때 가장 가까운 지도 차로까지 거리. 기록에 `/ets2/map/lane_file/main`이 있으면 그 파일의 `lane_lost`(마지막 차로를 둔 채)·`no_lane`(차로 없음)의 `distance_m`(provider가 거리가 1 m 단위로 바뀔 때 다시 씀)을 계단으로, 없으면 follow.log 상태 줄의 같은 문장(provider 주기마다). 차로 위에 있을 때는 값이 없습니다.
3. 트럭 자리의 GT 교통 방향: 0.5 s마다 트럭 위치 1.5 m 안을 **기록 전체 동안** 지나간 GT 차량(2 m/s 넘게 움직인 표본, 끌려가는 트레일러 빼고, 교통 GT는 캐시의 0.1 s 간격)을 차량 id로 세어, 그 차의 방향과 트럭 방향의 cos이 0.7 넘으면 같은 방향, −0.7 아래면 반대 방향, 그 사이면 가로. 오른쪽 통행 지도라 트럭이 제 차로에 있으면 같은 방향 차량만 그 자리를 지납니다.
4. 반대 방향 GT 차량이 트럭 옆을 지난 자리: 트럭 앞뒤 60 m·옆 20 m 안에서 차량의 앞뒤 좌표 부호가 1 s 안의 두 교통 표본 사이에 바뀐 때, 트럭 방향과 120° 넘게 다른 차량의 옆 거리(왼쪽 +). 오른쪽 통행에서 마주 오는 차는 보통 왼쪽으로 지납니다.

**카메라 `cameras/sNNN.jpg`**: 앞 카메라(`C_FW`) 프레임을 차례로 보며, 마지막으로 고른 프레임에서 트럭이 60 m 움직였거나 20° 돌았거나 15 s 지났으면 고릅니다(서 있을 때는 카메라도 드물게 기록됩니다). 왼쪽(`C_RL`)·오른쪽(`C_RR`)은 그 시각에 가장 가까운 프레임(1.5 s 안, 없으면 검은 칸)입니다. 기록 전체(어시스트가 꺼진 때 포함)를 덮고, 한 장에 2열 × 8행. 칸마다 머리줄: 앞 프레임 시각, 속도/게임 제한 km/h, 누가 몰았나, `off` 옆 오프셋 m(위 1과 같은 값), `blink` 켜진 깜빡이, `LC req`·`act` 차선 변경 요청·진행 쪽(`/ets2/drive/assist` `lane_change_request`·`lane_change_active`). `driver`·`off`는 빨간 글씨입니다. 고른 메시지가 든 bag chunk만 읽고(요약의 chunk 색인), JPEG는 칸 크기로 줄여 디코드합니다(`draft`).

시간: 02:36 주행(45분, bag 3.3 GB, 카메라마다 약 2 Hz)에서 어디를 달렸나 3.5–3.8 s(5쪽), 카메라 7.7–9.2 s(프레임 607개, 38장)로, 캐시가 있는 감사 전체 38 s 중 약 13 s입니다.

## 요금소 (`audit_toll.py`)

어느 칸이 플레이어 트럭에 열리는지 사람이 읽는 원시 자료입니다. 판정·문턱을 내지 않고 `anomalies.csv`에 종류를 더하지 않습니다. `summary.md`의 "요금소" 절과 `stats.json`의 `toll_plazas`에 지난 요금소마다 적습니다.

- **요금소와 지난 때**: GT 신호 목록(`/ets2/ground_truth/semaphores`)의 차단기 중 게임 형식(`type_raw`)이 5(`BarrierManualTimed`)·10(`BarrierAutomatic`)인 것이 있는 prefab, 또는 follow.log가 "toll plaza"라고 적은 prefab입니다. 캐시 판 8 전의 기록에는 형식이 없어 모든 차단기를 봅니다(철도 건널목도 나옴). 트럭 GT 위치가 그 차단기 중 하나에서 40 m 안에 든 때가 한 번 지남이고, 30 s 넘게 떨어지면 따로 셉니다.
- **칸마다**: provider 줄 그대로(그 prefab의 마지막 "toll plaza" 줄: `번호:형식:trucks|small:[진입 차로]:옆 거리[:taken][:usable]`), 칸 때문에 낸 차선 변경("toll booth:" 줄).
- **게임 쪽**: 트럭 자취에서 8 m 안의 차단기마다 번호·형식·가장 가까운 거리와 그 시각, 지나기 20 s 전부터 10 s 뒤까지의 상태 바뀜(0.5 s 표본).
- **결제**: `/ets2/drive/command`의 `activate_presses`(바뀔 때만), planner의 `/ets2/planning/activate`, 게임 event `player.tollgate.paid`·`player.fined`(지나기 30 s 전부터 30 s 뒤까지), 구간 최저 속도.

## 무엇을 어떤 기준으로 찾는가

가속도는 VehicleState 속도를 게임 물리 시간(`simulation_time_us`)으로 ±0.1 s 중앙 차분한 |v|의 미분입니다(로그 시각은 떨림이 있어 쓰지 않음; `acceleration_base_mps2`는 벽 충돌 때 0이라 쓰지 않음). 음수가 "움직이는 쪽으로 느려짐"이라 후진 가속을 감속으로 보지 않습니다.

### 1. 해제와 원인 (`disengage`, 심각도 1, 일시정지는 4)

해제는 `drive.log`의 "Disengaged:" 줄(이유 뒤 괄호 안에 괄호가 또 있어도 읽음), 그 줄이 없는 `disengage.jsonl`의 해제(1 s 안에 같은 해제가 없을 때), 로그가 없으면 DriveState의 armed가 꺼진 때입니다. 세션 시작은 "Driving armed;"·"Yard mode armed;" 줄(자율주행 줄은 설정 속도 없음)입니다. 해제 앞 10–20 s와 뒤 20 s에서 모으는 사실: 운전자 입력(조향·브레이크·가속이 해제 몇 초 전부터 이어졌는지, 최대값), 충돌·접촉(−8–+1.5 s), 후진(앞뒤), 해제 전 차로(그때의 `/ets2/drive/lane`)와 트럭 경로의 어긋남(최대 거리, 끝의 방향 차, 차로 앞 60 m와 트럭의 다음 60 m 방향 변화; 후진 구간은 뺌), 남은 차로와 provider의 끝 이유, 그때의 경로(revision, prefab 수, 없음), 해제 전에 provider가 내린 경로 판단(경로 출구에 갈 수 없음, 경로를 벗어나는 곳, 같은 prefab에서 출구가 바뀜, 게임의 경로 재계산; 일시정지·위치 이동 뒤 재계산은 뺌), 그때 따르던 path의 끝(300 m 안), 고리, 차선 변경, 운전자 깜빡이, 정지 지점과 늦은 정지, 앞차 간격, 제한속도 초과, LCC 오차와 비켜 준 횟수, 운전자 가속 덮어쓰기 시간, 다시 켠 시각과 설정 속도, 그때의 판단 문구. 자율주행에는 더해서: 시작 2 s 앞–1 s 뒤의 "Yard: nothing to start ... (no job)"(야드 안, 일 없음), "lane file is N m from the truck"의 N, LCC가 차로를 놓은 때(그 세션의 "Autopilot: nobody steers" 구간 시작, 바로 앞 "LCC: searching for a lane" 줄이 있으면 그 시각)와 그때의 옆·방향 오차를 "LCC takes it within A m ... and B rad"의 잡는 범위와 견줌, 놓기 8 s 앞–2 s 뒤의 차로 파일 바뀜(`lane_swap_before_s`·`lane_swap_after_s`: "Lane file: took path", "belongs to another path", "the lane was replaced during the wide turn").

규칙(위에서부터 맞는 것을 모두 후보로 내고 첫째를 추정 원인으로):

| 규칙 | 조건 | 확신 |
|---|---|---|
| `pause` | 이유 game_paused | 높음 |
| `software` | acc_fault, error, relay_release, node_stopped | 높음 |
| `start_failed` | `autopilot_start_failed`: 지도 차로 밖. 야드 안(일 없음)이면 그 사실, 차로 파일이 `lane_far_m`(50 m)보다 멀면 "다른 곳의 차로", 가까우면 트럭이 차로에서 벗어난 거리 | 높음 |
| `no_lane_swap` / `no_lane` | `autopilot_no_lane`: 놓기 앞뒤에 차로 파일이 바뀌었으면 "차로 파일이 바뀌어 LCC가 놓음"(바뀐 시각과 놓기와의 차), 아니면 "LCC가 차로를 놓음". 놓을 때 잡는 범위를 넘은 값, 조향 없이 세우기 시작한 시각("braking to a stop"), 그 사이의 충돌을 붙임 | 바뀜이 놓기 3 s 앞–2 s 뒤면 높음, 더 앞이면 중간 / 중간 |
| `no_lane_fast` | `autopilot_no_lane`, 놓기 전 3 s에 트럭 속도가 ACC 목표보다 3 m/s(`acc_speed_err_mps`) 넘게 빠르고 그 속도로 차로 곡률이 요구한 횡가속이 3 m/s²(`lat_accel_mps2`) 넘음, 놓기 3 s 앞–2 s 뒤에 차로 파일 바뀜 없음: "곡선에 너무 빠르게 들어가 LCC가 차로를 놓음"(속도, ACC 목표, 감속 목표의 최소, 요구 횡가속). 그 전의 차로 파일 바뀜은 덧붙임(02:14:56 기록: 경로가 가는 고리 램프 path 24에 16.2 m/s로 들어감, 목표 7 m/s, 감속 목표 −0.55–−0.68 m/s²) | 높음 |
| `yard` | `yard_done`·`yard_idle`·`yard_failed`·`yard_aborted`·`yard_cancelled`·`yard_waiting`: 야드 모드의 끝과 `detail` | 높음 |
| `stop_unknown` | 운전자 해제, planner.log의 그때 걸린 정지("Stop in force: barrier … (barrier state unknown)", 신호면 "state unknown")가 상태를 모르는 대상이고 트럭이 5 s 넘게 서 있었음: "planner가 상태를 모르는 차단기 앞에 세워 둔 채 N s 섬". 충돌 규칙 다음, 정지선 넘음(`late_stop`)보다 앞 | 10 s(`unknown_stand_s`) 넘으면 높음, 아니면 중간 |
| `obstacle_stop` | (`collision` 다음에 봄) 운전자 해제가 라이다 장애물 정지 중이거나, 정지의 끝과 트럭이 그 자리에 간 때(몸체가 칸을 덮은 때, 아니면 2.5 m 안으로 비켜 지나 트럭 위치가 칸보다 2 m 앞선 때) 중 늦은 것에서 3 s 안. 장애물 근거와 판정(`false`·`real`·`around`·`beside`·`vehicle`·`not_reached`), 끝난 뒤면 그 자리를 지난 지 몇 초인지를 붙임(21:35 기록 21:43:49.9: 정지 끝 4.8 s 뒤, 트랙터가 칸을 지난 21:43:47.8에서 2.1 s 뒤) | 높음 / 중간 |
| `collision` | 해제 −8–+1.5 s에 충돌 의심·게임 손상이나 움직이며 겹침. 충돌 전에 내려진 경로 판단을 "그 길로 간 까닭"으로 붙임. 자율주행이 스스로 넘긴 해제(`start_failed`, `no_lane`)에서는 그 뒤 후보 | 높음 |
| `lane_end_stale` | 이유 lane_end이고 해제 때 `lane_path_mismatch`(아래)가 이어지던 중: "drive가 provider와 다른 차로 파일(path·revision)을 따라가다 그 파일 끝에서 섬" | 높음 |
| `lane_end` | 이유 lane_end. provider 끝 이유, 고리, 같은 path의 끝. 끝 이유가 `route_end`·`site_entry`·`ferry`면 "목적지(경로 끝)·시설 입구·페리 입구에서 차로가 끝나 섬"이고, 자율주행 세션(drive.log의 arm 줄 "autopilot at")인데 `detail`에 주차 브레이크가 없으면 "주차 브레이크 없이 lane_end로 넘김"(경로 끝이면 "도착 처리 destination_arrived가 아님")을 붙임(P1-16) | 높음 |
| `arrived` | 자율주행의 `destination_arrived`: `detail`을 붙임(P1-16) | 높음 |
| `pad_off` | `pad_button_off`에 다른 규칙이 없을 때: 그때 LCC 상태, 켜진 시간, 운전자 입력. 개입 수에 넣음(크루즈 버튼 끔과 같은 행동: 사용자가 직접 끔, 2026-12-02 정함) | 낮음 |
| `reverse_after` | 운전자 해제 뒤 20 s 안에 후진. 해제 전 경로 판단이나 차로 끝이 있으면 "차로가 잘못된 길로 감", 없으면 "차로는 경로를 따랐음, 앞이 막혔거나 회전이 좁았음"(drive_speed의 교차로 줄을 붙임) | 높음 / 중간 / 낮음 |
| `route_lane_change` | `reverse_after`에서 경로 판단이 있고 해제 20 s 안에 planner 판단 "lane change left/right (route)"가 있었고 해제 전 10 s 안에 차선 변경이 시작됨: "planner의 경로 차선 변경으로 들어간 차로가 경로 출구에 닿지 않음"(03:11:49 기록: 03:11:32 "lane change right (route)", 03:11:41 오른쪽으로 옮김, 그 차로는 prefab 456b66b0116c0976에서 경로를 떠남) | 높음 |
| `diverged_route` / `diverged` | 운전자 해제, 트럭이 차로에서 3 m 넘게 벗어남(끝의 방향 차 20° 넘으면 돎, 아니면 옆으로), 차선 변경 중이 아님. 경로 판단이 있으면 diverged_route. 경로가 없으면 그 사실(게임 GPS를 못 읽은 줄 포함)을 붙여 높음 | 높음 / 중간 |
| `to_route_lane` | 곧은 길(차로 방향 변화 15° 아래)에서 1 m 넘게 옆으로 옮겼고 300 m 앞에 route_lane_mismatch | 낮음 |
| `curve_takeover` | 운전자 조향, 차로가 20° 넘게 돌고 트럭도 같은 쪽으로 돎, 어긋남 3 m 안. 가속 페달로 덮어쓴 시간·속도 변화·횡가속을 붙임 | 가속 덮어쓰기 2 s 넘으면 중간, 아니면 낮음 |
| `side_lane` | 2.5–5.5 m 옆에 나란히(옆 차로) | 중간 |
| `lane_change` | 해제 전 10 s 안에 차선 변경 시작 | 중간 |
| `lead`, `late_stop` | 앞차 TTC·시간 간격 짧음(`lead_gap`, 정지선이 아닌 `acc_emergency`), 정지가 늦게 뜸·정지선 넘음·정지선에 건 ACC 비상(drive.log "Speed set by emergency (stop_line)": 앞차가 아니라 정지선, `lead_id` 0) | 중간 |
| `set_speed` | 크루즈 버튼 끔 뒤 30 s 안에 다시 켜고 설정 속도가 8 km/h 넘게 다름 | 중간 |
| `slow_set` | 운전자가 가속 페달로 3 s 넘게 덮어썼고 설정 속도가 제한보다 10 km/h 넘게 낮음 | 낮음 |
| `lcc_error`, `yields`, `overspeed` | 그 전 10–20 s의 LCC 오차, LCC가 2번 넘게 비켜 줌, 속도 초과 | 중간 / 낮음 |
| `unknown` | 맞는 규칙 없음: 운전자 입력만 적음 | 낮음 |

### 2. 경로·차로 (provider)

`follow.log`는 한 주기에 따르는 차로를 먼저 걷고 옆 차로를 걷습니다. 둘 다 같은 형식의 prefab 줄을 남기고, JSON 상태 줄은 따르는 차로가 새 revision을 쓸 때만 찍힙니다(provider `1baf589` 소스). 그래서 줄마다 어느 걸음인지 가립니다(`assign_walks`): 0.3 s 안에 이어진 줄이 한 주기, 진입점이 트럭 쪽으로 50 m 넘게 돌아오면 새 걸음, 주기의 마지막 줄 뒤 0.5 s 안에 `updated` 상태 줄이 있으면 첫 걸음이 따르는 차로입니다. 줄 끝에 `, path N`이 있으면(2026-12-11 뒤 provider) 위치로 가르지 않고, 그 상태 줄의 `path_id`와 같은 줄만 따르는 차로입니다. "end" 줄은 0.5 s 안의 상태 줄이 같은 `end_reason`이면 따르는 차로의 끝이고 그 `path_id`를 붙입니다.

| 종류 | 무엇 | 심각도 |
|---|---|---|
| `route_mismatch` | 상태 줄 `route_events`의 route_lane_mismatch(prefab마다 한 번), 트럭이 그 prefab을 지난 시각. 그 판단의 경로 revision과 트럭이 지날 때의 revision이 다르면 옛 경로의 판단(3, 해제 원인으로 쓰지 않음) | 2 / 3 |
| `route_off` | 경로가 있는데 따르는 차로의 걸음이 출구가 둘 이상인 prefab에서 경로 규칙(`route`)이 아닌 출구를 고름. 경로 규칙을 따르던 다음의 첫 곳이 "벗어나는 곳"(2), 그 뒤는 3. 트럭이 지날 때의 방향 변화가 고른 출구와 30° 넘게 다르면 확신 높음 | 2 / 3 |
| `route_flip` | 같은 경로 revision 안에서 같은 prefab·같은 진입 차로에서 앞에서는 `route N`이었는데 따르는 차로의 새 걸음이 다른 출구를 고름(교차로 안에서 다시 시작해 경로 출구에 닿지 않는 곡선에서 출발). 직전 15 s의 크게 돌기 줄을 붙임. 직전 10 s에 drive.log "Lane change to the … over"가 있으면 원인은 차선 변경이 들어간 차로(그 앞 20 s의 planner "lane change … (route)" 판단을 붙임)이고 provider의 차로 고르기가 아님 | 2 |
| `route_recalc` | 게임 경로 revision이 올라감(follow.log의 provider 읽기, 없으면 기록의 `/ets2/map/route`). 판정은 기록의 `/ets2/map/route`(map_files_node가 경로 파일이 바뀔 때마다 보냄: 모든 revision의 polyline과 goal)로: goal이 50 m(`goal_moved_m`) 넘게 옮겨지면 `destination`(목적지 바뀜, 5); 새 revision 때 트럭이 앞 revision polyline에서 30 m(`route_on_m`) 안이면 `on_route`(게임이 경로 위에서 다시 계산, 5); 밖이면 앞 revision 동안 30 m 안에 있던 마지막 때를 찾아 `departure`(그때 LCC가 조향 중이면 2, 운전자면 3); 한 번도 30 m 안에 들지 않았지만 앞 revision이 나올 때보다 10 m 넘게 가까워졌으면 `approaching`(경로 첫 node로 가는 중, 5; 15:37 기록 15:39:29.8: revision 4가 나올 때 188 m, revision 5 때 56 m), 아니면 `not_joined`(다른 길로 감, 2 / 3; 같은 기록 15:39:19.1: revision 3이 나올 때 첫 node까지 119 m, 운전자가 몰아 188 m로 멀어짐). 바로 앞 revision이 경로 없음("no route")이면 `new_route`(사용자가 목적지를 정하거나 일을 받음, 5; 13:04 기록 13:04:53.8). polyline은 경로 node 사이 직선이고 첫 node가 트럭 앞 50–190 m일 수 있음(15:37 기록 revision 3–5). `route_on_m` 30 m: 따라가는 동안 트럭–polyline 거리 중앙 1.0–3.2 m, 90% 2.4–12.2 m(21:35 기록 revision 1, 15:37 기록 revision 6). 사이에 일시정지·위치 이동이 있으면 3. 해제 맥락의 "경로 재계산"에는 `departure`·`not_joined`·판정 없음만 씀 | 2 / 3 / 5 |
| `lane_end`, `lane_end_side` | road_end·loop·player_blocked 등으로 끝나는 차로(node마다 한 번). 따르는 차로이고 트럭이 그 끝 30 m 안에 오면 2. 원인은 "경로가 있는 길이면 provider가 경로 대신 막다른 길을 고름" | 2 / 3 |
| `lane_end_site`(옆 차로는 `lane_end_side`) | `route_end`·`site_entry`·`ferry`로 끝나는 차로(P1-16, `site_end_verdict`). 막다른 길이 아니라 목적지·시설·페리 입구로 보고 근거를 붙임: provider의 시설 줄(`…: company eolo_lines marseille … at node …; the lane ends at its entry`, `end_site`와 같은 내용), 경로 끝 줄의 goal까지 거리, 그 앞뒤 planner 목적지 정지(`/ets2/planning/stop` 이유 3), 트럭이 다가온 뒤 게임 경로가 사라진 시각과 그때 트럭과 끝의 거리. `route_end`는 목적지(5), `ferry`는 경로가 페리로 이어지거나 경로 없음(5), `site_entry`는 경로가 있으면 경로 끝이 아닌 시설 입구(provider는 경로가 거기서 끝나면 `route_end`를 씀: 차로가 경로를 벗어났거나 경로가 트럭 곡선 없는 시설을 지남, 따르는 차로이고 트럭이 오면 2, 아니면 3), 경로가 없으면 기본 규칙의 끝(5) | 2 / 3 / 5 |
| `no_curves` | 내비 곡선 없이 직선으로 지난 prefab | 2(따르는 차로) / 3 |
| `lane_lost` | 어시스트가 켜진 채 provider가 "outside the nearest mapped lane" | 2 |
| `lane_path_mismatch` | 어시스트가 켜진 채 `/ets2/drive/assist`의 `lane_path_id`가 그때 provider의 마지막 상태 줄(follow.log JSON)의 `path_id`·`left_path_id`·`right_path_id` 어느 것도 아님, 10 s(`path_mismatch_s`) 넘게. 차선 변경 중에는 drive가 옆 path로 넘어가고 provider 상태 줄이 2–4 s 뒤에 따라옴(03:08 기록). 근거: drive가 쓴 path와 revision(drive.log "path N revision R" 줄), 그때 provider의 path와 revision. provider가 그 path를 그때까지 쓴 적이 없으면 원인 "지난 세션의 남은 차로 파일"(02:57 기록: drive path 78 revision 17, provider path 1 revision 1–3) | 2 |
| `lane_restart` | 켜진 동안 `lane_path_id`가 바뀜(차선 변경 제외), 새 차로에서 옆 1 m 넘으면 2 | 2 / 3 |
| `loop` | 같은 곳을 같은 방향으로 다시 지남: 1 s 표본, 150 m·30 s 넘게 전에 지난 8 m 안·방향 45° 안의 점. 같은 지점을 지난 횟수와 시각 | 2 |
| `lane_end_close` | 남은 차로가 v²/(2·1.5 m/s²) + 20 m보다 짧음(1.5 m/s²는 `stopping_deceleration_mps2`), 켜진 채 5 m/s 넘게 | 2 |

### 3. 충돌·접촉

| 종류 | 기준과 근거 | 심각도 |
|---|---|---|
| `collision` | 브레이크로 설명되지 않는 감속(`unexplained_decel`): 움직이는 쪽 감속 4.0 m/s² 넘음이고, 그 앞 0.6 s–뒤 0.1 s의 브레이크 b(적용·차량·운전자 페달 중 최대)가 0.2 아래이거나 감속이 4.0 + b × 10 m/s²(`brake_full_decel`, 끝까지 밟아도 타이어가 내는 약 1 g) 넘음. ACC MPC의 평소 감속 한도가 3.0 m/s²(`acc_controller_params.m` `a_min_comf`)이고 브레이크 없이 트럭이 4 m/s²로 느려질 일은 없음. 2026-12-07 야드 주행에서 브레이크 0.25는 2.5–2.7 m/s²를 냈고, 같은 브레이크로 34.8 m/s²가 나온 때가 충돌. 게임의 적용 브레이크는 페달보다 몇 프레임 늦어 앞 0.6 s를 봄. 2 m/s 넘게 달리다 1 s 안에 멈추거나 6 m/s² 넘으면 "충돌 의심"(1). 그때 앞범퍼 앞 −3–8 m(`barrier_behind_m`·`barrier_ahead_m`)·옆 6 m(`barrier_side_m`) 안에 열림(3)이 아닌 차단기(SemaphoreState kind 2, prefab_uid 상관없음; 같은 차단기는 위치 1 m 안으로 찾음)가 있으면 원인 "닫힌 차단기", 근거에 그 차단기의 앞·옆 거리, 상태, 앞 30 s의 상태 변화 시각, 그때 planner 정지 지점(1) | 1 / 2 |
| `contact`, `near` | 트럭·트레일러 외곽(HUD와 같은 추정: 트랙터 `truck_rear_m`–`truck_front_m`×2.55 m, 13.6 m 트레일러가 자세 0.5 m 앞 킹핀에서 앞 1.6 m)과 교통 GT 상자의 간격, 0.1 s마다 30 m 안. 겹침(0 m)이고 어느 쪽이든 움직이면 1(기록에 마모가 있는데 그때 게임 손상이 없으면 2, 확신 낮음: 상자 추정 오차나 스침), 둘 다 서 있으면 3, 0.3 m 안이면 근접(2). 상자 바닥이 트럭 높이와 4 m 넘게 다르면(입체교차) 뺌, 열차 뺌 | 1 / 2 / 3 |
| `damage` | 게임이 센 손상: VehicleStatus의 `wear_cabin`·`wear_chassis`·`wear_engine`·`wear_transmission`·`job_cargo_damage`, TrailerState의 트레일러 `wear_body`+`wear_chassis` 합(트레일러 수가 바뀐 곳은 끊음)이 두 표본 사이 5e-6(`damage_step`) 넘게 오름, 1.5 s(`damage_gap_s`) 안은 한 번. 바퀴 마모는 거리로 늘어 쓰지 않음. 나머지는 부딪힐 때만 오름(2026-12-07 기록들: 오른 때마다 겹침·후진 접촉·긁힘). 근거: 부위별 증가, 속도·후진, 누가 몰았는지, 꺾임각(트랙터−트레일러 방향, 손상 1 s 앞–0.5 s 뒤의 최대, 20° 넘으면 적음), 앞뒤 3 s 게임 벌금 `crash`. 원인: 같은 때 `collision`·`contact`, 라이다 장애물 정지의 `real` 판정(그 자리를 지날 때), 없으면 꺾임 90°(`self_contact_hitch_deg`) 넘고 트랙터·트레일러가 같이 손상이면 "트레일러가 꺾여 트랙터와 닿음"(13:28 기록 14:01:23.6 야드 후진: 꺾임 +98°, 트랙터 +0.013%·트레일러 +0.067%), 후진 중, 가장 가까운 교통 상자 간격(0.5 m 안이면 교통 차량), 앞 차단기, 옆 가속 | 1 |
| `damage`의 지도 물체 | 위 원인이 교통 상자(겹침 `contact`, 0.5 m 안 상자, 교통·차단기 원인의 `collision`)나 앞 차단기가 아닌 손상에만. `research/map_objects/out/<기록>/map_objects.json`(없으면 건너뜀, `--map-objects`로 다른 파일)의 발자국 중 트럭 높이와 바닥이 4 m(`map_floor_m`) 안인 것(머리 위 전선 빼고)을, 손상 1 s 앞–0.5 s 뒤 0.1 s마다 트랙터·트레일러 외곽(위 `contact`와 같은 `truck_boxes`)과 잼. 그 외곽의 가운데를 품는 발자국은 트럭이 올라선 바닥으로 보고 그 외곽에 대해서는 뺌. 트랙터와 트레일러(화물)가 함께 손상되면 다른 몸체의 가장 가까운 것도 붙임. 가장 가까운 것(같은 간격이면 충돌 켬, 식생 아님, 손상 시각에 가까운 것)을 후보로: 종류(prefab 구조물·연석·건물·벽·울타리·기둥·표지·방호벽·차량 모델·식생·물체), 출처와 uid, 이름, 높이 띠, 최소 간격과 그 시각, 트랙터·트레일러의 어디(모서리 0.75 m 안이면 앞·뒤 왼쪽·오른쪽 모서리, 아니면 앞면·뒷면·옆과 앞에서 거리), 손상 때 간격, 손상 전부터 이어 닿아 있었으면 그 시간, 물리 물체면 그 사실. 확신: 0.3 m(`map_touch_m`) 안이고 충돌 켬·식생 아님·1 m 안에 다른 종류 없음이면 높음, 1 m(`map_near_m`) 안 중간, 2.5 m(`map_far_m`) 안 낮음, 없으면 "없음". 원인 문장 뒤에 붙이고 `damage` 판정과 심각도는 바꾸지 않음 | 1 |
| `emergency_brake` | `collision`인데 그 −1–+2 s(`damage_before_s`·`damage_after_s`)에 게임 손상이 없고 기록에 마모가 있음: 충돌이 아니라 급제동. 누가 냈는지: 그때 라이다 장애물 정지, ACC 비상 모드, planner 정지 지점, drive_speed 브레이크 명령, 운전자 브레이크와 그 값. 어시스트가 켜져 있으면 2, 아니면 3. 같은 때 손상이 있으면 `collision`은 확신 높음, 마모가 기록에 없으면(코어 0.68 전) 그대로 두고 근거에 "손상 자료 없음" | 2 / 3 |
| `blocked` | 가속 페달 0.5 넘음, 속도 0.3 m/s 아래 2 s, 기어 들어감, 주차 브레이크 아님 | 2 |
| `reverse` | 속도 −0.5 m/s 아래 1 s. 어시스트가 켜진 채면 2 | 2 / 3 |
| `hitch` | 트랙터·트레일러 각 60° 넘음, 전진 중 | 2 |

### 3a. 라이다 장애물 정지 (`obstacle_stop`)

planner의 장애물 정지(정지 이유 6)마다 하나. 구간은 planner.log "Obstacle on the lane: …"부터 "Obstacle stop ended: …"까지(없으면 `/ets2/planning/debug`의 `obstacle.stop`, 그것도 없으면 정지 지점 이유 6). 시작 줄에 "stopping (zone)"/"shown only (why)"가 없으면 그 전 planner로 보고 섰다고 봄("[obstacle_stop off]"는 표시만).

- 근거: 앞범퍼에서 거리, s, 정지선 거리, 속도, 필요 감속, 섰는지(구역)나 표시만(이유), 그때 `/ets2/perception/occupancy`의 미설명 칸(값 100) 중 그 자리 4 m(`obstacle_cell_m`) 안의 수, 가장 가까운 GT 차량, 끝난 때와 이유.
- 그 자리: 시작 때 따르던 차로(`/ets2/drive/lane`)에서 앞범퍼 s + 거리의 점과 그 근처 미설명 칸.
- 트럭이 그 자리에 간 때: 외곽이 칸을 덮은 첫 때, 덮지 않았으면 2.5 m 안으로 지나며 트럭 위치(base_link)가 칸 가운데보다 2 m 앞선 첫 때.
- 운전자: 정지 중이나, 정지의 끝과 트럭이 그 자리에 간 때 중 늦은 것에서 3 s(`obstacle_link_s`) 안의 운전자 해제, 가속 페달로 풂("Obstacle released by the driver's throttle", 없으면 AssistState `driver_throttle`), 운전자 조향.
- 판정(정지 시작부터 끝 + 60 s(`obstacle_follow_s`) 동안 트럭·트레일러 외곽이 그 칸을 지났는지): 외곽 안에 들어왔고 게임 손상이 없으면 `false`(오검출), 손상이 있으면 `real`(실제 물체, 그 `damage` 원인 앞에 이 정지를 붙임); 지나갔지만 2.5 m(`obstacle_beside_m`) 안으로 비켜 갔으면 조향했을 때 `around`(실제일 수 있음), 안 했으면 `beside`(정지 판정 폭이 트럭이 지난 자리보다 넓음); 더 멀리 지났거나 가지 않았는데 시작 때 칸이 GT 차량 상자에서 1 m(`obstacle_gt_edge_m`) 안이면 `vehicle`(그 차량이 GT 상자보다 크게 잡힌 것: 13:28 기록 13:54:28.7, 칸 4개가 서 있는 GT 차량 상자에서 0.6 m, 트럭은 그 뒤 9 m에 서서 60 s 넘게 머묾), 아니면 `not_reached`(모름).
- 같은 때의 `acc_emergency`(장애물·정지선)·`late_stop`·`stop_passed`(장애물)·`hard_decel`·`emergency_brake`·`collision`·`unexplained_stop` 원인 앞에 "라이다 장애물 정지(시각, 거리, 판정)"를 붙임(한 항목은 먼저 걸린 정지 하나에만).
- 해제 원인 규칙 `obstacle_stop`(충돌 다음 순서): 운전자 해제가 장애물 정지 중이면 확신 높음, 끝난 뒤 3 s 안이면 중간. 판정 문장을 붙임.
- 심각도: 섰는데 `false`·`beside`면 2, 그 밖에 섰으면 3; 표시만이면 `false`·`beside` 3, 그 밖 5. 확신: `false`·`real` 높음, `around`·`beside`·`vehicle` 중간, `not_reached` 낮음.

### 4. 횡방향 (LCC가 조향하는 동안, 차선 변경 제외)

| 종류 | 기준과 근거 | 심각도 |
|---|---|---|
| `lcc_error` | 오프셋 − 합류 기준(`merge_offset_m`) 0.5 m 넘음 또는 방향 오차 − 합류 방향 0.1 rad 넘음, 0.5 s. 셋째 주행 p99.9가 0.26 m·0.097 rad이고 4.5 m 차로에 2.55 m 트럭이면 여유가 한쪽 약 1 m. 1 m 넘으면 2 | 2 / 3 |
| `offset_jump` | 이어진 두 표본(0.2 s 안)에서 오프셋 0.3 m 넘게 바뀜(차로 기준선이 바뀜). 차선 변경·`lane_source` 변경은 뺌 | 3 |
| `mpc_fallback` | `lcc_status` 2(QP 폴백), 4(입력 오류) | 3 / 2 |
| `steer_saturation` | 조향 목표·적용 0.95 넘음 0.3 s | 2 |
| `lcc_yield` | LCC가 운전자 조향에 비켜 줌(`lcc_state` 2), 구간마다 | 3 |
| `lateral_accel` | v·요레이트 0.25 s 평균 3.0 m/s² 넘음 0.5 s(LCC가 조향한 때, 2). 운전자가 몬 때는 4.0 m/s² 넘을 때만(3). 최대가 10 m/s²(`tire_lat_mps2`, 타이어 약 1 g) 넘으면 곡선이 아니라 부딪힘·긁힘 수준(1). 충돌과 0.5 s 안에 겹치면 원인을 "충돌의 흔들림"으로 | 1 / 2 / 3 |
| `lane_search` | drive.log "LCC: searching for a lane" | 3 |

### 5. 종방향

| 종류 | 기준과 근거 | 심각도 |
|---|---|---|
| `overspeed` | 속도 > 제한 × 1.09 + 0.5 m/s, 3 s. 1.09는 drive_speed의 `speed_limit_tolerance`(게임이 봐주는 초과), 0.5 m/s는 drive_speed 자신의 여유 0.3 m/s를 넘는 몫. 누가(어시스트·운전자 가속), 제한이 몇 초 전에 낮아졌는지. 어시스트가 10 km/h 넘게 넘으면 2 | 2 / 3 |
| `hard_decel` | 감속 2.5 m/s² 넘음 0.3 s, 브레이크 0.2 넘음(planner의 정지 감속 한도 2.5, `signal_stop.hpp`). 어시스트가 3.0 넘으면 2. 운전자 브레이크는 4.0 넘을 때만. 브레이크로 설명되지 않는 표본이 있으면 `collision`으로 내고 여기서는 뺌 | 2 / 3 |
| `hard_accel` | 어시스트가 1.2 m/s² 넘게 1 s 가속(ACC 편안함 한도 0.8 m/s²에 여유). 운전자 가속은 내지 않음(저단 출발이 2.5–4.9 m/s²) | 3 |
| `acc_tracking` | ACC cruise 모드, 실제 앞차 없음, 운전자 가속 없음에서 목표 속도와 3 m/s 넘게 차이, 5 s | 3 |
| `lead_gap` | 실제 앞차(`lead_id` ≠ 0; 가상 앞차와 150 m 넘는 앞차는 0)와 TTC 2.0 s 아래(ACC MPC가 EMERGENCY로 가는 값, `ttc_on`) 또는 시간 간격 0.65 s 아래 1 s(ACC 간격 1.3 s의 반), 5 m/s 넘게 | 2 |
| `acc_emergency` | ACC 모드 6. drive.log 1 s 안에 "Speed set by emergency (stop_line)"이 있으면 정지선(교차로 기다림 선·정지 지점)이 가상 앞차로 갑자기 가까이 생긴 것: 그때 간격, `lead_id` 0(실제 앞차 아님), 목표 감속 최소, 바로 앞 2 s의 "waiting again (creep N of M)" 줄과 뒤 2 s의 "gone, leaving" 줄 | 2 |
| `unexplained_stop` | ACC 켜진 채 3 s 넘게 섬, 15 m 안에 정지 지점 없음, 25 m 안에 실제 앞차 없음, 차로 15 m 넘게 남음 | 2 |
| `junction_wait` | 위 정지인데 그 앞 15 s–뒤 2 s에 drive_speed 자신의 교차로 양보 줄이 있음("turn <prefab>: wait at s …", "no gap within 30 s", "creeping to s …", "creep N of M", "Speed set by conflict N km/h"): prefab, 기다린 차 id와 수, 만나는 곳("another junction curve" 등), "no gap" 줄 수, 조금씩 나아간 수, 다시 간 줄("it yields, going") | 3 |
| `stop_passed` | 정지 지점이 있는 동안 앞범퍼 s가 정지선을 0.5 m 넘음. 앞범퍼 s = `lane_s_m`(뒷차축 기준) + `truck_front_m` − (`truck_rear_m` + 1), 탠덤이면 ±0.7 m 오차 | 2(ACC 켜짐) / 3 |

### 6. 판단

| 종류 | 기준과 근거 | 심각도 |
|---|---|---|
| `late_stop` | 정지 지점이 처음 뜬 때 v²/(2(d − 2 m)) > 2.5 m/s²(planner 자신의 공식과 한도, d는 앞범퍼에서 정지선), 2 m/s 넘게 | 2 |
| `light_not_in_game` | 신호 정지인데 그때(0–1 s) SemaphoreState에 그 prefab·번호가 없음 | 3 |
| `light_state_unknown` | 판단 문구 "traffic light: stop (state unknown, …)"(표시만이면 표시) | 3 |
| `stop_state_unknown` | planner.log "Stop in force: …"(`parse_stop_in_force`: 종류, prefab:번호, s, 앞 거리, 속도, 필요 감속, 괄호 안 말)가 "state unknown"인 동안 어시스트가 켜진 채 10 s(`unknown_stand_s`) 넘게 섬. 차단기면 그때 SemaphoreState에서 앞범퍼에 가장 가까운 차단기의 거리·상태를 붙임(03:36 기록: 574dcc14aa1103b7:0 앞에 10.3 s, 가장 가까운 게임 차단기는 49 m 떨어져 열림) | 2 |
| `decision_flap` | 정지 지점(키별)·깜빡이 명령: 1 s보다 짧게 켜졌거나 같은 값이 3 s 안에 다시. 판단 문구의 주 판단(차선 변경 등)·교차로 깜빡이: 2 s보다 짧게 켜졌다 3 s 안에 다시, 또는 한 틱만. 정지 토픽이 없는 기록에서는 신호·교차로·차단기 상태어(stop, yield)도 | 3 |
| `decision_state` | 판단은 standby인데 어시스트가 켜짐(또는 반대) 1 s 넘게. 릴레이 DriveState를 아는 때(0.5 s 안의 표본)만 봄: 기록기는 토픽을 하나씩 구독해서, 다섯째 주행은 DriveState가 planner 첫 판단보다 2.1 s 늦게 기록되기 시작했고 그 사이를 "꺼짐"으로 읽었음(P1-16) | 3 |
| `blinker_mismatch` | 교차로 깜빡이(±2) 구간에서 구간+20 m 동안 트럭의 방향 변화가 15° 넘게 반대쪽. LCC가 그 구간의 70% 넘게 조향했을 때만(운전자가 몰면 트럭 경로가 planner 차로와 다름), 후진이 끼면 뺌. 방향 변화가 8° 안이면 "거의 직진"(확신 낮음, 갈림길·출구일 수 있음) | 3 |
| `lane_change_abort`, `lane_change_withdrawn` | 상태기계 Abort, drive.log "request withdrawn"(마지막 기다림 이유와 요청한 쪽), 시작한 변경이 15 s 안에 "done"이 없음 | 3 |
| `lane_change_early` | planner가 ±1을 낸 뒤 2.5 s 안에 차선 변경 시작, 운전자 레버는 그 전에 꺼짐(어시스트 깜빡이는 3 s 뒤가 규칙, `lane_change_request.hpp`) | 3 |
| `lane_change_back` | 변경 시작 10 s 뒤 트럭이 원래 차로에서 1.5 m 안 | 3 |
| `lane_change_stuck` | 상태기계 Done 10 s 넘게 | 3 |
| `policy_error` | PolicyStatus ok=false: 개수, 구간, NaN인 관측 번호(0번은 자차 속도), 게임 일시정지와 겹치는지 | 4 |

### 7. 자료·소프트웨어

| 종류 | 기준 | 심각도 |
|---|---|---|
| `topic_gap` | 평소 주기 0.2 s 아래 토픽의 메시지 간격이 max(0.25 s, 평소의 5배) 넘음, 일시정지·기록 첫 5 s·끝 2 s 제외. `/ets2/drive/*`(state 빼고)는 drive_speed가 켜진 동안만 내므로 LCC·ACC가 켜진 구간 안에서만. 겹치는 공백은 묶음 | 3(켜진 중) / 4 |
| `record_gap` | 모든 토픽이 0.5 s 넘게 없음 | 4 |
| `pause` | VehicleState paused 1 s 넘게 | 4 |
| `teleport` | 트럭 위치가 한 표본에 50 m 넘게 뜀 | 4 |
| `state_age` | drive.log "Game state late", 해제 기록의 `state_age_ms` 100 ms 넘음 | 4 |
| `relay_counter` | `/diagnostics`의 거절·늦은 명령, 큐·상태 버림, 거절된 누름, 느린 발행 카운터가 늘어남 | 4 |
| `log_error` | param.log 줄(실행 중 설정 실패), provider의 unreadable·error 줄, drive.log의 error·exception·refused·failed | 4 |

기록 크기는 목록이 아니라 `summary.md` 끝의 표입니다(토픽별 개수, 주기, 메시지당 바이트, 압축 전 MB, 비율, 1분당 MB, 교통 GT 메시지의 평균 상자 수).

### 조향이 없는 동안

자율주행이 "Autopilot: nobody steers"를 낸 때부터 "LCC: steering"·"Disengaged:"·"Autopilot off" 줄까지는 아무도 조향하지 않습니다. 이 구간과 겹치는 `collision`·`damage`·`emergency_brake`·`contact`·`lateral_accel`·`hard_decel`은 원인 앞에 "차로를 잃어 조향하지 않던 중"(구간 시작, 옆·방향 오차와 잡는 범위)을 붙이고, 구간 시작 0.5 s보다 앞에서 시작한 사건은 "이 사건 중 LCC가 차로를 잃음"으로 적습니다. "braking to a stop" 뒤의 `hard_decel`은 원인을 "자율주행이 조향 없이 세움"으로 바꿉니다.

## 한계

- 원인 추정은 기록과 로그에서 보이는 사실의 규칙입니다. 운전자가 무엇을 보고 개입했는지(화면의 벽, 다른 차의 움직임)는 기록에 없으므로 "낮음"으로 적고 사실만 붙입니다.
- 게임 경로의 모든 revision은 기록의 `/ets2/map/route`에 있습니다(그 토픽이 없는 옛 기록은 provider 판단 줄과 재계산만으로 봄). polyline은 node 사이 직선이라 굽은 길에서 트럭과 수십 m 벌어질 수 있어 `route_on_m`을 30 m로 둡니다.
- 게임 손상(마모)은 코어 0.68 이후 기록에만 있습니다. SDK에는 충돌 사건이 없어 무엇과 부딪혔는지는 교통 GT 상자·차단기와, 지도에서 뽑은 물체 발자국(`research/map_objects`)으로 가립니다. 발자국은 보이는 면(충돌 메시 .pmc가 아님)과 이름 낱말의 추정이고, 나무·지형 비탈은 없습니다. 트럭 외곽도 추정이라 0.3 m 안의 "닿음"은 위치가 받쳐 주는 후보이지 확인이 아닙니다. 물리 물체(지게차·통)는 밀리므로 지도 자리는 처음 자리입니다.
- 라이다 장애물 판정은 시작 때의 격자 칸 위치로 봅니다. 장애물 마커(`/ets2/perception/obstacles`)는 기록되지 않습니다. 움직이는 물체는 판정이 맞지 않을 수 있습니다.
- 트럭 앞범퍼와 트레일러 외곽은 추정치라 0.3 m 근접과 서 있는 겹침은 확신 낮음입니다.
- provider 걸음 판정은 로그 순서와 거리로 가르는 추정입니다. 옆 차로 걸음을 따르는 차로로 잘못 보면 경로 판단이 하나 더 나올 수 있습니다.
- 차단기는 SemaphoreState의 한 점(팔의 축으로 봄)과 0.5 s마다 솎은 상태로만 봅니다. 팔의 길이와 각도는 없어서, 앞범퍼 앞·옆 거리의 기준값으로 가립니다. 충돌 때의 상태는 최대 0.5 s 전의 값입니다.
- "조향이 없는 동안"은 자율주행의 drive.log 줄로만 정합니다. 크루즈 세션에서 LCC가 차로를 찾는 동안은 운전자가 조향하므로 넣지 않습니다.

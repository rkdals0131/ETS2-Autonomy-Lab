# 주행 기록으로 planner 판단 다시 돌리기

게임 없이, 녹화한 주행(`bridge/recordings/<이름>/bag`)을 지금의 planner 실행 파일에 실시간 속도로 다시 넣고, planner가 낸 정지·양보·깜빡이·차선 변경·결제 판단을 시간표와 요약으로 씁니다. 게임에서 달리기 전에 새 판단 규칙이 기록된 장면에서 어떤 판단을 내는지, 이상한 판단이 없는지 보는 도구입니다.

열린 고리(open loop)입니다. 트럭은 기록대로 움직이고, planner의 판단은 트럭에 돌아가지 않습니다.

## 학습한 차로 선택을 주행 명령과 분리해 보기

[56의 학습](../../docs/learning/56_interactive_policy.md)으로 만든 가중치를 지정하면 MPPI 작업자가 약 1초마다 현재 관측에서 옆 차로를 평가합니다. 이 옵션은 기본으로 꺼져 있습니다. 기존 런처로 녹화한 뒤 게임을 끄고 실행할 수 있습니다.

```powershell
$model = (Resolve-Path apps/learn/runs/decision/options/proposal.pt).Path.Replace('\','/')
pixi run --frozen python apps/replay/replay.py bridge/recordings/20261213-014145-c8320b7b `
  --from 02:02:40 --to 02:03:59 --recorded-map --occupancy --mppi shadow `
  --param "mppi_lane_shadow:=$model" --priority normal --out apps/replay/out/compare-highway
```

`mppi.csv`의 `lane_candidates`는 새로 비교한 옆 차로, `lane_suggestion`은 그중에서 선택한 방향 또는 유지입니다. 빈칸은 새로 비교하지 않은 시점입니다. `tree_side`는 같은 순간의 규칙 스택 요청(왼쪽 −1, 없음 0, 오른쪽 1)이며 경로상 필수 변경도 포함합니다. `lane_option_ms`는 비교 호출의 소요 시간입니다. 각 후보의 예측값과 허용 여부는 `mppi-*.jsonl.gz`의 `lane_option`에 있습니다. 이 기록에는 당시의 C2 관측과 요청 주체도 들어갑니다. `traj.options.Policy.choose`에 `obs`, `mask`, `own`, `keep_right`, `bumpers`를 순서대로 주면 ROS 시계를 다시 돌리지 않고 같은 시점에 다른 가중치를 비교할 수 있습니다. 시간별 제안 수와 실제 차로 변경 횟수는 구분합니다.

## 녹화 당시 차로와 현재 인식기를 함께 쓰기

`--recorded-map`은 bag에 저장한 주행 차로, 좌우 차로, 경로와 장면 파일을 사용합니다. 구간을 잘라 시작해도 시작 전 마지막 파일부터 복원하고, 이후 변경은 녹화 시각에 반영합니다. 옛 지도와 새 판단을 대조할 때 씁니다. 지도 생성기 자체를 바꿨다면 이 옵션을 빼고 같은 경로를 `--route`로 넘겨 별도 비교합니다.

저장소 루트에서 아래처럼 실행합니다. `$dest`는 새 폴더입니다. MPPI가 예열을 마친 뒤 재생 시계를 시작합니다. `--occupancy`와 `--mppi shadow`를 함께 쓰면 재계산한 궤적을 장애물 검사에도 전달합니다. 차량 자세와 운전자 조작은 녹화 그대로입니다.

```powershell
$dest = 'apps/replay/out/turn-recheck'
$dump = [IO.Path]::GetFullPath("$dest/scenes.jsonl.gz").Replace('\','/')
pixi run --frozen python apps/replay/replay.py bridge/recordings/20261213-014145-c8320b7b `
  --from 01:43:16 --to 01:44:12 --recorded-map --occupancy --mppi shadow --mppi-samples `
  --param "mppi_args:=--dump $dump" --priority normal --out $dest --no-report
```

`mppi.jsonl`의 응답과 `scenes.jsonl.gz`의 장면을 `t`로 연결합니다. 구간 끝에 노드가 종료되기 전 마지막 자세로 내는 응답은 `--to`까지의 평가에서 제외합니다. Foxglove에서는 `foxglove/foxglove_0.mcap`과 [레이아웃](../../bridge/config/foxglove-mppi.json)을 엽니다. [회귀평가](../../docs/learning/55_recorded_regression.md)에서 같은 출발점으로 조향과 가속을 되먹이는 비교 방법을 설명합니다.

## 무엇이 도는가

```
bag(MCAP) ──replay.py: 기록 시각대로 원래 CDR 그대로 발행──▶ planner.exe (런처와 같은 명령줄)
   │                                                          │  path_file = <out>/lane/follow-lane.json
   │ ego 위치 0.5 s마다 snapshot 한 줄                          ▼
   └──▶ map_lane_provider --follow --snapshot - ──차로 파일──▶ (1초마다 읽음)
                                    planner 출력 ──replay.py가 받은 bag 시각과 함께 기록──▶ outputs.jsonl
```

- `replay.py`(pixi 파이썬, rclpy): planner가 구독하는 토픽 7개(`/ets2/ground_truth/ego/pose`, `trailer/pose`, `traffic`, `semaphores`, `/ets2/vehicle/state`, `powertrain`, `/ets2/drive/assist`)를 bag의 기록 시각(log time)에 맞춰 냅니다. 메시지 정의가 1.62 기록 때와 같아서(MCAP에 저장된 정의와 비교함) 변환 없이 원래 바이트를 냅니다. 다만 `ets2_msgs` 0.8.0 이전 기록의 `TrafficState`에는 빈 의도 배열을 붙입니다(아래 "한계"). planner 출력 4개(`/ets2/planning/stop`, `behavior`, `turn_signal`, `activate`)를 받아 받은 순간의 bag 시각과 함께 적습니다.
- provider: 이 폴더에 따로 빌드한 `map_lane_provider`를 `--follow --snapshot -`로 띄우고, bag 시각 0.5 s마다 가장 최근 ego 위치를 snapshot으로 넣습니다(실게임 follow의 `--period-s 0.5`와 같은 주기). 차로 파일(`.left`·`.right` 포함)이 바뀔 때마다 `lanes/`에 사본을 남깁니다. 게임 압축 파일은 읽기만 합니다.
- planner: `ros2/install`(또는 `--install`로 고른 폴더)의 `planner.exe`를 런처의 `planner_command()` 명령줄 그대로 띄웁니다(`command:=true`). `--switches rules`는 런처의 "교통 규칙" 스위치와 같은 매개변수입니다.
- 모든 ROS 프로세스는 `ROS_DOMAIN_ID=72`(`--domain-id`로 바꿈, 127.0.0.1 UDP, `bridge/config/fastdds.xml`), 낮은 우선순위(BELOW_NORMAL)로 돕니다. 런처가 쓰는 기본 도메인(42)에는 아무것도 내지 않습니다.
- planner의 오래됨 판정(교통 0.5 s 등)이 벽시계를 쓰므로 1배속으로 돌립니다.

## 준비

provider를 이 폴더(`out/provider`, Git 제외)에 빌드합니다. 기본 출력 폴더(`bridge/build/map_lane_provider/Release`)의 DLL은 건드리지 않습니다. 중간 파일도 따로 둡니다. `bridge/map_lane_provider/Directory.Build.props`가 중간 폴더를 `bridge/build/map_lane_provider/obj`로 고정해 두어서, 그대로 두면 모든 빌드가 그 폴더를 같이 씁니다. 그러면 다른 소스(예: `git archive`로 푼 옛 커밋)의 컴파일 결과가 증분 빌드에 섞일 수 있습니다.

지금 소스의 provider는 기본 빌드 뒤 그 출력 폴더를 통째로 복사합니다.

```powershell
$env:DOTNET_CLI_TELEMETRY_OPTOUT = '1'
research/tools/dotnet10/dotnet.exe build bridge/map_lane_provider/map_lane_provider.csproj -c Release --disable-build-servers
Copy-Item -Recurse -Force bridge/build/map_lane_provider/Release/net10.0/* apps/replay/out/provider/
```

`-p:BaseIntermediateOutputPath=…`로 중간 폴더를 바꾸면 참조하는 TruckLib 프로젝트도 같은 폴더를 써서 특성 중복 오류(CS0579)로 실패합니다. 옛 커밋의 provider가 필요하면 그 커밋을 따로 풀고(`git worktree` 등) 그 안에서 기본 빌드를 합니다. 그 트리에 `research/sources`(TruckLib)가 없으면 main 트리의 TruckLib을 참조하는 임시 csproj가 필요합니다.

planner는 `pixi run build`로 만든 `ros2/install`의 것을 실행만 합니다. 고친 planner를 런처용 빌드에 넣기 전에 재생해 보려면 자기 폴더에 빌드하고 `--install`로 고릅니다(`ros2/`에서 `pixi run colcon --log-base log-x build --merge-install --build-base build-x --install-base install-x --packages-select ets2_msgs ets2_autonomy --cmake-args -G Ninja -DCMAKE_BUILD_TYPE=Release`, 재생은 `--install ros2/install-x`).

## 돌리는 명령

첫 주행(독일 도시 → 일반도로 → 고속도로, 393 s, 게임 GPS 경로 읽기 실패로 경로 없음):

```powershell
pixi run python apps/replay/replay.py bridge/recordings/20261201-010731-6e11b4e7 --switches rules --out apps/replay/out/drive1-rules
```

둘째 주행(고속도로 → 출구 → 일반도로, 140 s). 당시 게임 경로는 02:30:41에 처음 생기고 02:31:41, 02:32:07에 바뀌었는데(follow.log의 `route:` 줄) 마지막 판(revision 4, 로그 폴더의 `follow-lane.route.json`)만 남았습니다. 처음 판은 P1-6 작업에서 SD 경로와 revision 4를 이어 다시 만든 것(`out/routes/drive2-rev1-reconstructed.route.json`)을 씁니다.

```powershell
pixi run python apps/replay/replay.py bridge/recordings/20261201-023026-702b3e07 --switches rules `
  --route-at 02:30:41.5=apps/replay/out/routes/drive2-rev1-reconstructed.route.json `
  --route-at 02:32:07.7=bridge/recordings/logs/20261201-023018/follow-lane.route.json `
  --out apps/replay/out/drive2-rules
```

보고서만 다시 만들기, 같은 기록의 두 재생 비교:

```powershell
pixi run python apps/replay/report.py apps/replay/out/drive2-rules --twin apps/replay/out/drive2-rules-2
```

| `replay.py` 옵션 | 기본값 | 뜻 |
|---|---|---|
| `recording` | — | 기록 폴더(`bag/`가 있는 곳). 런처 로그 폴더(`bridge/recordings/logs/<시작 시각>`)는 이름 시각으로 찾음 |
| `--out` | — | 출력 폴더(없거나 비어 있어야 함) |
| `--switches` | `rules` | `rules`(교통 규칙 스위치 전부), `off`(정지 종류 모두 끔, 깜빡이 명령만), 또는 `signals,barriers,destination_stop,yields,turn_blinkers,toll_activate,stop_signs,yield_junction_speed_cap` 중 쉼표 목록 |
| `--param name:=value` | — | planner 매개변수 더하기(여러 번) |
| `--recorded-map` | 끔 | 녹화된 지도 파일을 복원. provider 빌드 불필요. `--route`, `--route-at`, 명시적 시작점과 함께 쓰지 않음 |
| `--route FILE` | — | 재생 내내 쓸 경로 파일 |
| `--route-at TIME=FILE` | — | 그 시각부터의 경로 파일(`none`은 경로 없음). TIME은 `+초`(bag 시작부터) 또는 한국 시각 `HH:MM:SS[.f]`. 없으면 "no route" 파일 |
| `--seed` | `auto` | provider 첫 차로의 시작 위치. `auto`: 로그의 `follow.log` 첫 `map: synchronous open for (x,z)`(당시 provider의 첫 위치, 기록 첫 위치에서 500 m 안일 때). `x,y`: 직접. `none`: 기록 첫 위치 |
| `--from` / `--to` | bag 처음·끝 | 재생 구간 |
| `--rate` | 1 | 배속. 1 말고는 오래됨 판정이 달라짐 |
| `--provider` | `apps/replay/out/provider/map_lane_provider.dll` | provider DLL |
| `--game` | `ETS2_DIR` 또는 Steam 기본 경로 | 게임 폴더(읽기만) |
| `--priority` | `below` | 이 재생과 띄우는 프로세스의 우선순위(`below`: BELOW_NORMAL, `normal`). 아래 "시각" 참고 |
| `--install` | `ros2/install` | 띄울 planner의 colcon install 폴더. 자기 빌드(예: `ros2/install-p18`)를 고르면 그 폴더를 `AMENT_PREFIX_PATH` 맨 앞에, 그 `bin`을 `PATH` 맨 앞에 두고 같은 `ros2 run` 명령줄로 띄움(그 빌드의 `planner.exe`와 `share/.../behavior.xml`, 메시지 DLL). 그 빌드에 `ets2_msgs`가 있으면(`--packages-select ets2_msgs ets2_autonomy`) 이 재생 프로세스 자신(bag 읽기, rclpy, 메시지 클래스)도 그 빌드를 쓰고, `AMENT_PREFIX_PATH`·`CMAKE_PREFIX_PATH`·`COLCON_PREFIX_PATH`·`PATH`·`PYTHONPATH`에서 `ros2/install` 항목을 뺍니다. 그래서 재생 중에도 런처용 빌드가 `ros2/install/bin`의 메시지 DLL을 덮어쓸 수 있습니다(P1-13 전에는 재생 프로세스가 그 DLL을 잡고 있었음). `run.json`의 `install`·`planner_exe`에 남음 |
| `--no-report` | 끔 | 끝난 뒤 `report.py`를 부르지 않음 |
| `--mppi` | `off` | `shadow`: 런처의 MPPI 스위치처럼 planner 옆에 MPPI 자식을 띄움. bag의 `/ets2/sensors/config`·`/ets2/vehicle/configuration`(시작 전 마지막 것을 transient local로 먼저)·`/ets2/wheels/state`도 내고, provider 장면 파일은 실게임처럼 180 m. 답은 `mppi.jsonl`(궤적 뺌, 도착 때 나이 `arrive_age_ms`), 자식 기록은 `mppi-<시각>.jsonl.gz`·`.log` |
| `--mppi-samples` | 끔 | `--mppi shadow`와 함께 사용한다. 후보 토픽을 구독하고 최종 응답·후보·녹화의 `/tf`를 `<out>/foxglove/foxglove_0.mcap`에 저장한다. [MPPI 레이아웃](../../bridge/config/foxglove-mppi.json)으로 연다. |
| `--perception` | 끔 | 녹화된 라이다 점유도를 냄: `/ets2/perception/blocked_m`(장애물 정지), `--mppi`가 있으면 근거리 격자. bag에 `/ets2/perception/occupancy_near`가 있으면 그것을 그대로(occupancy 노드는 구독자가 있을 때만 근거리 격자를 만들어, MPPI를 켠 주행의 녹화에만 있음), 없으면 `/ets2/perception/occupancy`를 그 이름으로 대신 냄(칸 값은 같고, 자차 축 0.5 m 칸을 planner의 지역 지도가 0.25 m 세계 칸으로 옮김). `run.json`의 `near_grid`에 쓴 토픽이 남음 |
| `--occupancy` | 끔 | `--perception` 대신: 녹화된 점유 토픽을 내지 않고, `--install`의 occupancy 노드(`lidar_input:=range/compressed`, 재생의 차로 파일)를 띄워 bag의 라이다 거리 영상(`/ets2/lidar/*/range/compressed`)·`/tf`와 래치된 빔 표·`/tf_static`을 줌. 그 노드의 `blocked_m`과 근거리 격자가 planner로 감. 기록은 `occupancy.log`. 한계: 녹화의 라이다는 라이다마다 평균 2.4–4 Hz(간격 중앙 210 ms, 최대 2–8 s 빈틈)이고, 노드는 300 ms보다 오래된 스캔을 쓰지 않아 빈틈 동안 격자가 새로 나오지 않음(녹화된 근거리 격자는 10 Hz). 그래서 재생의 격자는 실주행보다 드물게 바뀌고, 한 칸을 본 스캔 수가 적음 |
| `--domain-id` | 72 | 이 재생과 띄우는 프로세스가 쓰는 ROS 도메인. 다른 재생과 겹치지 않게 바꿈 |
| `--speed-offset` | 기록의 것 | MPPI 속도 규칙에 줄 자율주행 offset(`9%`, `10km/h`). 주지 않으면 기록의 `drive.log`에서 `--from` 시각에 걸려 있던 `Driving armed; … autopilot at the limit +9 %` 줄의 값, 그 줄이 없으면 런처 기본값(10 %). 쓴 값과 출처는 `run.json`의 `speed_offset` |
| `--mppi-python` | 런처의 것 | MPPI 자식을 돌릴 파이썬(기본 `apps/learn/.venv-cuda/Scripts/python.exe`) |

`--seed`가 필요한 까닭: 실게임 provider는 기록이 시작되기 몇 초 전부터 돌아 그때 트럭 위치에서 차로를 시작했습니다. 차로 파일의 `s`와, 앞 거리가 600 m 아래로 줄 때 하는 연장의 시각이 이 시작점에 달려 있고, 처음 1000 m 너머의 event(예: 1500 m 안을 보는 경로 차선 변경)가 planner에 보이는 시각도 따라 바뀝니다. 둘째 주행은 시작점이 기록 첫 위치보다 114 m 뒤라, `--seed none`이면 경로 차선 변경이 약 6 s 늦게 나옵니다.

## 출력 파일(`--out` 폴더)

MPPI를 켜고 보고서를 만들면 `mppi.csv`가 추가됩니다. `--no-report`로 재생했다면 `pixi run --frozen python apps/replay/report.py <출력 폴더>`로 따로 만들 수 있습니다. 한 행은 MPPI가 돌려준 계획 하나입니다. planner의 10 Hz 판단과 재생 횟수가 달라도 각 응답을 한 번만 셉니다.

- `clock`은 수신 시각에서 응답 나이와 배속을 반영해 복원한 녹화 시각입니다. 재생 종료 이후의 장면은 제외합니다.
- `latency_ms`는 planner가 응답을 받기까지의 시간, `accel_mps2`는 첫 가속 요청입니다. 실제 페달이나 실측 가속도와 구별합니다.
- `held`는 정지 중 짧은 계획이라 출발을 보류한 경우, `near_blocked`는 근거리 경로가 막혔다고 판단한 경우입니다. 진단 로그가 없는 행은 비워 둡니다.
- 위 예시처럼 `scenes.jsonl.gz`를 남겼다면 `stop_reason`, `stop_m`, `y2_m`, `x8_m`도 나옵니다. 마지막 두 값은 현재 구동축 기준 2 s 뒤 왼쪽 방향의 위치와 8 s 뒤 전방 위치입니다. 곡선에서 경로를 따라간 거리와 다릅니다.

| 파일 | 내용 |
|---|---|
| `run.json` | 기록·bag 경로, 재생 구간(bag ns), 스위치, planner·provider 명령줄, 경로 일정, seed, 메시지 수, 늦게 낸 메시지 통계(`publish_late_ms`), planner 트리 노드 이름 |
| `outputs.jsonl` | planner 출력 한 줄에 하나: `topic`, `t_ns`(받은 bag 시각), StopPoint 칸 / `decision`·`fsm_active`·`fsm_note`·`node_status` / `data` |
| `planner.log` | planner 표준 출력, 앞에 bag 시각(한국 시각) |
| `late.jsonl` | 20 ms 넘게 늦게 낸 입력 메시지와 20 ms 넘게 걸린 발행(`t_ns`, `topic`, `late_ms`, `publish_ms`) |
| `provider.log`, `provider_status.jsonl` | provider 표준 오류, snapshot마다의 응답 줄(+`t_ns`, `truck`, `answer_ms`) |
| `lane/` | 재생 중 planner가 읽던 차로·경로 파일(마지막 상태) |
| `lanes/` | 차로 파일 사본(`NNNN-main/left/right.json`)과 `index.jsonl`(그때 시각, revision, path id) |
| `timeline.csv` | planner 틱(10 Hz)마다 한 줄, 아래 칸 |
| `summary.md` | 판단 목록, 재생 충실도, 의심 목록, `--twin`이면 두 재생 비교 |
| `report.json` | 같은 내용(스크립트용) |

`timeline.csv`의 칸:

| 칸 | 뜻 |
|---|---|
| `t`, `clock` | bag 시작부터 초, 한국 시각 |
| `x`, `y`, `yaw_deg`, `speed_kmh` | 기록된 트럭 GT 위치(ROS world)·방향·속도 |
| `assist` | 기록된 drive_speed 상태: `acc+lcc`, `acc`, `lcc`, `armed`(켜졌지만 개입 안 함), `off`(0.5 s 넘게 AssistState 없음) |
| `driver_blinker` | 기록된 실제 깜빡이 레버(-1 왼쪽, 1 오른쪽). 당시 planner가 누르게 한 것도 포함 |
| `stop_reason`, `stop_reason_name`, `stop_key` | 지금 내는 정지 지점의 이유(1 신호, 2 차단기, 3 목적지, 4 교차로 양보, 5 정지 표지판, 6 장애물)와 대상(prefab uid/번호) |
| `stop_path_id`, `stop_s` | 정지선의 차로 파일 path id와 s |
| `stop_distance_m`, `stop_decel_mps2` | 앞 범퍼에서 정지선까지(앞 범퍼 = GT 위치 + drive_speed의 `truck_front_m`, 없으면 6 m), 그 거리에서 필요한 감속 v²/(2(d−2)) |
| `stop_first_t`, `stop_first_decel_mps2` | 이 정지(같은 이유·대상)를 처음 낸 시각과 그때 필요한 감속 |
| `yield_state`, `yield_reason` | 교차로 판단(`yield`/`go`)과 이유(decision 문구의 `junction:`) |
| `stop_sign`, `light`, `barrier`, `toll`, `destination` | decision 문구의 각 부분 |
| `turn_signal_cmd` | planner의 깜빡이 명령(-1/1 차선 변경, -2/2 교차로 회전) |
| `junction_blinker` | 교차로 회전 깜빡이 판단(문구) |
| `main_kind`, `lane_change_side`, `lane_change_reason`, `lane_change_note` | 트리의 판단 종류(standby, keep, lane_change, propose_overtake, propose_keep_right, held, emergency)와 차선 변경의 쪽·이유·진행 |
| `fsm_state`, `fsm_note` | 차선 변경 상태기계 |
| `activate_count` | 수동 요금소 결제 누름 수(`toll_activate`일 때) |
| `limit_ahead` | 앞의 낮은 제한속도 |
| `shown_only` | `[shown only]`(보여 주기만)인 부분 |
| `decision` | decision 문구 전체 |

`summary.md`의 "트럭이 한 것"은 기록된 트럭의 앞 범퍼가 정지선(차로 파일의 그 s 점, 그 점의 진행 방향에 수직인 선)에 닿기까지의 최저 속도와 닿을 때 속도입니다(0.5 m/s 아래면 "섰음"). 양보의 "상대 흐름"은 판단 시작 시각의 교통 GT를 그 교차로 `conflict` event의 접근선에 다시 투영한 것(planner 규칙과 같은 옆 2.5 m·방향 30°, 겹침 시간 계산은 하지 않음)입니다.

의심 목록의 자동 점검: 게임 신호 목록에 없는 신호·차단기로 정지, 상태를 모르는 신호로 정지, 처음 낼 때 2.5 m/s²보다 센 감속이 필요한 정지, 2 s 안에 꺼지거나 꺼진 지 3 s 안에 다시 켜지는 정지·양보·깜빡이·차선 변경 바람(운전자 레버 때문인 것은 뺌), 상대 흐름 접근선 80 m 안에 차가 없는 양보, 교통이 오래돼서 낸 양보, 지도 회전 방향이나 트럭의 실제 방향 변화와 맞지 않는 교차로 깜빡이, 차선 변경 판단 없이 낸 차선 변경 깜빡이.

## 재생 충실도를 보는 법

- (a) 오프라인 provider 차로와 기록된 `/ets2/drive/lane`(drive_speed가 쓰던 차로, 1초마다 50 m 뒤–400 m 앞)의 가로 거리. drive_speed가 쓰던 쪽(`AssistState.lane_source`)의 파일과 비교합니다.
- (b) 기록된 planner 출력(`/ets2/planning/stop`의 이유, decision 문구, 깜빡이 명령)과 0.1 s 격자로 비교. decision은 두 빌드가 함께 쓰는 부분만 봅니다(교차로 양보·정지 표지판·교차로 깜빡이·요금소 상태·제한속도 예고를 뺌). 당시 스위치(로그 `planner.log` 첫 줄)와 같은 조합, 당시 provider로 돌리면 차이가 재생 때문인지 그 사이 바뀐 코드 때문인지 가를 수 있습니다. 당시 provider는 그 커밋을 이 폴더에 풀어 따로 빌드합니다(둘째 주행은 `cf1665a`):

```bash
S=apps/replay/out/provider-cf1665a-src; mkdir -p $S/research/sources
git archive cf1665a bridge/map_lane_provider | tar -x -C $S
(cd research/sources && tar --exclude=bin --exclude=obj -cf - sk-zk_TruckLib-c42dbe4f2d6b) | tar -x -C $S/research/sources
research/tools/dotnet10/dotnet.exe build $S/bridge/map_lane_provider/map_lane_provider.csproj -c Release --disable-build-servers --no-incremental "-p:OutDir=$PWD/apps/replay/out/provider-cf1665a/" "-p:BaseIntermediateOutputPath=$PWD/apps/replay/out/provider-cf1665a-obj/"
pixi run python apps/replay/replay.py bridge/recordings/20261201-023026-702b3e07 --switches signals,barriers,destination_stop \
  --provider apps/replay/out/provider-cf1665a/map_lane_provider.dll --route-at ... --out apps/replay/out/drive2-then-cf1665a
```

## 한계

- 열린 고리: planner의 정지·깜빡이·차선 변경은 트럭을 움직이지 않습니다. 기록의 `AssistState`(drive_speed의 차선 변경 진행, 깜빡이를 누가 켰는지)와 깜빡이 레버는 당시 planner와 drive_speed가 만든 것이라, 지금 planner가 그것을 자기 일처럼 따라가는 곳이 있습니다(예: 당시 planner가 시킨 차선 변경을 drive_speed가 하고 있으면 지금 planner의 상태기계도 Execute로 따라감). 정지 판단 뒤 트럭이 실제로 서지 않은 것은 당시 스위치가 꺼져 있었거나 운전자가 몰았기 때문이고, 판단이 틀렸다는 뜻이 아닙니다.
- 시각: planner는 차로 파일을 1초마다 읽고 provider는 0.5 s마다 위치를 받으므로, 차로 파일에 새로 생긴 event에 따른 판단은 재생마다 최대 약 1 s 어긋날 수 있습니다. planner 틱(10 Hz)의 위상 때문에 판단 바뀜은 0.1 s 안에서 어긋납니다.
- 낮은 우선순위(기본)에서는 다른 무거운 프로세스(게임, 실게임 스택이 막 뜰 때의 provider 지도 읽기 등)에 밀려 이 재생 전체가 몇 초씩 멈출 수 있습니다. 그동안 planner는 입력을 못 받아 교통·위치가 오래된 것으로 봅니다. `run.json`의 `publish_late_ms`와 `late.jsonl`에 남고, 보고서는 0.1 s 넘게 늦은 메시지를 구간으로 묶어, 0.3 s 넘게 늦은 구간은 의심 목록에 "재생 지연"으로 적고 구간 안(끝난 뒤 1 s까지)에서 시작한 의심 판단에 표시를 붙입니다. 이렇게 늦은 재생은 다시 돌리거나 `--priority normal`로 돌립니다.
- provider 경로 파일 바꿈은 walker가 prefab을 지날 때만 다시 읽습니다(실게임과 같음). 둘째 주행의 02:31:41 경로(revision 3)는 남지 않아 쓰지 않았습니다.
- 트레일러 자세(`/ets2/ground_truth/trailer/pose`)는 기록에 있으면 그대로 냅니다(넷째 주행 2026-12-01 21:06부터 기록됨, P1-13). 없는 기록(첫째–셋째 주행, 트레일러 없음, drive.log `trailer=0`)에서는 planner가 뒤끝을 3 m로 봅니다. P1-13 전의 재생은 트레일러 자세를 내지 않아, 넷째 주행에서도 뒤끝을 3 m로 봤습니다.
- 오래된 기록에서는 `/ets2/game/events`가 빠져 수동 요금소 결제 누름이 끝나지 않거나 `/ets2/perception/blocked_m`가 없을 수 있습니다.
- 교통 GT는 `traffic` 토픽 그대로라 끊김도 기록대로입니다. 보고서는 교통을 0.2 s, 신호를 0.5 s 간격으로만 읽습니다.
- `ets2_msgs` 0.8.0(core 0.69.0, AI 의도 배열 21개를 `TrafficState` 끝에 더함) 이전 기록을 0.8.0 빌드로 재생하면, 원래 CDR이 새 형식으로 풀리지 않습니다. 그러면 planner는 교통 메시지를 모두 버리고 "traffic unknown"으로 양보하며, `report.py`는 멈춥니다(2026-12-02 P1-17에서 확인). 그래서 첫 교통 메시지가 그대로 풀리지 않으면 그 기록의 교통 메시지마다 빈 의도 배열을 붙여 냅니다(`replay_lib.with_empty_intent`). 이렇게 붙였는지는 `run.json`의 `traffic_intent_appended`에 남습니다. 다섯째 주행의 메시지로 확인했습니다(붙인 뒤 0.8.0 형식으로 풀리고 차량 수·위치가 같음).
- 게임 GPS 경로가 없던 첫 주행에서는 provider가 기본 규칙(본선, 가장 작은 꺾임)으로 차로를 고르므로, 운전자가 다른 쪽으로 꺾은 교차로에서는 차로 파일이 트럭과 갈라졌다가 다시 시작합니다(실게임과 같음).

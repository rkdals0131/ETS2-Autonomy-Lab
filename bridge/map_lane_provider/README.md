# 차로와 목적지 경로 제공기

[전체 구성](../../docs/README.md) · [그래프 형식](../../docs/game/37_lane_graph_file.md) · [교차로](../../docs/driving/39_junction_conflicts.md)

.NET 10 CLI가 설치된 게임 지도를 읽는다. 게임 프로세스 없이 지도 파일, 녹화 자세와 GPS 경로를 사용할 수 있다. `map_lane_provider.csproj`는 [로컬 TruckLib](../../SOURCES.md)를 참조한다. 게임 데이터와 생성한 경로는 Git에 넣지 않는다.

## 빌드와 게임 없는 확인

저장소 루트에서 실행한다. `ETS2_DIR`은 `base.scs`가 있는 설치 경로다.

```powershell
$dotnet = 'research/tools/dotnet10/dotnet.exe'
$map = 'bridge/build/map_lane_provider/Release/net10.0/map_lane_provider.dll'
& $dotnet build bridge/map_lane_provider/map_lane_provider.csproj -c Release --disable-build-servers
& $dotnet $map --game-route-selftest
& $dotnet $map --game $env:ETS2_DIR --follow-selftest
& $dotnet $map --game $env:ETS2_DIR --sign-selftest
```

`Directory.Build.props`가 런처와 시뮬레이터가 찾는 빌드 위치를 정한다. [실제 첫 출구](testdata/drive-20261213-first-exit.json)는 같은 GPS 출구에 첫 통과로 도달하는 차로와 한 바퀴를 더 도는 차로를 구별하는 회귀 사례다.

경로 탐색의 `--avoid-items`는 쉼표로 구분한 16진수 지도 항목 UID를 제외한다. 차로 추출의 `--limiter-geometry UID`는 지정한 제한물의 원본 선분을 출력한다. 기존 지도에서 벽을 지우지 않고 교차점과 우회 가능성을 확인할 때 사용한다.

## 입출력

| 작업 | 입력과 출력 |
|---|---|
| `--follow --game-route` | 현재 자세와 게임 경로를 읽고 주행·인접 차로, 경로와 장면을 발행한다. 런처가 `--out`과 경로를 전달한다. |
| `--follow --snapshot -` | 게임 대신 표준 입력에서 자세를 받는다. 시뮬레이터의 `--serve`는 여러 주행에서 지도와 정의를 재사용한다. |
| `--plan-route` | 지도와 출발 자세, 목적지로 오프라인 경로를 만든다. `RoutePlanner.cs`와 `SdMap.cs`가 경로를 다룬다. |
| `--export-lane-graph` | 경로를 따라 차로·연결·옆 차로·제한과 신호를 추출한다. [시뮬레이터](../../apps/sim/README.md)가 읽는다. |
| `--export-yard-library` | 게임 버전별 회사와 서비스 시설의 영역, 진출입·주차 기준점을 만든다. [파일 계약](../../docs/learning/42_trajectory_yard_sample_contracts.md)을 참고한다. |

경로는 `world` 좌표계다. `path_id`가 바뀌면 이전 진행 거리를 새 경로의 거리로 사용할 수 없다. `revision`은 파일 갱신, `start_s`는 경로상의 첫 점 위치다. `events`의 거리는 같은 누적 거리 기준이다. `lane_rank`·`lane_count`와 옆 차로의 유무를 구분한다. `end_reason`은 경로 끝, 접속 실패와 임시 제한을 구별하는 근거다.

주유소·쉼터·계근대에서 [서비스 자리](ServiceStop.cs)까지 차로를 이으면 `end_reason`은 `route_end`이고 마지막 누적 거리 `s`에 `service_stop` 이벤트가 붙는다. `kind`는 목적지 종류이고 `x`, `y`는 지도에 표시된 서비스 위치다. 실제 정지선은 차로 끝점이다. GPS가 입구에서 끝나도 이 끝점을 사용한다. 통과 경로, 회사 야드, 도달할 자리가 없는 경로에는 이 이벤트가 없다. 지도는 실시간 점유나 게임의 주유 허용 여부를 알려 주지 않는다.

서비스 시설 입구에서 끝날 때는 `service_entry` 이벤트에 `prefab` UID를 보낸다. 주행 노드가 이 값과 현재 위치를 [야드 라이브러리](../../docs/learning/42_trajectory_yard_sample_contracts.md#c8-야드-라이브러리)에 대조한다. 진입 차로가 없는 시설도 회사와 같은 내보내기 명령을 쓴다.

도로 중간에서 경로를 새로 시작하면 `rear_points`에 같은 도로의 같은 차로 중심선을 시작점 뒤 최대 30 m까지 담는다. `points`와 같은 좌표의 [x, y] 배열이며 주행 방향 순서다. 경로 시작점은 `points`에만 들어간다. 이 자료는 트레일러 아래의 경계를 관측할 때만 사용한다. 조향 기준선, 누적 거리와 이벤트 거리는 바뀌지 않는다. 프리팹이나 다른 도로로 거슬러 올라가지 않으며, 앞부분이 잘린 파일이나 이전 버전에서 이 배열은 비어 있거나 없을 수 있다.

가까운 선분만 찾으면 고가도로와 아래쪽 도로에서 진행 위치가 튈 수 있다. 차량 진행 방향과 45° 미만으로 나란하고 차량 중심이 차로 폭 안에 있는 구간을 먼저 찾는다. 이 위치를 기준으로 경로를 연장하고 지난 부분을 자른다. [카셀 교차 지점](../../docs/sim_to_real_20261221.md#카셀-교차-구간의-기준선)에서 두 구간을 잘못 선택한 사례를 재현했다. 신호는 [prefab UID와 semaphore 번호](../../docs/game/34_game_traffic_state.md)로 실제 상태에 연결한다. 교차로 충돌 정보는 `JunctionEvents.cs`, 제한속도는 `SpeedLimits.cs`, 야드는 `YardExport.cs`가 담당한다. 지도 변경을 검토할 때는 녹화 지도를 고정한 재생과 현재 제공기로 재계산한 재생을 구분한다.

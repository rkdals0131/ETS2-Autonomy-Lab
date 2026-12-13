# 지도 차로 기준선

설치 게임의 실제 지도(기본 지도와 설치된 지도 DLC)의 Road 곡선·road look과 prefab 내비 곡선(`.ppd`)을 읽어, 현재 차량이 있는 차로의 주행 기준선을 생성합니다. 기본 실행은 `ot` 파이프에서 SDK `truck.world.placement`만 읽습니다. 게임 입력·Tier·설정은 변경하지 않습니다.

한 번 실행하면 현재 위치부터 `--distance-m`까지 한 파일을 만들고 끝납니다. `--follow`는 상주하면서 차량 앞에 항상 `--distance-m` 이상이 남도록 같은 파일을 이어 씁니다.

## 읽는 지도

`base_map.scs`와 게임 폴더의 `dlc_*.scs` 중 지도 sector(`/map/europe`), 월드 정의(`/def/world`), prefab·road 모델을 가진 archive를 함께 엽니다. 현재 설치에서는 `dlc_east`·`dlc_fr`·`dlc_north`(지도)와 정의·모델이 있는 DLC 4개, 모두 7개입니다. 같은 경로 파일은 DLC가 기본보다 우선합니다. DLC sector는 기본 지도와 겹치지 않아 한 지도로 합쳐 읽습니다. road look·prefab 정의도 DLC 것을 포함합니다. 설치하지 않은 지도 DLC 지역으로 넘어가면 그 sector가 없으므로 `map_unresolved`로 끝납니다.

## 차로 위치

게임 AI 차로는 모든 road look에서 4.5m 격자에 놓입니다. template 노면 폭, shoulder, 구형 look의 `road_size`는 AI 차로 위치를 바꾸지 않습니다. 차로 중심(Road 기준선에서 오른쪽 +, 진행방향 기준)은 다음과 같습니다.

- **양방향**(`lanes_left`와 `lanes_right`가 모두 있거나 `template_left`가 있는 중앙분리 look): 오른쪽 i번째 차로(중앙에서 바깥으로) = `road_offset + 2.25 + 4.5·i + lane_offsets_right[i].x`. Road 방향 교통입니다. 왼쪽은 같은 식을 대칭으로 쓰며 반대 방향 교통입니다. 예: `ger1`·`un11`(1+1) ±2.25, `ger14` ±4.25/±8.75/±13.25, `un22_4m`(offset 6.75, lane offset -4.5) ±4.5/±9.0, 좁은 길 `ger4`(lane offset -1) ±1.25.
- **단방향**(한쪽만 차로): 차로들을 기준선 중심에 두고 홀수 차로를 왼쪽에 둡니다. `4.5·(k+0.5)`, k = -ceil(n/2) … floor(n/2)-1. 예: 1차로 -2.25, 2차로 ±2.25, 3차로 -6.75/-2.25/+2.25.
- **좌측통행** Road(`LeftHandTraffic`)는 위치를 그대로 두고 방향만 바꿉니다.
- `traffic_lane.rail.*`(철도·트램 궤도)은 주행 차로가 아닙니다. 차와 트램이 함께 쓰는 `traffic_lane.road.*.tram`, 버스 차로, AI가 없는 `no_vehicles` 차로는 주행 차로로 봅니다.
- 차로 폭(`lane_width_m`)은 가장 가까운 다른 주행 차로 중심까지 거리이며 3–4.5m로 제한합니다. 좁은 길은 3m, 그 밖에는 4.5m입니다.

이 규칙은 `--audit-looks`로 지도 전체에서 확인했습니다(아래 검증). 차로가 없는 look(보도·보행로·철도)만 지원하지 않습니다.

차량 위치에서 시작할 때는 진행방향과 같은 교통의 차로 중 가장 가까운 차로를 고릅니다. 양방향 도로에서는 자기 쪽 차로가 선택됩니다. 차로 중심에서 폭의 절반 안에 Road 차로가 없으면 prefab 내비 곡선(45° 이내 방향)을 찾습니다. 그래서 교차로·회전교차로 안에서도 시작합니다. 여러 이동 곡선이 겹치는 곳(교차로 진입부)에서는 0.5m 이내 후보 중 도달 가능한 출구의 방향 변화가 가장 작은 곡선을 고릅니다. 직진 중인 차량을 회전 곡선에 올리지 않기 위해서입니다.

## 연결 규칙

**Road→Road.** 공유 Node에서 다음 Road의 같은 진행방향 차로 중 지금 차로 끝과 0.5m·15° 이내로 이어지는 차로를 따라갑니다. 0.5m 이내 차로가 없으면(look 전환에서 lane offset이나 중앙분리대 폭이 바뀜) 왼쪽부터 같은 순위의 차로가 6m 이내일 때 이어 갑니다. 이 단차는 다음 조각의 앞부분에서 smoothstep으로 흡수합니다. 흡수 길이는 단차 1m당 25m이며 15–150m입니다(조각 길이 이내). 차로 변경은 하지 않습니다.

**prefab 통과.** prefab 서술자의 노드·곡선을 origin Node 기준으로 world로 옮깁니다. 진입 Node의 `InputLines`에서 출발해 `NextLines`로 다른 Node의 `OutputLines`에 닿는 모든 경로를 구합니다. 소형차 전용 곡선은 제외합니다.

1. **진입 곡선**: 차로 끝에서 가장 가까운 곡선입니다. prefab에 이 차로의 곡선이 없거나(차로가 prefab에서 끝남) 그 곡선이 어느 출구에도 닿지 않으면, 출구에 닿는 가장 가까운 곡선이 4.6m(한 차로) 이내일 때 이어 받고 단차를 흡수합니다(합류).
2. **본선(through) 출구**: 진행방향 변화 30° 이내 출구 중 ① 그 Node를 떠나는 차로 수가 가장 많고 ② 직전 Road와 같은 road look이고 ③ 방향 변화가 가장 작은 출구입니다. 같은 조건의 출구가 2° 이내로 여럿이면 분기(split)입니다. 이 차로가 본선 또는 분기 가지에 닿으면 왼쪽부터의 차로 순서를 유지하는 가지를 고릅니다.
3. **본선이 없을 때**: T자 교차로의 줄기, 본선이 크게 꺾이는 교차로, 출구 전용 차로, prefab 안에서 시작한 경우입니다. 이 차로가 닿는 출구 중 방향 변화가 가장 작은 쪽을 따라갑니다. 좌우 대칭 T자에서는 짧은 경로, 보통 우회전입니다.
4. 신호등·차단기(톨게이트)가 있어도 경로는 계속됩니다. 고른 곡선에 걸린 semaphore마다 그 semaphore가 걸린 첫 곡선의 시작점을 `events`로 냅니다(아래 "신호 event의 지도 키"). 페리 연결 prefab에서는 `ferry`로 끝냅니다. 그 앞이 그려진 도로가 없는 길(보이지 않는 도로)이면 그 길이 시작하는 곳에서 끝냅니다(2026-12-01, P1-14, 아래 "하적장과 페리 터미널").
5. 내비 곡선이 없는 prefab(건널목·다리·장식 조각 등, 지도에서 Road에 붙은 것 790개)은 진입 Node의 횡 위치를 유지해 방향 변화가 가장 작은 다른 Node로 Hermite 곡선으로 건넙니다(60° 이내, 200m 이내). 건너편 Node는 prefab 너머에 item이 있는 것만, 그리고 진입 방향에서 60° 안에 놓인 것만 봅니다(2026-12-01, P1-11). 차고·직업소개소·호텔처럼 곡선 없는 부지 prefab은 너머가 없는 Node로 들어가거나 출입구 둘이 길가에 나란히 있어, 예전에는 부지 안으로 18–35 m를 곧게 건너 `road_end`로 끝났습니다(첫 주행 `661bc910f5040001` `garage_medium_01`, 셋째 주행 `40d2a82cda4f0001` `recruitment_agency_balt`). 이제 너머가 없으면 부지 입구에서 `road_end`, 출입구가 나란하면 `prefab_unsupported`로 끝납니다. 회사·주유소 등 시설 prefab은 그보다 먼저 7번 규칙으로 입구에서 끝납니다(P1-14).
7. **시설과 그려진 도로가 없는 길**(2026-12-01, P1-14, 아래 "하적장과 페리 터미널"): 회사·서비스(주유소, 정비소, 트럭 판매점, 주차장, 직업소개소, 계량소)·차고 item이 붙은 prefab에는, 들어가는 node에 트럭 곡선이 없거나 경로가 거기서 끝나면 들어가지 않고 그 node에서 끝냅니다(경로가 거기서 끝나면 `route_end`, 아니면 `site_entry`). 트럭 곡선으로 지나가는 경로는 따라갑니다. 게임이 도로를 그리지 않는 길(`invisible: true` road look과 `/invis/` prefab: 터미널·부지·광장을 가로지르는 GPS 선)이 페리나 시설로만 이어지면 그 길이 시작하는 node에서 끝냅니다. 그 길 위에서는 차로를 새로 시작하지 않습니다.
6. **플레이어에게 막힌 길**(2026-12-01, P1-7): 게임은 AI 차량은 지나가고 플레이어 트럭만 막는 건물 item(`player_limiter: true`인 building scheme, 아래 "셋째 주행의 경로 추종 실패")을 길 위에 둡니다. 2~3의 출구 고르기는 곡선 경로와 그 출구가 이어지는 차로 15 m(출구 node 뒤의 도로 차로나 다음 prefab 곡선을 따라, 짧으면 그다음 item까지; 출구 뒤에 item이 없으면 출구 방향 직선)가 그런 건물을 가로지르지 않는 경로 중에서 합니다(규칙 이름 `through_closed`: 본선 출구가 막혀 다른 출구로 감). 가로지름은 평면에서 교차하고 그 자리 차로 높이가 건물 바닥 높이에서 4 m 안일 때만 셉니다(고속도로 다리가 그 아래 도로의 invisible wall 위를 지나는 곳, `snap-a` 1.3 km: 높이 차 10.5 m). 충돌이 꺼진 건물과 DLC guard가 있는 건물은 세지 않습니다. 모든 경로가 막혔거나 경로가 막힌 출구를 요구하면 그대로 고르되 차로를 그 건물에서 끝냅니다(`player_blocked`). Road와 곡선 없는 prefab도 같은 건물을 가로지르면 거기서 끝냅니다. 막히지 않은 경로 중에서는 트럭을 막는 곡선 교통 규칙(`toll_small`, `no_trucks`, `escort_only`, `buses_only`, `rail_tram`)이 없는 경로를 먼저 고릅니다(경로의 출구를 고를 때도 같음).

`--route <경로 파일>`이 없으면 내비게이션 목적지 경로를 쓰지 않습니다(SDK telemetry에는 남은 거리·시간·제한속도만 있고 경로가 없습니다). `--route`를 주면 경로 위 prefab에서 경로의 출구를 고릅니다(아래 "SD 지도 경로"). 경로 출구로 가는 곡선이 여럿이면(차로가 옆에 새로 생기는 prefab 등) 뒤 경로 prefab들까지 차선 변경 없이 더 멀리 가는 곡선을 고릅니다(2026-12-01, 아래 "이어진 prefab 너머의 경로 차로"). 보통 곡선으로 경로 출구에 못 가면 진입 node로 되돌아 나가는 길(회전교차로 U턴), 그다음 소형차 전용 곡선으로 갑니다. 경로의 마지막 item을 지나면 목적지에서 차로를 끝냅니다(`route_end`, 2026-12-01, 아래 "셋째 주행의 경로 추종 실패"). 같은 Road나 prefab을 같은 방향으로 다시 지나면 `loop`로 끝냅니다. 반대 방향 재방문(막다른 길에서 되돌아옴)은 허용합니다.

## end_reason

| 값 | 의미 |
|---|---|
| `distance_limit` | 지정 거리에 도달(follow에서는 계속 연장 가능) |
| `road_end` | 다음 item이 없음(지도의 막다른 길·지도 가장자리·회사 부지 입구) |
| `lane_ends` | 다음 Road에 이 차로를 잇는 차로가 없음(같은 순위 차로가 6m보다 멂, 또는 15° 넘는 꺾임) |
| `direction_change` | 다음 Road에 이 진행방향 차로가 없음(일방통행 역방향) |
| `unsupported_road` | 주행 차로가 없는 look(보도·철도) |
| `prefab_unsupported` / `prefab_no_lane` / `prefab_lane_mismatch` / `prefab_no_exit` | 곡선 없는 prefab을 건널 수 없음 / 진입 곡선 없음 / 진입 곡선이 4.6m·15°를 넘음 / 출구 없음 |
| `ferry` | 페리(또는 열차) 입구 prefab의 node, 그 앞이 그려진 도로가 없는 길이면 그 길이 시작하는 node(2026-12-01, P1-14). `end_site`에 항구가 있습니다 |
| `site_entry` | 회사·서비스·차고 prefab의 입구(트럭 곡선이 들어가지 않는 node), 또는 그런 시설이나 막다른 곳으로만 이어지는 그려진 도로가 없는 길의 시작. 경로가 거기서 끝나지 않을 때입니다(끝나면 `route_end`). `end_site`가 그 시설입니다(2026-12-01, P1-14) |
| `loop` / `ambiguous` / `unsupported_item` / `map_unresolved` | 같은 방향 재방문 / Node 연결 이상 / Road·prefab이 아닌 item / 설치되지 않은 지도 지역 |
| `player_blocked` | 플레이어에게 막힌 길(AI만 지나가는 건물 item)을 가로지르는 곳. 마지막 점이 그 건물 위입니다(2026-12-01) |
| `no_lane` | follow 파일만: 트럭 가까이 차로가 없음(점 없음). 아래 "차로 없음 파일"(2026-12-07) |
| `route_end` | `--route` 경로의 마지막 item을 지남. 마지막 점은 경로 `goal`에 가장 가까운 차로 점입니다(2026-12-01). 경로의 남은 부분이 시설 안이나 그려진 도로가 없는 길 안에서 끝나면 그 입구에서 끝내고, 경로가 시설 입구에서 끝나면(게임 경로의 회사) 그 시설을 `end_site`에 적습니다(P1-14) |

이전 버전의 `traffic_light`·`toll_gate`·`prefab_no_through`·`prefab_ambiguous`·`lane_leaves_through`는 더 이상 내지 않습니다. 제어기는 모든 끝점과 `events`의 신호 지점에서 감속해야 합니다. 신호 상태, 교통 대응, 차로 변경은 제공하지 않습니다.

## 빌드·실행

로컬 SDK와 기존 고정 TruckLib 소스가 필요합니다. SDK는 `research/tools/dotnet10`, TruckLib는 `research/sources/sk-zk_TruckLib-c42dbe4f2d6b`에 있습니다. 연구 자료는 Git에 포함되지 않습니다.

프로젝트 루트에서:

```powershell
$env:DOTNET_CLI_TELEMETRY_OPTOUT = '1'
$env:DOTNET_GENERATE_ASPNET_CERTIFICATE = 'false'
research/tools/dotnet10/dotnet.exe build bridge/map_lane_provider/map_lane_provider.csproj -c Release --disable-build-servers
$env:ETS2_DIR = '<게임 설치 폴더>'  # 또는 --game '<게임 설치 폴더>'
research/tools/dotnet10/dotnet.exe bridge/build/map_lane_provider/Release/net10.0/map_lane_provider.dll --out 'bridge/recordings/gt-path/current-lane.json' --distance-m 1000
# 상주 모드
research/tools/dotnet10/dotnet.exe bridge/build/map_lane_provider/Release/net10.0/map_lane_provider.dll --follow --out 'bridge/recordings/gt-path/current-lane.json' --distance-m 1000
# 지도 전체 look 감사(약 1.5분)
research/tools/dotnet10/dotnet.exe bridge/build/map_lane_provider/Release/net10.0/map_lane_provider.dll --audit-looks 'bridge/recordings/gt-path/offline/audit-looks.csv'
```

provider가 실행 중이면 빌드 폴더의 DLL이 잠깁니다. 이때는 `-p:OutDir=<다른 폴더>/`로 따로 빌드합니다.

| 옵션 | 기본값 | 설명 |
|---|---|---|
| `--game` | `ETS2_DIR` | 게임 설치 폴더. 런처는 설치된 loader 위치에서 찾아 전달 |
| `--out` | `bridge/recordings/gt-path/current-lane.json` | 출력 JSON |
| `--distance-m` | 1000 | 한 번 실행: 생성 길이. follow: 차량 앞에 확보할 길이 |
| `--snapshot` | (`ot` 파이프) | 저장 snapshot JSON(raw 또는 `{"snapshot": ...}`). follow에서는 매 주기 다시 읽음. `-`는 stdin 한 줄당 snapshot 하나(오프라인 재생) |
| `--follow` | 끔 | 상주 모드 |
| `--extend-below-m` | min(600, distance) | follow: 앞 남은 거리가 이보다 작으면 연장 |
| `--keep-behind-m` | 300 | follow: 차량 뒤로 남길 길이 |
| `--period-s` | 0.5 | follow: placement 읽기 주기(약 2 Hz) |
| `--scene-radius-m` | 180 | follow: 주변 지도 파일(`<out>.scene.json`)의 반경. 0이면 쓰지 않음 |
| `--game-route` | 끔 | follow: 게임 GPS 경로를 실행 중인 게임에서 읽어 `<out>.route.json`에 씀(값 없는 옵션, 오프라인 재생에서는 안 함). 쓸 때마다 `<out>.route-history.jsonl`에 한 줄씩 덧붙임(2026-12-01). 런처가 켬 |
| `--audit-looks` | — | 지도 전체 sector를 읽고 road look별 차로 모델을 prefab 내비 곡선 끝점과 비교한 CSV를 쓰고 끝냄 |
| `--dump-semaphores` | — | `<uid>[,<uid>...]`(16진). 그 prefab의 서술자 semaphore와 신호 곡선을 JSON으로 stdout에 쓰고 끝냄(아래 "신호 event의 지도 키"). 게임이 필요 없음. 지도 전체를 읽음(약 30 s) |
| `--dump-semaphores-near` | — | `x,y,radius`(ROS world, m). 반경 안 node가 있는 prefab 중 semaphore가 있는 것을 같은 형식으로, 나머지 prefab은 uid·서술자·node만 씀. 위 옵션과 함께 써도 됨 |
| `--from` | — | 한 번 실행: snapshot·파이프 대신 지도 위치에서 시작. `x,y,heading_deg`(ROS world, heading은 +x에서 반시계 도). 높이는 가장 가까운 도로의 높이(`--export-lane-graph`와 같음). 게임이 필요 없음 |
| `--dump-junction-near` / `--dump-junction` | — | `x,y[,radius]`(ROS world, 기본 60 m) / `<uid>[,<uid>...]`(16진). prefab마다 node, 모든 내비 곡선(우선권 칸, 약 1 m 점), 교차 레코드, 서술자 표지판·semaphore, 주변 40 m의 지도 표지판(모델 경로)을 JSON으로 씀(아래 "교차로 우선권 자료") |
| `--junction-stats` | — | 값 없음. 지도 전체 서술자의 `TrafficRule`·`Blinker`·`PriorityModifier`·교차 레코드 표(prefab 수 가중)와 교통 규칙 정의. `--out <파일>`이면 서술자마다 한 줄 JSON(곡선 점, 경로, 레코드)도 씀(약 45 s) |
| `--junction-signs` | — | `<정규식>`. 모델 토큰·경로·이름이 맞는 지도 표지판과 30 m 안 prefab의 서술자(예: `give_road\|stop`) |
| `--junction-selftest` | — | 값 없음. 저장 snapshot과 지도 위치 몇 곳에서 한 번 실행 차로를 만들고 `junction`·`conflict` event와 출발점 둘레 scene 파일의 `junction` 선(`prefab`·`curve`)을 검사함(아래 "교차로·충돌 event"). 실패 시 종료 코드 1. `--out <폴더>`면 각 차로 파일과 scene 파일(`<이름>.scene.json`)도 씀 |
| `--sign-selftest` | — | 값 없음. 제한속도 정의 해석, 두 주행 기록 위치의 한 번 실행 차로와 그때 SDK 제한속도 변화, 정지·양보 표지판 교차로를 검사함(아래 "제한속도와 정지 표지판"). 실패 시 종료 코드 1. `--out <폴더>`면 주행 위치의 차로 파일도 씀(약 15 s) |
| `--sign-stats` | — | 값 없음. 지도 전체의 규칙 있는 표지판·곡선·교통 구역 수, 표지판과 그 규칙이 붙는 차로 사이 거리, 나라별 트럭 기본값을 JSON으로 씀 |
| `--speed-trace` | — | `<궤적 JSON>`(`{"points": [[x, y, z, SDK 제한속도 m/s], ...]}`, ROS world, 약 2 m 간격). 기록 주행을 따라 규칙 있는 표지판(붙는 차로와 주행 차로), 지나간 곡선의 `TrafficRule`, 교통 구역 출입, 차로 종류·등급·나라, SDK 제한속도 변화를 s 순서의 JSON 줄로 씀 |
| `--limiter-stats` | — | 값 없음. 지도 전체의 플레이어를 막는 건물(scheme·DLC guard·충돌별 개수, guard 있는 것이 놓인 지도 archive), 주행 차로를 가로지르는 building scheme(막는 건물과 "event wall", 충돌이 켜진 다른 scheme 전부), direction blocker를 건너는 차로 방향(일방통행·양방향 도로·prefab 곡선별), walker의 출구 검사로 닫히는 prefab 출구(직선 15 m, 차로를 따라 15·30·60 m)를 JSON으로 씀. `--out <파일>`이면 막는 건물을 건너는 차로마다 한 줄. `--limiter-stats-part exits`는 개수와 출구 검사만(약 3분, 전체 약 6분) |
| `--dump-semaphores-find` | — | `<형식>[,<형식>...]`(TruckLib `SemaphoreType` 이름). 지도 전체에서 내비 곡선의 semaphore가 그 형식(UseProfile은 profile 칸 형식)인 prefab을 모델당 3개, 모두 40개까지 씀(`prefabs`). `descriptors`에는 그런 서술자 전부(개수 제한 없음)의 prefab 수, 예시 uid, node별 진입 곡선(소형차 전용 표시, 그 곡선에서 `NextLines`로 닿는 신호 곡선), 신호 곡선(`SemaphoreId`, 해석한 형식, 소형차 전용), 서술자 semaphore 목록이 있음(약 50 s) |
| `--toll-stats` | — | 값 없음. 지도 전체 요금소(곡선의 차단기 semaphore profile에 `barrier_manual`·`barrier_automatic`이 있는 prefab)의 진입 node마다 한 줄 JSON을 `--out <파일>`(없으면 stdout)에 씀: 칸(번호, profile, 해석 형식, 칸 이름, profile 형식 칸 목록, `trucks`, `usable`, 규칙, 닿는 진입 차로, 칸 곡선 시작점), 차단기 없이 지나는 트럭 경로 수(`free_truck_paths`), 트럭 진입 곡선(시작점, 방향), 서술자마다 한 번 trigger point. 아래 "요금소 칸 고르기"(약 1.5분) |
| `--export-yard` / `--export-yard-catalog` | — | 회사 야드 파일(docs/42 C6)을 `--out <폴더>`에 회사 item마다 하나(`--prefab-uid`·`--company`·`--near`로 고름) / 지도 전체 회사 목록 CSV와 요약. 아래 "회사 야드 파일". 게임이 필요 없음 |
| `--export-yard-library [--force]` | — | `<뿌리 폴더>`. 지도 전체 야드 파일과 입구의 차로를 `<뿌리>/<게임 판>/`에 한 번에 씀(docs/42 C8). 아래 "야드 라이브러리". 게임이 필요 없음 |
| `--export-surface` | — | 값 없음. 회사가 아닌 prefab(톨게이트·항만 등)을 포함해 `--prefab-uid`의 노면 칸(아래 "야드 노면")만 `--out <폴더>/prefab_<uid>.surface.json`에 씀. `--near`를 주면 그 둘레 sector만 읽음. `--margin-m`(기본 25)은 모델 상자 둘레 여유, `--surface-cells`(값 없음)는 다각형 전의 칸 판정도 `prefab_<uid>.cells.json`에 씀(대조용) |
| `--yard-selftest` | — | 값 없음. 야드 파일 규칙의 합성 입력 점검. `--game`이나 `ETS2_DIR`가 있으면 노면의 게임 자료 대조 3항목도 돎(약 25 s). 실패 시 종료 코드 1 |
| `--follow-selftest [--fixture <파일>]` | `testdata/drive-20261207.json`, `testdata/drive-20261207-0308.json`, `testdata/drive-20261207-2135.json`(현재 폴더 기준 `bridge/map_lane_provider/` 아래) | 값 없음. 기록 주행의 실제 위치와 그때 게임 GPS 경로로 follow의 차로 유지, 다시 시작할 곡선, 차로 없음 파일, `leave_s`, 차선 변경 중 경로 revision과 옆 차로 이어 받기를 검사하고, 손으로 만든 입력으로 곡선 선호와 차로 없음 상태 규칙을 검사(아래 "넓게 도는 회전과 차로 없음", "재설정 때 트럭이 있는 차로와 차로 없음 상태"). 실패 시 종료 코드 1(약 20 s) |

지도는 현재 위치 주변 3×3 sector(4 km)만 먼저 읽고, 기준선이 아직 읽지 않은 sector의 item에 닿으면 그 주변 sector를 더하고 멀어진 sector를 빼서 지도를 다시 엽니다(약 1–3초). prefab 서술자 경로표는 처음 prefab에 닿을 때 SII에서 읽고(약 5초) 빌드 폴더의 `prefab-desc-cache.json`에 저장합니다. `def.scs`나 정의를 가진 DLC archive의 크기·시각이 바뀌면 다시 만듭니다. road look과 제한속도 정의는 아래 "정의 캐시"에 저장합니다.

### 시작 시간과 정의 캐시 (2026-12-08)

시뮬레이터(`sim_city`)는 실행마다 provider를 새로 띄우므로 시작 시간이 실행 시간의 큰 몫이었습니다(10개 동시 실행에서 실행 38.8 s 중 10.8 s, `apps/sim/out/profile-a/report.md`). 시작은 이렇게 나뉘었습니다(측정, 다른 작업의 시뮬레이터 10–20개가 함께 도는 PC, 한 번 실행씩).

| 단계 | 바꾸기 전 | 지금 |
|---|---|---|
| .NET 시작 | 0.5–1.4 s | 같음 |
| archive 11개 열기(파일 표 읽기) | 1.1 s, 하나씩 | 0.5–1 s, 동시에 |
| road look 698개 SII 읽기(TruckLib 파서) | 3.4 s | 캐시 약 10 ms |
| 시작 위치 주변 9 sector 지도 열기 | 1.2–1.8 s, 차로 찾기 안에서 | 같은 시간, archive와 함께 뒤에서 |
| 제한속도 정의(표지판·규칙·나라) | 2.0–2.5 s | 캐시 5–30 ms |
| 서술자 경로표·제한 건물·신호 profile | 0.3–0.6 s | 지도를 기다리는 동안 |
| 첫 차로 1 km(서술자 읽기 포함) | 0.5–1.5 s | 같음 |

- **정의 캐시**: road look 중 차로 모델이 읽는 칸(`lanes_left/right`, `road_offset`, `lane_offsets_left/right`, `template_left` 유무, `invisible`; `LookDef`)과 제한속도 표(`SpeedRules.Tables`)를 빌드 폴더의 `road-look-cache.bin`, `speed-rule-cache.bin`에 이진으로 씁니다(`DefCache.cs`). 키는 형식 번호, 게임 실행 파일 판, 게임 폴더의 모든 `dlc_*.scs`와 `def.scs`·`base_map.scs`·`base_share.scs`·`base.scs`의 이름·크기·수정 시각, provider와 TruckLib 빌드(어셈블리 MVID: 코드가 바뀌면 바뀜)입니다. 키가 다르거나, 형식이 다르거나, 읽다 실패하면 다시 읽어 원자적으로 바꿔 씁니다(실행을 거부하지 않음). 여러 provider가 동시에 시작해도 각자 쓰고 마지막 것이 남습니다. 모드 폴더는 provider가 읽지 않으므로 키에 없습니다. 빌드 폴더는 git이 무시합니다(`bridge/build/`, `apps/sim/out/`). 다시 빌드하면 MVID가 바뀌어 첫 시작에서 다시 만듭니다(road look 약 3–5 s, 제한속도 약 2.5 s).
- **지도 미리 열기**: 첫 위치가 stdin에 이미 있으면(`--snapshot -`: 시뮬레이터, 오프라인 재생) archive를 열면서 그 위치의 sector(차로 찾기와 같은 범위)를 따로 연 리더로 뒤에서 엽니다. 다른 경우(게임 파이프, 파일)에는 첫 위치를 읽은 뒤 바로 뒤에서 엽니다. 그동안 이 스레드는 서술자 경로표, 제한속도, 신호 profile을 읽습니다. 차로 찾기는 그 지도를 기다려 바꿔 끼웁니다(`map: 9 sectors opened in the background ...`). 열리는 sector와 지도는 예전 동기 열기와 같습니다.
- archive는 모두 동시에 열고, 목록 순서(앞의 것이 이김)는 파일 순서 그대로입니다.
- `TieredPGO`를 껐습니다(`map_lane_provider.csproj`). 짧게 사는 프로세스에서 PGO 계측이 CPU를 썼습니다(같은 빌드 비교: 시작 CPU 중앙값 6.0 → 4.5 s, 첫 답 8.3 → 6.5 s). 시뮬레이터 실행 안의 provider 갱신 시간(`cost_ms.provider`)은 이 PC의 부하 때문에 실행마다 2–3배씩 달라 차이를 가려내지 못했습니다.
- 결과 파일은 바뀌지 않습니다(아래 ✔). stderr 줄 순서와 몇 줄(`... cache.bin: parsed in ...`, 지도 열기 줄)만 다릅니다.
- **상주 provider**(`--follow --snapshot - --serve <이름>`): 한 프로세스가 오프라인 follow를 차례로 여러 번 합니다. 이름 있는 파이프 `\\.\pipe\<이름>`에 클라이언트(`sim_city --provider-pipe <이름>`)가 붙어 요청 한 줄(`{"out", "route", "log", "distance_m", "scene_radius_m"}`: 실행마다 주던 인자)을 보내고, 그다음은 stdin과 같은 위치 줄을 보냅니다. 클라이언트가 파이프를 닫으면 그 follow가 끝나고 다음 클라이언트를 기다립니다. archive와 정의(road look, 제한속도, 서술자 경로표)는 남기고, 지도는 매번 새로 시작한 것과 같은 상태(첫 위치 주변 9 sector만, 경로·차로 상태 없음)에서 엽니다(`World.Reset`). 그래서 실행마다 .NET 시작, archive 열기, 정의 읽기가 없어지고 첫 위치의 지도 열기만 남습니다. stderr는 요청의 `log` 파일로 갑니다. `apps/sim/python/closed_loop.py run --resident-provider`가 작업 칸마다 하나씩 띄웁니다.
- ✔ 시작 시간(시뮬레이터와 같은 인자·첫 줄로 provider만 띄워 첫 답까지, 경로 띠 시작 4곳, 다른 작업의 시뮬레이터 9–16개가 도는 중이라 흩어짐이 큼):

| | 수정 전(9e8ae55) | 지금, 캐시 있음 | 지금, 캐시 없음 |
|---|---|---|---|
| 하나씩, 첫 답 중앙값(범위) | 13.0 s (9.9–21.4) | 5.9 s (4.6–9.4) | 9.0 s (8.2–9.9) |
| 하나씩, 프로세스 CPU 중앙값 | 10.3 s | 4.8 s | 8.7 s |
| 10개 동시, 첫 답 중앙값(두 번) | 35.9 s, 20.5 s | 15.6 s, 10.3 s | 37.4 s(한 번) |
| 10개 동시, CPU 중앙값 | 10.9–11.1 s | 5.4–5.9 s | 10.4 s |

- ✔ 시뮬레이터 실행(`sim_city`, plan-r2u의 `drive4-road1`·`de-city-2500`·`sd-koln`, 정책 없이 600 s, 하나씩): `provider_start_ms`는 캐시 있을 때 16.2 → 8.6 s, 14.3 → 9.3 s, 캐시 없던 첫 실행은 19.5 → 20.0 s였습니다. 세 실행 모두 출력이 같았고(`metrics.json`, `decisions.jsonl`, `episode.jsonl`; 벽시계 값 제외), 마지막 차로 파일도 바이트 단위로 같았습니다.
- ✔ 자체 점검(`--junction-selftest --out`, `--sign-selftest --out`, `--follow-selftest`, `--route-selftest`, `--game-route-selftest`, `--yard-selftest`)을 수정 전 빌드, 캐시 없이(점검마다 캐시를 지움), 캐시 있게 돌렸습니다. 모두 종료 코드 0이고, 차로·scene 파일(junction 14개, sign 4개)과 stdout이 바이트 단위로 같았습니다. 다른 것은 `--game-route-selftest`·`--yard-selftest` stdout의 지역 시각 두 줄뿐입니다.
- ✔ 위 시작 측정의 첫 주기 차로 파일(본·왼쪽·오른쪽)과 상태 줄(`elapsed_ms` 제외)이 수정 전 빌드와 같았습니다(66번, 10개 동시 시작 포함).

## 출력과 follow 프로토콜

JSON은 `frame_id: "world"`, `lane_width_m`, `points`, `end_reason`, `revision`, `path_id`, `start_s`, `events`, `lane_rank`, `lane_count`, `speed_limit_mps`입니다(`lane_rank`·`lane_count`는 2026-12-01 추가, 아래 "차로 번호·차로 수·차로 끝·요금소 칸". `speed_limit_mps`는 같은 날 추가, 아래 "제한속도와 정지 표지판"). 차로가 페리나 시설 입구에서 끝나면 맨 뒤에 `end_site`가 붙습니다(`{"kind", "prefab", "name", "city", "node"}`, 다른 끝에서는 필드가 없음; 아래 "하적장과 페리 터미널"). follow에서 트럭 자리에 차로를 시작하지 못하는데 마지막 차로를 그대로 두는 동안에는 그 뒤에 `lane_lost`가 붙습니다(아래 "재설정 때 트럭이 있는 차로와 차로 없음 상태"). 점 좌표는 기존 ROS world와 같은 `[SCS X, -SCS Z]` 미터입니다. 약 1.5m 간격으로 실제 차로 곡선을 샘플링하며(조각 접합부의 0.5m 미만 중복점은 제거), 현재 위치의 차로 투영점에서 진행 방향으로 시작합니다. `start_s`는 `points[0]`의 경로 시작점 기준 누적 거리입니다. 한 번 실행은 `revision`·`path_id` 1, `start_s` 0입니다.

`events`(추가 필드)는 `[{"type": "traffic_light" | "toll_gate", "s": 경로 누적 거리, "prefab": ..., "semaphore": ..., ..., "s_locator": ...}]`입니다. `s`는 `start_s`와 같은 기준이며, 그 semaphore가 걸린 첫 곡선의 시작점(정지선 부근)입니다. `s_locator`는 그 semaphore의 locator(차단기·신호등 자체)가 따라가는 경로에 투영되는 누적 거리입니다. 뒤의 필드는 아래 "신호 event의 지도 키"에 있습니다. follow에서는 버린 점보다 앞의 event를 함께 버립니다. 기존 소비자는 이 필드를 무시해도 됩니다.

### 신호 event의 지도 키 (2026-11-30)

게임 메모리의 신호등·차단기 상태를 지도 차로에 잇기 위한 키입니다. 게임은 prefab마다 semaphore 배열을 두고, 각 항목에 번호(첫 u32)를 둡니다. 이 번호는 prefab 서술자(`.ppd`)의 `SemaphoreId`입니다. 서술자 semaphore 목록의 순번이 아닙니다.

```json
{"type": "traffic_light", "s": 10.87, "prefab": "57be2c3c76b0001", "semaphore": 0,
 "semaphore_type": "TrafficLightMinor", "descriptor_type": "UseProfile", "profile": "cr_1x1", "s_locator": 11.87}
```

| 필드 | 뜻 |
|---|---|
| `type`, `s` | 예전과 같은 이름·기준입니다. `type`은 아래 `semaphore_type`이 `Barrier*`이면 `toll_gate`, 아니면 `traffic_light`입니다 |
| `prefab` | prefab uid(16진, 앞 0 없음; 경로 event의 `prefab`과 같은 표기). 메모리 덤프의 `prefab_uid`는 16자리라 앞 0을 채워 비교합니다 |
| `semaphore` | 서술자 `SemaphoreId`. 게임 메모리 semaphore의 번호와 같습니다 |
| `semaphore_type` | 해석한 형식(TruckLib `SemaphoreType` 이름). `UseProfile`이면 그 profile(`/def/world/semaphore_profile*.sii`)의 `type[SemaphoreId]` 칸(예: `traffic_light_minor` → `TrafficLightMinor`, `barrier_automatic` → `BarrierAutomatic`)입니다. 게임 메모리 항목의 둘째 u32가 이 값입니다(3 = Minor, 4 = Major) |
| `descriptor_type` | 서술자에 적힌 형식 그대로(대개 `UseProfile`) |
| `profile` | semaphore profile 이름 |
| `s_locator` | 그 `SemaphoreId`의 locator(차단기 축·신호등 기둥)가 따라가는 경로에 투영되는 누적 거리(2026-11-30 추가). 아래 참고 |

**`s_locator`(2026-11-30).** `s`는 semaphore가 걸린 첫 곡선의 시작점이라 차단기보다 앞입니다. 정지 위치는 차단기 자체를 기준으로 정해야 해서 locator의 투영점을 함께 냅니다. 투영은 그 prefab 안의 경로 점(합류 단차 흡수 뒤)에 하고, locator가 첫 점보다 뒤에 있으면 첫 구간의 연장선에 합니다(그래서 `s`보다 작을 수 있음). 한 `SemaphoreId`에 locator가 여럿이면 경로에 가장 가까운 것을 씁니다. 신호등은 locator -Z 축(통제하는 진행 방향)이 경로 방향과 60° 안인 것만 봅니다. 마주 오는 진입로가 같은 신호 단계(같은 번호)를 쓰는 교차로가 있어서입니다(`un_cross_1-1_t_1-1`의 번호 0은 locator 9개가 양쪽 진입로에 있음). 맞는 것이 없으면 방향을 보지 않습니다. locator가 없으면 필드를 내지 않습니다. stderr의 `locator ... m after the event, ... m beside the path` 줄에 차이와 옆 거리가 있습니다.

- ✔ 톨게이트 `tollgate_big_01_fr`(`4df141890370001`): 동쪽 방향 왼쪽 차로 `s` 149.11 → `s_locator` 151.84(번호 10 `BarrierAutomatic`, 경로 옆 2.27 m), 오른쪽 차로 149.44 → 152.10(번호 1 `BarrierManualTimed`, 3.36 m), 서쪽 방향 두 차로 모두 번호 6, 차이 4.80 m(2.56 m). 차단기 축은 부스 곡선 시작에서 2.7–4.8 m 뒤, 차로 옆 2.3–3.4 m입니다.
- ✔ 철도 건널목(`look6-fwd`, 번호 0 `BarrierDistanceActivated`): 차이 7.50 m, 옆 2.25 m.
- ✔ 신호등(저장 snapshot 경로의 `traffic_light` event 34개): 차이 −0.11–1.65 m입니다. 독일·발트·동유럽 교차로는 0–1.65 m(기둥이 정지선 부근, 옆 3.6–7.9 m), 북유럽 `un_*` 교차로는 0–1 m(옆 3.5 m)입니다. 방향을 보지 않던 첫 구현은 `un_14009`·`un_14004`에서 맞은편 진입로 기둥을 골라 35.4–36.5 m를 냈습니다.

- event는 경로 위 (prefab, `SemaphoreId`)마다 하나입니다. 2026-11-30 전에는 prefab·`type`마다 하나(그 형식의 첫 곡선)였습니다. 한 교차로에서 경로 곡선에 다른 semaphore가 둘 걸리면 이제 event가 둘입니다.
- 걸러 내기와 `toll_gate` 판정도 해석한 형식으로 합니다. 그래서 `UseProfile` 톨게이트(`ab_toll`, 칸 `barrier_automatic`)와 철도 건널목(`crossing`, 칸 `barrier_distance`)은 예전 `traffic_light`에서 `toll_gate`가 됐고, 칸이 `model_only`·`traffic_light_virtual`인 semaphore는 event를 내지 않습니다. 칸 이름은 형식 이름을 snake_case로 쓴 것이고, `barrier_distance`(→ `BarrierDistanceActivated`)와 `barrier_manual`(→ `BarrierManualTimed`)만 다릅니다. profile을 찾지 못하거나 profile에 형식 칸이 없으면(`2ph` 같은 신호 단계 profile) event는 그대로 내고 `semaphore_type`은 `UseProfile`, `type`은 `traffic_light`입니다.
- **마지막 칸 규칙(2026-12-11)**: `SemaphoreId`가 profile의 마지막 형식 칸보다 크면 마지막 칸의 형식입니다(`type[min(id, 칸 수 − 1)]`). 칸이 `type[]: barrier_automatic` 하나뿐인 profile은 모든 번호가 그 형식입니다. 근거는 기록된 게임 semaphore의 둘째 u32(`SemaphoreState.type_raw`)입니다: `ab_toll`(칸 0–10)의 번호 11·15·16·18·19가 10(`BarrierAutomatic`, 2026-12-01 11:08 기록, `52d104ce0210001`), 한 칸짜리 `br_hr1c_al`의 번호 1·3·4·5·8·12가 10, `br_hr1c_ml`의 번호 2·3·6·7·8·9가 5(2026-12-11 01:02 기록, `5ab6c8061e270001`·`5ad6cb8724360001`), `tol_g_l_sp`의 번호 25·26이 10(2026-12-09 17:59 기록, `4cd14de44866b317`). 형식 칸이 없는 `2ph`는 0xFFFFFFFF였습니다. 전에는 칸 번호를 그대로 찾아 이 번호들이 `UseProfile`이었고, 그래서 그 톨게이트(예: `5ab6c8061e270001`의 번호 5·6·7)는 `toll_gate`가 아니라 `traffic_light`로 나가 칸 목록이 없었습니다.
- **같은 번호의 여러 semaphore**: 요금소 칸의 차단기와 그 칸의 신호등(`2ph`)이 같은 `SemaphoreId`를 나눠 쓰는 서술자가 있습니다(`tollgate_storebaeltsbroen_poc`, `tollgate_oresundsbrons_poc`). 게임은 둘을 따로(위치마다 한 항목) 둡니다. 곡선의 semaphore는 그 번호 중 차단기로 해석되는 것을 먼저, 없으면 첫 것을 씁니다(`World.CurveSemaphore`).
- ✔ 톨게이트: `tollgate_big_01_fr` 두 곳(`4df1ca296570001`, `4df141890370001`)으로 가는 차로에서 `{"type": "toll_gate", "semaphore": 10, "semaphore_type": "BarrierAutomatic", "descriptor_type": "UseProfile", "profile": "ab_toll"}`가 나왔습니다. 수정 전 빌드는 같은 `s`에 `traffic_light`를 냈습니다. △ 톨게이트·건널목 semaphore가 게임 메모리에서 같은 번호인지는 확인하지 않았습니다(덤프에 없음). 건널목 profile에는 `id_map[]`(칸 → 번호)가 있어 다를 수 있습니다.
- scene 파일의 `signals`와 SD 지도의 신호등·차단기 표시도 2026-11-30부터 같은 해석 형식으로 판정합니다(아래 "주변 지도(scene)", "캐시(SD 지도)").
- 위 마지막 칸 규칙으로 톨게이트의 "칸 없는 번호"(`ab_toll`의 11·15·16·19 등)는 모두 해석됩니다. 지도 전체 요금소 칸 1,436개 중 해석되지 않는 것은 3개(발트 국경 `border_long` profile, 형식 칸 없음)입니다(아래 "요금소 칸 고르기").
- 이 두 event 형식을 읽는 ROS 노드는 아직 없습니다(판단 계층은 `route_lane_mismatch`만 읽음). semaphore가 없는 경로의 차로 파일은 예전과 바이트 단위로 같았습니다(2026-12-01부터는 최상위 `lane_rank`·`lane_count`와 `lanes`·`lane_end` event가 붙어 같지 않음. 비교는 그 밖의 필드로 함).
- ✔ 2026-11-30 `s_locator` 추가 뒤 커밋 f93f557 빌드와 비교(한 번 실행 3 km, 저장 snapshot 27개와 톨게이트 앞 snapshot 4개): semaphore가 없는 14개는 바이트 단위로 같았습니다. event가 있는 17개는 `events` 밖의 모든 필드가 같고, event의 `type`·`s`·`prefab`·`semaphore`·`semaphore_type`도 같았으며 `s_locator`만 붙었습니다.
- ✔ 수정 전 빌드와 비교(한 번 실행 3 km, 저장 snapshot 27개와 2026-11-30 트럭 위치 snapshot 2개, 그중 동쪽 방향 1개는 두 빌드 모두 차로 없음): 경로에 semaphore가 없는 14개는 바이트 단위로 같았습니다. 신호 event가 있는 14개는 점·`end_reason` 등이 같고 event의 `type`·`s`도 같았으며 키 필드만 붙었습니다. 예외는 건널목을 지나는 1개(`look6-fwd`)로, 같은 `s`의 `traffic_light`가 `toll_gate`(`BarrierDistanceActivated`)가 됐습니다. 이 31개에서는 새 규칙(번호마다 event)으로 event 수가 는 경로가 없었습니다.
- 메모리 덤프와 비교: `--dump-semaphores-near`로 지도 쪽을 쓰고 `research/semaphore_map_check.py <지도 덤프>`로 가장 최근 `research/live/*/world-*.json`과 비교합니다(결과는 덤프 옆 `semaphore-map-check.json`).
- ✔ 2026-11-30 프랑스 도시 교차로 prefab 5개(`fr_r1_x_r1(_t)_narrow`, `fr_r2_x_r1(_t)_narrow`), 메모리 semaphore 18개: 18개 모두 같은 `SemaphoreId`의 locator와 0.01 m 안, 회전도 같았습니다(|q·q| 1.000). 목록 순번 가설은 1개만 맞았고, 17개는 순번과 `SemaphoreId`가 달라 두 가설을 가릅니다. 메모리 배열 순서는 서술자 목록 순서이고, 둘째 u32는 18개 모두 profile 칸 형식 값과 같았습니다.
- ✔ 메모리에 없는 서술자 semaphore: 4갈래 교차로(`fr_r1_x_r1_narrow`)의 `SemaphoreId` 4–7(첫 등 옆 0.42 m의 둘째 등, 곡선에 걸리지 않음)입니다. profile `cr_1x1`의 칸은 `type[4]: model_only`뿐이고 5–7은 칸이 없습니다. T자 교차로에서 번호 2가 없는 것은 서술자에 `SemaphoreId` 2가 아예 없어서입니다(목록이 1, 0, 3).
- △ 명시 형식이 `TrafficLightVirtual`·`ModelOnly`인 서술자 semaphore가 메모리에 있는지는 확인하지 않았습니다(5개 prefab 모두 `UseProfile`). 5개 prefab에서는 `SemaphoreId` 하나에 locator 하나였고 메모리 항목도 번호마다 하나였습니다. 건널목(`rail2_x_road1_narrow_01_ger`)에는 `SemaphoreId` 1인 locator가 둘(`model_only`) 있어, 한 번호에 locator 여럿인 경우의 메모리 모양은 아직 모릅니다.
- △ prefab 밖 차단기(회사 부지·차고 출입문)는 메모리에 prefab uid 없이 있습니다. 2026-11-30 덤프의 6개는 서술자 semaphore가 없는 회사 prefab(`ika_01_fr`)과 플레이어 차고(`garage_medium_01`)의 출입 node에서 14–31 m 안쪽에 쌍으로 있었고, 지도의 `Gate` item은 그 주변에 없었습니다. 이 provider는 그것을 event로 내지 않습니다.

### 차로 번호·차로 수·차로 끝·요금소 칸 (2026-12-01)

판단 계층의 관측(docs/38 칸 3, 4, 21)과 요금소 칸 선택을 위한 필드입니다. 기존 필드와 기존 event 형식은 그대로이고, 모르는 필드는 무시해도 됩니다. 옆 차로 파일(`.left`·`.right`)도 같은 필드를 냅니다.

```json
{..., "events": [..., {"type": "lane_end", "s": 123.79, "merge": "left"}, {"type": "lanes", "s": 134.9, "rank": 2, "count": 3}],
 "lane_rank": 3, "lane_count": 4}
```

- **`lane_rank`, `lane_count`**(최상위): `points[0]`에서 따라가는 차로의 순위(0 = 같은 방향 주행 차로 중 가장 왼쪽, `lanes_ok`와 같은 셈)와 그 방향 주행 차로 수(`LaneGeometry.Lanes`: 철도·트램 궤도 제외, 버스·`no_vehicles` 차로 포함)입니다. docs/38의 차로 번호(0 = 가장 오른쪽)는 `lane_count − 1 − lane_rank`입니다.
- **`lanes` event**: 경로를 따라 두 값 중 하나가 바뀌는 곳마다 `{"type": "lanes", "s", "rank", "count"}`입니다. 값은 도로 조각이 시작하는 곳에서만 정합니다. **prefab 안에서는 그 앞 도로의 값을 다음 도로까지 유지합니다**(prefab 안 차로 수는 곡선이 갈라지고 합쳐져 정의가 흐림). 경로가 prefab 안에서 시작하면 앞 도로를 모르므로 그 prefab 출구의 값(출구 node를 떠나는 곡선 수와 그중 순위, walker의 `exitRank`)을 씁니다. follow에서 앞 점을 버리면 버린 구간의 마지막 값이 최상위 값이 됩니다.
- **`lane_end` event**: 따라가는 차로가 앞에서 없어지는 곳입니다. walker는 예전처럼 곡선이 이끄는 차로로 계속 가고, event만 더합니다. `merge`는 합쳐지는 차로가 있는 쪽(`"left"`·`"right"`), 없어지는 차로가 이어 갈 차로 없이 끝나면 `null`입니다. 판정은 지도 자료(도로의 차로 끝점, prefab 내비 곡선의 `NextLines`·끝점, 서술자의 합류 레코드)로 하며 규칙은 다음과 같습니다. 두 차로가 한 차로로 이어지는 곳에서 한쪽만 끝납니다.
  1. **도로 → 도로**: 그 node에 들어오는 같은 방향 다른 차로가 walker 규칙(0.5 m 안, 아니면 같은 순위 6 m 안)으로 같은 다음 차로에 이어지고 그 차로에 더 가까우면, 이 차로가 끝납니다(같은 거리 0.1 m 안이면 오른쪽 차로). `s`는 도로 끝입니다.
  2. **prefab 진입**: 앞 item(도로 차로, 또는 앞 prefab의 출구 곡선, 1 m 안은 한 차로)에서 들어오는 다른 차로가 walker 규칙(가장 가까운 진입 곡선, 출구에 닿는 곡선 우선, 4.6 m 안)으로 같은 진입 곡선을 받고 그 곡선에 더 가까우면, 또는 이 차로 자기 곡선(1 m 안)이 어느 출구에도 닿지 않으면 끝납니다. `s`는 prefab 진입점(차로 자기 형상이 끝나는 곳)입니다.
  3. **prefab 안**: 고른 경로가 다른 차로의 경로와 같은 출구에서 1 m 안에 끝나고, 둘이 1 m 넘게 떨어져 시작했을 때입니다. 다른 차로는 같은 진입 node의 다른 차로(그 차로가 고를 경로: 진입 순위에 가장 가까운 출구 순위, 그다음 짧은 것)와, 두 경로 모두 30° 안으로 도는 다른 node의 곡선(본선 옆 진입로; 교차로 회전은 제외)입니다. 둘 중 끝나는 쪽은 ① 서술자 합류 레코드(아래 "교차로 우선권 자료", 종류 2)가 두 차로의 곡선을 묶고 `PriorityModifier`가 다르면 낮은 쪽, ② 아니면 자기 곡선에만 방향지시등(`LeftBlinker`·`RightBlinker`)이 있는 쪽, ③ 아니면 합류점까지 방향 변화 합이 3° 넘게 큰 쪽(다른 차로로 S자로 들어감), 3° 안이면 오른쪽입니다. `s`는 그 뒤로 두 경로가 0.5 m 안에 계속 붙어 있는 첫 점입니다(합류가 끝나는 곳).
  4. walker가 `lane_ends`(다음 도로에 이어지는 차로 없음)로 끝나면 끝점에 `merge: null`을 냅니다.
- **요금소 칸**: 해석 형식이 `BarrierAutomatic`·`BarrierManualTimed`인 `toll_gate` event에 `lane`(진입 차로 순위)과 `booths`가 붙습니다. SD 지도·경로 파일의 `barrier`는 경로 곡선의 첫 차단기 하나뿐이라 따로 셉니다. 진입 node의 모든 진입 곡선(소형차 전용 포함)에서 walker가 고른 출구까지 가는 모든 경로를 보고, 경로에서 semaphore가 걸린 첫 곡선(`model_only`·virtual 제외)을 칸으로 셉니다. 시작점이 1 m 안인 칸 곡선은 한 칸입니다. 칸은 왼쪽부터 순서입니다.

```json
{"type": "toll_gate", "s": 172.81, "prefab": "4df141890370001", "semaphore": 1, "semaphore_type": "BarrierManualTimed", ..., "s_locator": 175.47, "lane": 1,
 "booths": [{"semaphore": 10, "semaphore_type": "BarrierAutomatic", "trucks": true, "rules": ["cross_end", "limit_30", "no_escort"], "lanes": [0], "s": 174.3, "offset_m": 22.51, "taken": false}, ...]}
```

| 칸 필드 | 뜻 |
|---|---|
| `semaphore`, `semaphore_type` | 칸 곡선의 `SemaphoreId`와 해석 형식(profile의 마지막 칸 규칙, 위 "신호 event의 지도 키"). profile에 형식 칸이 하나도 없으면 `UseProfile` |
| `trucks` | 소형차 전용 곡선도, 트럭을 막는 교통 규칙(`toll_small`, `no_trucks`, `escort_only`, `buses_only`, `rail_tram`; `/def/world/traffic_rules.sii`의 접근 목록)도 없는 경로로 닿음 |
| `rules` | 그 칸으로 가는 경로 곡선의 교통 규칙 토큰 |
| `lanes` | 그 칸에 닿는 진입 차로 순위(왼쪽부터) |
| `s`, `offset_m` | 칸 곡선 시작점(정지선)이 경로에 투영되는 누적 거리와 경로 왼쪽 거리(+ 왼쪽) |
| `taken` | walker가 고른 경로가 그 칸으로 감 |
| `usable` | `trucks`이고 해석 형식이 `BarrierManualTimed`·`BarrierAutomatic`: 플레이어 트럭이 쓸 수 있다고 보는 칸(아래 "요금소 칸 고르기", 게임 확인 전 가설) |

- ✔ 저장 snapshot과 커밋 b0eb42b 빌드 비교(한 번 실행 3 km): `snap-a/e/f`, `v2/cases4` 24개, 요금소 앞 3개, 모두 30개에서 `points`, `end_reason`, `frame_id`·`lane_width_m`·`revision`·`path_id`·`start_s`, 기존 형식 event(`booths`·`lane`을 뺀 나머지 칸)가 같았습니다. 요금소 snapshot 22개는 두 빌드 모두 "차로 밖"으로 실패했습니다.
- ✔ 고속도로 차로 수 변화(`snap-a`, 독일 3차로 고속도로, 순위 1 차로): 3→4(s 952.5, 감속 차로, `ger_hw3-hw3_exit_mirrored_tmpl`), 4→3(1071.3, 출구 `ger_hw3_exit_joint_mirrored_tmpl`), 3→4(1189.5, 진입로가 차로로 붙음, `ger_hw3_exit_joint_tmpl`), 4→3(1435.0, 가속 차로 끝), 3→2(1610.5, 고속도로 분기), 2→3이면서 순위 2(2765.6, 왼쪽에서 다른 본선이 합류). 이 차로는 끝나지 않아 `lane_end`가 없습니다. 같은 경로를 follow로 25 m씩 2.5 km 재생하면 마지막 파일이 `start_s` 2099.5에서 `lane_rank` 1·`lane_count` 2였고, 왼쪽 차로 파일은 2731.7에 `lane_end`(`right`)를 냈습니다(`ger_hw2_exit_double_mirrored`, 합류 레코드 우선권이 6 대 6으로 같아 방향지시등으로 판정).
- ✔ 가속 차로 끝(`--from -11777.6,994.1,-5.93`, 위 경로의 가속 차로): 최상위 `lane_rank` 3·`lane_count` 4, `lane_end` s 123.79 `left`, `lanes` 134.90에 2/3. prefab `4e20e1641acf1cc0`(`ger_hw3-hw3_exit_tmpl`)의 합류 레코드가 가속 차로 곡선 9(우선권 6, `LeftBlinker`)와 본선 곡선 5(우선권 12)를 묶습니다(반경 39.3 m). 프랑스 고속도로 분기점 `52775e177910014`(`fr_hw3-hw3_exit_tmpl`, `snap-fr-hw` s 2358.6)도 같은 모양입니다.
- ✔ 요금소(`tollgate_big_01_fr`, `4df141890370001`, 동쪽 방향 2차로): 칸 5개(왼쪽부터 번호 10 `BarrierAutomatic` 트럭, 11 `BarrierAutomatic` 소형, 0 `BarrierManualTimed` 소형, 1 `BarrierManualTimed` 트럭, 19 `BarrierAutomatic` `escort_only`; 11·19는 마지막 칸 규칙 전에는 `UseProfile`). 왼쪽 차로(순위 0)는 10에만, 오른쪽 차로(순위 1)는 나머지 넷에 닿습니다. walker는 왼쪽 차로에서 10, 오른쪽에서 1을 골랐습니다.
- walker의 칸 고르기와 칸 차선 변경은 아래 "요금소 칸 고르기"에 있습니다. 칸마다 `usable`(그 칸을 트럭이 쓸 수 있다고 보는지)이 붙습니다.
- △ 진입로가 본선에 새 차로로 붙고 그대로 이어지는 곳(`fr_hw2_exit_joint_tmpl`: 곡선 규칙 `lane_join`·`lane_add_o`, 합류 레코드 없음)은 차로 끝이 아니라 `lanes` 변화로만 나옵니다(`--from -14680,-37084,175`: 0/1 → 2/3, 그 뒤 1.4 km 3차로).

follow는 따라가는 차로 양옆의 같은 방향 차로도 `<out>.left.json`·`<out>.right.json`(예: `follow-lane.left.json`)에 같은 형식으로 씁니다. 따라가는 차로 중심에서 차로 폭만큼 옆 점으로 시작하고, 따라가는 차로와 함께 연장·정리합니다. 따라가는 차로가 reset되거나 옆 차로가 트럭 옆을 벗어나면(차로 감소·추가) 다시 시작하며, 없으면 파일을 지웁니다(재시도 2 s마다). reset 때 트럭이 옆 차로 위에 있고 트럭 자리에서 새로 시작한 차로가 그 옆 차로와 같은 길이면, 옆 차로가 자기 `path_id` 그대로 본 차로가 됩니다(2026-12-08, 아래 "재설정 때 트럭이 있는 차로와 차로 없음 상태"). 읽는 쪽이 파일을 열고 있어 교체나 삭제가 실패하면 그 revision 그대로 다음 주기에 다시 하고, stderr `side lane file: ...`를 바뀔 때만 남깁니다(2026-12-07; 예전에는 삭제 실패가 그 주기 전체를 오류로 끝내고 파일이 2 s까지 남았음). 본 차로 파일도 교체가 1 s 재시도 뒤 실패하면 다음 주기에 같은 revision으로 다시 씁니다. 차로 변경이 끝나 따라가는 차로가 새로 시작될 때 그 쪽 옆 파일이 지워지는 것은 정상입니다(03:08 주행 `drive.log`의 `Cannot open lane file ...left/right.json` 9번이 모두 이것: 그때마다 drive가 본 파일의 새 path로 넘어감). `path_id`는 세 파일이 한 카운터를 나눠 씁니다. 상태 줄에 `left_path_id`·`right_path_id`가 붙습니다. 차로를 걷는 prefab 줄(`prefab ... at (...): exits [...] ...deg`)과 `route ahead:` 줄 끝에는 그 줄을 걸은 차로의 `, path N`이 붙습니다(2026-12-11). 상태 줄의 `path_id`·`left_path_id`·`right_path_id`와 맞춰 어느 차로의 걸음인지 읽습니다. 한 주기에 따르는 차로와 옆 차로가 같은 prefab을 몇 m 간격으로 걸으면 위치만으로는 가릴 수 없었습니다(01:02 주행 01:15:55, 감사가 옆 차로의 `through 1` 줄을 따르는 차로가 경로를 벗어나는 곳으로 읽음). 차로·옆 차로·scene 파일은 바뀌지 않습니다(✔ 저장 snapshot `snap-a`·`snap-e` 6 km `follow_replay.py`, 수정 전 빌드와 바이트 단위로 같음, stderr는 이 꼬리와 캐시·scene 시간 줄 말고 같음). 용도는 방향지시등 차로 변경과 운전자 차로 변경 뒤 바로 다시 잡기입니다. ✔ 2026-10-21 고속도로 기록(왕복 2+2차로) 재생에서 옆 차로가 트럭 기준 4.5 m에 나왔고, 운전자가 차로를 바꾸자 반대쪽 차로로 바뀌었습니다.

### 요금소 칸 고르기 (2026-12-11)

사용자 결정(2026-12-11): 플레이어가 손으로 요금을 내는 요금소에서 트럭은 플레이어가 쓸 수 있는 칸으로 갑니다. 지도 자료로 칸을 고르고, 요금소 prefab에 들어가기 전에 그 칸에 닿는 차로로 옮깁니다.

**쓸 수 있는 칸(`usable`)**: `trucks`(소형차 전용 곡선도, 트럭을 막는 교통 규칙도 없는 경로로 닿음)이고 해석 형식이 `BarrierManualTimed`·`BarrierAutomatic`인 칸입니다. 칸 아래 차단기 없이 지나는 트럭 경로(오스트리아 `at_toll`의 GO-box 차로처럼 칸 옆으로 지나는 길)도 지날 수 있는 길로 봅니다.

- 근거: 게임은 소형차 전용 칸(`toll_small`, 곡선 `AllowedVehicles` 소형)과 `escort_only`·`no_trucks`·`buses_only` 칸으로 트럭 AI를 보내지 않습니다. 01:02 주행(2026-12-11)의 두 요금소 모두 activate 누름 0번으로 `player.tollgate.paid`가 나왔습니다. `5ab6c8061e270001`에서는 트럭 자취 옆 칸이 자동(번호 6·7, 2.3·2.7 m)이었고, `5ad6cb8724360001`에서는 자동 칸 1(2.4 m)과 수동 칸 0(2.9 m) 사이로 지났으며 paid 0.7 s 뒤 칸 1이 열리기 시작했습니다. 그래서 어느 칸이 요금을 받았는지는 이 기록으로 가리지 못합니다.
- 칸의 `rules`에 `escort_only`가 있어도 다른 경로로 막는 규칙 없이 닿으면 `trucks`입니다(`rules`는 그 칸으로 가는 모든 경로의 합).
- △ 가설(게임 확인 전): 수동 칸이 activate 없이 늘 열리는지, 오스트리아 무차단 차로가 플레이어에게 요금을 받는지(벌금 여부), 발트 국경 칸.

**walker**: 요금소 prefab(곡선 semaphore가 `BarrierManualTimed`·`BarrierAutomatic`로 해석되는 것)에서 walker가 고른 경로가 쓸 수 있는 칸을 지나지도, 차단기 없이 지나지도 않으면

1. 같은 진입 곡선에서 같은 출구로 가는 다른 경로 중 그런 경로가 있으면 그것으로 바꿉니다(막는 규칙 없는 것, 차로 이동 적은 것, 짧은 것 순). stderr `toll booth: curves [...] reach no booth the truck can use, curves [...] do`.
2. 없고 node에서 들어왔으면 `route_lane_mismatch` event를 `reason: "toll_booth"`로 냅니다. `lanes_ok`는 쓸 수 있는 칸에 닿거나 차단기 없이 지나는 진입 차로 순위, `lane`은 지금 차로, `s`는 prefab 진입점(차로 변경 기한)입니다. 경로가 이미 같은 prefab에서 `route_lane_mismatch`를 냈으면(경로 차로 변경이 먼저) 내지 않습니다. stderr `toll booth: lane rank R reaches no booth the truck can use, lanes [...] reach booths [...]`.
3. 그런 경로도 차로도 없으면 walker 선택을 그대로 둡니다.

그 밖의 walker 선택(출구, 경로, 다른 prefab)은 바뀌지 않습니다. planner는 이 event를 경로 차로 변경과 같은 형식으로 읽어 "Change lane (route)"로 prefab 앞에서 옮깁니다(planner 코드는 바꾸지 않음). 요금소 prefab 안에서는 차로 변경을 시작하지 않으므로(`NotInBarrierPlaza`) prefab 진입점이 기한입니다.

**지도 전체 조사**(`--toll-stats`, 1.62.3.3): 요금소 prefab 209개(서술자 53종), 진입 node 382곳, 칸 1,436개.

| | 마지막 칸 규칙 | 예전(정확한 칸만) |
|---|---|---|
| 쓸 수 있는 칸이 하나 이상인 진입 | 366 | 244 |
| 트럭 칸이 모두 해석 안 됨(`UseProfile`) | 1 | 123 |

- 칸 형식: 자동·소형 420, 수동·트럭 357, 수동·소형 341, 자동·트럭 315, 해석 안 됨 3(발트 국경 `border_long`).
- 트럭이 못 쓰는 칸을 막는 규칙: `escort_only` 182, `toll_small` 68, `no_trucks` 4, `buses_only` 2(나머지는 소형차 전용 곡선).
- 쓸 수 있는 칸이 없는 진입 16곳: 오스트리아 11곳(칸이 모두 `toll_small`, 트럭은 차단기 없는 차로), 발트 국경 5곳(`border_small_road_01_func_balt` prefab 2개의 두 방향, `256e71fc200e0001` node 0: 칸도 무차단 트럭 경로도 없음). 차단기 없는 트럭 경로가 있는 진입은 13곳(오스트리아 11, 슬로베니아 `tollgate_si_01_blkw` 2: 칸도 있음).
- 서술자 trigger point에 요금 관련 action은 없습니다(`hud_parking`만).

**검증**(cee747a 빌드와 비교, 한 번 실행): 요금소 진입 곡선마다 40 m 뒤(실패하면 15 m 뒤)에서 600 m, 저장 snapshot 27개는 3 km.

- ✔ snapshot 27개: `points`, `end_reason`, event 모두 같음.
- ✔ 요금소 151 실행(진입 87곳; 나머지는 두 빌드 모두 시작점이 "차로 밖"으로 실패): `points` 151개 모두 같음. 고른 칸 번호가 바뀐 곳 없음. 92개는 같은 `toll_gate` event에 `usable`만 더해짐, 59개는 예전에 해석 안 된 번호(`traffic_light`로 나가던 것)가 이제 `toll_gate` event와 칸 목록으로 나옴(`5ab6c8061e270001`, `ab_toll` 11–19 등 23 prefab). 칸 목록이 있는 123개 중 walker가 고른 칸이 쓸 수 있는 칸인 것이 121개입니다.
- ✔ 나머지 2개는 `toll_booth` event: `4380fcd887e60001`(`at_0v005`, node 1, 왼쪽 차로: 칸 다섯 모두 `toll_small`, `lanes_ok` [1, 2] = 무차단 트럭 차로), `5a43832be6330001`(`lux_5q001`, node 1, 왼쪽 차로는 소형 칸 3·4에만 닿음, `lanes_ok` [1] = 칸 0–2).
- 1번(같은 진입 곡선의 다른 경로로 바꾸기)은 이 비교에서 한 번도 일어나지 않았습니다.
- ✔ 01:02 주행(`20261211-010236-4a1fdefe`) 01:15:20–01:17:30 재생(`apps/replay/replay.py --seed none`, 게임 경로 파일): `5ad6cb8724360001`(`poc_5q001`) 앞에서 트럭은 오른쪽 차로(순위 1)에 있었고 본 차로 파일은 자동 칸 1(`usable`)로 갑니다. 왼쪽 차로 파일(순위 0, 소형 칸 3·4에만 닿음)에는 prefab 진입점(s 881.7)에 `route_lane_mismatch` `lanes_ok` [1], `reason: toll_booth`가 붙었습니다. 트럭이 이미 쓸 수 있는 칸의 차로에 있어 planner의 차로 변경은 없었습니다(`keep lane`).

### 지도 구역 읽기와 차로 찾기 (2026-10-21 저녁)

- **백그라운드 구역 읽기**: 지도 구역(sector)이 모자라면 예전에는 그 주기 안에서 지도를 다시 열어 주기가 0.7–2.4 s 멈췄습니다. 차로 변경 뒤 재시작과 겹치면 새 차로가 그만큼 늦었습니다. 이제 follow는 매 주기 끝에 다음 주기들이 쓸 구역을 계산해, 없는 구역이 있으면 지도 아카이브를 따로 연 리더로 백그라운드에서 지도를 엽니다. 다음 주기 시작에 그 지도로 바꿔 끼웁니다. 항목은 UID로 다시 찾으므로 바꿔 끼우기는 예전 재오픈과 같습니다. 필요한 구역: 트럭과 진행 방향 1.2 km 지점의 구역 하나 여유(차로 찾기 기준), 진행 방향 600·1200 m와 경로 끝, 끝에서 마지막 방향으로 600 m의 500 m 여유(경로 연장 기준). 그래도 주기 안에서 열게 되면 stderr에 `map: synchronous open for ...`(요청 위치, 그때 읽던 구역)를 남깁니다. 구역이 한 번에 최대 21개쯤 열려 메모리가 조금 늘었습니다.
- **차로 찾기 공간 색인**: 트럭에서 가장 가까운 차로를 찾을 때 열린 지도의 모든 도로를 2 m 간격으로 훑었습니다(25 ms 안팎, 차로 밖이면 0.5 s마다, 옆 차로 시작마다 두 번 더). 이제 지도를 열 때 도로(16 m 간격 표본)와 prefab(노드)을 64 m 격자에 넣어 두고 주변 칸만 봅니다. 주변에 색인된 도로가 없으면 예전처럼 전부 훑습니다.
- 검증(독일 고속도로 12 km 가상 주행, 0.5 s마다 실시간으로 넣음, 기존 provider와 비교): 차로 파일 revision 33개가 점 단위로 같았습니다. 주행 중 지도 열기 5번이 모두 백그라운드였습니다(예전: 3번 모두 주기 안, 1.0–1.7 s). 주기 p95는 41.6 → 7.5–15 ms(백그라운드 읽기 중 CPU를 나눔)이고, 4 km 실제 주행 기록의 차로 재시작은 56 → 6 ms, 86 s 고속도로 기록에서는 112 → 27 ms였습니다. 시작할 때 첫 지도 열기(1–2 s)는 그대로입니다.

### 주변 지도(scene)

follow는 Foxglove 표시용으로 트럭 주변 `--scene-radius-m`(기본 180 m, 지면 평면 거리) 안의 지도도 `<out>.scene.json`(예: `follow-lane.scene.json`)에 씁니다. 자율주행 화면처럼 내 차 주변의 차선·도로 경계·교차로·신호등을 보여 주기 위한 것으로 시작했고, 지금은 L3도 읽습니다(회전 경로의 차로 띠 `junction_path.hpp` `bands_from_scene`, 점유 칸 `prediction/ego_sweep.hpp` `scene_space`).

```json
{"frame_id": "world", "revision": 12, "center": [x, y, z], "radius_m": 40,
 "lines": [{"kind": "edge" | "lane" | "centre" | "junction", "s0": 14.2, "points": [[x, y, z], ...]},
           {"kind": "junction", "s0": 0, "points": [[x, y, z], ...], "prefab": "4ba12bfc0170000", "curve": 10}, ...],
 "signals": [{"type": "traffic_light", "position": [x, y, z], "height_m": 6.44, "heading": 1.57}, ...]}
```

- 좌표는 다른 파일과 같은 ROS world `[SCS X, -SCS Z]`에 높이 `SCS Y`를 더한 `[x, y, z]` 미터입니다(소수 둘째 자리). `center`는 그 주기의 트럭 위치입니다.
- **Road**(양방향 모두): 차로 모델(위 "차로 위치")의 주행 차로마다 중심 ± 폭/2를 경계로 두고, 이웃 차로의 마주 보는 경계가 0.75 m 안이면 한 선으로 합칩니다. `lane`은 같은 방향 차로 사이, `centre`는 반대 방향 사이, `edge`는 그 밖(도로 바깥 가장자리, 중앙분리대 양쪽)입니다. 철도·트램 궤도 차로와 차로가 없는 look(보도)은 그리지 않습니다.
- **prefab**(교차로·회전교차로·램프 조각 등): 내비 곡선(소형차 전용 제외)을 `junction` 선으로 냅니다. prefab 안의 도로 경계는 내지 않습니다(아래 한계).
- **`junction` 선의 prefab과 곡선**(2026-12-05, docs/43의 43-2p): `junction` 선에는 다른 칸 뒤에 `prefab`과 `curve`가 붙습니다. `prefab`은 그 prefab의 uid를 소문자 16진 문자열(앞 0 없음)로 쓴 것으로, 차로 파일 `junction`·`conflict` event의 `prefab`(C3), C1 그래프 차로의 `item`과 같은 형식입니다. `curve`는 서술자의 내비 곡선 번호(정수)로, C1 차로 id `j:<uid>:<curve>`, C3 `others[].curve`와 같은 번호입니다(게임 AI 계획 E4의 곡선 번호도 L3가 이 번호로 비교함, `junction_intent.hpp`). 다른 종류의 선에는 붙지 않습니다. 한 곡선이 반경 경계에서 여러 조각으로 나뉘면 조각마다 같은 값이 붙습니다. 이 두 칸 말고는 예전과 바이트 단위로 같습니다(아래 ✔). 쓰는 곳: `intent` 예측이 AI의 E4 곡선을 scene 곡선에 맞출 때(43-2).
- 선은 약 2 m 간격으로 샘플링하고 반경 안의 연속 구간만 냅니다. `s0`는 첫 점의 그 선(Road·곡선 하나) 시작부터의 거리로, 점선 무늬를 땅에 고정하는 데 씁니다.
- **신호등**: prefab 서술자의 semaphore locator마다 그 locator의 해석한 형식으로 정합니다(2026-11-30, 위 "신호 event의 지도 키"와 같은 해석). 명시 신호등 형식이거나 `UseProfile`의 profile(`/def/world/semaphore_profile*.sii`) 칸 `type[SemaphoreId]`가 `traffic_light*`이면 냅니다. 논리 없는 등 머리도 냅니다. 칸이 없는 번호의 `UseProfile` locator와 명시 `ModelOnly` locator는 그 profile에 `traffic_light*` 칸이 있을 때만 냅니다(신호 교차로의 가로대 등·보조 기둥 등; 독일 `ger_r1_x_r1_t_narrow_tmpl`의 번호 10·15·17). 차단기(톨게이트·회사 부지·주유소·건널목), `model_only` 칸, 논리 전용(virtual), 신호등 칸이 없는 profile의 칸 없는 번호(톨게이트 부스)는 뺍니다. 2026-11-30 전에는 profile에 `traffic_light*` 칸이 하나라도 있으면 그 profile의 `UseProfile`·`ModelOnly` locator를 모두 냈습니다. 지면 평면 1 m 안의 locator(기둥 밑동과 그 등)는 하나로 합칩니다. `position`의 z는 가장 가까운 내비 곡선 점의 높이(지면), `height_m`은 그 위 가장 높은 등의 높이입니다(0은 지면에 놓인 기둥 모델, 약 1.9 m는 기둥 등, 4.5 m 이상은 차로 위 가로대 등). `heading`은 locator의 -Z 축으로, 그 신호가 통제하는 교통의 진행 방향입니다(등은 반대쪽을 봅니다). ✔ 독일 신호 교차로 3곳에서 각 진입로의 오른쪽 정지선 부근에 진행 방향으로 나왔습니다.
- **신호 상태는 없습니다.** 게임 SDK가 신호등 상태를 내보내지 않으므로 위치와 방향만 냅니다.
- 타이밍: 매 주기(0.5 s) 계산하고, 트럭이 반경의 1/10(기본 18 m) 넘게 움직였거나 반경 안 item이 바뀌었을 때만 파일을 원자적으로 교체합니다(`revision` 1씩 증가). 넓게 쓰는 이유: hud는 파일이 바뀔 때만 읽고 매 프레임 트럭 앞 `scene_ahead_m`(50 m) 지점 주변 `scene_view_m`(70 m)만 그리므로(앞 120 m, 뒤 20 m), 다음 교체까지 트럭이 움직여도 주변이 비지 않습니다. 2026-10-22 전에는 반경 40 m를 트럭 위치 중심으로 쓰고 hud가 0.5 s마다 통째로 그려서, 90 km/h에서 앞쪽이 약 15–27 m만 나왔습니다. Road·prefab마다 형상을 캐시하므로 보통 주기는 2 ms 안팎입니다. 처음 보는 prefab 모델의 서술자를 읽는 주기, 지도 재오픈 뒤 색인을 다시 만드는 주기는 30–50 ms, 시작 첫 주기는 0.1–0.5 s입니다. 30 ms를 넘은 주기는 stderr에 `scene: ...` 줄로 남깁니다. 상태 줄에는 `scene_written`·`scene_ms`·`scene_items`가 붙습니다.
- scene 실패는 차로 파일에 영향을 주지 않습니다. scene은 차로 추종과 따로 계산하므로 지도 차로 밖(회사 부지 등)에서도 나옵니다.
- ✔ 2026-10-21 오프라인 재생(`--snapshot -`): 고속도로 기록 주행 80 s(161주기), 독일 일반도로 8 km(신호 교차로 포함, 1001주기), 북유럽 도시 8 km(1001주기). 보통 주기 중앙값 1.5–2.5 ms, p95 2.6–8.7 ms(같은 PC에서 MATLAB이 돌던 중). 따라가는 차로를 가로지르는 경계는 확인한 1,965주기 중 1,902주기에서 차로 중심 ±폭/2와 0.05 m 안(대부분 0.02 m 안)이었습니다. 나머지는 트럭이 prefab 안에 있거나(경계 없음) 따라가는 차로가 look 전환 단차를 흡수하는 S자 구간입니다. 파일 크기는 중앙값 3–7 KB, 최대 16 KB(점 613개)입니다(반경 40 m 때).
- ✔ 2026-10-22 반경 120 m 오프라인 재생(고속도로 기록 1040주기, 90 km/h, 실시간 0.5 s): 매 위치에서 그 전 주기까지 쓴 파일이 트럭 주변 60 m를 모두 덮었습니다(최소 60 m; 같은 재생에서 예전 40 m는 27.5 m, hud의 0.5 s 읽기 지연 제외). 주기 중앙값 2.0 ms·p95 3.1 ms(40 m: 1.5·2.3 ms), 파일 중앙값 25 KB·최대 89 KB입니다. 반경 안 item이 자주 바뀌어 교체는 거의 매 주기입니다.
- ✔ 2026-10-22 반경 180 m 같은 재생(실시간 대기 없이, 게임 실행 중): 그 전 주기까지 쓴 파일이 트럭 앞 50 m 지점 주변 70 m를 매 위치에서 덮었습니다(여유 최소 35 m, 90 km/h 0.5 s 지연 12.5 m보다 큼). 교체 718/1040회, 주기 중앙값 2.8 ms·p95 13.9 ms, 파일 중앙값 44 KB·최대 153 KB입니다.
- ✔ 2026-11-30 locator별 판정, 커밋 f93f557 빌드와 비교(`--follow --snapshot -`, 위 차로 비교 경로 31개를 300 m마다 놓은 위치 237곳, 그중 반경 안에 신호가 있는 곳 51곳, 톨게이트 `tollgate_big_01_fr` 앞 포함): 237곳 모두 `signals`와 `lines`가 같았습니다(신호 439개). 톨게이트에서는 두 빌드 모두 신호를 내지 않았습니다(`ab_toll`에 신호등 칸이 없음).
- ✔ 바뀌는 것은 신호 profile의 `model_only` 칸 locator뿐입니다. `--dump-semaphores-find`로 지도 전체 서술자 485개(prefab 6,855개)를 보면, 신호등 칸과 차단기 칸을 함께 가진 profile은 없습니다. 신호 profile 안에서 신호등이 아닌 칸은 `cr_1x1`·`cr_2x1`·`cr_1x2`의 `model_only`(prefab 388개)뿐입니다. 그 예 두 곳에서 그 locator만 빠졌습니다(`221989839f70135` 신호 4 → 3, 교차로 모서리의 홀로 선 locator; `255831b48d860001` 주변 31 → 29). `cr_1x1`의 `model[4]`는 빈 문자열입니다. △ 게임 화면에 그 자리 등이 보이는지는 확인하지 않았습니다.
- ✔ 2026-12-05 `prefab`·`curve` 칸(43-2p), 커밋 f5cd50b 빌드와 비교(둘 다 별도 출력·obj 폴더): C1 내보내기 세 곳(`--from` 독일 시내 `7084.25,18881.0,-156.75`, 프랑스 시내 `-29944.2,-35825.3,181.6`, S47 origin 띠 출발 `-29433.03,-35539.44,-11.6`, 2.5 km)의 그래프가 `created` 말고 같고 상태 줄도 경로·시간 말고 같습니다. 그 세 그래프의 경로 차로를 15 m마다 `--follow --snapshot -`로 넣은 재생(385위치)에서 scene 파일 303개가 모두, 새 빌드 파일에서 `,"prefab":"…","curve":N` 두 칸만 지우면 수정 전 파일과 바이트 단위로 같았습니다. `junction` 선 29,261개가 모두 두 칸을 가졌고(prefab 101개), 다른 선에는 없었습니다. 파일 크기는 5.8% 늘었습니다. 마지막 차로 파일도 바이트 단위로 같습니다. `--junction-selftest`는 실패 0, 차로 파일 35개가 바이트 단위로 같고 stdout은 새 `scene` 칸 말고 같습니다(아래 "교차로·충돌 event"의 자체 점검).

한계: 교차로·램프 prefab 안의 도로 가장자리는 없습니다(서술자의 지도용 `MapPoints`로 만들 수 있지만 단순하지 않아 하지 않았습니다). 내비 곡선이 없는 prefab(건널목·다리 조각 등) 구간에서는 선이 끊깁니다. look 전환에서 차로 위치가 바뀌는 곳은 경계도 계단처럼 끊깁니다(차로 기준선만 S자로 흡수). 경계는 AI 차로 격자(4.5 m, 좁은 길 3 m) 기준이라 실제 노면 도색과 폭이 다를 수 있고, 점선·실선 구분은 지도에 없어 종류(`lane`/`centre`/`edge`)로만 나눕니다. Road 위 신호등(prefab 밖)과 신호 상태는 내지 않습니다.

### 게임 GPS 경로(`--game-route`)

follow는 게임 GPS에 잡힌 경로를 실행 중인 게임 메모리에서 읽어 `<out>.route.json`(예: `follow-lane.route.json`)에 씁니다. 판단 계층이 언제 어느 차로로 갈지 정하는 전역 경로입니다. 읽기만 합니다(`PROCESS_VM_READ`, 주입·쓰기 없음).

- 찾는 길: 설치된 실행 파일 `.text`에서 ETS2LA 플러그인의 두 패턴(`research/sources/ETS2LA_plugin-3b01d90b5be2`, `src/patterns.win32.hpp`)으로 base_ctrl 정적 포인터와 gps_manager 멤버 오프셋을 찾고(1.61.1.9: RVA `0x36AF7C8`, `+0x4128`; 1.61.1.1은 `0x36AE6D8`, 같은 오프셋; 1.62.3.3은 `0x3714FB0`, 같은 오프셋), 두 패턴 모두 여러 곳(1.61.1.9·1.62.3.3에서 각각 두 곳)에서 맞으므로 맞은 곳마다 값을 풀어 모두 같을 때만 씁니다. base_ctrl이 `game_ctrl` 유닛일 때(주행 중) gps_manager → simple route source(+8) → route task(+0x20) → route items(+0x78, 0x30 바이트 항목)를 읽습니다. 항목은 경로 순서의 node(종류 0)와 그 사이 prefab(종류 1)이고, node마다 끝까지 남은 게임 거리·시간이 있습니다.
- 도로·prefab 사슬: 이웃한 두 node가 함께 닿는 item(node의 backward/forward item, 종류 3 도로·4 prefab)이 그 구간입니다. 도로는 앞 node의 forward item이면 도로 방향(`forward` true)입니다. 지도 없이 메모리만으로 만들므로 아직 읽지 않은 sector의 경로도 나옵니다. 둘이 함께 닿는 item이 없으면 `gap`(페리·열차: 게임이 항구 node를 바로 잇습니다).
- **prefab 항목(2026-12-01, P1-7):** 두 node 사이의 prefab 항목(종류 1, 포인터는 prefab item)이 가리키는 prefab이 두 node 모두에 닿으면 그 prefab을 구간으로 씁니다. 경로가 회전교차로 prefab 안에서 되돌아 나가면 앞뒤 node가 같은 node라, node만으로는 그 node가 닿는 다른 item(앞 prefab)을 골랐습니다. 셋째 주행의 revision 15가 그랬던 것으로 봅니다(작은 회전교차로 `40c8c804960f1f8b`에서 되돌아 나가는 경로; 아래 "셋째 주행의 경로 추종 실패"). 읽을 수 없는 prefab 항목은 무시하고 예전 규칙을 씁니다. △ 실행 중인 게임에서는 아직 확인하지 않았습니다. 항목 포인터·종류(+0xA)·uid(+0x40)는 node의 item 포인터와 같은 값으로 읽힌다고 보고 썼습니다(ETS2LA `route_item_t`: 종류 1이면 포인터가 `prefab_item_t`).
- **기록(`<out>.route-history.jsonl`, 2026-12-01):** 경로 파일을 쓸 때마다(`unavailable` 포함) 그 JSON 객체를 한 줄로 덧붙입니다. 맨 앞에 `local_time`(로그와 같은 지역 시각, ms)이 붙습니다. provider가 시작할 때 빈 파일로 새로 씁니다. 셋째 주행에서 revision 17개 중 마지막 것만 남아 원인을 가리기 어려웠기 때문입니다. 크기는 node 하나에 약 240 바이트입니다(revision 17: node 45개 10.7 KB). 셋째 주행의 revision node 수(99, 176, 176, 319, 169×3, 133, 136, 133, 29, 52, 45)로 어림하면 16분에 약 0.43 MB입니다.
- 쓰는 때: 매 주기(0.5 s) route task 머리(포인터·배열 주소·크기)만 읽고, 바뀌었을 때만 전체를 읽어 원자적으로 교체합니다(`revision` 1씩 증가). 읽는 중에 task가 바뀌면 그 주기를 버리고 다음 주기에 다시 읽습니다. 화물을 내린 직후 게임 경로에는 목적지 node 하나만 남습니다(2026-12-07 03:39:04, 예전에는 stderr `route nodes unreadable: no route item size passes (... 1 nodes ...)`). 이제 node가 2개 미만이면 `"unavailable": "no route"`(`detail` `1 route node`)로 씁니다. 경로가 없거나 주행 중이 아니면 `{"source": "game", "unavailable": "no route" | "not driving", "detail": ...}`로 바꿉니다. `not driving`의 `detail`은 `base_ctrl empty` 또는 `base_ctrl holds <유닛 이름>`이라, 메뉴·로딩과 업데이트 뒤 엉뚱한 포인터를 구분할 수 있습니다. 실행 파일에서 패턴을 찾지 못하면 `"unavailable": "pattern not found"`, 패턴이 맞는 곳들이 서로 다른 값을 주면 `"pattern ambiguous"`(`detail`에 패턴 이름과 값)를 쓰고, 이 판정은 provider를 다시 띄울 때까지 유지합니다(실행 파일 스캔은 한 번만). 이유나 `detail`이 바뀔 때마다 파일을 다시 씁니다. 상태 줄에 `route_written`·`route_nodes`가 붙고, 오류는 stderr `game route: ...`로 바뀔 때만 남깁니다.

```json
{"frame_id": "world", "source": "game", "revision": 1, "created": "ISO 시각",
 "start": [x, y], "goal": [x, y], "length_m": 9581.5, "eta_s": null,
 "game_distance_m": 145909.6, "game_time_s": 8689.6,
 "items": [{"kind": "road" | "prefab" | "gap", "uid": "16진 uid", "entry_node": "16진 uid", "exit_node": "16진 uid",
            "forward": true, "exit_curves": [], "lanes_ok": [], "s_start_m": 0, "length_m": 64.3, "game_distance_m": 198.8}, ...],
 "polyline": [[x, y, z], ...]}
```

- 좌표는 ROS world입니다. `polyline`은 경로 node 위치(도로 곡선이 아닌 node 사이 직선), `length_m`·`s_start_m`·항목 `length_m`은 그 직선 길이입니다. `game_*`는 게임이 GPS에 보여 주는 지도 축척 거리·시간(도시 밖 약 19배, 도시 안 3배)이며 참고용입니다.
- 이 형식은 자체 경로 탐색(B, 같은 파일 형식에 `"source": "sdmap"`)과 같습니다. `exit_curves`(그 prefab에서 경로를 따르는 내비 곡선)와 `lanes_ok`(차로 변경 없이 다음 출구로 갈 수 있는 차로)는 빈 배열이고, `--enrich-route`가 SD 지도로 채웁니다. walker는 이 파일을 `--route`로 받아 교차로 출구를 고릅니다(아래 "SD 지도 경로", ✔ 2026-10-22 이 절의 실게임 경로 파일로 확인).
- 경로는 게임이 마지막으로 경로를 계산한 지점에서 시작합니다(달려도 앞 항목이 줄지 않음). 트럭의 진행 위치는 소비자가 `polyline`에 투영해 구합니다.
- ✔ 2026-10-22 실행 중인 1.61.1.9 게임: 패턴이 각각 두 곳(같은 값)에서 맞았습니다. 첫 읽기 경로는 node 688개(prefab 항목 70개), 직선 81 km·게임 거리 1,507 km(구간 비율 중앙값 19.0, 18.5 km 한 구간은 페리)였고, 다시 읽었을 때 경로는 node 176개(도로 134·prefab 41·gap 0), 직선 9.6 km였습니다. 트럭은 그 폴리라인에서 2.7 m(30번째 항목, prefab 안)였고, 그 항목 시작의 남은 게임 거리 137,461이 SDK `truck.navigation.distance` 136,216과 항목 안 진행만큼 차이 났습니다. 1.61.1.1(2026-10-08, `research/live/2026-10-08-readonly`)에서도 같은 경로가 읽혔습니다.
- **경로 항목 크기(2026-12-01):** route task의 항목 하나는 1.61에서 0x30바이트였고 1.62.3.3에서 0x38바이트입니다(남은 거리 +0x24와 남은 시간 +0x28은 그대로이고 뒤에 8바이트가 늘었음). 0x30으로 읽으면 둘째 항목부터 어긋나 `game memory at ... unreadable`로 실패했습니다(1.62.3.3 첫 주행, `logs/20261201-010720/follow.log`). 이제 크기를 정해 두지 않고 고릅니다.
  - 후보는 0x30, 0x38, 0x40, 0x28 순서입니다.
  - 통과 조건: 모든 항목의 종류가 0(node)이나 1(prefab)이고, node마다 uid가 0이 아니고 위치가 지도 범위 안이며, node가 2개 이상입니다.
  - 여럿이 통과하면 이웃한 node가 item을 함께 닿는 쌍이 가장 많은 후보를 씁니다.
  - 고른 크기는 stderr에 한 번 씁니다(`game route: route item size 38`). 그 크기로 읽은 것이 검사에 걸리면 다시 고릅니다.
  - ✔ 1.62.3.3 실행 중인 게임(2026-12-01): node 107개, item 106개(도로 72, prefab 31, gap 3), 직선 9.31 km, 게임 거리 140,710. 그 파일을 받은 walker가 앞 1 km에서 경로 출구를 3번 골랐습니다(`route_taken` 3). node의 item 포인터(+0x20, +0x28), item 종류(+0xA)와 uid(+0x40)도 그대로 맞았습니다.
  - `--game-route-selftest`: 게임 없이 가짜 메모리(크기 0x30, 0x38, 어느 크기도 통과하지 못하는 것)로 파서를 돌립니다. 실패하면 종료 코드 1입니다. `--game`이 없어도 됩니다.
- 한계: 차로 단위 안내(게임 route advisor의 차로 화살표, simple route source의 `lane_routing_task`)는 아직 읽지 않습니다. 게임 업데이트로 패턴이 안 맞으면 stderr `game route: pattern not found: ...`를 남기고 경로 파일에 `"unavailable": "pattern not found"`를 쓴 채 경로 없이 계속 돕니다(맞은 곳들의 값이 다르면 `pattern ambiguous`). 구조체 오프셋(+8, +0x20, +0x78, node +0x20/+0x28/+0x30, item +0xA/+0x40)이 바뀌면 읽기 검사(배열 크기·uid 0·읽는 중 변경)에서 걸러지지만 엉뚱한 값을 걸러 내지 못할 수 있어, 업데이트 뒤에는 위 검증(트럭이 폴리라인 위, 남은 거리)을 다시 해야 합니다.

follow는 매 주기 placement를 기준선에 투영합니다.

- 차로 중심에서 `0.75 × lane_width_m`보다 멀어지면(차로 변경, 교차로에서 다른 방향, 다른 도로, 끝 통과) 그 위치에서 새 경로를 만듭니다. 이때 `path_id`가 1 늘고, 상태 줄의 `reset`은 `true`입니다. prefab 안에서도 새 경로를 시작합니다. 예외: 트럭 위치의 차로가 prefab 곡선이고 앞뒤 10 m 사이에서 15° 넘게 돌면 1.5 m를 더 봐줍니다(2026-12-07, 아래 "넓게 도는 회전과 차로 없음").
- 계속 가능한 경로(`distance_limit`)에서 앞 남은 거리가 `--extend-below-m`보다 작으면 차량 앞 `--distance-m`까지 **뒤에 덧붙이고**, 차량 뒤 `--keep-behind-m`보다 오래된 점을 버립니다. 이미 낸 점은 바뀌지 않습니다.
- 바뀔 때마다 `revision`을 1 늘리고 같은 디렉터리의 임시 파일을 완성한 뒤 교체합니다. 소비자가 파일을 열고 있어 교체가 실패하면 25ms 간격으로 최대 1초 재시도합니다.
- stdout에 갱신마다 JSON 한 줄을 씁니다. 필드는 `revision`, `path_id`, `updated`, `reset`, `start_s`, `end_s`, `truck_s`, `ahead_m`, `offset_m`, `point_count`, `end_reason`, `prefabs`, `sectors`, `elapsed_ms`, `error`, `lost_since`입니다. 오류는 메시지가 바뀔 때만 출력합니다. 트럭 자리에 차로를 시작하지 못하면(차로 밖 등) 본 차로 파일이 그 상태를 말합니다(`lane_lost` 또는 차로 없음 파일, 아래 "재설정 때 트럭이 있는 차로와 차로 없음 상태"). `lost_since`는 그 상태가 시작된 시각(UTC ISO, 없으면 null)입니다. 파이프 끊김·로딩·메뉴는 마지막 파일을 그대로 둔 채 재시도합니다. 차로에 다시 올라오면 자동으로 새 경로를 냅니다. `--snapshot -`에서는 매 줄마다 한 줄씩 답합니다.

소비자는 `LanePath::extend(file)`(`ros2/src/ets2_autonomy/src/control/path_following.hpp`) 또는 C ABI `lat_extend(handle, file)`(`apps/sysid/lateral_capi.cpp`)로 이어 붙입니다. 이 함수들은 새 파일에서 자신의 마지막 점과 같은 누적 거리(`start_s + s`, 0.01m 이내)·위치의 점을 찾고, 그 뒤 점만 덧붙입니다. 기존 점의 `s`·heading·`progress`는 그대로입니다. revision이 같거나 작으면 0을 반환합니다. `path_id`가 다르거나 이어지는 점이 없으면 실패하고(`lat_extend`는 -1), 호출자가 파일을 새로 읽습니다. 런처는 이 provider를 `--follow`로 띄우고, ROS 노드(`gt_drive_node`, `drive_speed engage:=cruise`)는 0.25 s마다 쓰는 차로 파일을 `LanePath::extend`로 이어 붙입니다(이어지지 않으면 세 파일에서 트럭이 있는 차로를 새로 읽음).

### 넓게 도는 회전과 차로 없음 (2026-12-07)

2026-12-07 02:10 주행(`bridge/recordings/20261207-021022-6a40681f`)의 두 문제를 고쳤습니다.

- **넓게 도는 회전에서 차로 유지.** 출발 직후 교차로 `mod_ger_63` `456b66b0d36c382b`(`ger_r1_x_r1_narrow_tmpl`)에서 진입 곡선 35로 경로 출구 0(`456b66b05c2c55f0`)에 가는 길은 소형차 전용 곡선 10을 지나는 [35,10,5,14]뿐이고, 직진 [35,8,20,7]은 invisible wall `45b037c4c2ec0001`에 막힙니다. 판단 계층이 일부러 왼쪽으로 1.25 m 벗어나 돌다 차량 때문에 선 사이 트럭은 path 1에서 최대 3.60 m 떨어졌습니다(bag GT 위치). `0.75 × 4.5 = 3.375 m`를 넘자 새 경로를 잡았고, 그 자리에서 가장 가까운 곡선 20(벽으로 막힘)을 골라 `player_blocked` 21 m 차로를 냈습니다(라이브: path 1 → 4 → 8).
  - 이제 트럭 위치의 차로 조각이 prefab 곡선이거나 10 m 뒤까지 prefab 곡선이었고, 차로가 그 앞뒤 10 m 사이에서 15° 넘게 돌면 `0.75 × 폭 + 1.5 m`(4.875 m)까지 그 차로를 유지합니다. stderr: `path N: kept with the truck 3.40 m off it in prefab ..., where it turns 83 deg (up to 4.88 m)`. 곧은 곳(차로 변경)은 예전처럼 3.375 m입니다.
  - 새 경로를 prefab 곡선에서 시작할 때, 원래 규칙(가장 가까운 곡선 0.5 m 안에서 출구 방향 변화가 가장 작은 것)으로 고른 곡선을 한 번 걸어 보고 플레이어 벽에 막히거나 끝나면 반 차로 + 1.5 m(3.75 m) 안, 경로 출구가 아닌 출구로만 나가면 반 차로(2.25 m) 안의 다른 곡선 중 가장 가까운 열린 경로 곡선을 고릅니다(시작 허용 거리는 둘 다 1.5 m 더). 2026-12-08 전에는 경로 출구가 아닌 경우도 3.75 m였습니다. 그러면 트럭이 옆 차로 곡선 위에 있을 때 한 차로 건너의 경로 곡선을 본 차로로 잡았습니다. stderr: `locate: prefab ... curve 20 1.14 m from the truck runs into a player wall; curve 5 3.04 m instead`. 시험 걷기의 로그 줄은 쓰지 않습니다.
- **차로 없음 파일.** 출발 때 트럭은 야드 안(지도 차로에서 약 22 m)이었고 provider는 오류 줄만 냈습니다. 그동안 다른 세션의 `follow-lane.json`(54 km 떨어짐)이 남아 있었습니다. 이제 follow에서 차로를 시작하지 못하면(차로 밖 `off_lane`, 방향이 맞는 차로 없음 `no_lane_near`) 차로 파일을 아래처럼 바꾸고 옆 차로 파일을 지웁니다. 이유와 거리(1 m 단위)가 바뀔 때만 다시 씁니다. 이 실행에서 이미 차로를 냈고 가장 가까운 차로가 두 차로 폭(9 m) 안이면 차로 없음 파일 대신 마지막 차로를 둡니다(두 차로 사이를 지나는 한두 주기: 03:13:20.6 `456b66b0302c086e` 갈림목에서 운전자가 왼쪽으로 옮길 때). 2026-12-08부터는 그 차로에 `lane_lost`를 붙여 다시 씁니다(아래 "재설정 때 트럭이 있는 차로와 차로 없음 상태"; 그 전에는 아무 표시 없이 남아 기록 주행에서 최대 24 s 동안 트럭과 3–9 m 떨어진 차로가 그대로였음). 게임 로딩·메뉴·파이프 끊김은 예전처럼 마지막 파일을 둡니다.

```json
{"frame_id":"world","points":[],"end_reason":"no_lane","revision":1,"path_id":null,"start_s":null,"events":[],
 "no_lane":{"reason":"off_lane","distance_m":23.4,"truck":[-1217.35,10340.48],"detail":"Current vehicle is outside the nearest mapped lane (distance 23.370m)"}}
```

  - `lane_width_m`이 없고 점이 없어서 `LanePath`(L3)는 이 파일을 읽지 못해 "차로 없음"으로 다룹니다(다른 읽는 쪽 planner·hud·occupancy·`SpanSource`도 예외를 잡음). 모르는 칸 `no_lane`은 무시됩니다.
- **둘째 문제(차선 변경 직후)는 provider 잘못이 아니었습니다.** 02:14:56 follow.log의 `[8,2,1] through 1` 줄은 왼쪽 옆 차로(path 25)이고, 본 차로 path 24는 [6,0,4]로 경로 출구 2(`456b66b0532c5287`)로 나갔습니다. 트럭은 그 차로를 0.03 m로 따라가다 출구 뒤 반지름 21–34 m 램프에서 16 m/s로 들어가 벗어났습니다.
- ✔ `--follow-selftest` 첫 fixture 26항목 통과. 수정 전 규칙(유지 3.375 m, 곡선 선호 없음)으로 되돌린 빌드에서는 넓게 도는 회전 11항목이 실패합니다(3.38 m부터, 다시 시작한 곡선이 `456b66b086ac913c`로 나가 `player_blocked`).
- ✔ 재생(bag 위치 0.5 s마다 551개, 경로 revision 1): 수정 전 빌드는 02:11:18.8에 path 2(`player_blocked`, 21 m)로 바꾸고 02:11:34까지 그대로였으며 옆 차로를 매 주기 다시 만들었습니다. 고친 빌드는 path 1을 끝까지 유지했습니다(reset 5 → 3번). 02:14:56 차선 변경 구간은 두 빌드가 같습니다.
- ✔ 기존 점검: `--junction-selftest --out`(차로·scene 파일 70개)과 `--sign-selftest --out`이 수정 전 빌드와 바이트 단위로 같고 실패 0, `--route-selftest` 12항목, `--game-route-selftest`, `--yard-selftest` 통과. 이 점검들에서 곡선 선호가 쓰인 곳은 없었습니다.
- **03:08 주행(`bridge/recordings/20261207-030828-b303b1c8`)으로 다시 본 것.**
  - 03:34:57 `57e4c2e911330001`(`un_14098`) 우회전: 트럭이 크게 돌아 왼쪽 출구 차로까지 갔다가(차로에서 최대 4.55 m) 오른쪽 경로 차로로 돌아왔습니다. 라이브 main은 3.7 s 동안 path 166→174→177→179로 바뀌었습니다(곡선 9, 29·30, 경로 차로). 수정 전 빌드 재생도 reset 3번(`route_end`·`player_blocked`·`route_end`)이었습니다. 고친 빌드는 path 1을 끝까지 유지합니다(prefab 출구 뒤 10 m까지 유지가 필요했음: 4.11 m가 출구 바로 뒤).
  - 03:11:43 `456b66b0116c0976`: 판단 계층이 경로 때문에 오른쪽 차로로 옮겼고(그 차로는 이 prefab에서 node 2로 빠짐: 옆 파일의 `route_lane_mismatch` s 67.7), 트럭은 곡선 1(경로)에서 6.0 m, 곡선 0에서 1.4 m였습니다. 새 path가 node 2로 나간 것은 맞는 답이고 곡선 선호(3.75 m 안)도 바꾸지 않습니다. 경로 차로가 필요한 곳은 232 m 뒤 `456b66b074ac08aa`였습니다.
  - 03:13:19 `456b66b0302c086e`: 본 차로(순위 2)는 경로 밖 node 2로 빠지고 `route_lane_mismatch`(`lanes_ok` [0,1], `lane` 2)를 0.33 km 앞부터 냈습니다. 판단 계층이 차선 변경을 포기한 03:13:18.7에 트럭은 그 prefab 입구(s 309.3)였고 `leave_s`는 332.5(23 m 앞)였습니다.
  - ✔ `--follow-selftest`에 둘째 fixture(`testdata/drive-20261207-0308.json`, 경로 revision 1·4) 15항목: 위 세 곳의 출구, 우회전 유지 10위치, 곧은 곳에서 3.9 m는 유지하지 않음, `leave_s`. 출구 뒤 유지와 `leave_s`를 뺀 빌드에서는 2항목이 실패합니다.
- 한계: 도는 prefab 안(회전교차로)과 그 출구 뒤 10 m 안에서는 4.5 m 차선 변경으로 새 경로를 만들지 않습니다(유지 폭 4.875 m가 한 차로보다 넓음). 곡선 선호는 시작 곡선 하나만 바꾸고, 소형차 전용 곡선에서는 시작하지 않습니다.

### 재설정 때 트럭이 있는 차로와 차로 없음 상태 (2026-12-08)

본 차로를 새로 시작하거나 다시 걷는 곳은 셋입니다: 트럭이 본 차로를 벗어날 때(reset), 경로 파일의 새 revision(다시 걷기), 그리고 그 안의 시작 곡선 고르기(곡선 선호). 셋 모두 트럭이 실제로 있는 차로를 본 차로로 잡습니다.

- **reset**: 트럭 자리에서 차로를 시작합니다(예전과 같음). 트럭이 옆 차로 파일의 차로 위(그 차로 폭 절반 안)에 있고, 새로 시작한 차로가 처음 20 m를 0.5 m 안에서 그 차로 위로 시작해 앞으로도 1 m 안에 있고 끝(이유·길이 2 m)과 경로 event(`route_turn`, `route_lane_mismatch`)가 같으면, 새 차로 대신 그 옆 차로를 **자기 `path_id` 그대로** 본 차로로 씁니다(stderr `path N: the side lane the truck is on (… m) goes on as the main lane`). 예전에는 차선 변경이 끝날 때마다 같은 차로를 새 `path_id`로 냈고 그 쪽 옆 파일은 새 차로로 바뀌거나 지워져, 옆 파일을 따라가던 drive가 `Cannot open lane file ...left/right.json` 뒤 본 파일을 새로 읽었습니다. 이제 본 파일이 그 path를 잇습니다(같은 path_id, 더 큰 revision).
- **경로 revision**: 트럭이 본 차로 폭 절반(2.25 m)을 넘게 비켜 있고 그 자리 차로가 곧으면(`TurnAt` 없음: 차선 변경 중, 옆 차로로 밀림), 트럭 자리에서 차로를 시작해 그것이 본 차로가 아니면(처음 20 m에서 0.5 m 넘게 벗어남) 그 차로를 새 경로로 씁니다(stderr `route revision N: the truck is … m off the published lane, on another lane (…): path P`). 예전에는 늘 트럭의 본 차로 투영점에서 다시 걸어, 차선 변경 중 경로가 바뀌면 트럭이 떠나는 차로를 그대로 두거나 그 차로로 새 path를 냈습니다(코드로 본 것 △: 2026-12-01–08 주행 로그 14개에서 경로 revision을 받을 때 트럭은 본 차로에서 많아야 1.72 m였음, 직전 상태 줄 기준). 도는 곳과 폭 절반 안에서는 예전 규칙입니다.
- **곡선 선호**: 위 "넓게 도는 회전과 차로 없음"의 곡선 선호에서, 고른 곡선이 경로 출구가 아닌 출구로만 나갈 때(벽·끝 아님) 대신 고를 곡선은 트럭에서 반 차로(2.25 m) 안으로 줄였습니다. 한 차로 건너(약 4.5 m 간격, 트럭이 차선 변경 중이면 2.3–3.75 m)의 경로 곡선은 트럭이 있는 차로가 아닙니다. 벽에 막히거나 끝나는 곡선은 예전처럼 3.75 m 안에서 바꿉니다(그 차로로는 갈 수 없음).
- **차로 없음 상태**: 트럭 자리에 차로를 시작하지 못하면(reset 실패) 본 차로 파일이 그 상태를 말합니다. 쓰는 때는 고른 쪽(아래 둘), 이유, 거리(1 m 단위)가 바뀔 때입니다.
  - 이 실행의 차로가 파일에 있고 가장 가까운 진행 방향 차로가 두 차로 폭(9 m) 안이거나 이유가 `error`이면: 그 차로를 그대로 두고 `revision`만 올려 맨 뒤에 `lane_lost`를 붙입니다. 점·`path_id`·`start_s`는 그대로라 `LanePath::extend`는 0개를 덧붙이고 계속됩니다. 옆 차로 파일은 그대로 둡니다.
  - 아니면(9 m 넘음, 방향 맞는 차로 없음, 이 실행의 차로가 파일에 없음): 위 "차로 없음 파일"(`no_lane`)을 씁니다. 옆 차로 파일은 지웁니다.
  - 차로에 다시 올라와 새 차로를 쓰면 두 칸 모두 없어집니다.

```json
{..., "speed_limit_mps": ..., "lane_lost": {"reason": "off_lane", "distance_m": 4.8, "truck": [-22836.37, 6515.89], "since": "2026-12-08T12:12:52.054Z", "detail": "Current vehicle is outside the nearest mapped lane (distance 4.762m)"}}
{"frame_id": "world", "points": [], "end_reason": "no_lane", ..., "no_lane": {"reason": "off_lane", "distance_m": 11.8, "truck": [...], "since": "...", "detail": "..."}}
```

| 칸(`lane_lost`, `no_lane` 공통) | 뜻 |
|---|---|
| `reason` | `off_lane`(가장 가까운 진행 방향 차로가 폭/2(+곡선 선호 1.5 m)보다 멂), `no_lane_near`(진행 방향 45° 안 차로가 주변에 없음), `lane_ends_here`(트럭 자리에서 시작한 차로가 바로 끝나 점이 2개가 안 됨: 벽 앞, 경로 끝), `error`(그 밖의 실패, `detail`에 메시지) |
| `distance_m` | 가장 가까운 진행 방향 차로까지(0.1 m 단위). `no_lane_near`·`error`는 null |
| `truck` | 그때 트럭 위치(ROS world) |
| `since` | 이번에 차로를 잃은 첫 주기의 시각(UTC ISO, ms). 차로를 다시 낼 때까지 같은 값. 오프라인 재생(`--snapshot -`)에서는 재생한 시각 |
| `detail` | 오류 메시지 |

- 상태 줄의 `lost_since`도 같은 값입니다(차로가 있으면 null).
- 읽는 쪽: `lane_lost`는 모르는 칸이라 지금 읽는 쪽(L3 `LanePath`, planner, drive, 기록 노드)은 무시합니다. `no_lane`의 `since`도 같습니다. 그래서 L3는 고치지 않았습니다. 판단에 쓰려면 planner·drive가 `lane_lost`를 읽어야 합니다(지금은 기록에만 남음).
- ✔ 재생(기록의 GT 위치를 0.5 s마다 `--follow --snapshot -`, 기록된 `/ets2/map/route` 판을 그 시각에 바꿔 넣음, 같은 조건에서 수정 전 빌드 `8c5ec23`과 비교):
  - `20261207-145353` 15:08:30–15:09:45: 수정 전에는 15:08:37.99–15:09:00.99(23 s) 동안 트럭이 그 차로에서 3.75–5.02 m인데 본 파일이 path 1 그대로였습니다. 그 뒤 두 번 더(15:09:02.98–15:09:03.99 4.5–8.1 m, 15:09:37.99–15:09:38.99 5.7–8.3 m). 트럭과 3.375 m 넘게 떨어진 채 표시 없는 단계가 53 → 0. 9 m를 넘은 뒤의 차로 없음 파일은 두 빌드가 같습니다.
  - `20261207-161436` 16:27:10–16:27:45(회사 입구, `site_entry`): 16:27:33.5–16:27:41.5에 트럭이 5.1–8.8 m 떨어진 path 2가 표시 없이 남던 것이 `lane_lost`(5.1 → 8.8 m)로 바뀜. 22 → 5단계, 남은 5단계는 회전 prefab 안 유지 폭(4.875 m) 안이라 차로를 잃은 것이 아닙니다(`path 2: kept with the truck 3.89 m off it`).
  - `20261207-213520` 21:37:25–21:38:05, 21:45:30–21:47:20: 차선 변경 reset 5번 모두 옆 차로가 자기 path로 본 차로가 됐습니다(예: 21:37:41.5 path 1의 오른쪽 path 2가 본 차로; 수정 전은 새 path 3). 트럭과 본 차로 거리는 모든 단계에서 두 빌드가 0.01 m 안에서 같습니다(같은 선, 옆 차로는 다른 자리에서 샘플링을 시작함). 위 `lane_lost` 예는 `20261207-145353` 15:08:40.5 재생의 것입니다(`since`는 재생한 시각).
  - 같은 기록 21:35:29–21:35:45(야드에서 나와 첫 차로): 두 빌드가 같습니다. 이 구간의 실게임 곡선 선호(21:35:33.1, 1.39 m 곡선 대신 2.08 m 경로 곡선)는 반 차로 안이라 그대로입니다.
- ✔ `--follow-selftest`: 손으로 만든 입력의 곡선 선호 5항목과 상태 규칙 8항목, 첫 fixture에 차선 변경 중 기록 위치 11개(02:14:50.5–02:14:55.6). 트럭이 본 차로에서 2.28·2.99 m인 두 위치에서 경로 revision이 트럭이 옮겨 간 차로를 걷고(그 차로가 02:14:56.1 트럭 위치에서 0.89 m), 2.25 m 안의 9위치는 차로를 그대로 둡니다. 02:14:56.1에서 옆 차로가 본 차로로 이어집니다.
- 한계·남은 것: 게임 로딩·메뉴·파이프 끊김(트럭 위치 모름)은 파일에 표시하지 않습니다. `lane_lost` 동안 옆 차로 파일은 갱신하지 않고 둡니다. 경로 revision에서 트럭 자리 차로 시작이 실패하면 "no lane from the truck; the lane stays"로 옛 경로의 차로가 남고 이것은 stderr에만 있습니다. 회전 prefab 안 유지 폭(4.875 m) 때문에 나란한 두 회전 차로 사이 차선 변경은 여전히 본 차로를 바꾸지 않습니다.

차량이 지도 차로 밖(회사 부지, 주차장, 갓길 바깥)에 있으면 한 번 실행은 실패하고 기존 출력을 유지합니다. 호출자는 종료 코드 0을 확인한 뒤 새 파일을 사용해야 합니다. 한 번 실행의 stdout 요약에는 시작 item(`start_item`: road/prefab), `junction_choices`(출구가 여럿인 prefab 수), `events`, `blends`·`max_blend_m`(흡수한 단차)도 나옵니다.

## 검증 (2026-10-21)

증거는 `bridge/recordings/gt-path/offline/v2/`(Git 제외)에 있습니다. 도구는 `offline/tools/`의 `check_lane.py`, `follow_replay.py`(`PROVIDER` 환경변수로 DLL 지정), `snap2`(임의 Road·prefab 위 snapshot), `many2`(지도 전체 무작위 snapshot)입니다.

- **차로 모델 감사**(`--audit-looks`, 기본+DLC 486 sector, Road 114,663개 10,800 km): 주행 차로가 있는 look 244개(9,578 km)를 모두 모델링했습니다. 지원하지 않는 1,222 km는 모두 보도·보행로·철도 look입니다. Road 끝에 붙은 prefab 내비 곡선 끝점 152,179개 중 151,722개(99.7%)가 같은 방향 모델 차로와 0.3m 이내입니다. 일치한 끝점의 최대 오차는 0.25m, look별 중앙값은 0.001–0.016m입니다. 양방향 look 169개(6,931 km)는 99.9%, 단방향 75개는 99.4%, 좌측통행 22개(510 km)는 98.3%가 일치합니다. 90% 미만은 표본이 적은 4개 look입니다(`look9`, `blke_40`, `blke41`, `look27:lht`).
- **기존 경로 재현**: 2026-10-20 snapshot 4개(독일 고속도로)의 출력이 이전과 최대 0.002m 차이입니다. 기존 기록 차로 1 km는 차이가 없습니다. 이전에 29.4 km에서 `prefab_no_through`로 끝나던 `lane-a`는 고속도로가 1차로로 줄어드는 곳을 지나 30 km까지 이어집니다.
- **양방향 일반도로·DLC**(독일·북유럽·프랑스·발칸·발트 일반도로, 좁은 길, 도시 4차로, `dlc_east`·`dlc_fr`·`dlc_north` 각 3곳, 10 km 요청): 모두 시작했습니다. 최대 점 간격은 1.88m, 접합 오차는 최대 0.04m입니다. 교차로 회전(R 5–10m)과 도시 T자 우회전에서 최대 꺾임 21°가 생깁니다. 이는 내비 곡선 자체의 반경입니다. 중앙분리대 폭이 바뀌는 `un22_4m`↔`un22_10m` 전환에서는 3m 단차를 흡수했습니다.
- **prefab 안 시작** 5곳(T자, 도시 교차로, 좁은 길 교차로, 동유럽 교차로): 모두 시작해 3 km 이어지거나 실제 막다른 길에서 끝났습니다.
- **무작위 80곳**(`many2`, Road 길이 가중, 10 km): 80곳 모두 시작했고 353 km를 만들었습니다. 10 km를 채운 경로가 23개, 5 km 이상이 30개입니다. prefab 947개(출구가 여럿인 곳 206개)를 지났고 신호 event는 117개입니다. 종료 원인은 `road_end` 52, `distance_limit` 23, `map_unresolved` 3(설치하지 않은 지역), `loop` 2입니다. `road_end` 14곳을 확인한 결과 모두 다른 도로나 prefab이 80m 안에 없는 실제 막다른 길이었습니다. 무작위 표본에는 연결망에서 떨어진 풍경용 도로가 많이 섞입니다. 최대 점 간격은 2.02m, 흡수 없이 이은 접합은 최대 0.5m·2.6°입니다. 단차 흡수는 37번 있었고 최대 5.0m입니다(좌측통행 고속도로 look 전환). 꺾임 10° 초과가 15개 경로에 있으며 모두 교차로 회전 곡선입니다.
- **follow 재생**(가상 차량 주기당 25m, 횡 ±0.3m, `lat_extend`로 이어 붙임): 일반도로 8 km(ger1, 신호 교차로 포함), 북유럽 도시 8 km(prefab 40개), 발트 일반도로 8 km, 교차로 안 시작 3 km, 중앙분리대 전환 7 km, 독일 고속도로 12 km(prefab 50개)에서 이음 오류가 없었습니다. 이어 붙인 경로는 한 번 실행 경로와 점 단위로 같았습니다(차이 0). 남은 앞 거리는 최소 623m, 파일 점 수는 최대 889개, 갱신 시간은 지도 재오픈을 포함해 최대 2.1초였습니다.
- **실게임**(`ot` 읽기 전용, 프랑스 고속도로 `template15`, `dlc_fr`): 한 번 실행 2 km가 시작 오차 0.56m로 만들어졌습니다. 45초 follow에서 revision 2까지 정상 연장했습니다(차량 앞 999m 유지, 운전자 주행 중 횡 오차 0.8–1.25m). 게임이 로딩 중일 때는 placement 없음 오류를 내고 재시도했습니다. 램프 옆(차로 바깥 5.8m)에서는 차로 밖 오류를 냈습니다. 최종 빌드의 30초 follow도 같은 고속도로에서 시작 오차 0.63m로 경로를 냈습니다(정차 중).

## SD 지도 경로(`--plan-route`, `--route`)

설치된 지도 전체(기본+지도 DLC)를 한 번 읽어 경로 탐색용 그래프(SD 지도)를 로컬 캐시로 만들고, 그 위에서 목적지까지 시간 최소 경로를 찾아 `<out>.route.json`(게임 GPS 경로와 같은 형식)을 씁니다. follow나 한 번 실행에 `--route <파일>`을 주면 walker가 교차로(prefab)에서 그 경로의 출구를 고릅니다. 판단 계층(차로 변경 계획)은 아직 없고, 이 기능은 경로와 "어느 차로여야 하는지"를 그 계층에 넘기는 데까지입니다. 코드는 `SdMap.cs`(캐시), `RoutePlanner.cs`(탐색·경로 파일·`--route`·CLI)이고, `Program.cs`에는 옵션 처리, walker 출구 선택 훅, 경로 event 전달만 더했습니다.

### 캐시(SD 지도)

- **그래프**: 정점은 item 통과 하나입니다. 도로는 진행 방향마다(주행 차로가 그 방향에 있을 때) 하나, prefab은 진입 node → 출구 node마다 하나(내비 곡선 경로가 있을 때, 소형차 전용 곡선 제외, 같은 node로 돌아오는 출구 제외)입니다. 통과는 출구 node에서 그 node 반대편 item의 통과로 이어집니다(walker의 한 걸음과 같은 연결). 내비 곡선 없는 prefab(건널목·다리 조각 등)은 walker의 PassThrough처럼 진입 node마다 가장 곧은 node 하나로 건넙니다(60°·200 m 이내). 페리 prefab은 통과를 만들지 않습니다.
- **통과마다 저장**: 길이, 비용(초), 속도, 진입→출구 방향 변화(`turn_deg`, 왼쪽 +), 폴리라인(도로: 그 방향 주행 차로들의 중심선, prefab: 가장 짧은 곡선 경로; `--sdmap-step-m` 간격, 기본 10 m), 도로의 진행 방향 차로 수와 왼쪽부터 순위별 차로 양 끝점, prefab의 진입 곡선(시작점·왼쪽 오프셋·출구 도달 여부)과 이 출구로 가는 모든 경로의 곡선 번호. 회사(company·city 토큰, depot prefab, 위치) 807개와 도시 구역 463개도 넣습니다.
- **속도·비용**: 주행 차로의 traffic lane 종류로 속도를 정합니다(motorway 85, expressway 80, local 65, slow_road 등 55, no_vehicles 30 km/h; 도로 가운데가 지도의 도시 구역(CityArea 사각형, node에서 폭·높이만큼) 안이면 최대 45 km/h). prefab은 붙은 도로 중 빠른 쪽 속도이고, 꺾이면 곡선 길이와 방향 변화로 구한 반경에서 횡가속 1.5 m/s²로 제한합니다. 벌점은 우측통행 기준 좌회전(45° 초과) 8 s, 우회전 3 s, U턴(150° 초과) 60 s, 신호등이 있는 곡선 10 s(`SdMap.LightPenalty`), 톨게이트·주유소 차단기 20 s(`SdMap.StopBarrierPenalty`), 철도 건널목 차단기 0 s입니다(좌측통행 prefab은 좌우를 바꿈). 게임 GPS가 피하는 도로(`GpsAvoid`)는 시간 3배입니다. 이 값들은 손으로 정했고 게임 GPS 비용과 맞춘 것이 아닙니다.
- **신호등·차단기**(형식 5, 2026-11-30): prefab 통과의 가장 짧은 곡선 경로에 걸린 semaphore를 차로 event와 같은 해석 형식(`UseProfile`은 profile 칸)으로 나눕니다. 신호등 형식이면 `TrafficLight` 표시와 10 s, 차단기 형식이면 첫 차단기의 형식을 통과에 저장합니다(`SdEdge.Barrier`). 톨게이트(`BarrierAutomatic`·`BarrierManualTimed`)는 트럭이 매번 부스에서 섭니다. 20 s는 교차로 속도에서 서고 다시 출발하는 손실에 차단기가 열리는 몇 초를 더한 값입니다. 주유소 차단기(`BarrierGas`)도 같은 정지라 20 s지만 통과 경로에 없어 경로 선택을 바꾸지 않습니다. 건널목(`BarrierDistanceActivated`)은 열차가 올 때만 닫혀 0 s입니다. `model_only`·virtual 칸과 칸을 찾지 못한 번호는 둘 다 아닙니다. 2026-11-30 전에는 명시 `ModelOnly`·`TrafficLightVirtual`이 아닌 모든 semaphore를 신호등으로 세어 톨게이트·주유소·건널목도 10 s였습니다.
- ✔ 형식 5 캐시(1.62.3.3, 지도 DLC 3개): prefab 통과 중 신호등 32,581개, 차단기 `BarrierGas` 565, `BarrierDistanceActivated` 387, `BarrierManualTimed` 134, `BarrierAutomatic` 89개입니다. 칸을 찾지 못한 번호가 걸린 곡선은 738개입니다. 만들기 83.5 s, 68.8 MB(통과 289,741, 점 2,760,746), 읽기 120 ms였습니다. `--route-selftest` 11항목이 모두 통과했습니다(캐시 왕복 검사는 `Flags`·`Barrier`도 비교).
- **prefab 출구 곡선**(형식 6, 2026-12-01): prefab 통과마다 출구 node를 떠나는 곡선(끝점과 walker의 출구 순위)을, 진입 곡선마다 그 출구로 가는 경로가 끝나는 곡선(비트, node당 32개까지)을 더했습니다. 이어진 prefab 너머의 `lanes_ok`에 씁니다(아래 "이어진 prefab 너머의 경로 차로"). 형식이 바뀌었으므로 처음 쓸 때 다시 만듭니다. ✔ 1.62.3.3: 만들기 63 s, 73.9 MB(출구 곡선 140,419개), 통과·신호·차단기 수는 형식 5와 같았습니다. 런처는 SD 지도를 쓰지 않습니다.
- **플레이어에게 막힌 통과**(형식 7, 2026-12-01, P1-7): 모든 차로가 막는 건물(위 "연결 규칙" 6, `PlayerLimiters.cs`)을 가로지르는 도로 방향과, 모든 경로가(출구 뒤 차로 15 m 포함) 가로지르는 prefab 통과에 `Closed`(64)를 두고 비용에 3,600 s를 더합니다(`SdMap.ClosedPenalty`). 다른 길이 있으면 그 길로 갑니다. 경로 파일 item에는 `"closed": true`가 붙습니다(그 길밖에 없을 때만 나옴). ✔ 1.62.3.3: 막힌 도로 방향 5,878개, prefab 통과 14,024개. 만들기 75.6 s(형식 6은 63 s), 73.9 MB. 2026-11-30 시내 경로(`city`, 2,874 m)는 막힌 출구(`57be5087aeb0000` 출구 2)를 지나 차로가 116 m에서 끝났고, 같은 출발·목적지로 다시 계획하면 4,386 m 경로가 막힌 통과 없이 나와 차로가 목적지까지 갑니다(`route_end` 4,388 m).
- **부지를 옆으로 건너는 통과 없음**(형식 8, 2026-12-01, P1-11): 곡선 없는 prefab의 통과는 너머에 item이 있는 Node로, 진입 방향 60° 안에 놓인 Node로만 만듭니다(walker의 "연결 규칙" 5와 같음). 형식 7까지는 길가에 출입구가 나란한 부지(호텔·depot·물류 회사 등)를 옆으로 건너는 통과가 138개 있었고, 그 통과를 지나는 SD 경로는 walker가 따라가지 못해 `prefab_unsupported`로 끝났습니다(대량 시험 `r194`: `fr_hotel_01_fr` `54ca33612b10001`를 91 m 건넘). 형식이 바뀌어 처음 쓸 때 다시 만듭니다.
- **형식**: 이진 파일 하나입니다. 머리(형식 번호, 키, 간격) 뒤에 노드·item·통과·폴리라인 점·차로 끝점·진입 곡선·곡선 번호를 고정 크기 구조체 배열 그대로(리틀 엔디언) 쓰고, 회사·도시 표를 붙입니다. 읽기는 블록 복사뿐이라 65 MB를 55–73 ms에 읽습니다. 같은 내용을 JSON으로 쓰면 몇 배 크고 파싱에 수 초가 걸려서 이진으로 했습니다. 압축은 하지 않았습니다(읽기 시간이 늘어남).
- **키·재생성**: 캐시 키는 형식 번호, 폴리라인 간격, 게임 실행 파일 버전, `def.scs`·`base_map.scs`와 지도·월드 정의를 가진 `dlc_*.scs`의 이름·크기·수정 시각입니다. 게임 업데이트나 지도 DLC 설치·제거로 키가 바뀌면 다음 실행에서 자동으로 다시 만듭니다(`--sdmap-build`는 강제). 기본 위치는 빌드 폴더의 `sdmap-cache.bin`(`--sdmap-cache`로 변경)입니다. 키 계산은 DLC archive를 열어 보므로 0.25–0.55 s 걸립니다.
- ✔ 측정(2026-10-22, 1.61.1.9, 지도 DLC 3개): 486 sector, node 156,940, item 134,518(도로 102,871, prefab 31,647), 통과 278,785. 도시 구역 안 도로 13,175개. 10 m 간격: 만들기 72 s(지도 열기 32 s 포함; 다른 재생과 함께 돌 때 87–97 s), 메모리 최대 작업 집합 2.0 GB(프로세스 측정; 처음 빌드 중 tasklist로는 4.0 GB를 봄), 파일 65.5 MB(점 2,664,378), 읽기 55–73 ms. 25 m 간격: 만들기 78 s, 51.2 MB(점 1,473,112), 읽기 60 ms.
- **차로 없는 도로**(형식 4, 2026-10-22): AI 차로가 하나도 없는 look(`lanes_left`·`lanes_right` 둘 다 빈 것: depot·부지 진입로, 비포장길; 10종, 도로 5,383개)은 기준선 위 양방향 20 km/h 통과로 넣습니다(`NoLanes`, 차로 수 0, `lanes_ok` 없음). 철도·트램 선로뿐인 look은 넣지 않습니다. walker는 이런 도로를 따라가지 못합니다(차로 모델 없음).
- **연결성**(✔ `--route-selftest`, 형식 4): 가장 큰 강연결 성분(주 연결망)이 방향별 도로 길이 17,297 km의 40.8%입니다. 주 연결망에서 들어가기만 하는 막다른 부분 10.8%, 나오기만 하는 부분 10.3%, 어느 쪽도 아닌 고립 도로 38.2%입니다. 고립 도로의 80%는 UI 지도에 보이지 않는 도로(전체의 52.8%)로, 풍경용 도로·연결 없는 도로 조각입니다. 두 번째 성분(4.0%)은 영국입니다. 막다른 길에서 되돌아오는(U턴) 통과는 없습니다.
- **본토는 한 연결망**(✔ 2026-10-22 진단): 도시 구역 중심 1.5 km 안의 보이는 도로로 보면 도시 182곳 중 133곳이 주 연결망이고, 밖의 49곳은 페리 너머(영국, 코르시카, 사르데냐)와 설치하지 않은 지도 DLC 지역(서발칸, 러시아·발트, 핀란드 동부, 이탈리아 DLC의 제노바·파르마, 루마니아)뿐입니다. 이 지역의 도로 조각은 기본 지도에 있지만 이어지는 item이 DLC에만 있어(node가 가리키는 item이 설치된 지도 archive 어디에도 없음, TruckLib `UnresolvedItem`) 수백 개의 작은 성분으로 쪼개집니다. 이 지역 고속도로 661 km가 주 연결망 밖 성분의 대부분입니다.

### 경로 탐색

- **A\***: 통과를 정점으로 하는 A\*입니다. 휴리스틱은 출구 node에서 목적지까지 직선거리를 가장 빠른 속도(25 m/s)로 나눈 값이라 과대평가하지 않아, 결과는 Dijkstra와 같습니다(✔ 자체 점검 40쌍에서 비용 일치). ALT·contraction hierarchy는 쓰지 않았습니다. 가장 긴 경로도 약 50 ms 이하라 한 번 계획에 전처리·메모리를 더 쓸 이유가 없었습니다.
- **시작**: `--from x,y,heading_deg`(ROS world, heading은 +x에서 반시계 도) 또는 `--snapshot`(파일·`-`)이나 `ot` 파이프의 트럭 placement입니다. 시작점 15 m 안에서 진행 방향 45° 안의 통과를 모두 출발 후보로 두고(없으면 40 m·60°), 각 후보는 남은 구간 시간에 벗어난 거리 1 m당 2 s를 더해 시작합니다. 교차로 안에서도 그 prefab 통과에서 시작합니다.
- **목적지**: `--to x,y`(가까운 도로 8개, 50 m → 500 m → 3 km로 넓혀 찾음), `--job company,city`, 또는 작업 목적지입니다. 작업 목적지는 SDK job 구성의 `destination.company.id`·`destination.city.id`이고, `--snapshot` 파일에 `"configs": {"job": ...}`(ot 파이프 `configs` 명령의 모양)가 있으면 그것을, 실행 중이면 파이프의 `configs`를 읽습니다(snapshot에는 job이 없음). 회사는 지도의 Company item(같은 회사·도시의 depot 전부)으로 찾고, 그 depot prefab으로 들어가는 통과의 끝에 닿으면 도착입니다. 들어가는 통과가 없는 depot(AI가 들어가지 않는 부지, 도로에 이어지지 않은 표지용 회사 prefab)은 depot 300 m 안의 도로 64개가 목적지이고, 거기에 닿는 경로가 없으면 1 km·2 km 안 도로 512개까지 넓혀 다시 찾습니다. 가까운 도로가 아무 데도 이어지지 않은 부지 길 조각인 경우가 많아서입니다(가까운 8개만 쓰던 처음 구현에서 본토 depot 45곳이 닿지 않았습니다). 회사 없이 도시만 있으면 도시 구역 중심 근처 도로입니다(△ 확인 안 함).
- ✔ 탐색 시간(`--route-bench`, 주 연결망 위 무작위 쌍 구간별 30개, 모두 경로 있음). 월드 직선거리 기준이며, 게임 지도 축척으로는 도시 밖 약 19배입니다.

| 직선거리(월드) | 경로 길이 중앙값(최대) | 탐색 중앙값 / p95 / 최대 | 펼친 정점 중앙값 |
|---|---|---|---|
| 4–6 km | 11.0 km (37.9) | 1.3 / 10.8 / 12.1 ms | 1,306 |
| 40–60 km | 80.6 km (131.8) | 13.0 / 30.4 / 51.0 ms | 44,089 |
| 80 km 이상(게임 축척 약 1,500 km 이상) | 130.7 km (159.0) | 24.0 / 31.1 / 33.7 ms | 103,410 |

### 경로 파일(`<out>.route.json`)

`--plan-route --out <파일>`은 `<파일 이름>.route.json`을 씁니다(`--out`이 이미 `.route.json`으로 끝나면 그대로). follow의 `--game-route`도 `<out>.route.json`을 쓰므로, 같은 `--out`을 주면 게임 경로를 덮어씁니다. 게임 GPS 경로(A)와 SD 지도 경로(B)가 같은 형식을 씁니다.

```json
{"frame_id": "world", "source": "sdmap" | "game", "revision": 1, "created": "ISO 시각",
 "start": [x, y], "goal": [x, y], "length_m": 10686.3, "eta_s": 734.1,
 "items": [{"kind": "road" | "prefab" | "gap", "uid": "16진", "entry_node": "16진", "exit_node": "16진",
            "exit_curves": [0, 2], "lanes_ok": [1], "s_start_m": 0, "length_m": 64.3,
            "lanes": 2, "entry_curves": [3], "turn_deg": -90.0, "traffic_light": true, "barrier": "BarrierAutomatic", "curveless": true}, ...],
 "polyline": [[x, y, z], ...]}
```

| 필드 | 뜻 |
|---|---|
| `source` | `sdmap`(이 탐색), `game`(게임 GPS, 위 절) |
| `revision` | 파일이 바뀔 때마다 1 증가(B는 한 번 쓰므로 1) |
| `start`, `goal` | 요청한 출발·목적지(ROS world 평면) |
| `length_m`, `eta_s` | 폴리라인 길이, 비용 모델의 예상 시간(벌점 포함; A는 `null`) |
| `items[].kind` | `road`, `prefab`, A의 `gap`(페리·열차, `uid` null) |
| `uid`, `entry_node`, `exit_node` | 지도 item과 들어가는·나오는 node(16진 문자열; B는 앞 0 없이, A는 16자리). walker는 prefab의 이 셋만 씁니다 |
| `exit_curves` | prefab: 진입 곡선에서 이 출구로 가는 모든 경로의 내비 곡선 번호(ppd 순서). 도로는 빈 배열 |
| `lanes_ok` | 도로: 진행 방향 차로 중 왼쪽부터 센 순위(0 = 가장 왼쪽)로, 차로 변경 없이 경로를 이어 갈 수 있는 차로. 다음 item이 곡선 있는 prefab이면 walker 규칙(가장 가까운 진입 곡선, 출구에 닿는 곡선 우선, 4.6 m 이내)으로 고른 진입 곡선이 경로 출구에 닿는 차로, 다음이 도로면 그 도로의 `lanes_ok`로 이어지는 차로(0.5 m 이내, 아니면 같은 순위 6 m 이내), 그 밖(목적지, 곡선 없는 prefab, gap)은 모든 차로. prefab: 경로 출구에 닿는 진입 곡선의 왼쪽부터 순위(1 m 안 곡선은 한 차로). 2026-12-01부터는 뒤 경로 prefab(1.5 km 안)까지 봅니다. prefab은 경로 출구에 닿는 진입 곡선 중 차선 변경 없이 경로를 가장 멀리 따라가는 곡선만, 그 앞 도로는 그 곡선으로 이어지는 차로만 남습니다. 다른 곡선이 놓치는 prefab 앞 1.5 km 안에서 끝나는 도로까지만 좁힙니다(아래 "이어진 prefab 너머의 경로 차로") |
| `s_start_m`, `length_m` | 경로 시작부터 그 item까지, 그 item 안에서 경로가 지나는 길이(첫·끝 item은 일부) |
| `lanes` | 도로: 진행 방향 차로 수(B·보강만) |
| `entry_curves` | prefab: 경로 출구에 닿는 진입 곡선 번호(B·보강만) |
| `turn_deg`, `traffic_light`, `barrier`, `curveless` | prefab: 진입→출구 방향 변화(왼쪽 +), 신호등 곡선 여부(해석 형식이 신호등일 때만), 경로 곡선의 첫 차단기 해석 형식(`BarrierAutomatic`·`BarrierManualTimed`·`BarrierGas`·`BarrierDistanceActivated`, 2026-11-30), 곡선 없는 prefab(B만) |
| `forward`, `game_distance_m`, `game_time_s`, `unavailable` | A만(위 절). 읽는 쪽은 모르는 필드를 무시합니다 |
| `enriched` | `--enrich-route`가 채운 파일이면 `"sdmap"` |
| `polyline` | ROS world `[x, y, z]`. B: 도로는 진행 방향 차로들의 중심선, prefab은 곡선(차로 중심에서 최대 차로 폭 절반 남짓 떨어짐), 간격은 캐시 간격. A: node 위치 |

`--enrich-route <파일> [--out <파일>]`은 어느 출처의 경로 파일이든 SD 지도로 `exit_curves`·`entry_curves`·`lanes_ok`·`lanes`와 지도 형상 폴리라인을 채웁니다(지도에 없는 item·`gap`은 그대로, 나머지 필드 유지). `--out`이 없으면 그 파일을 고쳐 씁니다. ✔ 실게임 경로 파일(175 item)에서 174개를 찾아 36 ms에 채웠습니다. 못 찾은 1개는 트럭 내비 곡선으로는 진입 node에서 GPS 출구로 가는 경로가 없는 prefab입니다(아래).

### `--route`(walker 출구 선택)

- follow와 한 번 실행에 `--route <경로 파일>`을 주면, walker가 prefab에 들어갈 때 경로 파일에서 그 prefab과 진입 node(prefab 안에서 시작하면 prefab만)로 경로의 출구 node를 찾습니다. 지금 차로의 진입 곡선이 그 출구에 닿으면 그 출구를 따라갑니다(같은 출구로 가는 길이 여럿이면 차로 순위 유지, 짧은 길 순). 기본 규칙(본선·분기·가장 작은 꺾임)으로 골랐을 출구와 다르면 `route_turn` event를 냅니다.
- 경로 출구로 가는 길이 여럿이면 뒤 경로 prefab들(1.5 km 안)까지 차선 변경 없이 가장 멀리 가는 길을 고르고, 지금 차로의 길이 모두 다른 차로보다 먼저 경로를 놓치면 이 prefab에서 `route_lane_mismatch`를 미리 냅니다(2026-12-01, 아래 "이어진 prefab 너머의 경로 차로").
- 지금 차로의 곡선이 경로 출구에 닿지 않으면 기본 규칙의 출구를 그대로 따라가고 `route_lane_mismatch` event를 냅니다. event에는 그 출구에 닿는 진입 차로(`lanes_ok`, 왼쪽부터 순위)와 지금 차로 순위(`lane`)가 있어, 판단 계층이 그 전에 차로 변경을 계획할 수 있습니다. 2026-12-01부터 `lanes_ok`는 그중 뒤 경로 prefab까지 가장 멀리 가는 차로입니다(모두 같으면 예전과 같음). walker는 차로 변경을 하지 않습니다. 그 뒤 경로를 벗어난 prefab에서는 경로 항목이 없으므로 기본 규칙입니다(경로로 돌아오면 다시 따릅니다).
- 같은 GPS 출구에 닿는 경로라도 다른 진입 차로에서 한 바퀴 덜 돌아 먼저 나갈 수 있으면 `route_lane_mismatch`에 `reason: "route_circuit"`을 붙입니다. 진입·출구 방향을 기준으로 각 곡선의 방향 변화를 이어서 회전 수를 비교합니다. 이미 그 차로에 들어온 트럭에는 출구까지 연결된 경로를 제공합니다. 2026-12-13 02:09 주행의 `54ce15854b0f0d8b`에서 오른쪽 경로는 53.46 m, 왼쪽 경로는 170.89 m였습니다.
- **갈라지는 지점 `leave_s`(2026-12-07):** prefab 입구에서 들어온 차로의 `route_lane_mismatch`에는 `leave_s`가 붙습니다. 지금 차로의 길이 그 prefab의 경로 출구로 가는 모든 길에서 입구 때보다 반 차로(2.25 m) 더 멀어지는 곳의 누적 거리입니다(1 m 간격 표본). 그 뒤로는 차로 변경으로 경로 차로에 닿지 못하므로, 판단 계층은 `leave_s - 트럭 s`를 차로 변경에 남은 거리로 씁니다. prefab 안에서 끝까지 그만큼 벌어지지 않으면 붙지 않습니다(prefab 뒤에서 갈라짐). `lanes_ok`와 `lane`은 prefab 입구의 왼쪽부터 순위라 옮길 쪽과 차로 수는 둘의 차입니다. ✔ 03:08 주행 `mod_ger_95` `456b66b0302c086e`(`lanes_ok` [0,1], `lane` 2): 22.1 m, 같은 곡선을 `--dump-junction` 점으로 따로 계산한 값 22.15 m.
- 차로가 prefab 안에서 시작했으면(차선 변경·재시작) 진입 차로가 없으므로, 그 곡선에 닿는 진입 node의 진입 곡선으로 `lanes_ok`(경로 출구에 닿는 것)와 `lane`(그 곡선에 닿되 출구에 못 가는 것)을 냅니다(2026-12-01, P1-11; 예전에는 빈 `lanes_ok`). 트럭은 이미 그 prefab 안이라, 이 event는 그 진입에서 어느 쪽 차로였어야 했는지를 알려 줄 뿐입니다.
- event는 차로 파일 `events`에 `{"type": "route_turn" | "route_lane_mismatch", "s": 누적 거리, "prefab": "16진", "exit_node": "16진", "lanes_ok": [..], "lane": n}`로 신호등 event와 함께 s 순서로 들어가고(경로 event가 없으면 `events`는 예전과 같음), follow 상태 줄(과 한 번 실행 요약)에는 `route_revision`, `route_taken`(이 경로에서 경로 출구를 고른 prefab 수), `route_events`(지금 파일에 남은 경로 event)가 붙습니다. 옆 차로(`.left/.right`)도 같은 경로를 따릅니다.
- 경로 파일은 수정 시각을 보고 바뀌었으면 다시 읽습니다. follow는 매 주기(0.5 s), walker는 prefab에 들어갈 때 최대 1초에 한 번 봅니다. 처음에 파일이 없어도 시작하고 생기면 읽습니다. `unavailable`만 있는 파일은 경로 없음으로, 읽기 오류는 직전 경로 유지로 처리합니다. 그래서 follow에 `--game-route --route <out>.route.json`을 함께 주면 게임 GPS 경로를 따라갑니다(런처가 2026-10-23부터 이렇게 띄움).
- **새 경로 revision(follow, 2026-12-01, P1-7):** 예전에는 이미 낸 점을 그대로 두고 앞으로 지날 prefab부터 새 경로를 썼습니다. 그래서 1 km 앞까지 낸 차로와, 더 이어지지 않는 차로(`loop`, `road_end`)는 새 경로를 반영하지 못했습니다(셋째 주행에서 revision 16·17이 회전교차로 차로에 끝까지 반영되지 않음). 이제 prefab 항목이 있는 새 revision을 읽으면 트럭의 차로 위치에서, 그 차로 방향으로 차로를 다시 만듭니다. 그 차로가 낸 차로에서 1 m 넘게 벗어나거나, 끝이 다르거나(끝 이유가 다르거나 길이가 2 m 넘게 다름, 둘 중 하나가 이어지지 않을 때), 겹치는 구간의 경로 event(`route_turn`·`route_lane_mismatch`, 트럭이 있는 prefab 것은 뺌)가 다르면 새 `path_id`로 바꿉니다(상태 줄 `reset` true). 같으면 그대로 둡니다. 다시 만든 차로가 처음 20 m 안에서 낸 차로와 0.5 m 넘게 떨어지면(교차로 안에서 다른 곡선을 잡음) 바꾸지 않습니다. stderr에 `route revision N: the lane ahead changes (...): path K` 또는 `... stays`가 남습니다. `unavailable`만 있는 revision(경로를 다시 계산하는 동안 잠깐 나옴)으로는 다시 만들지 않습니다.
- **같은 prefab을 두 번 지나는 경로(2026-12-01):** 회전교차로에서 되돌아 나가는 경로는 그 앞 prefab들을 반대 방향으로 한 번 더 지납니다. prefab 안에서 시작한 차로는 경로의 그 prefab 통과 중 시작 곡선이 닿는 출구를 가진 첫 통과를 씁니다(예전에는 늘 첫 통과).
- **보통 곡선으로 못 가는 경로 출구(2026-12-01, P1-7):** 지금 차로의 곡선이 경로 출구에 닿지 않으면, 진입 node로 되돌아 나가는 길(경로 출구가 진입 node일 때, 회전교차로 U턴), 그것도 없으면 소형차 전용 곡선을 거치는 길로 경로 출구에 갑니다(소형차 전용 곡선이 적은 길부터). stderr `route exit K only back through the entry node`/`only along small-vehicle curves`. 게임 GPS는 플레이어 트럭을 소형차 전용 곡선으로도 보냅니다(셋째 주행 `4ba140c5a670001`의 좌회전은 소형차 곡선 `[52,27]`뿐이었고 GPS가 그리로 보냈음). 그래도 닿지 않으면 예전처럼 기본 규칙과 `route_lane_mismatch`입니다.
- **소형차 곡선으로만 닿는 경로 출구의 다른 차로(2026-12-08):** 2026-12-07 21:35 주행의 세 교차로(`600d5b3eae4d0016` `ger_r2_x_r2_narrow_tmpl` 출구 0, `4e20e168708f04a7` `ger_tram_r2_x_r2_narrow_tmpl` 출구 1, `4e20e168908f2216` `ger_r2_tram_x_r1_turn` 출구 1)에서 GPS 좌회전은 내비 곡선의 `AllowedVehicles`(서술자 곡선 플래그, TruckLib `PlayerOnly` 0·`SmallVehicles` 1·`LargeVehicles` 2·`AllVehicles` 3)가 `SmallVehicles`인 곡선을 지나야만 닿고, 진입 차로 하나에서만 닿습니다. 이 서술자들은 좌회전을 모두 소형차 곡선으로만 그리고, 우회전은 소형차 곡선과 트럭용 `LargeVehicles` 곡선을 함께 둡니다. 트래픽 규칙(`TrafficRule`)은 모두 비어 있어 `no_trucks` 같은 금지가 아닙니다. 고친 것:
  - prefab event의 `lanes_ok`와 `leave_s`, 앞보기의 가장 멀리 가는 차로는 진입 차로마다 보통 곡선이 없으면 소형차 곡선 길(위 대체 길)까지 셉니다(`RouteAhead`와 같은 규칙). 예전에는 지금 차로의 대체 길만 세어, 닿지 못하는 차로의 `route_lane_mismatch`가 `lanes_ok` [](판단 계층이 버리는 값)였습니다. 그 주행에서 판단 계층은 옆 차로가 경로를 놓치지 않는다고 보고 교차로 바로 앞에서 그 차로로 옮겼습니다(21:41:28, 21:51:32). prefab 안에서 시작한 차로의 `lanes_ok`(`InsideEntry`)도 소형차 곡선으로 닿는 진입 차로를 셉니다.
  - 지금 차로의 길이 모두 플레이어에게 막혔고(`exit K closed to the player`) 한 차로(4.6 m·15°) 안의 다른 진입 곡선에서 막히지 않은 길이 경로 출구로 이어지면, 차로는 막힌 곳까지 가서 `player_blocked`로 끝나지 않고 그 진입 곡선의 길로 경로 출구를 나갑니다(진입 단차는 보통 합류처럼 섞음). prefab 입구에 `lane_end`(`merge`: 그 곡선 쪽)를 내고, `route_lane_mismatch`(`lanes_ok`: 경로 차로, `leave_s`: 지금 차로의 막힌 길이 갈라지는 곳)는 그대로 냅니다. 규칙 이름 `route_merge`, stderr `every path of lane rank R is closed to the player: it merges left into entry curve C ...`. 막히지 않은 길이 있으면 예전과 같습니다(기본 규칙과 `route_lane_mismatch`).
  - 반경: 세 좌회전 소형차 길의 차로 중심 최소 반경(6 m 현 원 맞춤)은 12.4 m, 7.2 m, 11.0 m로, 같은 서술자의 트럭 `LargeVehicles` 우회전(8.3–8.7 m)과 비슷하고 판단 계층 `junction_turn`의 구동축 한계 5.3 m보다 큽니다. 지도 전체(서술자 1,912개)에서 트럭 곡선 없이 소형차 곡선으로만 가는 (진입 node, 출구 node) 쌍은 468개(prefab 5,936개)이고, 그중 5.3 m 미만이 29개(prefab 183개), 4.4 m 미만이 10개(prefab 93개)입니다. provider는 반경으로 거르지 않습니다(게임 GPS가 그 길로 보내고 사람은 지나감, 차량 한계는 판단 계층이 앎).
  - ✔ `--follow-selftest --fixture testdata/drive-20261207-2135.json` 8항목: 세 prefab에서 경로 출구로 나감(`600d` 왼쪽 차로와 막힌 오른쪽 차로, `04a7` 가운데 차로, `2216`), `600d` 오른쪽 차로 `lanes_ok` [0]·`lane` 1·갈라짐 19 m, `04a7` 오른쪽 차로 `lanes_ok` [1]·`lane` 2·갈라짐 18 m, `600d` 오른쪽 차로의 `lane_end` `left`가 진입 곡선 35 시작점에, `600d` 안 곡선 48에서 시작한 차로 `lanes_ok` [0]·`lane` 1. 기대값은 `--dump-junction` 곡선(0.25 m 표본)에서 따로 계산했습니다. 수정 전 빌드에서는 오른쪽 차로 둘의 `lanes_ok`가 []이고 `600d` 오른쪽 차로가 `player_blocked`로 끝납니다.
- **경로 끝(2026-12-01, P1-7):** 경로 파일의 마지막 도로·prefab item을 그 item의 `exit_node`로 나가면, 그 item 안의 차로 점 중 경로가 끝나는 점(경로 `polyline`의 마지막 점, 없으면 `goal`; P1-11)에 가장 가까운 점에서 차로를 끝냅니다(`route_end`). 게임 경로는 마지막 node가 goal이라 둘이 같고, SD 경로는 목적지에 가장 가까운 도로 위 점이라 `--to`에서 50 m까지(회사는 그보다 더) 떨어질 수 있습니다. 예전에는 goal에서 재어 20 m를 넘으면 차로가 경로 끝을 지나 계속 갔습니다(대량 시험 391개 중 37개, goal에서 20.5–49.8 m, 중앙값 32.9 m; 아래 "지도 전체 대량 시험"). 그 점이 경로 끝에서 20 m보다 멀거나, 차로가 그 item에서 시작해 goal이 시작점(1 m 안)이나 뒤에 있으면(목적지를 지난 뒤) 끝내지 않고 기본 규칙으로 계속합니다. `goal`이 없는 파일에는 적용하지 않습니다. 예전에는 경로가 끝난 뒤에도 기본 규칙으로 1 km를 채웠습니다. 판단 계층의 목적지 정지(`destination_stop.hpp`)는 `distance_limit`이 아닌 끝을 이어지지 않는 차로로 보므로 그 끝점에서 섭니다.
- `--route`가 없으면 경로 event가 없을 뿐 다른 출력은 `--route` 없는 실행과 같습니다(아래 검증. 2026-12-01 차로 번호 필드는 둘 다에 붙음).

| 옵션 | 기본값 | 설명 |
|---|---|---|
| `--route` | — | follow·한 번 실행: 이 경로 파일의 출구를 prefab에서 고름 |
| `--plan-route` | — | 경로를 계획해 `--out` 옆 `.route.json`을 쓰고 끝냄(값 없음). 시작 `--from x,y,heading_deg` 또는 `--snapshot`/파이프, 목적지 `--to x,y`·`--job company,city`·작업 목적지 |
| `--enrich-route` | — | 경로 파일을 SD 지도로 채움(위) |
| `--sdmap-cache` | 빌드 폴더 `sdmap-cache.bin` | 캐시 파일 |
| `--sdmap-step-m` | 10 | 폴리라인 간격(0.5–100 m, 키에 포함) |
| `--sdmap-build` | — | 캐시를 강제로 다시 만듦(값 없음) |
| `--route-selftest` | — | 캐시·탐색 자체 점검(값 없음, 실패 시 종료 코드 1) |
| `--route-bench <n>` | — | 거리 구간별 n개 무작위 경로 탐색 시간 |
| `--route-compare <포즈 jsonl>` | — | 기록 주행의 첫·끝 포즈로 경로를 계획하고 주행 위치와 비교(`--out`에 경로 저장) |

### 이어진 prefab 너머의 경로 차로 (P1-6, 2026-12-01)

둘째 주행(2026-12-01 02:31, 1.62.3.3 독일 고속도로)에서 경로 출구를 놓친 원인을 고친 것입니다. 차로가 늘어나는 prefab(`mod_ger_27` `4cd14de44666808c`, `ger_hw2-hw2_exit_mirrored_tmpl`, 2차로 → 3차로) 뒤 32 m 도로를 지나면 바로 분기 prefab(`mod_ger_17` `4cd14de4d0a68081`, `ger_hw2_exit_joint_mirrored_tmpl`)이고, 경로 출구(node 2, 램프 `ger2`)는 새로 생긴 오른쪽 차로(진입 순위 2)에서만 닿습니다. 감속 차로는 두 prefab에 걸친 약 130 m뿐이라 차선 변경으로는 잡을 수 없습니다. walker는 `mod_ger_27`에서 오른쪽 차로(순위 1)의 두 길 중 차로 순위를 유지하는 곡선 [3,1]을 골랐고, 새 차로로 가는 [3,2,4]를 고르지 않았습니다. 그래서 분기 prefab에서 `route_lane_mismatch`(`lanes_ok` [2], `lane` 1)만 냈고, 판단 계층은 아직 없는 오른쪽 차로(합쳐져 끝나는 진입 차로)로 옮기려 했습니다.

**walker의 규칙**(`RouteAhead.cs`, `--route`가 있을 때만)

- 경로 위 prefab에서 경로 출구로 가는 길마다, 그 길이 나가는 차로를 walker 자신의 규칙으로 앞으로 따라가 봅니다(앞보기). 도로는 0.5 m 안에서 시작하는 차로, 없으면 같은 순위 6 m 안(꺾임 15° 안)입니다. 경로 위 prefab은 walker가 고를 진입 곡선(가장 가까운 곡선, 출구에 닿는 곡선 먼저, 4.6 m·15° 안)과 그 곡선에서 경로 출구로 가는 길 전부입니다. 곡선 없는 prefab은 같은 횡 위치로 건넙니다.
- 앞보기의 답은 그 차로가 진입 곡선이 경로 출구에 닿지 않는 경로 prefab(walker가 `route_lane_mismatch`를 낼 곳)을 만나기 전에 지나는 prefab 수입니다. 중간 prefab에서는 가장 멀리 가는 길로 셉니다. 모든 차로가 같은 경로 item을 지나므로 이 수로 차로끼리 비교합니다. 그런 prefab을 만나지 않으면 끝까지 간 것으로 봅니다.
- 범위는 prefab 출구에서 차로 길이 1.5 km(판단 계층의 경로 범위 `route_range_m`와 같음), prefab 16개까지입니다. 경로 밖 prefab이나 경로 끝, 차로가 끝나거나 꺾이는 곳, 페리, 차로 모델이 없는 도로에서도 앞보기를 멈춥니다(놓친 것이 아님).
- 고르는 순서: 경로 출구로 가는 길 중 예전 순서(차로 순위 변화가 작은 것, 그다음 짧은 것)의 첫 길이 가장 멀리 가면 그대로입니다. 다른 길이 더 멀리 가면 가장 멀리 가는 길 중 예전 순서의 첫 길을 고릅니다. stderr에 `route ahead: curves [..] lead into a lane that misses the route's exit at prefab .. m on: curves [..] instead`가 남고, prefab 줄의 규칙 이름은 `route_ahead`입니다. 길이 하나뿐이거나 모두 같은 곳까지 가면 예전과 같습니다.
- 이 차로의 길이 모두 같은 진입 node의 다른 차로보다 먼저 경로를 놓치면, 이 prefab 시작점에 `route_lane_mismatch`(`lanes_ok`: 가장 멀리 가는 진입 차로, `lane`: 지금 차로)를 미리 냅니다(stderr `route ahead: lane rank .. misses ..`). 판단 계층이 차로가 늘어나기 전에, 늘어난 차로로 이어지는 차로로 옮기게 하는 것입니다. 형식은 예전 event와 같고, 뒤 분기 prefab의 event도 그대로 남습니다. 모든 차로가 같은 곳에서 놓치면 내지 않습니다.
- 이 prefab의 경로 출구에서 지금 차로 바로 옆 차로(순위 차 1)가 가장 멀리 가는 진입 차로만큼 경로를 따라가면 미리 내지 않습니다(2026-12-10, stderr `route ahead: ... the lane beside it past the route's exit K gets as far as lanes [..]`). 이 prefab을 지난 뒤 차선 변경 한 번으로 닿으므로, 지금 차로가 실제로 경로에서 갈라지는 뒤 prefab이 `leave_s`와 함께 냅니다. 회전교차로 안쪽 원 차로가 그 예입니다. ✔ 02:36 주행 03:13:29(`FollowCheck` `drive-20261210-0236.json`): 안쪽 차로가 원 prefab 여섯 개마다 `lanes_ok` [1], `lane` 0을 내서 판단 계층의 경로 마감이 25 m 앞 원 prefab이었으나, 이제는 실제 출구 `55b1418e90a70000`의 event 하나(`leave_s` 입구에서 11.7 m)뿐이고 03:13:31의 마감은 153 m 앞입니다.
- 한 점에 `route_turn`과 미리 낸 `route_lane_mismatch`가 함께 올 수 있어, 차로 파일은 한 점의 경로 event를 여럿 담습니다(예전에는 하나만 남았음).
- 앞보기가 아직 읽지 않은 sector의 item에 닿으면 그 주변 1.5 km를 읽고 그 prefab을 다시 계산합니다(prefab마다 한 번, 두 번째부터는 읽지 않은 곳에서 멈춤). follow는 트럭 주변 3×3 sector(4 km)를 미리 읽어 두므로, 차로 파일 끝(트럭 앞 약 1 km)에서 1.5 km를 더 봐도 보통 이미 읽혀 있습니다.
- 바뀐 길은 지도 곡선 그대로입니다. `mod_ger_27`의 곡선 2·4는 약 57 m에 4.5 m를 옮기며 곡률이 최대 약 0.01 1/m(반경 약 100 m)입니다. 분기 prefab의 램프 곡선(−17.2°)과 비슷한 값이고, 판단 계층의 곡선 속도 제한(`curve_speed.hpp`)이 이 곡률로 속도를 낮출 것으로 봅니다(△ 게임에서 확인하지 않음).

**경로 파일의 `lanes_ok`**(`RoutePlanner.RouteLanes`: `--plan-route`, `--enrich-route`, `--export-lane-graph --route`)

- 같은 앞보기를 SD 지도로 합니다(`After`, 형식 6 캐시의 prefab 출구 곡선 사용). prefab 항목은 경로 출구에 닿는 진입 곡선 중 가장 멀리 가는 곡선의 순위, 그 앞 도로는 그 곡선으로 이어지는 차로입니다. 모든 곡선이 같은 곳까지 가면 예전 규칙(다음 prefab만)과 같습니다. 앞 도로에서 그 곡선으로 이어지는 차로가 하나도 없어도 예전 규칙입니다.
- 도로끼리는 예전처럼 다음 도로의 `lanes_ok`를 이어 받습니다. 다만 앞보기로 좁혀진 값은 다른 곡선이 놓치는 prefab 앞 1.5 km 안에서 끝나는 도로까지만 이어 받고, 그보다 앞의 도로는 예전 값입니다. 고속도로에서 다음 prefab까지 몇 km의 도로가 통째로 좁혀지지 않게 하려는 것입니다(처음 구현에서는 30.8 km 경로의 3.9–6.8 km 도로 12개까지 [2]로 좁혀졌음).
- SD 지도에는 곡선 없는 prefab 너머의 차로가 없어 앞보기를 거기서 멈춥니다(walker는 건너 봄).
- 차로 그래프(`--export-lane-graph --route`)의 도로 `on_route`도 이 `lanes_ok`를 따르므로, 차로가 늘어나는 prefab 앞 도로에서 좁아집니다(아래 검증).

**검증**(✔ 2026-12-01, 게임 없이 설치 지도와 저장 파일로; 수정 전 빌드는 커밋 4abed52의 provider, 둘 다 별도 출력 폴더)

- **둘째 주행 재현.** 주행 로그 폴더의 경로 파일(`logs/20261201-023018/follow-lane.route.json`)은 출구를 놓친 뒤 게임이 다시 계산한 revision 4(램프에서 시작)라 이 구간이 없습니다. 그래서 같은 날 01:27(P1-5 확인) 실행 중인 게임에서 읽은 게임 GPS 경로를 썼습니다. 목적지(3526.1, 19469.5)와 prefab 31개가 주행 로그의 `route: ... revision 1, 31 prefabs`와 같고, 분기 prefab의 출구가 램프 node(`4cd14de8cce671c2`)입니다. SD 구간과 revision 4를 이어 붙인 게임 형식 경로로도 결과가 같았습니다.
  - 한 번 실행 `--from 4454.22,17603.23,172.01`(02:30:41의 트럭 위치, 가운데 차로) 2.5 km: 수정 전은 `mod_ger_27`에서 곡선 [3,1](순위 1→1), s 960.8에 `route_lane_mismatch`(`4cd14de4d0a68081`, `lanes_ok` [2], `lane` 1)를 내고 본선으로 갑니다. 수정 후는 [3,2,4](순위 1→2, 곡선 4의 `RightBlinker` s 909.5–929.1), s 929.1에 `lanes` 2/3, 분기 prefab에서 곡선 [1,2](−17.2°, 순위 2→0)로 램프에 들어가 경로대로 `ch_4201b`, `at_2o002`(`route_turn` s 1254.1)로 갑니다. mismatch는 없습니다. 점은 s 872.2(`mod_ger_27`의 곡선 2 시작)까지 같습니다.
  - 02:31:11 위치의 오른쪽 차로, 02:31:19 `mod_ger_20` 안에서 시작한 경우도 같은 램프로 갑니다.
  - 같은 위치의 왼쪽 차로(4.5 m 왼쪽): 점은 같고 `route_lane_mismatch`가 둘 더 나옵니다. `mod_ger_20` `4cd14de4a926809a`(s 179.7)와 `mod_ger_27`(s 194.7)이고 둘 다 `lanes_ok` [1], `lane` 0입니다. 예전에는 분기 prefab의 `lanes_ok` [2], `lane` 0(s 285.6)뿐이었습니다.
  - follow 재생(`--follow --snapshot -`, 주행 기록의 ego 위치를 0.5 s마다, 02:30:31–02:31:30): 수정 후에는 02:30:48.9의 연장(트럭은 분기 704 m 전)부터 차로 파일이 감속 차로와 램프를 지납니다(분기 prefab 램프 곡선 끝과 0.00 m). 수정 전 같은 revision은 본선 곡선 끝과 0.00 m였고 s 1194에 mismatch가 있었습니다. 실제 트럭은 본선에 남았으므로 재생에서는 02:31:21.6에 차로 파일을 벗어나 다시 시작했습니다.
- **1.61 예(위 7,957 m, `2f99e818068740a7`).** 1.62.3.3에서도 같은 모양입니다. 105 m prefab `2f99e8185cc740b9`에서 차로가 늘고 15 m prefab `2f99e818d48740a5`를 지나 분기 `fr_hw2_exit_joint_mirrored_tmpl`입니다. 예전 SD 경로 파일이 남아 있지 않아 그 분기의 출구 node `2f99e8181e07c1d5`로 나가는 SD 경로(730 m)를 다시 만들었습니다. 오른쪽 차로는 `2f99e8185cc740b9`에서 [5,8] 대신 [5,7]로 새 차로에 들어가 출구로 나갑니다(수정 전: s 231.0 mismatch, `lanes_ok` [2], `lane` 1). 왼쪽 차로는 `2f99e8185cc740b9`(s 110.3, `lanes_ok` [1])와 `2f99e818d48740a5`(s 215.3, `lanes_ok` [2])에 미리 낸 mismatch가 붙습니다. 경로 파일 `lanes_ok`는 앞 prefab·도로·`2f99e8185cc740b9`가 [0,1] → [1], `2f99e818d48740a5`가 [0,1,2] → [2]입니다.
- **같은 모양의 다른 곳.** 둘째 주행 출발점에서 목적지까지의 SD 경로(7.5 km)의 2.9 km(`4cd14de479664528` → 103 m 도로 → `4cd14de44fa64505`)에서는 새 차로로 가는 길도 합류 뒤 640 m에서 차선 변경이 필요한 출구(`4cd14de400666cb5`)를 놓칩니다. 그래도 본선 길(103 m 뒤에 놓침)보다 멀리 가므로 새 차로를 고르고, 합류 뒤 prefab(`4cd14de43be64502`)에서 `lanes_ok` [0,1], `lane` 3을 냅니다. 30.8 km 독일 고속도로 경로(`snap-a`, 위 차로 그래프 절의 띠)의 8.5 km 감속 차로(`49ce0de48d4f0cdc` → `49ce0de48c4f0d0e`)도 같은 경우였습니다. 이제 그 출구로 나가 경로를 따라가다 15.7 km의 다른 출구(325 m 나란한 감속 차로, 차선 변경 몫)에서 본선에 남아 막다른 길로 끝납니다. 예전에는 8.9 km에서 경로를 벗어나 본선으로 30 km를 갔습니다. 8.4 km까지의 차로 파일은 바이트 단위로 같았습니다.
- **시내.** 게임 경로 앞부분(2차로 시내 도로, 1.4 km 뒤 좌회전 `4cd14de4a96693a6`은 왼쪽 차로만): 오른쪽 차로에 신호 교차로 5곳(좌회전 194–1,138 m 앞)에서 `lanes_ok` [0]의 mismatch가 미리 붙고 점은 같습니다. 왼쪽 차로는 바이트 단위로 같았습니다.
- **바뀌지 않은 것.** `--route` 없는 한 번 실행 5개(`snap-a`, `snap-e`, `snap-f`, `snap-fr-hw`, 둘째 주행 출발점)와, 경로가 있어도 이 경우가 없는 6개(시내 2.9 km SD 경로, 독일 신호 교차로 3 km, 프랑스 톨게이트 두 방향, 게임 경로 앞부분 짧은 구간, 같은 경로의 왼쪽 차로 3 km)의 차로 파일이 수정 전과 바이트 단위로 같았습니다. `--junction-selftest`는 차로 파일 35개가 모두 바이트 단위로 같고 출력도 같았습니다(실패 0). `--game-route-selftest` 모두 통과(17항목).
- **경로 파일.** 보강·계획한 경로 8개에서 바뀐 칸은 `lanes_ok`뿐이었습니다(item, 폴리라인, 예상 시간 같음). 둘째 주행 게임 경로는 106개 중 37개, 30.8 km 고속도로 경로는 306개 중 77개(14구간, 가장 긴 구간 1.6 km), 시내 2.9 km 경로(42개)는 0개가 바뀌었습니다. `--route-selftest`는 12항목이 모두 통과했습니다. 새 항목 "lanes_ok through chained prefabs only narrow the next prefab's lanes"는 무작위 경로의 prefab 직전 도로 365개 중 77개가 좁혀지고, 넓어지거나 비게 된 도로는 0개였습니다. 나머지 항목은 수정 전 빌드(형식 5)와 출력이 같았습니다.
- **차로 그래프.** 둘째 주행 구간 띠(item 47개, 차로 164개)의 `on_route`가 80 → 76개였습니다(차로가 늘어나는 prefab 앞 도로의 왼쪽 차로). `research/lane_graph_check.py`는 두 빌드 모두 통과했습니다.
- **시간.** 한 번 실행 시간은 지도 열기가 대부분이라 차이가 보이지 않았습니다(시내 3 km 5.6 → 4.8 s, 고속도로 8.4 km 8.2 → 9.4 s, 한 번씩 잰 값). follow 재생에서 한 주기가 1.44 s 걸린 적이 있는데, 앞보기가 배경에서 열리던 지도를 기다린 것입니다(재생은 실시간보다 빨라 시작 직후 배경 열기가 아직 끝나지 않았음). 실시간 follow에서는 시작 2 s 안에 끝나는 열기라(둘째 주행 로그 02:30:29) 해당하지 않는다고 봅니다.
- △ 게임에서 이 선택으로 실제로 출구를 나가는 것은 아직 확인하지 않았습니다.

### 셋째 주행의 경로 추종 실패 (P1-7, 2026-12-01)

셋째 주행(2026-12-01 11:08–11:24, 발트 지역 시내·고속도로, `logs/20261201-110751`, 기록 `20261201-110804-0631f3b5`)에서 차로 파일이 게임 GPS 경로를 벗어난 곳과 원인입니다. 기록의 트럭 위치, `/ets2/drive/lane`, AI 차량(`/ets2/ground_truth/traffic`), `follow.log`, 남은 경로 revision 17을 맞대어 찾았습니다. `follow.log`의 prefab 줄에는 옆 차로 시도(2 s마다, 상태 줄 없이 stderr만 남김)도 섞여 있어, 따라가는 차로는 상태 줄의 `path_id`와 `/ets2/drive/lane`으로 가렸습니다(예: 11:20:52의 `40c8c804b40f1bc0 ... through 1`은 옆 차로 시도였고, 따라가는 차로는 경로대로 우회전했음).

**플레이어에게 막힌 길.** 지도에는 플레이어만 막는 건물 item이 있습니다. TruckLib `Buildings`의 `Name`이 `/def/world/building_scheme*.sii`에서 `player_limiter: true`인 scheme입니다. 1.62.3.3에서는 `scheme18` "dead end", `scheme29` "invisible wall", `scheme30` "direction blocker" 셋입니다. 도로·prefab·node의 플래그(`AiVehicles`, `GpsAvoid`, `Secret`, node의 `PlayerVehicleTypeChange` 등)는 이 길들에서 다른 길과 같았습니다. AI 차량은 이 건물을 지나가고, 플레이어 트럭은 부딪힙니다. 게임 GPS도 이 길로 경로를 내지 않습니다(아래 회전교차로에서 남은 두 출구가 모두 막혀 GPS가 U턴 경로를 냄).

| 시각 | 곳 | 경로가 요구한 것 | walker가 고른 것과 근거 | 원인 |
|---|---|---|---|---|
| 11:10:44–46 | `4ba140c5a670001`(`fr_r2_x_r1_narrow_tmpl`, (-30253, -35558)), 남쪽에서 진입 | node 1(서쪽, `4c366cc29570000`)로 좌회전(revision 2, `route_lane_mismatch` `lanes_ok` []) | `through 2`(북쪽 직진) → 3 prefab 뒤 `road_end` | 좌회전 곡선이 소형차 전용 `[52,27]`뿐이라 walker 경로에 없었음. 북쪽 출구는 "dead end"(`65d3d8a0f8b0002`)와 "invisible wall"(`6b03aed6bf30001`)로 막혀 있음. 운전자가 좌회전 신호를 켜고 직접 돌았음. AI 승용차는 같은 좌회전을, 다른 AI는 북쪽 출구를 썼음 |
| 11:21:41–11:22:20 | 작은 회전교차로 `40c8c804960f1f8b`(`fr_r1_x_r1_sw_round_narrow_tmpl`, (-24350, -24182)), 북쪽에서 진입 | revision 15(11:21:44 씀): 이 prefab 안에서 U턴해 서쪽 목적지로 | `through 3`(남쪽 출구) → 트럭이 남쪽 출구의 "direction blocker"(`40f8ca84354f0000`)에 11:22:17.8 3.3 m/s에서 0.4 s만에 멈춤(충돌), 후진 | ① revision 14(11:21:41 읽음)에는 이 동쪽 방향 prefab들이 없어 기본 규칙. ② revision 15를 11:21:53에 읽었지만 이미 낸 차로에는 반영하지 않음. ③ 게임 경로 읽기가 U턴을 앞 prefab `60cf1f71`로 적었던 것으로 봄(아래). 남쪽·남서쪽 출구는 "invisible wall"+"direction blocker"로 막혀 있음. AI 차량 11대가 같은 시간에 남쪽 출구 도로를 지났음 |
| 11:22:34–11:24:39 | 회전교차로 `40c8c8040dcf20a0` 외 6조각((-24095, -24030)) | revision 16(11:22:38 씀)·17(11:23:44 씀): 회전교차로를 돌아 `40c8c8048c8f1bde`의 출구 2로 나가 서쪽 목적지로 | 차로 `path 32`(revision 15로 만듦, 회전교차로가 경로에 없음): 진입 `smallest_turn`, 조각마다 `split`/`through`로 고리를 돌아 `loop`(466 m). 트럭이 두 바퀴 돌고 차로 끝에서 두 번 섬(11:23:53, 11:24:39) | revision 16은 읽히지도 않았고(그 뒤 prefab을 지나는 walk가 없었음), revision 17은 옆 차로 시도에서 읽혔지만 `loop`로 끝난 차로는 다시 걷지 않음. 트럭이 늘 그 차로 위(고리 전체를 덮음)라 재시작도 없었음 |
| 11:22:30 | 목적지 근처(도로 `40c8c804f04f19b6`) | revision 15의 끝(goal (-24414, -23781)) | `path 30`이 경로 끝 뒤로 기본 규칙으로 1 km를 이어 감 | 경로 끝에서 차로를 끝내는 규칙이 없었음. 판단 계층의 목적지 정지(11:22:31)는 차로가 바뀌며 취소됨 |

- 11:20:44–54 `40c8c804b40f1bc0`의 우회전(진입로 `40c8c804d14f1eb0`)은 차로가 revision 4대로 돌았고, 막는 건물도 없었습니다(AI도 그리로 감). 운전자가 회전 중 브레이크를 밟고 후진했고, 11:21:22–41에 게임이 경로를 9번 다시 계산했습니다(목적지를 바꾼 것으로 봄). 경로 이탈이 아닙니다.
- 11:08:58부터 11:15:53까지 게임 경로가 다시 쓰이지 않았습니다. 게임 경로 읽기는 매 주기 route task의 포인터·배열·크기를 보고 바뀌면 다시 씁니다. 그 사이 트럭은 계속 revision 2 위에 있었습니다(walker가 그 경로의 prefab을 계속 찾았고, 경로를 벗어난 곳은 운전자가 경로대로 돈 `4ba140c5a670001`과 차선 변경뿐). 11:15:53·11:16:08의 revision 3·4는 일시정지 중 트럭이 12 km 떨어진 곳으로 옮겨진 뒤의 경로입니다. 읽기를 놓친 근거는 없습니다. △ 게임이 같은 배열·같은 크기로 경로를 고쳐 쓰면 이 검사로는 모릅니다.
- revision 15의 U턴 추정 근거: 그때 prefab 키가 13개였습니다. revision 17의 서쪽 부분에 트럭 위치에서 동쪽으로 가는 `70cf1f09`·`60cf1f71`을 붙이면, U턴 prefab을 따로 세면 14개, 예전 읽기처럼 `60cf1f71`로 적어 서쪽 방향 `60cf1f71`과 키가 겹치면 13개입니다. node 수도 29개(이 재구성 30개)로 거의 맞습니다. 이 회전교차로의 남쪽·남서쪽 출구가 막혀 있어 서쪽으로 돌아가는 길은 U턴뿐이었습니다. 11:21:53 walk가 `70cf1f09`·`60cf1f71`에서 `route`를 고르고 `960f1f8b`에서 경로를 찾지 못한 것도 이와 맞습니다.

**고친 것**(위 "연결 규칙" 6, "`--route`"의 새 revision·두 번 지나는 prefab·보통 곡선으로 못 가는 출구·경로 끝, "게임 GPS 경로"의 prefab 항목·기록): 막힌 길 제외와 그 앞에서 끝내기(`PlayerLimiters.cs`), 소형차 전용 곡선·U턴으로 경로 출구 가기, 새 revision에서 차로 다시 만들기, 경로 끝에서 끝내기, U턴 prefab 읽기, revision 기록.

**검증**(✔ 2026-12-01, 게임 없이 설치 지도로; 수정 전 빌드는 HEAD f310540의 provider, 둘 다 별도 출력·obj 폴더)

- **잃어버린 revision 대신 쓴 것.** revision 2·4: `follow.log`에서 walker가 그 revision으로 `route K`를 고른 prefab(진입 node는 기록된 진입점에서 9.5 m 안의 node, 출구는 서술자 node K)과 revision 2의 `route_lane_mismatch`가 적은 `4ba140c5a670001`의 출구로 만든 부분 경로(prefab 28개·8개, goal 없음). revision 14: 동쪽 방향 prefab이 하나도 없었으므로 `unavailable` 파일. revision 15: revision 17의 서쪽 부분(`60cf1f71`부터 goal까지)에 트럭이 서 있던 곳에서 `960f1f8b`까지 동쪽 방향과 그 안의 U턴을 붙임(item 29개·node 30개; 기록은 node 29개). U턴을 옛 읽기처럼 `60cf1f71`로 적은 것도 따로 만듦(walker가 읽으면 prefab 13개로, 기록의 `revision 15, 13 prefabs`와 같음; 바르게 적은 것은 14개). revision 16: revision 17에 `960f1f8b` 동쪽 출구에서 회전교차로 입구(`0dcf20a0`의 node 2)까지를 붙임(item 52개·node 53개; 기록은 node 52개). 재생은 기록의 ego 위치를 0.5 s마다 `--follow --snapshot -`로 넣고, 경로 파일은 실제로 쓰인 시각(11:08:44, 11:16:08, 11:21:41, 11:21:44.1, 11:22:38, 11:23:44.7)에 바꿨습니다.
- **시내 출발(11:08:50–11:11:30).** 수정 전: 첫 차로(11:08:57.7)가 `4ba140c5a670001`에서 `through 2`로 북쪽 막힌 출구를 지나 1,360 m에서 `road_end`, 경로 출구 선택 7번. 수정 후: 곡선 `[16,33,52,27,4,15]`로 좌회전(`route_turn`), 경로대로 고속도로 쪽 1,400 m `distance_limit`, 경로 출구 선택 15번. 트럭이 아직 직진 중이던 11:10:47.0에 트럭 위치에서 다시 만든 차로는 북쪽 곡선뿐이라 25 m 앞 invisible wall에서 `player_blocked`로 끝났습니다. 그 뒤(11:10:48부터)는 두 빌드가 같습니다.
- **작은 회전교차로(11:20:30–11:24:45).** 수정 전: 11:21:41.8 차로가 남쪽 출구로 `road_end` 489 m(트럭이 실제로 부딪힌 길). revision 15를 받아도 그대로. 수정 후: 11:21:41.8 차로는 막힌 남쪽·남서쪽을 빼고 동쪽 출구(`through_closed`), 11:21:44.3 revision 15를 받자 `960f1f8b` 안 U턴(곡선 13개, `junction` `turn_deg` 180)으로 서쪽 목적지 쪽 1,000 m. 11:22:30.6 차로는 목적지에서 `route_end`(823 m, goal에서 2.2 m). 옛 읽기 형식의 revision 15로는 차로가 바뀌지 않고 동쪽 출구로 갑니다(U턴은 못 하지만 막힌 출구로 가지 않음). 트럭이 실제로 남쪽 출구로 들어간 11:22:16.4에 그 자리에서 다시 만든 차로는 9 m 앞 direction blocker에서 `player_blocked`로 끝났습니다.
- **회전교차로(11:22:35–11:24:45).** 수정 전: `loop` 466 m 차로가 끝까지 남음(revision 16·17 반영 없음), 실제 주행과 같음. 수정 후: 11:22:38.3 revision 16을 받아 `the lane ahead changes (11.9 m off at 432 m ...; loop 449 m -> distance_limit 1000 m)`로 새 차로, `40c8c8048c8f1bde`에서 출구 2(`route_turn` s 409)로 나가 서쪽으로. 트럭이 실제로는 계속 돌아 11:23:44.0에 다시 시작한 차로도 다음 바퀴의 `8c8f1bde`에서 나갑니다. revision 17(11:23:45.0)에는 `the lane ahead stays (995 m, distance_limit)`.
- **비교 경로 23개**(한 번 실행, P1-6의 `cases-all.txt`): 14개가 바이트 단위로 같았습니다. 다른 9개는 모두 이번 변경입니다. `route_end` 4개(`fr161-l` 651 m·`fr161-r` 665 m, 경로 goal에서 15.0·12.0 m; `toll` 347 m, 2.8 m; `junction`은 점이 같고 끝 이유만 `distance_limit` → `route_end`, goal에서 0.0 m). 막힌 출구 5개: `city`(SD 경로가 `57be5087aeb0000`의 출구 2로 감. 그 출구는 "dead end" `677d4e9592b0001`로 막혀 116 m에서 `player_blocked`. SD 경로 탐색은 막힌 길을 모름), `mw`(14.8 km의 `3ab0d904a18a0289` 출구 2가 "dead end"로 막혀 14,755 m에서 끝남; 수정 전은 그 뒤 막다른 길 15,694 m `road_end`), `game2`·`rev1-early-1`(독일 시내의 막다른 옆길 입구 "dead end"를 피해 다른 출구로, AI 전용 옆길 `ger9` 입구의 direction blocker에서 끝남), `rev1-early-0`(점은 같음. `ch_2y00k 4cd14de4a96693a6`의 직진 출구가 "dead end"로 막혀 기본 규칙도 경로 출구를 골라 `route_turn` 1개가 빠짐; `route_turn`을 읽는 노드는 없음). 높이 확인을 넣기 전에는 `mw`·`mw-nr`이 1.3 km에서 끝났습니다(고속도로 다리 아래 도로의 invisible wall, 높이 차 10.5 m). 지금 `mw-nr`은 바이트 단위로 같습니다.
- **자체 점검.** `--game-route-selftest` 27항목 모두 통과(수정 전 17항목; prefab 항목 3, U턴 4, 기록 3 추가). `--route-selftest`(형식 6 캐시 사본) 12항목 통과, 캐시 경로 줄 말고 출력이 같음. `--junction-selftest` 실패 0(두 빌드), 차로 파일 35개 중 25개가 같고 10개는 막힌 출구로 달라짐(대부분 수정 전 차로가 막다른 길 `road_end`로 끝나던 곳). `--sign-selftest` 통과, 주행 위치 차로 4개는 같고 정지·양보 교차로 표본 차로만 막힌 출구로 달라짐(교차로 34 → 46개 검사).
- **첫·둘째 주행 follow 재생.** 둘째 주행(경로 `drive2-game.route.json`): 02:30:31–02:31:30 차로 갱신 4개, 전체 252주기 갱신 7개가 모두 같았습니다. 첫 주행(경로 없음, 750주기): 갱신 22개 중 15개가 같고, 7개는 독일 시내 막다른 옆길 입구의 "dead end"(`ch_2y00k 4cd14de4a96693a6` 출구 3 등) 때문에 달라졌습니다. 7개 모두 트럭이 실제로 간 길과 맞는 앞부분 길이는 두 빌드가 같거나 3 m 안이었습니다(달라진 곳은 트럭이 그 차로를 떠난 뒤).

### 검토 뒤 고친 것 (P1-7, 2026-12-01 저녁)

지도 전체 통계는 `--limiter-stats`(위 옵션 표, 약 6분)로 냈습니다. building 항목 530,426개, 1.62.3.3, 지도 DLC 3개입니다.

- **DLC guard와 충돌.** 막는 건물은 모두 36,066개입니다. `scheme18` "dead end" 5,737개(충돌 꺼짐 1개, `dlc_fr.scs`), `scheme29` "invisible wall" 29,183개, `scheme30` "direction blocker" 1,146개이고, **DLC guard가 0이 아닌 것은 하나도 없었습니다**(지도 archive 넷 모두). guard 값과 DLC의 대응은 TruckLib `Lookup.DlcGuard`(1 East, 2 Scandinavia, 3 France, …)에만 있고, guard가 있을 때 보이는지 없을 때 보이는지는 TruckLib에도 정의 파일(`/def`)에도 적혀 있지 않습니다. 그래서 충돌이 꺼진 것과 guard가 있는 것은 넣지 않습니다(`PlayerLimiters.Keep`). 이 설치에서는 충돌 꺼진 1개만 빠집니다.
- **direction blocker의 방향.** 주행 차로를 건너는 1,094개를, 건너는 차로가 건물의 node → forward node 방향의 왼쪽으로 가는지 오른쪽으로 가는지로 나눴습니다. prefab 곡선만 건너는 것은 왼쪽 510·오른쪽 475·둘 다 72개, 일방통행 도로만 건너는 것은 왼쪽 11·오른쪽 6·둘 다 1개, 양방향 도로는 오른쪽 2·둘 다 4개입니다. 셋째 주행의 표본은 막힌 길로 나가는 곡선이 왼쪽(트럭이 부딪힌 `40f8ca84354f0000`), 들어오는 곡선이 오른쪽이었습니다. 독일 시내 두 곳(`4cd14de40126c151`, `4cd14de42166a784`)은 나가는 곡선이 오른쪽이었습니다. 놓인 방향으로는 막는 쪽을 정할 수 없어 양방향으로 둡니다. 일방통행 도로만 건너는 18개 중 15개는 UI 지도에 없는 도로이고, UI 지도에 있는 도로를 건너는 것은 5개(벽 가운데 기준 `template20` 두 곳 (-22509, -37508)·(-22997, -37542), `template19` (-46612, -18394), 양방향 도로의 한 차로만 건너는 (29615, -27440)·(10213, -20810))입니다. 이 5곳이 역주행만 막는 것이라면 walker는 합법 방향 차로도 거기서 끝냅니다 △.
- **출구 뒤 15 m.** 처음 검사는 prefab 끝에서 출구 방향 직선 15 m였습니다. 이제 출구 node에 이어진 도로 차로(또는 다음 prefab의 진입 곡선)를 15 m 따라가고, 짧으면 그 뒤 item까지 갑니다(6 m짜리 도로 끝 조각 뒤에 벽이 있는 곳이 있음). 출구 뒤에 item이 없으면 직선입니다. 지도 전체 prefab 출구 102,497개 중 닫히는 출구는 직선 14,038개, 차로를 따라 14,024개입니다. 직선으로만 닫히는 출구 48개 중 38개는 차로를 30 m 따라가도 벽이 없어(예: `4cf1ee9d8e80001` 출구 1, 출구 뒤 도로가 바로 꺾이고 그 바깥에 invisible wall) 직선 검사의 오탐입니다. 나머지 10개는 벽이 차로로 15 m 근처에 있는 곳입니다. 차로를 따라야만 닫히는 출구는 34개입니다. 따라가는 길이를 30·60 m로 하면 14,694·16,478개가 닫힙니다(다른 갈래의 벽까지 세게 되어 15 m로 둠).
- **트럭을 막는 교통 규칙.** 막히지 않은 경로 중에서 곡선 교통 규칙이 트럭을 막는 경로(`toll_small`, `no_trucks`, `escort_only`, `buses_only`, `rail_tram`)는 다른 경로가 있으면 고르지 않습니다(기본 규칙과 경로 출구 모두). 비교 경로 23개와 재생에서는 바뀐 곳이 없었습니다.
- **배경에서 만들기.** 막는 건물 색인을 배경 지도 열기(`Prefetch`)에서 지도·item 색인과 함께 만듭니다. 셋째 주행 재생(11:20:30–11:24:45)에서 배경 열기 두 번의 색인이 42·25 ms였고, 그 지도로 바꾼 주기는 164.8 → 125.3 ms, 63.2 → 42.1 ms였습니다(그 주기는 경로 revision으로 차로를 다시 만든 주기이기도 함).
- **SD 지도와 차로 그래프.** 위 "캐시(SD 지도)"의 형식 7, "차로 그래프 내보내기"의 `player_blocked` 칸과 U턴 item.
- **다른 막는 것 찾기.** 충돌이 켜진 다른 building scheme 중 주행 차로를 가로지르는 것은 412종입니다. 대부분 배수구 격자·타이어 자국·노면 균열·전선처럼 막지 않는 것입니다. 막을 수 있는 이름인 것(`red_white barrier` 26개 항목, `crash barrier france` 18, `conc_barrier_01` 14, `barrier work red grey 01 fr` 12, `concrete barrier` 10 등)은 대부분 UI 지도에 없는 도로나 prefab 곡선 위입니다. player_limiter가 아니고 AI와 같은 조건이라 넣지 않았습니다. "event wall"(`mod_scene_15`, `/model/wall/invisible_low.pmd`, player_limiter 없음)은 정적 지도에서 차로를 가로지르는 것이 없었습니다.
- **다시 돌린 확인**(검토 뒤 빌드): 비교 경로 23개는 HEAD 기준 14개 같고 9개가 위와 같은 의도한 변경이며, 첫 수정 빌드와는 23개 모두 바이트 단위로 같습니다. 자체 점검 넷 통과(`--game-route-selftest` 27항목; `--route-selftest` 형식 7 캐시 12항목, HEAD와 출력이 같음; `--junction-selftest` 실패 0; `--sign-selftest` 통과, 둘 다 첫 수정과 같은 출력). 셋째 주행 세 곳과 첫·둘째 주행 재생은 첫 수정 빌드와 같습니다(구간 B 갱신 9개, 첫 주행 22개, 둘째 주행 7개 모두 같음).

### 한계 (P1-7)

- 막는 건물은 양방향을 막는 것으로 봅니다(위 방향 통계). 다섯 곳 중 네 곳은 SD 경로가 정방향으로 지나고 walker는 거기서 끝납니다(아래 "지도 전체 대량 시험", 게임 확인 필요 △). 높이 기준(4 m)과 출구 뒤 15 m는 손으로 정했습니다. DLC guard가 있는 막는 건물은 넣지 않습니다(이 설치에는 없음).
- `lanes_ok`의 앞보기와 walker의 앞보기(`RouteAhead`)는 막는 건물을 보지 않습니다. 차로 그래프 내보내기는 소형차 전용 곡선으로만 갈 수 있는 경로 item을 여전히 내보내지 못합니다.
- 새 revision으로 차로를 다시 만드는 것은 트럭이 그 차로 위(차로 폭 0.75배 안)일 때만이고, 교차로 안에서 다른 곡선을 잡으면 하지 않습니다. 트럭이 차로 폭 절반을 넘게 비켜 있고 차로가 곧은 곳이면 트럭 자리의 차로(옆 차로)에서 다시 걷습니다(2026-12-08). 새 차로는 새 `path_id`라 소비자가 파일을 새로 읽습니다.
- 경로 끝은 경로 파일의 마지막 item과 경로가 끝나는 점(`polyline`의 마지막 점, 없으면 `goal`; 2026-12-01 P1-11)으로 정합니다. 게임 경로는 마지막 node가 goal이라 그 node에서, SD 경로는 마지막 도로에서 경로 끝점에 가장 가까운 차로 점에서 끝납니다.
- 게임 경로의 prefab 항목 읽기와 기록 파일은 실행 중인 게임에서 확인하지 않았습니다 △. revision 15의 U턴은 기록에서 추정했습니다(prefab·node 수, walk 기록).

### origin 띠의 막힌 입구 (S53, 2026-12-05, 읽기 전용 조사)

S47 시뮬레이터 띠 `s47-sd-origin`의 모든 회전 계획이 약 720 m에서 차로 끝(`player_blocked`)이 된 곳입니다. invisible wall `6adeb9d0f130001`이 도로 `4ba1dcd16f70001`(template28, 2+2 차로 expressway)을 교차로 `4ba12bfc0170000`(`fr_r2_x_r1_narrow_tmpl`) 입구에서 막습니다. 지도 자료로는 맞는 판단이고, 고치지 않았습니다.

- **벽의 놓임.** 벽은 47.3 m 직선으로, 그 도로 좌표에서 교차로 node부터 0.24–1.68 m에 옆으로 −23.9 ~ +23.4 m를 덮습니다(차로 중심 ±3.25·±7.75 m). 네 차로를 87.8–88.6°로 가로지릅니다. 길가를 따라 놓인 벽이 아닙니다. 같은 node의 교차로 안 0.1–0.5 m에 "dead end"(`6811ba5aa1b0002`, `/dlc/dead_end_dlc.pmd`, 충돌 켬)가 옆으로 −10.5 ~ +10.6 m, 곧 도로 폭만큼 놓여 진입 곡선 10·30과 진출 곡선 11·34를 88–89°로 가로지릅니다. 이 교차로의 node 0 갈래(막다른 `fr_road1_sw_end_tmpl` 쪽)도 dead end `685179299ab0001`과 invisible wall `6adebd3dd130001`로 막혀 있습니다. 도로의 반대쪽 끝(`5602d6da3db0001`)에는 막는 건물이 없습니다.
- **UI 지도.** 그 도로와 그 앞의 띠 item 9개(`5729be6b4ab0001`부터 `4ba1dcd16f70001`까지, 띠 경로 0–757 m)가 모두 UI 지도에 없습니다(`ShowInUiMap` false). 교차로 `4ba12bfc0170000`부터는 보입니다. 띠의 출처 경로(`city_koln.route.json`, 2026-11-30, 막는 건물 규칙 전의 SD 지도로 계획)는 이 숨은 길로 보이는 회전교차로 `57be5087aeb0000`의 출구 2(도로 `572ebaaab8b0001` 쪽)로 들어갔는데, 그 출구도 dead end `677d4e9592b0001`과 invisible wall `6b03e391e830001`로 막혀 있습니다(68–73°, 위 "검증"의 `city`). 곧 이 띠의 앞 757 m는 출처 경로가 들어간 곳과 나오는 곳이 모두 막힌 숨은 도로 위입니다(그 숨은 도로망에 막히지 않은 다른 입구가 있는지는 보지 않았습니다).
- **AI.** 그 도로는 `AiVehicles` true이고 차로 형식이 `traffic_lane.road.expressway`라 C1 class도 `expressway`입니다(`no_vehicles` 아님). AI 교통이 쓰고, AI는 막는 건물을 지나갑니다(위 셋째 주행).
- **지도 전체의 같은 꼴.** 막는 건물(walker 기준, 충돌 켜짐·guard 0) 36,065개를 트럭 곡선 415,175개와 도로 103,012개의 모든 주행 차로에 대 보면, invisible wall이 도로 차로를 가로지르는 곳은 4,932곳(벽 2,426개)입니다. 그중 89%(4,375)가 80–90°이고 30° 아래는 54곳(1.1%)뿐입니다. 99.4%(4,901)가 UI 지도에 없는 도로이고, 62%(3,063)가 도로 끝 3 m 안, 77%(3,790)는 5 m 안에 dead end가 함께 있습니다. dead end도 98.5%가 80–90°, 99.5%가 숨은 도로입니다. origin의 벽은 이 흔한 꼴(숨은 도로를 보이는 도로망과의 이음매에서 dead end와 함께 직각으로 막음)입니다.
- **다른 곳의 의심 사례**(이번에 고치지 않음): UI 지도에 보이는 도로에서 invisible wall이 30° 아래로 차로를 지나는 곳이 3곳(벽 둘)입니다. `6155888dc3b90001`이 도로 `574dc28efb910211`의 한 차로를 11.1°·6.9°로 두 번 지나는데(길가를 따라 놓인 벽으로 보임), 같은 차로 시작점을 다른 벽 `6155873c90b90001`이 88°로 막고 있습니다. `60e639cbc2390002`는 도로 `574dfa1c7511056b`(slow_road, `AiVehicles` false)를 9.5°로 한 번 지납니다. △ 게임에서 막히는지 모릅니다.
- △ 게임에서 트럭이 이 입구에서 실제로 멈추는지는 확인하지 않았습니다. 시뮬레이터 쪽에서는 이 띠의 출발점을 교차로 `4ba12bfc0170000` 뒤로 옮기거나 지금 SD 지도(형식 7 이상, 막힌 길을 앎)로 다시 계획하는 것이 맞습니다.

### 지도 전체 대량 시험 (P1-11, 2026-12-01)

게임 없이 설치 지도(기본 + `dlc_east`·`dlc_fr`·`dlc_north`) 곳곳의 SD 경로 391개로 provider를 돌려, 차로가 경로를 따라가지 못하는 곳을 종류별로 모으고 원인이 분명한 다섯을 고쳤습니다. 도구와 결과는 세션 scratchpad `p111/`에 있습니다(저장소 밖).

**경로 고르기.** SD 캐시(형식 7)의 주 연결망(가장 큰 강연결 성분)에서 차로가 있고 UI 지도에 보이며 GPS가 피하지 않고 막히지 않은 도로 방향만 씁니다. 회사 depot, UI에 보이는 도시 중심, 주유소 prefab에서 400 m 안의 가장 가까운 그런 도로 점을 출발·도착으로 삼았습니다(출발 방향은 그 도로 방향). 같은 지도 archive 안에서 도시 중심↔회사·주유소(직선 0.8–6 km), 회사·주유소끼리(2.5–12 km), 주유소 한쪽(1.5–12 km)을 무작위로 짝지었습니다. 회전교차로·톨게이트 prefab의 통과 하나를 고르고 그 앞뒤로 0.8–5 km를 지도 따라 걸어 간 점을 잇는 경로도 넣었습니다. 계획한 500개 중 2–20 km인 391개를 씁니다.

| 지도 archive | 경로 | 도로 km(≥80 km/h / 그 밖 / 시내 ≤45 km/h) | prefab 통과 | 신호 | 회전교차로 | 톨게이트 |
|---|---|---|---|---|---|---|
| 기본 지도 | 159 | 852 / 220 / 171 | 5,350 | 412 | 103 | 61 |
| `dlc_fr` | 82 | 413 / 91 / 46 | 2,925 | 166 | 128 | 56 |
| `dlc_north` | 80 | 2 / 560 / 75 | 3,272 | 566 | 188 | 0 |
| `dlc_east` | 70 | 184 / 240 / 25 | 1,181 | 273 | 13 | 31 |
| 모두 | 391 | 1,451 / 1,110 / 317 | 12,728 | 1,417(경로 271개) | 432(183개) | 148(111개) |

요청 종류는 도시 중심 짝 42, 회사 짝 104, 주유소 짝 103, 회전교차로 통과 85, 톨게이트 통과 57개입니다. 길이의 10·50·90 백분위는 3.3·7.7·16.3 km이고, 2 km 구간별(2–4 … 18–20 km)로 61·74·69·38·35·34·35·30·15개입니다. `dlc_north`의 고속도로가 2 km뿐인 것은 그 지역 차로 종류가 SD 속도 80 km/h 아래로 분류되기 때문입니다.

SD 경로는 게임 GPS 경로와 다를 수 있습니다(비용 모델을 손으로 정함, 위 "한계"). 그래서 여기 실패는 "provider가 이 경로를 따라가는가"이고, 게임 GPS가 같은 출발·도착에 이 경로를 낸다는 뜻은 아닙니다. SD 지도는 소형차 전용 곡선을 빼므로(형식 4부터) 그런 곡선이 필요한 경로는 이 시험으로 셀 수 없습니다(stderr `only along small-vehicle curves`는 0번).

**돌리기.**

- 한 번 실행: 경로 출발점에서 `--from`, `--route`, `--distance-m`은 경로 길이 + 3 km. 출발점이 두 차로 사이라 "outside the nearest mapped lane"이면 오른쪽 2.25 m에서 한 번 더 합니다. 차로를 바꾸지 않으므로 처음으로 차선 변경이 필요한 `route_lane_mismatch`(`lanes_ok`에 지금 차로가 없음)까지만 판정합니다.
- follow 재생(가상 트럭): `--follow --snapshot - --route`, `--distance-m 1000`, scene 없음. 트럭은 낸 차로 위를 한 주기에 25 m씩 갑니다(주기 최소 10 ms라 실제보다 몇 배 빠름). 앞 600 m 안에 지금 차로가 빠진 `route_lane_mismatch`가 있고 그쪽에 차로가 있으면(차로 파일의 `lanes` event) 옆 차로 파일 위로 옮깁니다(판단 계층의 차선 변경 몫). 옆 차로 파일이 아직 없으면 2.1 s 기다립니다(provider는 없던 옆 차로를 벽시계 2 s마다 다시 찾음). 옮긴 차로의 더 가까운 event가 되돌아가라고 하면 되돌아가고, 그 prefab을 지날 때까지 그쪽으로 옮기지 않습니다. 차로가 경로 폴리라인에서 15 m 넘게 벗어나 500 m 안에 8 m 안으로 돌아오지 않거나(넓은 교차로·요금소처럼 돌아오면 세지 않음) 경로 끝 전에 끝나면 적고, 경로 위 40 m 뒤의 도로 item에 트럭을 다시 놓습니다(GPS를 따르는 운전자처럼).

**결과: 한 번 실행**(HEAD `f5b9a08` → 고친 빌드, 같은 경로 파일)

| 판정 | 전 | 후 |
|---|---|---|
| 경로 끝까지 감(`route_end`) | 118 | 154 |
| 차선 변경이 필요한 곳까지 감(그 뒤는 판정 안 함) | 221 | 221 |
| 경로 끝을 지나 계속 감(경로 끝점이 goal에서 20 m 넘음) | 36 | 0 |
| 막힌 item을 지나는 경로라 그 앞에서 끝남(`player_blocked`) | 8 | 8 |
| 출발점에서 차로를 못 찾음(오른쪽 2.25 m도 실패) | 4 | 4 |
| 출발점에서 겹친 다른 도로를 잡음 | 2 | 2 |
| 곡선 없는 부지를 옆으로 건너는 SD 통과(`prefab_unsupported`) | 1 | 1(형식 8로 다시 계획하면 0) |
| 도로 사이 차로 단차 8 m(`lane_ends`) | 1 | 1 |

- 차로 파일 391개 중 302개가 바이트 단위로 같았습니다. 다른 89개는 경로 끝(앞부분이 같고 경로 끝점에서 끝남), `conflict`만 다른 41개(아래 합쳐짐 레코드), 곡선 없는 부지 입구에서 끝나는 6개이고, 나머지는 이것들이 겹친 것입니다.
- 이음매: 점 사이 3 m 넘는 틈은 0입니다. 약 1.5 m 점 사이에서 20°를 넘게 꺾이는 곳은 43곳(34개 경로)이고 1곳(도로) 말고는 모두 작은 교차로 prefab 안입니다. 반경 3–5 m의 90° 회전 곡선, 곡선 이음에서 접선이 17°까지 꺾이는 지도 자료(`un_cross_1-1_t_0-2_in_enter` 곡선 12, 1 m에 21°), 4.5 m 진입 단차를 prefab 안에서 흡수한 곳입니다. 차로 폭은 파일마다 하나(4.5 m 376개, 3 m 10개, 3.5 m 1개)입니다.
- 신호: 경로 위 신호 prefab을 850번 지나며 `traffic_light` event가 없는 곳은 0입니다. 그중 847번은 `junction`의 `stop_line_s`가 `null`입니다(`cross_line` 곡선이 지도에 851개뿐). 정지 위치는 신호 event의 `s`입니다.
- 제한속도 event 2,057개 중 0(제한 없음, SDK와 같은 뜻)은 28개로 모두 `no_pl_limit` 구역(`border_cross`·`border_cr_s`·`company_area`·`gas_area`·`truck_stop`·`weigh_area`)이고, `null`은 11개(10개는 주유소에서 출발해 구역을 나오는 8–29 m)입니다. 50 km/h 넘게 바뀌는 곳이 있는 경로 53개는 대부분 교차로 곡선의 `limit_30` 뒤 `cross_end`로 도로 기본값(80–90 km/h)이 되는 곳입니다(P2-8에서 SDK 기록과 맞춘 게임 규칙).
- 시간: 한 번 실행 중앙값 7.7 s, 95% 11.5 s, 최대 20.8 s(지도 열기가 대부분).

**결과: follow 재생**(같은 391개, HEAD → 고친 빌드; 경로 수, 괄호는 기록 수)

| 기록 | 전 | 후 |
|---|---|---|
| 실패 기록 없이 경로 끝까지 | 264 | 338 |
| 경로 끝에서 차로가 끝나지 않음 | 85 | 0 |
| 차선 변경이 필요한 곳에서 트럭이 제때 못 바꿔 경로를 벗어남 | 22(24) | 27(32) |
| 빈 `lanes_ok`의 `route_lane_mismatch` 뒤 경로를 벗어남(prefab 안에서 시작한 차로) | 9(12) | 3(4) |
| 막힌 item을 지나는 경로의 `player_blocked` | 9(18) | 9(18) |
| 차선 변경 직후 `player_blocked`(앞뒤 prefab이 다른 차로를 요구하는 엇갈림 구간) | 2(2) | 2(2) |
| provider 예외(`Index was out of range`) | 1(1) | 0 |
| `lane_ends`(8 m 단차) / `prefab_unsupported`(부지) / `prefab_lane_mismatch` / `unsupported_road` | 1 / 1 / 1 / 1 | 1 / 2 / 0 / 1 |
| 원인 없는 차로 재시작(`reset`) | 0 | 0 |

- "제때 못 바꿈"은 판단 계층 몫(차선 변경 시점과 여러 번의 차선 변경)과 가상 트럭의 단순한 규칙이 섞인 것입니다. 대부분 차로가 늘어나고 곧 출구가 있는 엇갈림 구간(새 차로가 진입로에서 와서 137 m 뒤 출구로 나감 등)이나, 가까운 prefab과 먼 prefab이 서로 다른 차로를 요구하는 곳입니다. 후에 늘어난 것은 빈 `lanes_ok`였던 기록이 차로 번호를 갖게 되어 이 줄로 옮겨 온 것입니다.
- `prefab_unsupported` 1 → 2는 `s065`입니다. 형식 7 SD 경로가 슈퍼마켓 부지(`supermarket_01_fr`, 출입구가 길가에 나란함)를 104 m 건너는데, 예전에는 그 안에서 `prefab_lane_mismatch`, 이제는 부지 입구에서 `prefab_unsupported`로 끝납니다. 형식 8로 다시 계획한 경로는 부지를 지나지 않습니다.
- 위 표 밖에, 가상 트럭이 옮긴 자리에서 provider가 차로를 못 찾은 오류가 14번(12개 경로, 전과 같음) 있습니다. 옆 차로 파일 점의 높이를 경로 폴리라인에서 가져와 갈라지는 램프 위에서 9 m쯤 어긋나거나, 되돌려 놓은 점이 두 차로 사이라서입니다(도구 쪽). `s019`는 차로 없는 도로에서 되돌림이 같은 자리를 되풀이해 주기 한도에 닿았습니다(도구 쪽).
- 주기 시간(고친 빌드, 142,218주기): 보통 주기 중앙값 0.4 ms(95% 0.6 ms). 차로를 1 km 연장하는 주기 7,423번은 중앙값 23 ms, 95% 278 ms, 최대 1.38 s(300 ms 넘는 것 319번), 재시작 1,066번은 중앙값 30 ms, 최대 2.1 s. 재생은 실제보다 수십 배 빨라 배경 지도 열기를 앞질러 기다린 주기(174번, 최대 4.6 s)와 동기 열기(38번)가 있지만, 실시간(0.5 s 주기)에서는 배경 열기(1–1.5 s)가 먼저 끝납니다. 다른 에이전트가 CPU를 함께 쓰는 중에 잰 값입니다.

**고친 것**

1. **경로 끝을 지나 계속 감.** SD 경로는 `--to`(또는 회사)에서 50 m 안의 도달할 수 있는 도로에서 끝나는데, walker는 goal에서 20 m 안의 차로 점에서만 끝냈습니다. 391개 중 37개는 goal이 차로에서 20.5–49.8 m(중앙값 32.9 m)라 차로가 경로 끝을 지나 기본 규칙으로 1 km를 더 갔습니다(판단 계층의 목적지 정지가 일어나지 않음; 표의 36개와, 그 전에 차선 변경 판정이 나온 1개). 이제 경로 폴리라인의 마지막 점(SD 경로가 실제로 끝나는 도로 위 점; 게임 경로는 마지막 node = goal)에 가장 가까운 차로 점에서 끝냅니다(위 "`--route`"). 37개 모두 그 점에서 0–4.5 m에서 끝났습니다.
2. **곡선 없는 부지 prefab.** walker와 SD 지도는 곡선 없는 prefab을 "item이 이어진 Node"로 건넜는데, prefab의 Node는 한쪽이 늘 그 prefab이라 이 조건이 아무것도 거르지 않았습니다. 그래서 차고·직업소개소·슈퍼마켓 depot·제재소·호텔 안으로 18–120 m를 곧게 건너 건물 안에서 `road_end`(또는 `player_blocked`)로 끝났습니다(한 번 실행 6곳, 첫 주행 재생 갱신 5개, 감사의 `661bc910f5040001`·`40d2a82cda4f0001`). 이제 prefab 너머에 item이 있는 Node만, 그리고 진입 방향 60° 안에 놓인 Node로만 건넙니다. 너머가 없으면 부지 입구에서 `road_end`, 출입구가 길가에 나란하면 `prefab_unsupported`입니다. SD 지도(형식 8)도 같은 규칙이라 곡선 없는 통과가 3,074 → 1,235개입니다. 빠진 것은 대부분 너머가 없는 부지로 들어가는 막다른 통과이고, 출입구가 나란한 부지를 옆으로 건너는 통과가 138개였습니다(walker는 따라가지 못해 `prefab_unsupported`, `r194` 호텔 91 m). 형식 8로 다시 계획하면 `r194`·`s065` 모두 부지를 지나지 않습니다. `--route-selftest` 12항목은 형식 8 캐시로도 통과하고 회사 depot 도달 수(651/807)는 같습니다.
3. **합쳐짐 레코드가 곡선 끝을 넘음**(위 "교차로·충돌 event"의 충돌 지점). 지도 전체의 합쳐짐 묶음 42,514개(prefab 수 가중) 중 383개(서술자 51개, prefab 281개, 레코드×prefab 799개)는 레코드가 곡선 끝을 1 m 넘게(최대 44 m, `gas_plaza_01_it`) 지나, 그 흐름의 `approach`가 실제 합류점보다 앞에서 끝났습니다(첫 주행 출발점 근처 `4cd14de47826a1d4`는 7.5 m). 이제 다음 곡선을 따라 실제 점까지 잇습니다. 다음 곡선은 그런 레코드 모두에서 하나뿐이었습니다. 한 번 실행 391개에서 `approach` 마지막 점이 경로 밖에서 끝나는 합쳐짐 흐름이 4 → 0, `--junction-selftest`의 합쳐짐 끝 거리 최대가 0.868 → 0.059 m입니다. 칸은 그대로입니다. 바뀐 뜻: `approach`의 마지막 점은 그 흐름이 경로와 만나는 점이고, 한 묶음에 지점이 둘이면 event `s` 점이 아닌 경로 위 다른 점일 수 있습니다(391개에서 17개 흐름, `s` 점에서 7.3–8.7 m).
4. **prefab 안에서 시작한 차로의 `lanes_ok`**(follow 재생에서 찾음). 차선 변경이나 재시작으로 차로가 prefab 안에서 시작하고 그 곡선이 경로 출구에 못 가면, 진입 차로가 없어 `route_lane_mismatch`의 `lanes_ok`가 빈 배열이었습니다(판단 계층에는 "갈 차로 없음"). 이제 그 곡선에 닿는 진입 node의 진입 곡선 중 경로 출구에 닿는 것들의 순위를 `lanes_ok`로, 그 곡선에 닿되 출구에 못 가는 진입 곡선의 순위를 `lane`으로 냅니다(그 node로 들어왔다고 보는 것). 그런 진입 곡선이 없으면 예전처럼 빈 배열입니다. stderr `path inside the prefab misses the route's exit K: entry lanes [..] reach it, lane N`. follow 재생에서 빈 `lanes_ok` 뒤 경로를 벗어난 기록이 12 → 4번(9 → 3개 경로)입니다. 트럭은 이미 prefab 안이라 이 정보로 바로 돌아오지는 못합니다.
5. **옆 차로 예외**(follow 재생에서 찾음). 옆 차로 후보가 막는 건물에 시작점부터 잘려 점이 하나뿐이면 `At`이 점 둘을 요구해 "Index was out of range"로 그 주기가 오류가 됐습니다(그 주기의 옆 차로·지도 미리 읽기가 빠짐; HEAD 재생에서 `r040` 1번). 이제 점이 둘 이상인지 먼저 봅니다.

둘째 주행 감사의 `4cd14de4dfa67fb5`(`smallest_turn`)는 고칠 것이 없었습니다. 게임이 경로 revision 3을 쓴 02:31:41에 트럭은 출구를 지나 본선에 있었고(그래서 revision 3에는 램프가 없음), 운전자가 후진해 램프로 들어갔습니다. 램프 끝 T자(두 출구 모두 90°)는 경로 항목이 없어 기본 규칙이었고, 램프가 든 revision 4는 트럭이 이미 그 T자 안에 있던 02:32:07.7에 나왔습니다. 지금 코드는 새 revision을 받으면 차로를 다시 만듭니다(P1-7).

**고치지 않은 것과 권하는 해결**

- **양방향으로 보는 direction blocker**(P1-7 한계): 다섯 곳을 지나는 SD 경로를 따로 만들었습니다(1.9–2.5 km, 8개). 네 곳 (-22509, -37508)·(-22997, -37542)·(-46612, -18394)·(29615, -27440)에서 SD 경로가 막힘 표시 없이 그 자리를 지나고(SD는 모든 차로가 막혀야 막힌 방향으로 봄), walker 차로는 그 blocker에서 `player_blocked`로 끝났습니다. 앞의 둘은 일방통행 `template20`의 정방향입니다. (10213, -20810)은 대량 시험의 `r146`이 반대 방향으로 지나 막히지 않았습니다. 일방통행 도로의 direction blocker가 정방향을 막는지는 게임에서 그 방향으로 지나 봐야 압니다 △. 막지 않으면 "일방통행 도로만 건너는 direction blocker는 역방향만 막음"으로 바꾸면 됩니다(지도 전체 18개, UI 지도 도로는 그중 5개). 셋째 주행의 blocker는 양방향 도로에서 트럭 진행 방향을 막았으므로 양방향 도로에는 쓰지 않습니다.
- **`lanes_ok`·`RouteAhead`가 막는 건물을 보지 않음**(P1-7 한계): 이 한계로 생긴 실패는 391개에서 보지 못했습니다. follow에서 트럭이 `lanes_ok`로 옮긴 직후 `player_blocked`로 끝난 2번(`r040`, `r066`)은 둘 다 바로 앞 prefab이 다른 차로를 요구하는 엇갈림 구간에서 너무 일찍 옮긴 것이고, 한 번 실행의 "경로 출구가 막힘" 7번은 모두 막힌 item을 지나는 경로입니다. 판단 계층이 차선 변경 전에 옆 차로 파일의 가까운 `route_lane_mismatch`를 보고 시점을 정하면 엇갈림 구간의 실패도 줄어듭니다.
- **막힌 item을 지나는 경로**(8개): 출발이나 도착이 막는 건물로 둘러싸인 구역이라 SD 경로가 막힌 통과(3,600 s 벌점)를 지날 수밖에 없었습니다. walker는 그 벽에서 끝냅니다. 목적지를 고르는 쪽(판단 계층·런처)이 그런 도로를 고르지 않게 하는 것이 맞습니다.
- **출발점의 겹친 도로와 출발 오류**(2개, 4개): `--from` 점에서 0.4–1.6 m 안에 두 도로가 겹쳐 walker가 경로의 첫 도로가 아닌 도로를 잡은 것이 2개, 경로 폴리라인 위의 출발점인데 "outside the nearest mapped lane"(3.4–5.8 m)인 것이 4개입니다. `--from`은 높이를 가장 가까운 도로에서 가져오므로 겹친 도로에서 다른 높이를 잡은 것으로 봅니다. 경로 폴리라인의 높이를 주는 follow 재생에서는 이 6개가 모두 경로 끝까지 갔습니다. 실제 follow는 트럭 높이를 받으므로 해당하지 않고, 한 번 실행에는 `--from`에 높이를 받게 하면 됩니다.
- **도로 사이 8 m 단차**(1곳, `r342`·`s093`, (36849, -9129)): `look23`(+12.25/+16.75)과 그 앞 도로의 같은 순위 차로가 8 m 떨어져 `lane_ends`(6 m 제한). 실제 노면이 이어지는지 게임에서 보고 제한을 정합니다 △.
- **4.5 m 진입 단차의 교차 지점**: 차로가 prefab 진입에서 4.5 m 옆 곡선으로 이어 받는 곳(`un_cross_1-1_t_1-1_invis_enter` 등 2곳)에서는 흡수한 경로 점과 곡선이 떨어져, 교차 `approach`의 마지막 점이 경로에서 2.7–3.8 m 떨어집니다(391개에서 16개 흐름).
- **느린 주기**: 실시간 follow에서 1 km 연장이 0.5 s 주기를 넘는 일이 연장 7,423번 중 86번(1.2%) 있습니다(최대 1.38 s). 연장 길이를 줄이거나 연장을 배경에서 하면 주기가 고르게 됩니다. 이번에는 바꾸지 않았습니다.

**확인**(HEAD `f5b9a08`와 같은 방법; 둘 다 자기 소스 사본·obj로 `--no-incremental` 빌드)

- 비교 경로 23개(P1-6 `cases-all.txt`, 한 번 실행): 23개 모두 바이트 단위로 같습니다.
- `--game-route-selftest` 27항목 통과. `--route-selftest`는 형식 7 사본(HEAD)과 형식 8로 다시 만든 사본(고친 빌드: 만들기 84.7 s, 73.7 MB, 통과 287,902개) 모두 12항목 통과. `--junction-selftest` 실패 0(차로 35개 중 2개가 `conflict`만 다름, 합쳐짐 끝 거리 최대 0.868 → 0.059 m). `--sign-selftest` 통과, 출력이 같음.
- 재생(P1-7과 같은 창과 경로 revision): 셋째 주행 시내 출발 갱신 7개 중 6개 같고 1개는 `4ba140c5a670001` 합쳐짐 `approach` 두 개가 0.6 m 늘어남. 작은 회전교차로·회전교차로 구간 갱신 9개 모두 같음. 둘째 주행 7개 모두 같음. 첫 주행 22개 중 17개 같고 5개는 슈퍼마켓 depot(`at_0j002`, 120 m)과 차고(`661bc910f5040001`, 35 m) 입구에서 끝남(점은 앞부분이 같음).
- 위 확인은 고친 것 1–3까지의 빌드와 4–5까지 더한 마지막 빌드 둘 다로 돌렸고, 두 빌드의 결과(23개, 자체 점검 넷, 재생 넷, direction blocker 경로 8개)가 같았습니다. 한 번 실행 391개는 마지막 빌드로 다시 돌려 차로 파일 387개가 모두 바이트 단위로 같았습니다(출발점 오류 4개는 파일 없음). follow 재생의 "후"는 마지막 빌드입니다.

### 하적장과 페리 터미널 (P1-14, 2026-12-01)

넷째 주행(2026-12-01 21:06–21:31, 코르시카 Bastia → 페리 → Marseille, 기록 `20261201-210613-c745c98a`, 로그 `logs/20261201-210605`; provider는 `f5b9a08`)에서 사용자는 "하적장이나 페리 타는 곳으로 들어가면 경로가 실제 갈 경로가 아닌 이상한 곳으로 안내해 장애물에 박는다"고 했습니다. 기록의 트럭 위치, `/ets2/drive/lane`, 게임 경로 revision 다섯 개(`gt-path/follow-lane.route-history.jsonl`, 로그 폴더에 `route-history.jsonl`로 사본), `follow.log`, 설치 지도를 맞대어 본 결과입니다.

| 시각 | 곳 | 게임 경로 | 차로 | 실제 | 원인 |
|---|---|---|---|---|---|
| 21:08:10–21:11:05 | 회사 1: Bastia `fle`(`dlc_fr_2` `2f99e818a3872558`, 곡선 없는 depot prefab) | revision 1의 마지막 node `2f99e818f6c799e9`가 depot prefab의 입구 node | 그 node 2.2 m 앞에서 `route_end` | planner가 21:09:31부터 목적지 정지, 21:10:10 6 m 앞에 섬. 운전자가 부지 안으로 몰고 후진(주차) | 차로는 맞는 곳에서 끝남. 부딪힌 것 없음 |
| 21:24:07–21:26:38 | Porto-Vecchio 페리 터미널(Ferry item `30626420c1830001` `porto_vec`, 입구 prefab `dlc_no_39` `2f99e8189c075e90`) | revision 3이 교차로 `2f99e818afc75d3c`(소형차 곡선으로만 감)에서 보이지 않는 도로 셋(`30e6b9f4a7c30001` 24 m, `30e6ba08ae830001` 121 m, `30e6b74c28430001` 66 m; look `blke40` "invis road 1", `invisible: true`, AI 없음)을 지나 페리 입구 node `2f99e8186307ef87`, 그다음 `gap` | 그 세 도로의 -2.25 m 선을 따라 페리 입구 node에서 `ferry`(트럭에서 85 m 앞) | 21:25:50.9 10.4 m/s에서 0.12 s 만에 멈춤(충돌). 차로가 터미널 게이트 옆 울타리(`fence metal conc white 01 fr`, building `2f99e81813075de2`) 끝과 기둥 줄을 지남. 게이트 틈(산업용 게이트 모델 `gate_industrial_01_fr` 옆, 약 8 m)은 차로 왼쪽 4–5 m. 운전자가 후진해 그 틈으로 지나 21:26:38 활성화 지점 3 m 안에서 페리를 탐. 21:26:19에 트럭 위치에서 다시 만든 차로도 같은 보이지 않는 도로를 따름 | 게임이 터미널 안에 도로를 그리지 않고 GPS 선(보이지 않는 도로)만 둠. walker는 그 선을 보통 도로처럼 따라감 |
| 21:27:01–21:31:06 | 회사 2: Marseille `eolo_lines`(`dlc_no_35` `2fee5d0c44c30001`, 곡선 없음) | revision 4의 마지막 node `2f9ae59453430000`이 depot 입구 node | 2.3 m 앞에서 `route_end` | 21:28:41부터 목적지 정지, 운전자가 부지 안에서 주차 | 차로는 맞는 곳에서 끝남 |

- 감사(`apps/audit/out/drive4`)의 "경로 대신 막다른 길" 3번은 위 셋의 차로 끝입니다(`route_end` 둘, `ferry` 하나). 충돌 의심은 21:25:50.9 하나이고, 21:07:52는 일반도로에서 크루즈 버튼을 끈 해제입니다.
- 회사 입구에서 ACC가 본 "앞차 4.6–5.0 m"는 교통 GT에 없었습니다(가장 가까운 차량 29 m, 60 m). 목적지 정지 지점입니다.
- `551fccd`(P1-11) 빌드로 세 구간을 재생해도 따르는 차로는 `f5b9a08`과 갱신마다 같았습니다. P1-11은 넷째 주행의 따르는 차로를 바꾸지 않았습니다.

**보이지 않는 길.** road look 중 `invisible: true`는 7개(`blke40` "invis road 1", `blke_40`, `blke41`, `template64`, `template65`, `un11_min_in`, `un11_nar_in`)이고 도로 2,654개(114 km)가 씁니다. 모두 AI가 없습니다(UI 지도에는 2,648개가 보임). 이 도로들은 이어진 묶음 913개를 이루고, 그중 559개는 `/prefab2/fork_temp/invis/`의 보이지 않는 갈림 prefab(`invis r1 split`·`merge` 등, 서술자 39종)끼리를 잇습니다. 국경 검문소 게이트 사이, 주유소·휴게소, 톨게이트 광장, 항구·회사 부지 안에 있습니다. 그 위 ±2.25 m 차로는 walker가 정한 것이고 노면에 그려진 차로가 아닙니다. 울타리·벽·연석 이름의 building(473 scheme, 229,000개)과 가상 차로가 만나는 비율은 보이지 않는 도로 29/2,654(1.1%, 대부분 연석), 그려진 도로 713/100,358(0.7%, 대부분 나무 벽)로 크게 다르지 않아, 보이지 않는 길 전체를 막지는 않았습니다.

**고친 규칙**(`Sites.cs`, walker의 연결 규칙 7)

1. **시설 prefab.** 회사(Company item), 서비스(Service item: 주유소·정비소·트럭 판매점·주차장·직업소개소·계량소), 차고(Garage item), 주유기(FuelPump)가 붙은 prefab에 들어갈 때, 그 node에 트럭이 들어가는 곡선이 없거나 경로가 거기서 끝나면(경로의 마지막 item이 그 prefab이거나 마지막 node가 그 입구) 들어가지 않고 그 node에서 끝냅니다. 경로가 끝나는 곳이면 `route_end`, 아니면 `site_entry`입니다. 예전에는 곡선 없는 시설을 다음 node까지 곧게 건너거나(P1-11 뒤로는 너머가 없으면 `road_end`, 나란하면 `prefab_unsupported`) 트럭 곡선을 따라 부지 안으로 들어갔습니다. 트럭 곡선으로 지나가는 경로(항구 회사 prefab을 지나 페리로, 주유소를 지나는 경로)는 그대로 따라갑니다.
2. **페리.** 페리 입구 prefab(`Ferry` 연결 또는 `IsFerryEntrance`)에서 끝나는 것은 같고, `end_site`에 항구(`porto_vec` 등)를 적습니다. 열차(유로터널)는 `kind` `train`입니다.
3. **보이지 않는 길.** 그려진 도로나 prefab에서 보이지 않는 도로·`/invis/` prefab으로 들어갈 때, 그 길이 어디로 가는지 봅니다. 경로가 거기로 들어가면 경로 item을 따라 처음 그려진 item까지: `gap`이나 페리 입구면 `ferry`, 시설 prefab이면 그 시설, 경로가 그 길 안에서 끝나면 끝 node의 시설·페리(없으면 `yard`)입니다. 경로가 없거나 거기로 들어가지 않으면 그 길의 모든 갈래(64 item까지)를 봐서, 한 갈래라도 그려진 도로나 시설이 아닌 prefab으로 나가면 그대로 따라가고, 모두 페리·시설·막다른 곳이면 그것입니다. 페리·시설로 이어지면 그 길이 시작하는 node에서 끝냅니다(`ferry`, 경로가 그 안에서 끝나면 `route_end`, 아니면 `site_entry`). 국경 광장처럼 그려진 도로로 다시 나가는 길은 예전처럼 따라갑니다. 페리 입구 prefab은 서술자가 `/invis/`여도(Priwall의 `14004`) 페리로 봅니다.
4. **차로 시작.** 페리·시설로만 이어지는 보이지 않는 길 위(터미널·부지 안)에서는 차로를 시작하지 않습니다(`Current vehicle is outside the nearest mapped lane`). 넷째 주행에서 21:26:19에 터미널 안에서 다시 만든 차로가 울타리 쪽 길로 간 것을 막습니다. 운전자가 몰아 그려진 도로로 나오면 다시 시작합니다.
5. **`end_site`**(차로 파일, 페리·시설 입구에서 끝날 때만): `{"kind": company | gas_station | service_station | truck_dealer | parking | recruitment | weigh_station | garage | ferry | train | yard, "prefab", "name"(회사 이름·항구), "city", "node"(그 시설·페리 prefab의 입구 node; 보이지 않는 길에서 끝났으면 차로 끝은 그보다 앞)}`.

`route_end`라는 이름은 회사 목적지에서도 그대로 둡니다. 작업 중인 `gt_drive_node.cpp`의 autopilot 도착 판정(2026-12-01 작업 트리 932·995줄, 아직 커밋 전)이 차로 끝의 `end_reason == "route_end"`를 보기 때문입니다. 무엇의 입구인지는 `end_site`로 알 수 있습니다. planner의 목적지 정지(`destination_stop.hpp`)는 끝 이유가 `distance_limit`인지만 보므로 새 이름 `site_entry`에서도 그 끝에 섭니다(경로 goal이 차로에서 150 m 안일 때).

**지도 전체**(1.62.3.3, 지도 DLC 3개; 작업 트리 규칙으로 센 수)

- 그려진 item에서 보이지 않는 길로 들어가는 곳 1,068곳(경로 없이 센 수): 그대로 따라감 913, 회사 103, 주유소 25, 페리 6(Porto-Vecchio, Ajaccio, Oppedal, Lavik, Priwall, IJmuiden), 트럭 판매점 5, 차고 3, 직업소개소 3, 주차장 3, `yard` 3, 정비소 2, 계량소 2. 페리 37곳(열차 2) 중 9곳은 입구 prefab 앞이 보이지 않는 도로입니다. 나머지 셋(Calais, Trieste, Travemünde Priwall)은 보이지 않는 갈림 prefab이 다른 그려진 도로로도 나가, 경로가 없으면 따라가고 경로가 페리로 가면 경로 규칙으로 그 길 앞에서 끝납니다.
- 시설 prefab(괄호: 트럭 곡선 있음/없음; 그려진 item이 닿는 입구 node 중 트럭 곡선이 들어가지 않는 것 = 경로와 상관없이 `site_entry`): 회사 806(57/749; 761 중 683), 주유소 761(708/53; 904 중 345, 대부분 나가는 쪽 node), 주차장 158(56/102; 161 중 72), 차고 94(0/94; 89 중 89), 직업소개소 84(0/84; 68 중 68), 정비소 80(0/80; 30 중 30), 트럭 판매점 50(0/50; 42 중 42), 계량소 4(4/0; 8 중 4).
- 톨게이트 사무소와 국경 검문소는 시설 item이 없고(트럭 곡선이 있는 게이트 prefab), 그 사이의 보이지 않는 길은 그려진 도로로 다시 나가므로(위 913곳) 예전처럼 따라갑니다.

**확인**(✔ 2026-12-01, 게임 없이 설치 지도로; HEAD `551fccd`와 작업 트리, 둘 다 자기 소스 사본·obj로 `--no-incremental` 빌드)

- **넷째 주행 follow 재생**(기록 위치 0.5 s마다, 게임 경로 revision을 실제로 쓰인 시각에 바꿈; P1-7의 `replay.py`). 회사 1(21:07:30–21:11:30) 갱신 3개와 회사 2(21:26:50–21:31:06) 1개는 점이 같고 `end_site`(company `fle` bastia, `eolo_lines` marseille)만 붙었습니다. 페리(21:22:30–21:26:38): HEAD는 21:24:16 차로가 보이지 않는 도로를 따라 페리 입구 node에서 `ferry`, 21:26:19 터미널 안에서 다시 만든 차로도 같은 길이었습니다. 작업 트리는 21:22:30 첫 차로부터 교차로 `2f99e818afc75d3c`의 출구 node `2f99e8185587ed96`((-7523.3, -51019.8), 터미널 입구, 충돌 지점에서 직선 96 m 앞)에서 `ferry`(`end_site` porto_vec)로 끝나고, 트럭이 그 입구를 지난 21:25:36부터 페리에 오른 21:26:38까지는 차로를 내지 않았습니다(HEAD는 차로 없는 주기 25, 작업 트리 123). 주행 빌드 `f5b9a08`은 세 구간 모두 HEAD와 같았습니다.
- **비교 경로 23개**(P1-6 `cases-all.txt`): 23개 모두 HEAD와 바이트 단위로 같습니다.
- **자체 점검 넷**: `--game-route-selftest` 27항목 통과(출력은 기록 줄의 시각만 다름). `--route-selftest`(형식 8 캐시 사본) 12항목 통과, 출력이 같음(캐시 경로·시간 말고). `--junction-selftest` 실패 0, 차로 35개 중 34개가 같고 `snap-north-un11`은 점이 같고 끝 이유만 `road_end` → `site_entry`(곡선 없는 회사 `ns_chem` Stockholm 입구). `--sign-selftest` 통과, 출력이 같음.
- **첫·둘째·셋째 주행 재생**(P1-7·P1-11과 같은 창과 경로 revision): 셋째 주행 시내 출발 7개, 작은 회전교차로·회전교차로 9개, 둘째 주행 7개는 모두 같습니다. 첫 주행 22개 중 17개가 같고 5개는 점이 같고 끝 이유만 `road_end` → `site_entry`(슈퍼마켓 depot 회사 `sellplan` Rostock 입구 3개, 차고 `661bc910f5040001` 입구 2개; P1-11에서 부지 입구 `road_end`로 바꾼 곳)입니다. direction blocker 경로 8개(`set-b5`)는 바이트 단위로 같습니다.
- **페리·회사 목적지 SD 경로 46개**(새로 계획: 페리 활성화 지점 22곳, 보이지 않는 접근로가 있는 회사 24곳; 출발은 P1-11 경로 집합의 출발점 중 직선 2–8 km): 한 번 실행에서 35개 같음, 3개는 점이 같고 `end_site`(페리)만 붙음, 8개가 짧아짐. Calais는 터미널 안 보이지 않는 도로 1.1 km 앞(경로 끝 476 m 앞)에서 `ferry`, Travemünde Priwall은 160 m 앞에서 `ferry`, Kapellskär·Oslo는 경로가 항구 회사(`polarislines`, 트럭 곡선 있음) prefab 안에서 끝나 그 입구에서 `route_end`(329·186 m 앞), 보이지 않는 도로 안에서 끝나는 회사 경로 3개는 그 길 앞에서 `route_end`(20–122 m 앞, 하나는 `yard`), 경로에서 벗어난 출발 하나는 회사 입구에서 `site_entry`. 나머지 보이지 않는 접근 경로(Priwall·Rostock·Trieste·IJmuiden 등)는 한 번 실행이 차선 변경이 필요한 곳 뒤로 경로를 벗어나 끝까지 가지 않았습니다. 같은 46개를 P1-11의 가상 트럭 follow 재생(`vtruck.py`, 20 m/주기, 차선 변경 포함)으로 돌리면 29개가 같고 17개가 경로 끝보다 앞의 입구에서 끝납니다: 보이지 않는 도로 안에서 끝나는 회사 경로 9개(20–179 m 앞, `route_end` 8, 경로를 벗어난 뒤 다른 회사 입구 `site_entry` 1), 항구 회사 prefab 안에서 끝나는 페리 경로 3개(Kapellskär 329, Oslo 186, Kristiansand 139 m 앞, `route_end`), 페리 5개(Priwall 89, Trieste 173, Travemünde Priwall 160, Calais 476 m 앞 `ferry`; Travemünde는 37 m 앞 `route_end`). 도구는 차로가 경로 끝 전에 끝나면 트럭을 경로 40 m 앞에 다시 놓는데, 그곳이 터미널 안 보이지 않는 도로라 차로를 내지 않아(규칙 4) Calais·Trieste·Travemünde Priwall은 주기 한도까지 "차로 밖" 오류를 냈습니다(도구 쪽).
- **P1-11 경로 391개 중 앞 104개**(한 번 실행; 나머지는 시간 때문에 돌리지 않음. HEAD 쪽은 P1-11 마지막 빌드의 출력 `p111/os-new3`이고, HEAD로 다시 돌린 65개와 바이트 단위로 같았음): 96개 같음. 3개는 점이 같고 끝 이유·`end_site`만 다름(곡선 없는 회사 입구 `road_end` → `site_entry` 2, 주유소에서 끝나는 경로의 `route_end`에 `end_site` 1). 3개가 짧아짐(경로가 주유소 prefab 안에서 끝나 그 입구에서 `route_end`, 138 m 앞 2; 보이지 않는 도로로 이어진 회사 DAF Eindhoven 입구에서 `site_entry` 1). 1개(`r004`)는 출발점이 주유소 구역(Primel Eindhoven) 안의 GPS 선 위이고 그 선이 회사 depot prefab(`d_cust_1w1`)으로 이어져 차로를 시작하지 않습니다(규칙 4; 예전에는 그 선을 따라 구역 밖으로 나감). 1개(`r125`)는 둘 다 출발 실패(P1-11과 같음).

**한계와 게임에서 볼 것 (P1-14)**

- Porto-Vecchio의 새 끝은 교차로 출구 node라, 트럭 앞이 그 node에 서면 트레일러는 교차로 안에 남습니다 △. 실제로 표 사는 곳·게이트가 터미널 안 어디인지는 지도 자료에 따로 없어(게이트 모델과 울타리만 있음), 보이지 않는 길이 시작하는 곳을 터미널 입구로 봅니다.
- 그려진 도로로 페리 입구 prefab에 닿는 곳(27 node)은 예전처럼 그 node에서 끝나고, 활성화 지점은 그 40–70 m 안쪽입니다. 그 사이에 부스·차단기가 있는지는 보지 않았습니다 △.
- 시설로 가는 보이지 않는 길에서는 경로가 그 시설을 지나 다른 곳으로 가더라도 길 앞에서 끝냅니다(주유소 구역 안의 GPS 선과 그 안의 회사 depot `d_cust_*`). 그려진 도로에서 트럭 곡선으로 지나가는 시설은 따라갑니다.
- 그려진 도로로 다시 나가는 보이지 않는 길(국경·톨게이트 광장 등 913곳)은 예전처럼 ±2.25 m 가상 차로로 따라갑니다. 그 위에 부스·연석이 없는지는 확인하지 않았습니다 △.
- `end_site`를 읽는 노드는 아직 없습니다. autopilot 도착(주차 브레이크)은 `route_end`에서만 하므로(`gt_drive_node.cpp`), `site_entry`·`ferry` 끝에서는 예전 `road_end`처럼 서고 운전자에게 넘깁니다. planner의 목적지 정지는 경로 goal이 차로 150 m 안이면 그 끝에 섭니다.
- 경로 없이 걷는 walker는 보이지 않는 갈림의 모든 갈래 중 하나라도 그려진 도로로 나가면 따라가므로, 기본 규칙이 고른 갈래가 부지로 가면 그 안 시설 입구까지 갑니다.

### 검증(2026-10-22)

증거와 도구는 세션 scratchpad(`route/`: `replay.py`·`diff_runs.py`·`follow_check.py`·`route_walk_check.py`·`synth_drive.py`)에 있습니다.

- ✔ **자체 점검**(`--route-selftest`, 11항목 통과): 캐시 왕복(쓰기→읽기 배열 동일), 통과 278,785개의 node·비용(길이/최고 속도 이상)·폴리라인, 도로 폴리라인 끝이 node에서 21.8 m 이내, 막다른 통과 18,751개(6.7%), 주 연결망 하나(42.7% 대 다음 4.2%), A\* = Dijkstra(40쌍), 경로 item이 공유 node로 이어짐, 폴리라인 점 간격 최대 13.5 m, prefab 직전 도로 319개 모두 `lanes_ok` 있음, 회사 depot 807개 중 651개 도달(진입 통과 504, 주변 도로 147; 나머지 156개는 모두 2 km 안에 주 연결망에서 닿는 도로가 없는 페리 너머·설치하지 않은 DLC 지역. 처음 구현은 606개: 본토 depot 45곳을 놓침), walker가 경로 파일에서 prefab 134개의 출구를 모두 읽음.
- ✔ **기록 주행과 비교**(`--route-compare`, 첫 포즈 → 끝 포즈): 독일 일반도로 12.99 km(poses_f)는 주행 위치 100%가 경로 10 m 안(중앙값 0.02 m, 탐색 8 ms, 예상 629 s·실제 520 s), 고속도로 1.87 km(bag2) 100%(중앙값 2.25 m, 예상 110 s·실제 82 s), 일반도로 4.33 km(lcc_bag) 100%(2.25 m, 예상 221 s·실제 224 s). 2.25 m는 2차로 중심선과 주행 차로의 차이입니다. `bridge/recordings`의 다른 기록 34개는 지도 차로가 없는 시험 구역이라(provider도 "No drivable lane") 비교할 수 없었습니다.
- ✔ **같은 출발·도착의 게임 GPS 경로와 비교**(코르시카 9.7 km): SD 경로 9.97 km, 게임 경로의 87%가 SD 경로 10 m 안, 게임 경로 prefab 41개 중 32개가 같음. 나머지는 비용 모델 차이로 다른 길을 고른 구간입니다.
- ✔ **walker `--route`, 기록 주행 재생**(`--snapshot -`): 세 기록 모두 경로가 기본 규칙과 같은 출구라 차로 파일이 `--route` 없을 때와 같았고(경로 출구 선택 42·9·8번, mismatch 0, reset 수 같음), 운전자가 다르게 꺾은 교차로가 기록에 없어 경로가 바꾼 출구는 아래로 확인했습니다.
- ✔ **walker `--route`, 실게임 경로 파일**(`source: game`, 1.61.1.9에서 읽은 175 item): 한 번 실행에서 경로 9.72 km 중 9.08 km를 따라갔습니다(차로 점의 93.6%가 경로 10 m 안, 경로 출구 선택 34번, `route_turn` 3번). `--route` 없이는 501 m 뒤 막다른 길(`road_end`)로 갔습니다(39%). 9,066 m의 prefab(`2f99e81849c71c9d`, 목적지 근처)은 트럭 내비 곡선으로 진입 node에서 GPS 출구로 가지 못해 `route_lane_mismatch`(`lanes_ok` [])를 내고 기본 출구로 갔습니다.
- ✔ **walker `--route`, SD 경로**(10.70 km, prefab 48개, 탐색 6.7 ms): 차로 점의 91.6%가 경로 10 m 안이었고(출구 선택 41번, `route_turn` 4번), `route_lane_mismatch`가 두 번 나왔습니다. 10,220 m는 우회전 출구가 오른쪽 차로에서만 닿는 곳(`lanes_ok` [1], `lane` 0)으로 계획 파일의 직전 도로 `lanes_ok`도 [1]이었습니다. 7,957 m는 차로가 늘어나는 prefab 바로 뒤의 분기 prefab(`2f99e818068740a7`, `lanes_ok` [2])이라 계획 파일의 도로 `lanes_ok`에는 나타나지 않았습니다(아래 한계). walker는 거기서 기본 출구로 갔다가 경로로 돌아왔습니다. 2026-12-01에 고쳤습니다(위 "이어진 prefab 너머의 경로 차로").
- ✔ **follow 가상 주행**(위 두 경로의 차로를 주기당 12.5 m로 재생): 차로 재시작(reset)이 게임 경로 4 → 1번, SD 경로 5 → 1번(처음 시작만)으로 줄었고(SD 경로는 mismatch 2번 포함), 앞 300 m 차로가 실제 지나간 길과 맞은 비율이 89.9 → 96.1%, 94.6 → 96.0%였습니다.
- ✔ **`--route` 없을 때 동일성**(main 4dca51c 빌드와 비교): poses_f 1,040주기(revision 33), bag2 161주기(6), lcc_bag 440주기(12, 실시간 속도)에서 차로 파일이 모든 revision에서 바이트 단위로 같았고, 상태 줄도 시간 필드를 빼고 같았습니다. lcc_bag를 대기 없이 재생하면 `path_id`만 달라지는데, main 빌드끼리도 똑같이 달라집니다(옆 차로 재시도가 2 s 벽시계 기준).
- ✔ **신호등·차단기 표시**(2026-11-30, 형식 5 캐시와 커밋 f93f557 빌드의 형식 4 캐시 비교): 톨게이트 `tollgate_big_01_fr`(`4df141890370001`)를 동쪽으로 지나는 경로(346.7 m)는 그 prefab 항목이 예전 `traffic_light: true`에서 `barrier: "BarrierAutomatic"`(`traffic_light` 없음)이 됐고, 예상 시간이 24.68 → 34.68 s입니다(신호 10 s 빠지고 차단기 20 s). 서쪽 방향은 `BarrierManualTimed`입니다. 독일 신호 교차로 3곳을 지나는 경로(2,998 m, `2935de11a02e89`·`2bc02a5c438d0051`·`2bc02a5cd44d002d`)는 두 빌드 모두 세 prefab에 `traffic_light: true`였고 예상 시간도 199.3 s로 같았습니다.
- ✔ **작업 목적지**: snapshot의 `configs.job`(itcc, ostrava)으로 47.6 km(24 ms), `--job eco,marseille`로 67.5 km(40 ms) 경로를 냈습니다. △ 실제 게임의 job 구성 읽기(파이프 `configs`)는 job이 있는 상태에서 해 보지 않았습니다.

### 한계

- 페리·열차를 경로에 넣지 않습니다. 영국·코르시카·사르데냐와 본토 사이는 "No route"입니다(게임 경로 파일은 `gap`으로 표시). 설치하지 않은 지도 DLC 지역도 없습니다.
- 비용 모델(차로 종류별 속도, 벌점)은 손으로 정했습니다. 게임 GPS와 87% 겹쳤지만 다른 길을 고를 수 있고, 예상 시간은 맞지 않을 수 있습니다(도시 구역을 지나는 고속도로 110 s 대 실제 82 s, 일반도로 221 s 대 224 s).
- `lanes_ok`와 walker의 앞보기는 뒤 경로 prefab을 1.5 km(prefab 16개)까지만 봅니다(2026-12-01 전에는 다음 prefab 하나). 그보다 먼 곳이 요구하는 차로는 거기에 가까워져야 나타납니다. 앞보기는 차선 변경 없이 가는 거리만 비교하므로, 여러 길이 모두 경로를 놓치면 가장 멀리 가는 길을 고를 뿐 차선 변경이 가장 적은 길을 찾지는 않습니다. 여러 교차로에 걸친 차로 계획, 차로 변경 위치·시점은 판단 계층 몫입니다.
- 미리 낸 `route_lane_mismatch`는 시내에서 좌·우회전 차로를 1 km 넘게 앞의 교차로들부터 알릴 수 있습니다(위 검증의 신호 교차로 5곳). 판단 계층은 범위 안 첫 event의 방향만 쓰므로 방향은 예전과 같고, 시작이 빨라질 수 있습니다.
- SD 지도의 앞보기는 곡선 없는 prefab 너머를 보지 않습니다(walker는 봄).
- 곡선 없는 prefab은 가장 곧은 node로만 건넙니다(walker와 같음). 그런 prefab에서 꺾는 경로는 없습니다.
- walker는 경로의 (prefab, 진입 node)로만 경로를 압니다. 경로를 벗어나도 따로 알리지 않고(경로 event가 더 나오지 않음), 경로 위 도로에서의 진행 위치는 소비자가 `polyline`에 투영해야 합니다.
- 시작점은 캐시 폴리라인(차로들의 중심선)에 15 m·45°로 붙입니다. 옆 평행 도로가 가까우면 다른 도로에서 시작할 수 있습니다(1 m당 2 s 벌점으로 덜 고름).
- 도시만 있는 목적지, 실게임 job 구성 읽기, 실게임 주행 중 `--route`는 확인하지 않았습니다.

## 차로 그래프 내보내기(`--export-lane-graph`, 2026-11-30)

실제 지도의 한 구간(띠)을 차로 그래프 파일로 냅니다. 시뮬레이터가 그 도로에서 돌기 위한 파일입니다. 형식은 [docs/37](../../docs/game/37_lane_graph_file.md)(계약 C1, `version` 1)에 있고 여기서는 되풀이하지 않습니다. 코드는 `LaneGraph.cs`입니다. `Program.cs`에는 옵션 처리, walker가 지난 item 기록(`Trace`, 이 기능에서만 켬), `--from`의 높이 찾기(`GroundHeight`)만 더했습니다. 게임이 필요 없습니다.

```powershell
# 경로를 따라: 경로 파일(--plan-route 등)과 SD 지도 캐시
research/tools/dotnet10/dotnet.exe <빌드 폴더>/map_lane_provider.dll --export-lane-graph --snapshot <snapshot> --route <x.route.json> --out <graph.json>
# 경로 없이: walker 기본 선택으로 --distance-m(기본 30000)
research/tools/dotnet10/dotnet.exe <빌드 폴더>/map_lane_provider.dll --export-lane-graph --from -29944.2,-35825.3,181.6 --out <graph.json>
py -3 research/lane_graph_check.py <graph.json>
```

| 옵션 | 기본값 | 설명 |
|---|---|---|
| `--export-lane-graph` | — | 값 없음. 띠를 `--out`에 쓰고 끝냄(`--out` 필수) |
| `--from` / `--snapshot` | — | 시작. `--from x,y,heading_deg`(ROS world, heading은 +x에서 반시계 도, 높이는 가장 가까운 도로에서 찾음) 또는 snapshot 파일 |
| `--route` | — | 이 경로 파일의 item을 띠로 씀. `lanes_ok`는 SD 지도(`--sdmap-cache`)로 다시 채워 씀 |
| `--distance-m` | 30000 | 경로가 없을 때 walker가 갈 길이(마지막 item은 통째로 넣음) |

- **띠**: `--route`가 있으면 경로 파일의 item(도로·prefab), 없으면 walker가 시작 차로에서 기본 선택으로 지난 item입니다. 띠의 sector를 한 번에 열고(1 km 여유) item을 uid로 찾습니다.
- **차로**: 도로마다 그 방향 주행 차로 전부, prefab마다 내비 곡선 하나가 차로 하나입니다. 점은 차로 파일과 같은 차로 중심, 같은 1.5 m 표본입니다(소수 둘째 자리). 내비 곡선이 없는 prefab은 walker처럼 건너는 차로를 들어오는 차로마다 만듭니다(`curveless: true`, `rank` -1).
- **이음**: walker의 규칙 그대로입니다(위 "연결 규칙"). 도로→도로, 도로→prefab 진입 곡선, 곡선→`NextLines`, 곡선 끝→출구 도로(출구 순위), 곡선 없는 prefab 건너기. walker가 단차를 S자로 흡수하는 이음(도로 사이 0.5 m 초과, prefab 진입 0.1 m 초과)에는 `next_offset_m`(단차 거리)을 적습니다.
- **prefab에서 넣는 곡선**: 띠의 진입 node에서 모든 출구로 가는 곡선, 다른 node에서 띠의 출구로 들어오는 곡선. 다른 node끼리의 곡선(교차 교통)은 넣지 않습니다.
- **곁가지**: 띠 밖 출구 뒤, 띠 밖 진입 앞으로 300 m입니다. 마지막 도로는 곡선 매개변수로 자릅니다. 곁가지에 prefab이 있으면 가장 곧은 쪽(앞으로는 방향 변화가 가장 작은 출구, 뒤로는 그 node로 가장 곧게 들어오는 진입)의 곡선을 넣고 계속 갑니다(prefab 4개까지). 램프 대부분이 몇십 m 뒤 차로 분리 조각 prefab을 지나서입니다(처음 구현처럼 prefab에서 멈추면 고속도로 띠의 곁가지 51개 중 16개가 60 m 미만이었습니다).
- **`player_blocked`**(docs/37에 없는 칸, 2026-12-01, P1-7): 플레이어만 막는 건물(위 "연결 규칙" 6)이 그 차로를 가로지르면 `{"s": 차로 시작에서 지면 거리, "scheme": 이름, "wall": uid}`. AI 차량은 지나가므로 이음(`next`·`prev`)은 그대로 둡니다. 경로 띠의 시내 경로(`city`, 다시 계획한 4.4 km)와 작은 회전교차로 U턴 경로(셋째 주행 revision 15)에서 각각 11개, 모두 곁가지였습니다. 경로 item이 진입 node로 되돌아 나가면(U턴) 그 길의 곡선을 씁니다(예전에는 `no curves`로 실패).
- **`on_route`**: 경로 파일의 `lanes_ok`(도로), 경로 출구에 닿는 곡선(prefab)입니다. 경로가 없으면 띠의 차로는 모두 참, 곁가지는 거짓입니다. 2026-12-01부터 `lanes_ok`가 뒤 경로 prefab까지 보므로(위 "이어진 prefab 너머의 경로 차로"), 차로가 늘어나는 prefab 앞 도로에서는 새 차로로 이어지는 차로만 참입니다.
- **`route_item`**(docs/37에 없는 칸): 띠 자체의 차로(띠 도로의 모든 차로, 진입 node에서 띠 출구로 가는 곡선)면 참입니다. `on_route`는 차로 변경이 필요한 곳 앞에서 좁아서, 경로를 벗어났는지는 이 칸으로 봅니다(아래 △).
- **`class`·`speed_mps`**: 도로는 그 차로의 traffic lane 종류와 SD 지도의 종류별 속도(`SdMap.LaneSpeed`)입니다. 도시 구역 45 km/h 제한과 prefab 회전 제한은 넣지 않습니다. 곡선은 그 곡선을 지나는 경로의 node에 붙은 도로 중 가장 빠른 종류입니다.
- **`semaphores`**: 차로 파일 event와 같은 해석과 칸입니다(`descriptor_type`, `profile` 포함). 같은 `SemaphoreId`가 이어진 곡선에서는 첫 곡선에만 `s` 0으로 둡니다. `s_locator`는 그 곡선과 같은 prefab 안의 뒤 곡선에 투영합니다.
- **`entries`·`exits`**: `prev`(`next`)가 없고 그 앞(뒤) item이 띠에 없는 차로입니다. 띠 안에서 생기거나 끝나는 차로(차로 증가·감소)는 넣지 않습니다.
- 추가 칸: `route.end_reason`, `branch_m`(300), `route_item`, `curveless`. stdout 요약 한 줄에 차로 수, 길이, 파일 크기, 시간이 나옵니다.

검사(`research/lane_graph_check.py`)는 docs/37의 조건(id, 대칭, 이음 거리, 점 간격, 옆 차로 묶음, 경로만 따라가는 길)을 보고 요약을 냅니다. 깨진 파일이면 문제를 나열하고 종료 코드 1입니다. 시험은 `tests/python/test_lane_graph_check.py`입니다.

- ✔ 차로 파일과 같은 형상: 경로 없이 `snap-a` 30 km 띠에서 시작 차로를 따라간 차로가 한 번 실행 차로 파일(30 km) 점과 최대 0.7 cm였습니다(반올림). 단차 흡수가 있는 북유럽 일반도로·도시 10 km 3곳(`north-un22`·`north-city`·`junction-city-north`, 흡수 1–3 m 2–5번)은 `next_offset_m` 자리에서 walker와 같은 smoothstep으로 이어 붙이면 최대 1.2 cm였습니다. 곡선 없는 prefab 건너기(`north-un11`)는 0.6 cm였습니다. 프랑스 도시 경로 2.87 km(`--route`)는 경로 끝까지 0.7 cm, 고속도로 경로는 walker가 경로를 벗어나는 8.9 km까지 0.7 cm였습니다(아래 △의 차로 변경 지점에서 walker는 본선으로 갑니다).
- ✔ 고속도로 띠(`snap-a`에서 `--plan-route`로 30.8 km, 독일 고속도로): 검사 통과. 차로 1,623개(도로 816, 곡선 807), 차로 길이 합 111.6 km, 경로 길의 차로 수 변화 71곳(대부분 가속·감속 차로의 3→4→3), 곁가지 47개(나가는 23, 들어오는 22, 둘이 이어진 것 2), 신호 7개(모두 곁가지 끝 교차로, 그중 3개는 profile 칸을 찾지 못한 `UseProfile`), 2.55 MB, 8.6 s(지도 열기 6.8 s 포함).
- ✔ 도시 띠(2026-11-30 트럭 위치에서 2.87 km, 프랑스 도시): 검사 통과(차로 변경 없이 `on_route`만으로 끝까지 감). 차로 395개, 곁가지 29개, 신호 22개(키 17개), 386 KB, 4.1 s. 경로 위 신호 event 6개 모두 같은 차로의 `semaphores`와 `prefab`·`semaphore`·형식이 같고 `s`·`s_locator`가 0.01 m 안이었습니다. 교차로 `57be2c3c76b0001`: 경로 곡선 10번이 번호 0 `TrafficLightMinor`(차로 파일 event와 같음), 옆길에서 들어오는 곡선 7번이 번호 1 `TrafficLightMajor`입니다. 옆길에서 시작한 한 번 실행 차로 파일의 event도 번호 1 `TrafficLightMajor`였습니다.
- ✔ 차로 파일·scene·경로 파일 동일성: 커밋된 빌드와 이 빌드의 한 번 실행 3 km 차로 파일이 저장 snapshot 27개(`snap-a/e/f`, `v2/cases4`)와 도시 `--route` 1개에서 바이트 단위로 같았습니다. scene·경로 파일 코드는 바꾸지 않았습니다.
- △ 경로가 차로 변경을 요구하면 docs/37의 "`on_route` 차로만 `next`로 끝까지"가 성립하지 않습니다. 고속도로 띠는 4번의 차로 변경이 필요했습니다(감속 차로가 본선 옆에서 생겨 이어지는 차로가 없음). 검사는 그때 `route_item` 차로를 `next`와 `left`·`right`로 찾고(차로 변경 수를 요약에 냄), `--strict`면 문서대로 실패로 봅니다.
- △ 옆 차로 묶음 길이 5%: 짧은 곡선 도로에서 바깥 차로가 더 깁니다(띠마다 0–7개 묶음, 예 7.4 대 8.6 m). 검사는 차로 사이 거리 × 방향 변화 + 0.5 m까지 허용합니다.
- △ 둘이 이어진 곁가지: 나가는 곁가지와 들어오는 곁가지가 300 m 안에서 같은 prefab을 지나면 하나로 이어져 `entries`·`exits`가 없는 고리가 됩니다(고속도로 띠 2곳).
- △ 경로 파일이 트럭 뒤에서 시작하면(게임 GPS 경로) 그 item도 띠에 들어갑니다. 반대 방향 차로, 교차 교통, 제한속도는 넣지 않습니다(docs/37 범위 밖).

## 교차로 우선권 자료 (P2-5a, 2026-12-01)

prefab 서술자(`.ppd`, TruckLib.Models 0.4.2)의 교차 레코드(`Intersections`: `CurveId`, `Position`, `Radius`, `Flags`)와 내비 곡선의 `PriorityModifier`, `AdditivePriority`, `TrafficRule`, `Blinker`, `LowProbability`, `LimitDisplacement`를 실제 지도 값에서 읽은 결과입니다. 코드는 `JunctionDump.cs`(`--dump-junction-near`, `--dump-junction`, `--junction-stats`, `--junction-signs`)입니다. 이 자료로 차로 파일에 `junction`·`conflict` event를 냅니다(아래 "교차로·충돌 event"). 위 "차로 끝" 판정도 합류 레코드를 씁니다. 지도 전체: 서술자 1,912개, prefab 31,661개, 곡선 433,665개, 교차 레코드 324,444개(prefab 수 가중)입니다.

**교차 레코드** (✔ = 지도 전체에서 예외 없음, △ = 추정)

- ✔ 레코드는 묶음으로 나옵니다. 묶음 첫 레코드의 `Flags` 비트 4–7이 묶음 크기 n이고, 뒤따르는 n−1개 레코드의 `Flags`는 0입니다(서술자 기준 묶음 12,282개 모두). 비트 0–3은 늘 0입니다.
- ✔ 비트 16–18이 묶음 종류입니다: 1 = 갈라짐(모든 레코드가 곡선 시작, 0 m), 2 = 합쳐짐(모든 레코드가 곡선 끝), 0 = 교차(곡선 중간), 4 = 곡선 중간의 다른 교차. 묶음 크기는 갈라짐 2–4, 합쳐짐 2–5, 교차·종류 4는 늘 2입니다.
- ✔ 한 묶음의 레코드는 같은 점을 각 곡선에서 본 것입니다. `Position`을 곡선 시작부터의 미터로 읽으면 묶음 안 점 사이 거리 중앙값이 교차 0.08 m, 갈라짐 0 m, 합쳐짐 0.23 m입니다. 묶음 안 순서는 곡선 번호 오름차순이고 우선권과 상관없습니다. △ 합쳐짐 레코드의 `Position`이 곡선 `Length`보다 0.6 m쯤 긴 경우가 있습니다(`fr_r2_x_r1_t_narrow_tmpl` 곡선 29: 10.53 대 9.93).
- △ 종류 4: 두 곡선의 경로가 같은 출구 또는 같은 진입 node를 쓰는 교차가 89%입니다(종류 0은 2%). 같은 방향으로 가는 두 흐름이 차로를 바꾸며 엇갈리는 교차(예: 옆길 좌회전이 본선 직진의 먼 차로로 들어감)로 보입니다.
- △ `Radius`: 교차에서는 첫 곡선에서 다른 곡선이 2 m 안에 있는 구간 길이와 중앙값 0.85 m 차이(반경 중앙값 4.2 m), 합쳐짐에서는 합류점 앞에서 다른 곡선이 4.5 m 안에 있는 구간 길이와 1.2 m 차이(중앙값 10.9 m, 가속 차로 끝 39.3 m)입니다. 충돌 구역의 길이로 보이지만 정확한 정의는 모릅니다. 갈라짐(중앙값 12.3 m)은 어느 거리 기준과도 4 m 넘게 다릅니다.

**우선권** (`PriorityModifier`, 0–15)

| 값 | 놓인 곳(경로 단위, 지도 전체 prefab 가중 경로 수) |
|---|---|
| 12 | 주도로 직진(신호 있음 14,610, 없음 13,152), 회전교차로 원 안 곡선, 고속도로 본선(가속 차로 끝) |
| 11 / 10 | 주도로 우회전(7,156 / 3,448) / 좌회전(7,517 / 3,417) |
| 6 / 5 / 4 | 부도로 직진(2,725 / 2,170) / 우회전(6,489 / 3,286) / 좌회전(6,999 / 3,686), 회전교차로 진입 곡선 6, 가속 차로 6 |
| 0 | 진입·출구 짧은 곡선, 갈라짐 전 곡선(곡선의 71%) |
| 1, 2, 3, 7, 8, 9, 13, 14, 15 | 드묾(합 3,600 곡선). 뜻을 보지 않음 |

- ✔ 우선권은 곡선의 회전 부분(교차로 안 곡선)에 있고, 진입 곡선은 0입니다. 같은 서술자는 어디 놓여도 같은 값이라 주도로·부도로는 템플릿이 정합니다.
- ✔ 표지판 양보 T자(`fr_r1_narrow_x_r1_t_enter_tmpl` `2f99e818098718a1`, 양보 표지판 `give_road_fr` `3078b6e4eac30000`이 node 0 옆 6 m): node 0 접근로의 경로가 5(우회전)·4(좌회전), 주도로가 12(직진)·11(우회전)·10(좌회전)입니다. 신호 T자(`fr_r1_x_r1_t_narrow_tmpl` `57be2c3c76b0001`, `cr_1x1`)와 신호 2+1 T자(`fr_r2_x_r1_t_narrow_tmpl` `4ba11321f870001`, `cr_2x1`)도 같은 값이고, `TrafficLightMinor`(번호 0)가 걸린 접근로가 부도로(4/5), `TrafficLightMajor`(번호 1, 3)가 주도로(10–12)입니다.
- ✔ 회전교차로(`fr_r1_x_r1_sw_round_narrow_tmpl` `2f99e818294720b9`, `un_round_1-1_x_1-1_40m` `53191d572ca70067`): 원 안 곡선 12, 진입 곡선 6. 진입과 원은 합쳐짐 묶음(12 대 6)이고 교차 묶음은 없습니다.
- ✔ 교차·합쳐짐 묶음의 두 곡선은 대부분 우선권이 다릅니다(교차 98%, 합쳐짐 82%). 쌍은 "12 직진 대 4 좌회전", "10 좌회전 대 12 직진"(마주 오는 직진에 좌회전이 양보), "10 좌회전 대 4 좌회전"이 가장 많습니다. △ 높은 값이 우선이라고 보았습니다(표지판·신호 종류·회전교차로와 모두 맞음). 게임 AI가 이 값을 어떻게 쓰는지는 확인하지 않았습니다.
- △ `AdditivePriority`는 곡선 468개(서술자 46개 이하, 회전교차로 `r2xr2_sw_roundabout_4m` 등)뿐이라 뜻을 정하지 못했습니다.

**방향지시등** (`Blinker`): ✔ 회전하는 경로에 그 쪽 등이 있습니다(우회전 경로 28,092, 좌회전 25,599). 직진 경로의 오른쪽 등 4,320은 출구 램프, 왼쪽 등 2,932는 가속 차로 합류입니다. 회전교차로는 진입·원 안 곡선이 `NoBlinkerForced`, 출구 곡선만 `RightBlinker`라 경로 전체가 좌회전이어도 오른쪽 등입니다. 등은 그 동작을 하는 곡선에만 있어 경로 전체 회전과 다를 수 있습니다.

**교통 규칙** (`TrafficRule`, 곡선의 97%는 빈 값): `lane_add_o`(바깥 차로 추가, 3,268), `cross_end`(교차로 끝: 제한속도·우선권 초기화, 2,716), `lane_join`(차로 합류, 1,594), `lane_split`(차로 분리, 1,367), `cross_line`(정지선, 851), `no_escort`(폐기, 691), `limit_30`·`limit_80`·`limit_20`·`limit_8`·`limit_end`(제한속도), `escort_only`·`toll_small`·`no_trucks`·`buses_only`·`trucks_only`·`tr_bus_only`·`road_tram`·`rail_tram`·`no_trams`·`road`(접근 규칙), `physics`, `speed_bump_s`, `border_truck`. 정의는 `/def/world/traffic_rules.sii`이고 `--junction-stats`가 함께 냅니다. 양보·정지 규칙 토큰은 곡선에 없습니다(양보는 우선권 값, 정지 표지판은 지도 표지판 item뿐).

**그 밖**: `LowProbability`(곡선 6,682개)는 AI가 드물게 고르는 곡선(2차로 주도로에서 1차로 옆길로 꺾는 경로 등), `LimitDisplacement`(11,142개)는 △ AI 횡 이동 제한으로 보이나 확인하지 않았습니다.

## 교차로·충돌 event (P2-5b, 2026-12-01)

차로 파일과 옆 차로 파일(`.left`·`.right`)의 `events`에 `junction`과 `conflict`를 더합니다. 형식은 [docs/39](../../docs/driving/39_junction_conflicts.md)의 계약 C3입니다. 칸 이름과 뜻은 거기 있고 여기서는 되풀이하지 않습니다. 코드는 `JunctionEvents.cs`입니다. `Program.cs`에는 walker가 prefab을 지날 때 부르는 호출과 `RollingLane`의 보관·정리·쓰기만 더했습니다. 다른 event와 필드는 바뀌지 않습니다.

- `junction`은 경로가 내비 곡선으로 지나는 prefab마다 하나입니다. 고속도로의 차로 분리 조각처럼 교차로가 아닌 prefab도 들어갑니다(그런 곳은 대개 `priority` 0이고 `conflict`가 없음).
- `conflict`는 경로 곡선에 레코드가 있는 교차(종류 0 → `cross`), 합쳐짐(2 → `merge`), 종류 4(→ `cross_same_flow`) 묶음마다 하나입니다. 갈라짐(1)과 그 밖의 종류는 내지 않습니다. `others`가 비면 내지 않습니다.
- follow에서는 버린 점보다 앞의 event를 다른 event처럼 버립니다. 단, 경로가 아직 안에 있는 교차로(`s_end`가 첫 점보다 뒤)는 `junction`과 그 `conflict`를 모두 남깁니다.

**계약이 정하지 않은 곳에서 고른 규칙**

- **우리 흐름**: 진입 node의 진입 곡선 중 경로의 진입 곡선 시작점에서 1 m 안에서 시작하는 곡선들(소형차 전용 곡선 포함)이 우리 진입 차로입니다. `others`에서는 이 진입 곡선들에서만 `NextLines`로 닿는 곡선을 뺍니다. 다른 진입 곡선에서도 닿는 곡선은 다른 교통이 오므로 남깁니다. 경로가 prefab 안에서 시작하면 시작 곡선에 닿는 진입 곡선 전부를 우리 진입 차로로 보고, 시작점보다 뒤의 레코드는 내지 않습니다.
- **충돌 지점**: 레코드의 `Position`은 서술자 `Length` 기준 미터입니다. 그런데 Hermite 표본의 호 길이가 `Length`보다 긴 곡선이 많아서, 그대로 미터로 읽으면 한 묶음의 두 점이 1.3 m까지 벌어졌습니다(`un_cross_1-1_t_1-1` 합쳐짐 1.14 m). 그래서 `Position / Length`를 표본 호 길이의 같은 비율로 읽습니다. 이렇게 읽으면 합쳐짐 묶음의 두 점은 0.005 m 안입니다. 교차와 종류 4는 그래도 0.8 m까지 떨어져서(`un_*` 교차로 3곳), 레코드 점 4 m 안에서 두 곡선의 실제 교점(0.1 m 표본 선분의 교차)을 찾아 씁니다. 교점이 없으면 레코드 점을 씁니다. `s`는 우리 곡선의 그 점을 경로 점(합류 단차 흡수 뒤)에 투영한 거리입니다. **곡선 끝을 넘는 레코드**(2026-12-01, P1-11): 합쳐짐 레코드의 `Position`이 그 곡선의 `Length`보다 0.3 m 넘게 길면, 점은 그 곡선 다음 곡선들 위에 있습니다(`ger_r2_no_offset_x_r1_cross_tmpl` `4cd14de47826a1d4`: 곡선 20·38의 레코드 14.676·20.008 m는 곡선 31을 지나 곡선 4·37의 끝점(7104.95, 18838.46)에서 만나는 자리). 예전에는 곡선 끝에서 잘라 그 흐름의 `approach`가 실제 합류점보다 7.5 m 앞(곡선 31 시작점)에서 끝났습니다. 이제 우리 곡선은 경로의 다음 곡선을, 상대 곡선은 다음 곡선(여럿이면 가장 곧게 이어지는 것)을 남은 길이만큼 따라가 점을 정하고, `approach`도 그 점에서 거꾸로 그 곡선들을 지나 시작합니다. 상대 흐름이 그 전에 경로 곡선으로 들어가면 들어가는 곳(그 경로 곡선의 시작점)이 마지막 점입니다. 이때 마지막 점은 경로 위에 있지만 그 event의 `s` 점이 아닐 수 있습니다(한 묶음에 지점이 둘). 지도 전체에서 곡선 끝을 1 m 넘게 지나는 합쳐짐 레코드는 서술자 51개, prefab 281개, 레코드×prefab 799개입니다(아래 "지도 전체 대량 시험").
- **`approach`**: 상대 곡선의 충돌 지점에서 곡선을 거꾸로 따라갑니다. 앞 곡선(`PreviousLines`)이 여럿이면 우리 흐름이 아닌 곡선을 먼저 보고, 그중 이음에서 방향이 가장 곧게 이어지는 곡선을 고릅니다. 진입 곡선에 닿으면 그 node 너머 item으로 갑니다. 도로면 그 node에서 끝나는 같은 방향 차로 중 끝점이 진입 곡선 시작점에서 가장 가까운 차로입니다(1 m 안). 앞 도로가 여러 차로여도 그 곡선으로 이어지는 차로 하나입니다. 그 뒤로도 도로는 같은 규칙으로, prefab은 끝점이 1 m 안인 출구 곡선에서 가장 곧은 앞 곡선으로(회전교차로는 앞 원 prefab들을 거쳐) 그 흐름의 길이까지 갑니다. 길이는 충돌 곡선 자리의 제한속도(승용차 값, 없으면 트럭 값; `SpeedHistory`)로 planner의 예측 범위 `PredictionHorizonS` 8 s 동안 가는 거리이고, 제한속도를 모르면 80 m입니다(2026-12-10; 50 km/h면 111 m). 80 m에서는 회전교차로 원 위의 차가 정지선 21 m 앞의 트럭에게 처음 보여 설 시간이 없었습니다(sim `drive4-road1` s3, AI 56). 앞 곡선이 여럿이면 `PriorityModifier`가 가장 높은 곡선들 중에서 고릅니다(회전교차로는 진입 곡선보다 원 곡선). 가장 곧은 곡선만 보던 때는 원 `2f99e818ba0726ba` 곡선 40의 선이 곡선 33에서 남쪽 진입 도로로 빠져, 원을 돌아오는 AI 56이 80 m 안에 들어올 때(168.0 s)까지 선 위에 없었습니다. 이제 선은 원을 거꾸로 한 바퀴(177.7 m) 따라가고 AI 56은 원에 들어온 156.0 s부터 선 위에 있습니다. 점은 충돌 지점부터 거꾸로 3 m마다 보간하고(마지막 구간은 0.3 m를 넘을 때만), 충돌 지점을 향하는 순서로 씁니다. 1 m 안 차로가 없거나, 길이 끝나거나(node 너머 item 없음), 차로 없는 look, 곡선 없는 prefab이면 거기서 짧게 끝납니다.
- **`in_prefab_m`**: 상대 곡선의 충돌 지점까지 거리와, 거꾸로 따라간 앞 곡선들의 서술자 `Length` 합(진입 곡선까지)입니다. 80 m를 넘어도 끝까지 셉니다. 회전교차로 원 위의 곡선은 원을 거꾸로 돌다가 다른 진입 곡선에 닿으므로 `approach`보다 길 수 있습니다(`un_round_1-1_x_1-1_40m` 119.6 m).
- **`signal`**: 상대 곡선부터 같은 prefab의 진입 곡선까지 위 순서로 따라가며 처음 만나는, 해석 형식이 신호등(`TrafficLight`, `TrafficLightMinor`, `TrafficLightMajor`, `TrafficLightBlockable`)인 semaphore의 `{"prefab", "semaphore"}`입니다. 칸을 찾지 못한 `UseProfile`은 신호등으로 보지 않습니다(차로의 `traffic_light` event와 다름).
- 경로가 prefab 안에서 끝나 그 뒤 점이 아직 없으면, 그 prefab의 `junction`은 내고 마지막 점보다 뒤의 `conflict`는 경로가 이어질 때 냅니다.
- 숫자는 소수 둘째 자리(`turn_deg`는 첫째)로 씁니다.

**자체 점검**(`--junction-selftest`, 게임 불필요, 약 40 s)

```powershell
research/tools/dotnet10/dotnet.exe <빌드 폴더>/map_lane_provider.dll --junction-selftest [--out <차로 파일 폴더>]
```

작업 폴더(프로젝트 루트)의 `bridge/recordings/gt-path/offline/snap-*.json`, `offline/v2/cases4/snap-*.json`(`--snapshot-dir`로 변경)과 지도 위치 7곳(도시 출발 `--from -29944.2,-35825.3,181.6`, 아래 예의 양보 T자 두 방향, 회전교차로 두 곳, 가속 차로, 정지선 곡선이 있는 `at_r1_turn_x_r1_t`)에서 3 km(`--distance-m`) 차로를 만들고 다음을 봅니다.

- `approach` 마지막 점이 경로의 `s` 점에서 교차·종류 4는 0.5 m, 합쳐짐은 1 m 안. 아니면 그 점이 같은 `junction` 안의 경로 점에서 같은 거리 안(상대 흐름이 `s` 점 전에 경로로 들어감, `others_joining_before_s`로 셈; 2026-12-01 P1-11). 연속 점 간격 4 m 이하. 끝 방향이 교차는 경로와 5–175°, 합쳐짐은 45° 안. `approach_m`이 점 간격 합과 같고 그 흐름의 길이 이하, `in_prefab_m` > 0.
- `conflict`가 같은 prefab `junction`의 `s`–`s_end` 안. 경로의 `s` 점이 우리 곡선의 충돌 지점에서 0.5 m 안. `own_priority`가 그 경로 곡선의 `PriorityModifier`. `priority`가 경로 곡선의 0 아닌 첫 값. 방향지시등 구간과 정지선이 그 `junction` 안.
- 정리: 경로가 안에 있는 교차로 가운데에서 `Trim`하면 `junction`과 `conflict`가 남고, `s_end` 뒤로 `Trim`하면 빠짐.
- scene(2026-12-05, 43-2p): 출발점에서 follow처럼 반경 180 m scene 파일을 한 번 써서 읽습니다. `junction` 선마다 `prefab`이 소문자 16진 uid이고 읽은 지도의 prefab이며, `curve`가 그 prefab의 트럭 곡선이고, 점이 그 곡선을 `Scene.Step`(2 m)마다 뽑은 점의 `s0`부터와 0.01 m 안에서 같음. 다른 선에는 두 칸이 없음. 차로의 `junction` event 곡선 중 반경 안에 다 들어오는 트럭 곡선은 event의 `prefab` 문자열 그대로와 그 곡선 번호의 `junction` 선이 있음. 출력의 `scene` 칸에 파일·선·`junction` 선·prefab 수와 찾은 event 곡선 수를 씁니다.

✔ 2026-12-05 scene 점검: 파일 35개, 선 3,162개, `junction` 선 1,810개(파일마다 센 prefab 수의 합 121), event 곡선 132개를 찾았고 실패 0입니다. 곡선 0을 1로 적도록 바꾼 시험 빌드에서는 실패로 잡혔습니다(출력 상한 40개가 모두 "points from s0 0.00 are not that curve's samples", 종료 코드 1). 다른 칸(차로 35, `junction` 239, `conflict` 270, `others` 283, 신호 165, 정리 검사 26)은 수정 전(f5cd50b) 빌드와 같습니다.

✔ 2026-12-01 결과: 차로 35개, `junction` 220, `conflict` 262(교차 142, 합쳐짐 116, 종류 4 4), `others` 279(신호 163), 방향지시등 구간 35, 정지선 1, 정리 검사 26, 실패 0. 마지막 점 거리 최대 교차 0.029 m, 합쳐짐 0.005 m. 점 간격 최대 3 m. 끝 방향은 교차 최소 29.4°, 합쳐짐 최대 29.5°. 80 m 전에 끝난 `approach`는 36개입니다(길 끝 22: 다른 item이 붙지 않은 교차로 갈래, 곡선 없는 prefab 12, 차로 없는 look 2). 경로 끝(3 km) 너머라 쓰지 않은 `conflict`가 4개입니다. `--route-selftest`(11항목)와 `--game-route-selftest`도 통과했습니다.

✔ follow 재생(`--follow --snapshot -`, 가상 트럭이 25 m씩 2.5 km, `snap-a`·`v2/cases4/snap-north-un22`·`snap-un11min-fwd`): 첫 점보다 `s_end`가 앞인 `junction`은 없었고, 경로가 안에 있는 교차로의 `junction`이 첫 점보다 앞의 `s`로 남은 파일이 각 재생에 있었습니다. 옆 차로 파일에도 `junction`이 나왔습니다(`snap-a`에서 11번).

✔ 커밋된 빌드(cf1665a)와 비교(한 번 실행 3 km, `snap-a/e/f`, `v2/cases4` 24개, `--from` 3곳(도시, 가속 차로, 프랑스 진입로 합류) 모두 30개): `points`, `end_reason`, 최상위 필드, 기존 형식 event가 모두 같았습니다. 다른 것은 더해진 `junction` 195개와 `conflict` 226개뿐입니다. 한 번 실행 시간은 도시 3 km에서 두 빌드 모두 4.3–4.6 s였습니다.

**크기**: 상대 흐름 하나가 점 28개라 약 0.7 KB입니다. 프랑스 도시 3 km(prefab 25, `conflict` 43)는 69.8 → 109.4 KB(+39.6 KB, 1 km당 약 13 KB), 북유럽 일반도로(`snap-un11min-fwd`, `conflict` 24)는 25.8 → 46.6 KB였습니다. 고속도로는 1–3 KB 늘었습니다. follow 파일(앞 1 km, 뒤 300 m)은 도시에서 약 15–20 KB 늘어나는 셈입니다.

**예** (`--from`, 한 번 실행)

- 도시 신호 T자 `57be2c3c76b0001`(`fr_r1_x_r1_t_narrow_tmpl`, (-29955, -35826)), 도시 출발에서 부도로 우회전: `junction` s 10.83–37.36, `turn_deg` -90, `priority` 5, 오른쪽 등 22.43–34.45. `conflict`는 합쳐짐 하나(s 34.45, 반경 10.9, `own_priority` 5)이고 상대는 주도로 직진 곡선 19(우선권 12, `signal` 번호 1 = `TrafficLightMajor`, `approach` 79.9 m, `in_prefab_m` 33.1)입니다. 우회전은 다른 흐름과 교차하지 않습니다. 같은 접근로의 좌회전(`--from -29959.9,-35826.0,184`, 곡선 12→17→5→8)은 `priority` 4, `turn_deg` 88.6이고 교차 둘과 합쳐짐 하나입니다. s 9.72 교차의 상대는 주도로 좌회전 곡선 4(10, 번호 3), s 11.89 교차는 주도로 직진 곡선 19(12, 번호 1), s 27.43 합쳐짐은 반대쪽 주도로 직진 곡선 2(12, 번호 3)입니다.
- 도시 신호 2+1 T자 `4ba11321f870001`(`fr_r2_x_r1_t_narrow_tmpl`, (-29980, -35572), 같은 경로 s 281.2): 부도로(`TrafficLightMinor` 번호 0) 우회전, `priority` 5, 오른쪽 등 294.01–304.99. 합쳐짐 s 304.99(반경 11.3)의 상대는 곡선 6(12, 번호 1, `approach` 80 m, `in_prefab_m` 34.1)입니다.
- 양보 T자 `2f99e818098718a1`(`fr_r1_narrow_x_r1_t_enter_tmpl`, 신호 없음): 부도로 우회전(`--from -6948.5,-43693.3,79.8`)은 `priority` 5, 합쳐짐 s 8.23 하나(상대 주도로 직진 곡선 18, 12)입니다. 좌회전(`--from -6948.3,-43690.6,95`)은 `priority` 4, `turn_deg` 78.4이고 교차 s 2.96(주도로 직진 18, 12), 교차 s 4.41(주도로 좌회전 16, 10), 합쳐짐 s 14.35(주도로 직진 2, 12)입니다. `signal`은 모두 `null`입니다.
- 회전교차로 진입 `2f99e818294720b9`(`fr_r1_x_r1_sw_round_narrow_tmpl`, `--from -7181.53,-44998.55,52.2`, 직진 통과): `priority` 6, 오른쪽 등은 나가는 곡선(60.02–80.39)에만 있습니다. 진입 합쳐짐 s 31.03(`own_priority` 6, 반경 7.4)의 상대는 원 곡선 13(12, `in_prefab_m` 48.7)이고, 원 위에서 다음 진입이 들어오는 합쳐짐 s 51.9(`own_priority` 12)의 상대는 진입 곡선 21(6)입니다. `53191d572ca70067`(`un_round_1-1_x_1-1_40m`, `--from 1288.1,31399.1,-154.2`)도 같은 모양입니다: 진입 합쳐짐 s 57.59(6 대 원 곡선 12, `in_prefab_m` 119.6), 원 위 합쳐짐 s 80.89(12 대 진입 곡선 24의 6).
- 고속도로 가속 차로 `4e20e1641acf1cc0`(`ger_hw3-hw3_exit_tmpl`, `--from -11777.6,994.1,-5.93`): `junction` s 75.66–134.90, `turn_deg` 0, `priority` 6, 왼쪽 등 92.43–132.72. 합쳐짐 s 132.72(반경 39.3, `own_priority` 6)의 상대는 본선 곡선 5(12, `approach` 80 m, `in_prefab_m` 56.8)입니다. 기존 `lane_end`(s 123.79, `left`)와 같은 곳입니다. planner는 `turn_deg` ±20° 안의 합쳐짐이라 이것을 양보 판단에서 뺍니다(docs/39).
- 정지선(`cross_line`): `42bf29dc354f7461`(`at_r1_turn_x_r1_t_tmpl`, `--from 9630.93,-15884.71,13.9`) 우회전에서 `stop_line_s` 15.61입니다(`junction`과 신호 event는 s 15.0). 저장 snapshot 경로에는 `cross_line` 곡선이 없었습니다(지도 전체 851 곡선).

## 제한속도와 정지 표지판 (P2-8, 2026-12-01)

planner는 SDK에서 제한속도를 표지판을 지난 뒤에야 받습니다. 그래서 낮은 제한(램프, 마을 진입) 앞에서 미리 줄이지 못합니다. 이 절은 게임이 보고하는 제한속도를 지도의 무엇이 만드는지 조사한 결과와, 그것으로 차로 파일에 낸 `speed_limit` event, `junction`의 `stop_sign`·`give_way_sign`입니다. 코드는 `SpeedLimits.cs`입니다. `Program.cs`에는 walker가 조각을 낼 때 부르는 호출, `RollingLane`의 상태·보관·쓰기, follow 재시작 때 상태 넘기기만 더했습니다.

### 게임 제한속도를 만드는 것

자료는 모두 설치 게임의 정의와 지도에서 읽습니다(TruckLib, 읽기 전용).

| 무엇 | 어디 | 내용 |
|---|---|---|
| 나라 기본값 | `/def/country/<나라>/speed_limits.sii`의 `country_speed_limit`(`vehicle_speed_class: truck`, `car`) | 차로 속도 등급(`lane_speed_class`)마다 `limit`(시외), `urban_limit`(시내), 트럭은 `max_limit`(트럭 상한). 독일 트럭: `local_road` 60/50/60, `expressway` 80/50/80, `motorway` 80/80/80. 나라 번호는 `/def/country/<나라>.sui`의 `country_id`, 지도 node의 `ForwardCountry`·`BackwardCountry`가 그 번호입니다 |
| 차로 속도 등급 | `/def/world/traffic_lane.sii`의 `traffic_lane_data`의 `speed_class` | road look의 차로 종류(`traffic_lane.road.local` → `local_road`, `.expressway` → `expressway`, `.motorway*` → `motorway`) |
| 표지판 | 지도 sign item의 모델(`/def/world/sign*.sii`의 `sign_model`)에 적힌 `traffic_rule` | 예: `speedlimit_60_de` → `traffic_rule.limit_60`. 규칙 있는 모델 1,243개. 도시 표지판처럼 템플릿(`sign_templ.*`)을 쓰는 표지판도 모델의 규칙을 가집니다 |
| 규칙 값 | `/def/world/traffic_rules.sii`의 `traffic_rule_data` | `rule: "speed_limit"`, `num_params[0]` = km/h(0 = 해제). `str_params[]: "truck_all"`이면 트럭만(`limit_60_t`), 둘째 `num_params`가 1이면 그 차종 제외(`limit_80_60` = 트럭 제외 80 + `limit_60_t`). `impl_reset`(`str_params: "implicit"`)은 암묵 해제이고 `cross_end`(교차로 끝), `city_start`·`city_end`, `motorway_st`·`motorway_end`·`expressw_st`·`expressw_end`, `lane_join`·`lane_add_o`·`lane_add_i`가 포함합니다. `rule: "lane"`은 차로 속성입니다(`urban_area` start/end, `motorway`·`expressway` start/end) |
| prefab 곡선 | 서술자 내비 곡선의 `TrafficRule` | `limit_30`·`limit_80`·`limit_20`·`limit_8`·`limit_end`, `cross_end`, `lane_join` 등(아래 지도 전체 수) |
| 교통 구역 | 지도 `TrafficArea` item의 `Rule` | `city_area`·`village_area`·`city_xl_area` → 도시(`urban_area`). `gas_area`·`truck_stop`·국경·회사 부지류는 `limit_30`과 `no_pl_limit`("No player speed limit") |

- ✔ AI 차량의 `speed_limit` 경로 규칙이 지도 표지판 15 m 안에 있던 것([docs/34](../../docs/game/34_game_traffic_state.md))과 같은 출처입니다.
- prefab 서술자 안 표지판(`Signs`)과 표지판 템플릿 안의 부품은 보지 않았습니다. 두 주행 경로 주변 prefab의 서술자 표지판에는 규칙 있는 모델이 없었습니다(`--speed-trace`의 `prefab_sign` 0개).

### 모델 (두 주행 기록에 맞춤)

트럭의 제한속도는 경로를 따라 아래 상태로 정합니다. 각 줄 끝은 근거입니다(✔ 기록과 맞음, △ 정의만 보고 정함).

1. **기본값**: 나라 트럭 표의 등급 값, 도시면 `urban_limit`. ✔ 도시 안 일반도로 50(첫 주행 시작), 시외 `local_road` 60, `motorway` 80.
2. **제한 표지판**: 게시값 = min(표지판 값, 그 등급의 트럭 `max_limit`). 트럭 전용 규칙은 그 값. ✔ `limit_120`·`limit_130` → 80(`expressway`·`motorway` 상한 80), `limit_60` → 60, `limit_80_60` → 60.
3. **해제 표지판**(`limit_end`): 게시값을 지우고 기본값. ✔ 둘째 주행 s 1645(60 그대로).
4. **암묵 해제**(`impl_reset`): 모든 차 대상 게시값만 지웁니다. 트럭 전용 게시값(`limit_80_60`의 60)은 남습니다. ✔ `motorway_st`가 일반 60을 지워 80(첫 주행 s 4299), `expressw_st`는 트럭 전용 60을 남겨 60 그대로(s 3053). 둘 다 지운다고 하면 s 3053에서 80이 나와 SDK와 다릅니다.
5. **등급 표지판**: `motorway`·`expressway` start는 등급을 그것으로, end는 `local_road`로 바꿉니다. 차로 종류 등급이 다른 도로에 들어가면 풀립니다. ✔ 둘째 주행에서 차로 종류가 `motorway.low_density`인 도로의 고속도로 끝 표지판 → 60(`local_road` 시외). `expressway`였다면 80입니다.
6. **도시**: 도시 구역 진입과 `city_start`는 도시, `city_end`와 마지막 도시 구역 이탈은 시외입니다. 가장 나중 것이 이깁니다. △ 두 주행에서는 도시 경계에서 게시값이 있어 구별되지 않았습니다.
7. **교통 구역 제한**: 제한 있는 구역(`gas_area` 등의 `limit_30`) 안에서는 그 값, `no_pl_limit` 구역 안에서는 0(제한 없음). △ 기록 없음.
8. **표지판이 붙는 차로**: 표지판 -Z축(마주 보는 교통의 진행 방향)과 60° 안으로 달리는 가장 가까운 주행 차로(도로 차로나 prefab 곡선, 소형차 곡선 포함) 하나, 12 m 안. prefab 곡선이면 그 곡선과 1 m 안에서 함께 지나는 곡선(한 진입 차로가 회전별로 갈라지는 부분)도 포함합니다. ✔ 첫 주행 s 2707의 `city_end`는 오른쪽 차로(3.9 m)에 붙고 트럭은 왼쪽 차로였습니다. SDK는 60 그대로였습니다. 같은 방향 모든 차로에 붙는다고 하면 그 해제로 80이 나옵니다. 일부 표지판 모델의 `traffic_rule_lane_count: 1`(램프 제한 표지판)은 쓰지 않습니다(모두 한 차로).

같은 자리(0.5 m 안)의 표지판은 해제·등급 변경을 먼저, 제한을 나중에 적용합니다(한 기둥의 "자동차전용도로 끝" + "60"). 시점은 표지판을 차로에 투영한 곳, 곡선 규칙은 그 곡선의 시작입니다.

### 기록 주행과 대조

`bridge/recordings/20261201-010731-6e11b4e7`(첫 주행, 독일 도시·일반도로·자동차전용도로·고속도로, 5.3 km)과 `20261201-023026-702b3e07`(둘째, 고속도로 → 일반도로, 2.2 km)의 `/ets2/ground_truth/ego/pose`와 `/ets2/vehicle/powertrain`(`speed_limit_mps`)을 읽었습니다(`apps/learn/.venv`의 `mcap`, 읽기 전용). 위치 0.5 s마다 snapshot을 만들어 `--follow --snapshot -`로 재생하고, 모든 revision의 `speed_limit` event를 주행 궤적에 투영했습니다. SDK 변화 위치는 두 powertrain 표본 사이 시각의 위치입니다.

| 주행 | SDK 변화(차로 위) | 맞춘 것 | 놓친 것 | 더 낸 것 | 위치 차(예측 − SDK) | 트럭 위치의 값이 SDK와 같은 표본 |
|---|---|---|---|---|---|---|
| 첫 주행 | 4 | 4 | 0 | 1 | +0.76, +0.95, +1.53, +1.84 m | 626/627 |
| 둘째 | 1 | 1 | 0 | 0 | +1.44 m | 263/264 |

- 맞춘 변화: 50 → 60(`limit_60`, s 2684), 60 → 80(`limit_120`, 트럭 상한, s 3089), 80 → 60(`limit_60` + 자동차전용도로 끝, s 4064), 60 → 80(`motorway_st`, s 4298), 둘째 80 → 60(고속도로 끝, s 1449).
- SDK는 늘 표지판보다 0.8–1.8 m 먼저 바뀌었습니다. 자세 기준점(트럭 원점)과 게임이 규칙을 적용하는 차량 위치의 차이로 보입니다. planner는 ±2 m로 보면 됩니다.
- 다른 표본 하나씩은 변화 지점의 0.5 s 표본(SDK가 먼저 바뀜)입니다.
- 더 낸 1개: 트럭이 오른쪽 차로로 잠깐 잡힌 경로(t 252 s)에서 그 차로의 `city_end` 뒤 80 → `limit_80_60`으로 60이 나왔습니다. 트럭 차로는 계속 60이었고 같은 값이라 planner에게는 변화가 없습니다.
- 기록에서 뺀 SDK 변화: 차로 밖(회사 부지, 시작 30 s)의 0, 첫 주행 s 436–452의 0·NaN(트럭이 지도 차로 밖), 둘째 s 1269의 0.02 s 동안의 0, 기록 끝의 NaN.
- 조사 도구: `--speed-trace <궤적>`(위 옵션). 기록 변환·재생·대조 스크립트는 세션 scratch에만 있고 저장소에는 넣지 않았습니다.

### 차로 파일의 `speed_limit` event

```json
{"type": "speed_limit", "s": 114.76, "limit_mps": 16.67, "source": "sign", "truck": false, "rule": "limit_60"}
{"type": "speed_limit", "s": 349.61, "limit_mps": 22.22, "source": "default", "truck": true, "rule": "motorway_st"}
```

(첫 주행 s 3950에서 한 번 실행: 60 표지판, 고속도로 시작에서 해제되어 독일 트럭 고속도로 기본 80. 승용차는 제한 없음이라 `truck`이 참.)

| 칸 | 뜻 |
|---|---|
| `s` | 새 제한이 시작되는 곳(다른 event와 같은 기준, 소수 둘째 자리) |
| `limit_mps` | 새 트럭 제한(m/s, 소수 둘째 자리). 0은 제한 없음(SDK와 같은 뜻), `null`은 정할 수 없음(나라 표가 없음) |
| `source` | 새 값이 어디서 오는가: `sign`(표지판 게시값), `rule`(곡선 규칙의 게시값, 교통 구역 제한), `default`(나라 기본값: 해제, 등급·도시·나라가 바뀜) |
| `truck` | 같은 자리 승용차 제한과 다름(트럭 전용 규칙, 트럭 상한, 트럭 기본값) |
| `rule` | 바꾼 규칙 토큰(`limit_60`, `motorway_st`, `city_area` 등). 도로가 바뀌어(등급·나라) 생긴 변화는 `null` |

- 값이 실제로 바뀌는 곳만 냅니다. 0.5 m 안의 규칙은 함께 적용한 뒤 비교합니다.
- `rule`은 요청 형식에 더한 칸입니다. `source`가 `default`인 변화가 교차로 끝 해제인지, 고속도로 시작인지, 도시 이탈인지를 가리려면 필요했습니다.
- **최상위 `speed_limit_mps`**: `points[0]`의 제한(같은 단위, 모르면 `null`). 기존 칸 뒤에 붙습니다. follow에서 앞 점을 버리면 버린 구간의 마지막 event 값이 됩니다.
- 옆 차로 파일(`.left`·`.right`)도 같은 event를 냅니다. follow에서는 버린 점보다 앞의 event를 버립니다. 마지막 점보다 뒤(점 간격 안)의 event는 경로가 이어질 때 냅니다.
- **경로 시작의 상태**: walker는 앞으로만 가므로, 시작 차로를 거꾸로 1.5 km까지 따라가 그 표지판·곡선 규칙·구역을 적용한 상태에서 시작합니다. 거꾸로 갈 길이 하나가 아닌 곳(앞 곡선이 여럿인 prefab 곡선, 다른 차로가 합쳐지는 곳)에서 멈춥니다. 다른 접근로의 제한 표지판을 잘못 가져오지 않기 위해서입니다(처음 구현은 교차로 너머 다른 접근로의 `limit_30`을 가져와 30을 냈습니다). 멈춘 곳 너머의 게시값은 모르므로 기본값으로 봅니다. prefab 안에서 시작해 도로가 없으면 그 prefab node의 나라와 붙은 도로의 등급을 씁니다. 한 번 실행의 stdout 요약 `speed_history`에 따라간 조각 수·길이와 시작 상태가 있고, 환경변수 `SPEED_DEBUG=1`이면 stderr에 조각마다 적용한 규칙과 조각 주변 표지판이 붙은 차로를 씁니다.
- **follow의 재시작**: 차로 변경이나 교차로에서 경로를 벗어나 새 경로를 만들 때(트럭이 옛 경로에서 차로 폭 2배 안), 옛 경로의 트럭 위치 상태를 새 경로에 넘깁니다. 옆 차로 파일도 따라가는 차로의 트럭 위치 상태로 시작합니다. 한 번 실행과 그 밖의 재시작은 위의 거꾸로 따라가기를 씁니다. △ 그래서 한 번 실행에서 트럭이 게시 구간 안에서 차로를 바꾼 뒤라면 시작 값이 틀릴 수 있습니다(첫 주행 s 3000에서 시작하면 다른 차로의 `limit_50`을 가져와 50, SDK는 60).

### 정지·양보 표지판 (`junction` event)

`junction`(계약 C3)에 선택 칸 `stop_sign: true`, `give_way_sign: true`를 더합니다. 해당할 때만 쓰고 기존 칸은 그대로입니다.

```json
{"type": "junction", "s": 25.04, "s_end": 51.58, "prefab": "49ce22980a8f088a", "turn_deg": -90, "priority": 5,
 "blinkers": [{"s": 35.51, "s_end": 48.67, "side": "right"}], "stop_line_s": null, "stop_sign": true}
```

- 정지 표지판은 규칙 `stop`(모델 예: `stop_de`, `stop_fr`), 양보는 `give_way`·`give_way_m`(`give_road_*`)인 sign item입니다. 위 8번 규칙으로 차로에 붙입니다. 정지·양보 규칙은 곡선에는 없습니다.
- 교차로(경로 곡선에 0 아닌 우선권이나 `conflict`가 있는 prefab)는 그 앞 50 m 안의 경로 차로에 붙은 표지판과, 경로 곡선의 첫 `conflict`(없으면 끝) 앞에 붙은 표지판을 가집니다. 표지판이 진입 차로가 회전별로 갈라진 뒤에 서 있으면 다른 회전 곡선에 더 가까워서, 그 prefab에서 우리 진입 차로만 쓰는 곡선(다른 진입이 닿지 않는 곡선)에 붙은 표지판도 셉니다(prefab 안 시작은 그 곡선에 닿는 진입이 한 node일 때).
- ✔ 독일 `mod_ger_67`(`49ce22980a8f088a`, `stop_de` `4b45278ca1ec0001`이 진입 곡선 4.7 m), 프랑스 `fr_r1_x_r1_t_narrow_tmpl`(`2f99e8188a8733bb`, `stop_fr` `2f99e818390739be`이 우회전 곡선 쪽 6.1 m, 경로는 좌회전), 양보 T자 `2f99e818098718a1`의 우회전·좌회전 접근(둘 다 `give_way_sign`, 우선권 5/4)에서 맞게 나왔습니다. 정지선 곡선이 있는 `at_r1_turn_x_r1_t` 우회전은 `give_way_sign`이었습니다.
- △ 게임 AI가 이 표지판 앞에서 서는 위치(정지 규칙 주석: 가까운 교차로나 `cross_line`으로 옮김)는 보지 않았습니다. `priority`가 부도로 값(4–6)이 아닌데 표지판이 붙는 경우는 세지 않았습니다.

### 지도 전체 (`--sign-stats`, 1.62.3.3, 약 45 s)

- 규칙 있는 sign item 31,348개: `give_way` 6,963, `limit_50` 3,219, `give_way_m` 2,781, `limit_70` 2,478, `limit_end` 2,377, `limit_80` 1,900, `motorway_st` 1,513, `limit_60` 1,335, `limit_30` 1,305, `limit_100` 1,214, `stop` 1,203, `motorway_end` 1,012, `limit_110` 1,004, `limit_90` 941, `limit_40` 629, `limit_120` 368, `city_start` 328, `city_end` 262, `limit_130` 152, `expressw_st` 106, `expressw_end` 79, `limit_80_60` 59, `motorway_en2` 35, 그 밖 85.
- 표지판에서 붙는 차로까지(3 m 단위, 12 m 넘거나 방향 맞는 차로 없음): 제한 770 / 9,927 / 3,803 / 53 / 없음 136(0.9%), 해제 50 / 1,679 / 641 / 2 / 5, 해제·등급 106 / 2,252 / 969 / 1 / 7, 양보 702 / 6,959 / 1,359 / 79 / 645, 정지 187 / 664 / 90 / 25 / 237(20%). 제한 표지판은 거의 9 m 안에 있어 12 m에서 끊었습니다. 붙지 않는 정지 표지판 237개는 보지 않았습니다(회사 부지 출구 등 지도 차로가 없는 곳으로 보임 △).
- prefab 곡선 규칙(prefab 수 가중): `lane_add_o` 3,268, `cross_end` 2,716, `lane_join` 1,594, `limit_30` 435, `limit_80` 77, `limit_end` 63, `speed_bump_s` 16, `limit_20` 12, `limit_8` 8. 두 주행 경로의 독일 교차로 prefab에는 `cross_end`가 없었고, 게시값은 교차로를 지나도 남았습니다(첫 주행 s 4064의 60이 prefab 둘을 지나 s 4299까지).
- 교통 구역: 도시 `city_area` 284, `village_area` 159, `city_xl_area` 39. `no_pl_limit`이 있는 구역 `gas_area` 236, `company_area` 161, `border_cross` 26, `rest_area` 25 등. 제한만 있는 구역 `limit_50` 70, `limit_30` 35, `speed_bump`(20) 20 등.
- 나라 트럭 기본값(시외/시내/상한): 독일 60/50/60·80/50/80·80/80/80(`local_road`·`expressway`·`motorway`), 프랑스 80/50/80·80/50/80·90/90/90, 영국 50/30/50·60/30/60·60/60/60, 스웨덴 `local_road` 70/50/80(상한이 기본보다 큼). 36개국 모두 트럭 표가 있습니다.

### 자체 점검과 비교

- `--sign-selftest`(약 15 s): 정의(독일 트럭 표, `limit_80_60`·`limit_60`·`limit_end`·`city_start`·`motorway_end`·`cross_end`·`stop`·`give_way`·`city_area` 해석), 두 주행 위치 4곳(시작 값과 SDK 변화 지점의 event, 다른 event 없음), `--junction-selftest`의 지도 위치 7곳과 정지 표지판 교차로 2곳의 표시를 봅니다.
- ✔ 2026-12-01: 실패 0. 주행 위치 4곳의 시작 값(50, 60, 80, 80)과 변화 5개가 모두 맞고 위치 차는 +0.76–+1.85 m입니다(`d1-truck60`은 자동차전용도로 시작 표지판을 지나도 트럭 60이 남는 경우). 지도 위치 7곳의 교차로 34개 중 `give_way_sign` 9개, 정지 표지판 교차로 2곳 모두 `stop_sign`.
- ✔ 기존 점검: `--junction-selftest`(차로 35, `junction` 220, `conflict` 262, 실패 0, 숫자 모두 전과 같음), `--route-selftest`(형식 6 캐시 사본, 12항목 통과), `--game-route-selftest` 통과.
- ✔ 수정 전 빌드(HEAD)와 비교(한 번 실행, P1-6 비교 경로 23개: 고속도로 30 km, 시내 3 km 경로, 요금소, 둘째 주행 경로 등): 새 `speed_limit` event, 최상위 `speed_limit_mps`, `junction`의 두 칸을 글자로 지우면 23개 모두 바이트 단위로 같았습니다. 새 event는 `speed_limit` 26개, `stop_sign` 5개, `give_way_sign` 13개입니다. 예: 요금소 경로에서 부스 곡선 `limit_30` → 30(`rule`), 그 뒤 `cross_end` → 90(프랑스 `motorway`), 둘째 주행 SD 경로 끝 `truck_stop` 구역 → 0.
- **크기**: event 하나가 약 100 바이트입니다. 시내 3 km 경로 105,192 → 105,775 바이트(+583, event 5개와 양보 표시 2개, 1 km당 약 0.2 KB), 프랑스 도시 3 km(`--from -29944.2,-35825.3,181.6`) 109,359 → 109,937 바이트. 첫 주행 follow 재생의 차로 파일 중앙값은 31,171 → 31,399 바이트였습니다.
- **시간**: 한 번 실행은 정의를 읽느라 약 1.4 s 늘었습니다(시내 3 km 4.1–4.3 → 5.5–5.6 s; 표지판 정의 정규식 읽기 약 1.2 s). follow 재생(첫 주행 758주기)에서는 주기 중앙값 0.09 ms, 갱신 주기 중앙값 56 → 53 ms로 차이가 없었습니다.

### 한계 (제한속도·정지 표지판)

- 근거 주행은 독일 두 번뿐입니다(변화 5개). 도시 출입 구역 대 표지판의 우선, 구역 제한·`no_pl_limit`(회사·주유소 0), 트럭 전용 제한이 다른 해제를 견디는지(교차로 끝 `cross_end`), 다른 나라 표는 기록으로 확인하지 않았습니다 △.
- 표지판이 한 차로에만 붙는다는 것은 한 사례(첫 주행 s 2707 `city_end`)로 정했습니다. 다른 차로의 값은 확인하지 않았습니다 △.
- 표지판 템플릿 부품, prefab 서술자 안 표지판의 규칙은 보지 않습니다.
- 시작 상태는 뒤로 하나의 길만 따라가므로 차로가 합쳐지는 곳 너머의 게시값을 모릅니다(위 "경로 시작의 상태").
- SDK는 지도 차로 밖(회사 부지, 차로에서 벗어남)에서 0이나 NaN을 냅니다. 차로 파일은 그것을 예측하지 않습니다.

## 회사 야드 파일(`--export-yard`, 2026-12-03, S33)

회사 item 하나의 자리·윤곽·장애물·입구·문·trigger를 야드 파일 하나로 냅니다. 다음 묶음의 `yard_planner_node`가 읽습니다. 형식은 [docs/42](../../docs/learning/42_trajectory_yard_sample_contracts.md)의 C6(`version` 1)이고 여기서는 되풀이하지 않습니다. 연구 S24([research/yard_parking](../../research/yard_parking/README.md))의 `extract/`(C#: 자리, UI 지도 점, trigger, 주변 도로·곡선)와 `make_scenarios.py`(다각형 고리, 입구 규칙, 안쪽 법선)를 옮긴 것입니다. 코드는 `YardExport.cs`이고, `Program.cs`에는 옵션 처리와 `World.Index`(셀별 도로·prefab, 입구 옆 교통 찾기)만, `LaneGraph.cs`에는 `GameVersion`을 공개로 바꾼 것만 더했습니다. 게임이 필요 없습니다. 지도 전체를 한 폴더로 내는 야드 라이브러리(C8)와 입구의 차로는 아래 "야드 라이브러리"(S39)에 있습니다.

```powershell
# 연구 야드 7곳과 지도 전체 목록(지도 전체를 읽음, 약 1.5–3분)
research/tools/dotnet10/dotnet.exe <빌드 폴더>/map_lane_provider.dll --export-yard --prefab-uid 40c8c804fe4f1977,40e3269052cf0001,40c8c804cd8f0eff,002935dec6108589,002935ded3d05db0,002935deacf0c2d2,04a675511e0b0001 --out <폴더> --export-yard-catalog <companies.csv>
# 회사와 도시로(지도 전체), 지점 근처로(그 주변 sector만 읽음, 약 15 s)
research/tools/dotnet10/dotnet.exe <빌드 폴더>/map_lane_provider.dll --export-yard --company kaarfor.lyon --out <폴더>
research/tools/dotnet10/dotnet.exe <빌드 폴더>/map_lane_provider.dll --export-yard --near -24414,-23781 --radius-m 300 --out <폴더>
# 야드 라이브러리(C8): 지도 전체를 한 번 읽어 <뿌리>/<게임 판>/에 씀(약 3분). 같은 판이 있으면 바로 up to date
research/tools/dotnet10/dotnet.exe <빌드 폴더>/map_lane_provider.dll --export-yard-library bridge/recordings/yards [--force]
# 연구 추출과 대조(표준 라이브러리만), 라이브러리·입구 차로 점검, C1 파일과 대조, 합성 입력 자체 점검
py -3 bridge/map_lane_provider/yard_check.py --yards <폴더> --catalog <companies.csv>
py -3 bridge/map_lane_provider/yard_check.py --library bridge/recordings/yards/1.62.3.3 --yards bridge/recordings/yards/1.62.3.3 --catalog bridge/recordings/yards/1.62.3.3/companies.csv
py -3 bridge/map_lane_provider/yard_check.py --yards <폴더> --graph <C1 파일> [...]
research/tools/dotnet10/dotnet.exe <빌드 폴더>/map_lane_provider.dll --yard-selftest
```

| 옵션 | 기본값 | 설명 |
|---|---|---|
| `--export-yard` | — | 값 없음. 고른 회사 item마다 `--out <폴더>`에 `<company>_<city>_<prefab uid 16자리>.json`을 씀. 고르기는 아래 셋 중 하나 이상(합집합) |
| `--prefab-uid` | — | `<16진>[,...]`. 그 prefab에 붙은 회사 item |
| `--company` | — | `<회사>.<도시>[,...]`(예 `kaarfor.lyon`). 같은 회사·도시의 item이 여럿이면 모두. 도시를 빼면 모든 도시 |
| `--near`, `--radius-m` | —, 300 | `x,y`(ROS world, m). 회사 점이 반경 안인 item. `--near`만 주면 지도 전체 대신 그 둘레 sector만 읽음 |
| `--nearby-radius-m` | 160 | 파일의 `nearby`(회사 점 둘레 도로·다른 prefab 곡선) 반경 |
| `--export-yard-catalog` | — | `<파일.csv>`. 지도 전체 회사 item마다 C6의 목록 열 한 줄, 끝에 요약 JSON을 stdout. `--export-yard`와 함께 써도 됨(지도를 한 번 읽음) |
| `--export-yard-library` | — | `<뿌리 폴더>`. C8 야드 라이브러리를 `<뿌리>/<게임 판>/`에 씀(아래). 다른 야드 옵션과 함께 쓰지 않음. 끝에 요약 JSON 한 줄(`status`가 `written` 또는 `up to date`) |
| `--force` | — | 값 없음. `--export-yard-library`에서 같은 판이 있어도 다시 쓰고 옛 폴더를 `<게임 판>.old-<시각>`으로 옮김 |
| `--yard-selftest` | — | 값 없음. 다각형 고리, 야드 길 묶기, 입구 규칙(3 m·10 m, 안쪽 법선, 중복), 문 거리, 자리 플래그, 색 판정, yaw 규약, 입구 차로 잇기(2 m 간격·40 m, 갈래, 지나가는 차로 자르기, 고리, 갈래 상한), 라이브러리 폴더(임시 폴더에 쓰고 이름 바꾸기, up to date, `--force`, 다른 판의 색인, 쓰다 실패), 장애물 규칙(자리 축, 입구 축, custom 자리, 차량 상자 겹침, 표시점, 순서와 색), 차로로 `yaw_in` 뒤집기, `comp_off` 찾기를 합성 입력으로 검사. 게임 폴더가 필요 없음. 실패 시 종료 코드 1 |

**규칙**(C6에 적힌 것 말고 여기서 정한 것)

- **자리**: `difficulty`의 rigid는 자리 node에 놓인 서술자 spawn point가 `UnloadRigid`일 때입니다(지도 플래그보다 먼저). 서술자 spawn point는 prefab 변환으로 놓아 자리 node 0.1 m 안의 것을 찾고, 그 종류를 `ppd_type`(C6에 없는 칸, `trailer`·`long_trailer`·`unload_easy` 등)에 적습니다. `trailer_type`은 TruckLib 이름의 snake case(`any`, `box`, `tank`, `dump_and_bulk`, ...)입니다.
- **윤곽 색**: 서술자 MapPoint 색은 비트 묶음(None 0, Light 1, Dark 2, Green 4)인데, TruckLib.Models 0.4.2는 넷째 비트(8)까지 색으로 읽어 새 서술자에서 `9`·`10`·`12`가 나옵니다. 아래 3비트가 Light인 다각형(`Light`와 `9`)을 윤곽으로 봅니다. 연구는 이름이 `Light`인 것만 봐서 새 서술자(`car_factory_01_at`·`car_factory_ibe`, `farm_animal_01_at`, `farm_family_01_at`·`_b`, `ika_01_de`·`_1`, `supermarket_01_at`·`_de`)의 바닥 다각형 `9`를 놓쳤습니다(회사 58곳, 모두 이 규칙으로 입구를 찾음). C6의 "road_over" 조건은 따로 보지 않고 세기만 합니다(요약 `light_polygons_without_road_over`, 지도 전체 0).
- **입구**: 연구 규칙(제어 node → UI 지도 출구점 순서, 윤곽 3 m 안, 주변 도로·다른 prefab 곡선 15 m 안)을 첫 후보만이 아니라 모든 후보에 씁니다. 앞 입구 2 m 안의 후보는 같은 입구로 보고 뺍니다. 3 m 안에 하나도 없는 야드만 10 m까지 넓혀 찾습니다(NBFC depot 출구점 3.4 m, 공사장 9.5 m, 일부 채석장·풍력 공사장 3.7 m, 컨테이너 광장 4.9 m). 입구마다 후보 위치(`point`), 가장 가까운 윤곽 번호(`outline`), 후보에서 윤곽까지 거리(`outline_gap_m`)를 C6에 없는 칸으로 더 씁니다. `x, y`는 늘 윤곽 위의 가장 가까운 점입니다. "주변 도로"는 지도에 그려지지 않는 길(`blke40` 등)도 셉니다(연구와 같음).
- **야드 길**(`yard_roads`): 다각형이 아닌 UI 지도 점 사이의 선분(어느 한쪽이 다른 쪽을 이웃으로 가지면)을 이웃이 둘인 점에서 이어 붙인 선입니다. 닫힌 선은 첫 점을 끝에 한 번 더 씁니다.
- **문**: 지도 `Gate` item 중 윤곽 안이거나 윤곽에서 30 m 안인 것. 윤곽이 없는 야드에는 없습니다. `type`은 `trigger_activated`·`always_open`·`always_closed`, 더한 칸 `model`. **trigger**: 서술자 TriggerPoints를 prefab 변환으로 놓은 것. 더한 칸 `id`, `sphere`, `neighbors`(서술자 번호).
- **`nearby`**: 회사 점에서 반경 안에 표본점이 있는 도로(기준선, 2 m 이하 간격)와 다른 prefab의 내비 곡선(`max(2, ceil(길이/2))` 구간) 전체 점. 연구 `context`와 같은 표본입니다.
- **좌표**: 위치는 소수 셋째 자리, 방향은 여섯째 자리(라디안)입니다. 방향은 (−π, π]라서 연구 JSON의 −3.14159가 3.141593으로 나옵니다.
- **목록 CSV**: C6의 열 뒤에 `outlines`(윤곽 수), `entrance_miss`(입구가 없을 때 까닭: `no_outline`, `no_candidate`, `off_outline` = 10 m 안 후보 없음, `no_traffic`, `no_descriptor`), `entrance_gap_m`(그 회사 입구의 가장 큰 `outline_gap_m`)을 더합니다. `entrance_how`는 `;`로 잇고 `has_nav_curves`는 1/0입니다.

**확인**(✔ 2026-12-04, 1.62.3.3, 지도 DLC 3개, 게임 없이 설치 지도로)

- ✔ 연구 야드 7곳(`yard_check.py`, 62항목 통과): 자리 수·depot·난이도·허용 길이·트레일러 종류·node uid가 모두 같고, 위치 차 최대 0.0022 m, 높이 0.0005 m, 방향 0.00023°입니다(연구 파일은 float 셋째 자리 반올림). 윤곽 8개(꼭짓점 32개)·장애물 43개(164개)가 순서까지 같고 최대 0.0022 m입니다. 연구 시나리오의 `gate`가 7곳 모두 첫 입구이고 거리 0.001 m 이하, `yaw_in` 차 0.0004° 이하, 종류(`node_joins_prefab` 2, `node_joins_road` 2, `prefab_exit` 3)도 같습니다. kaarfor 리옹과 trameri 리옹은 둘째 입구(다른 node)가 더 있습니다. trigger는 7곳 모두 0개(연구도 0)입니다.
- ✔ 목록(지도 전체): 회사 item 807, Load 2,681, 쉬움 879, 보통 997, 어려움 890으로 연구 `companies.csv`와 같고, 회사마다 Load·쉬움·보통·어려움 수도 같습니다. rigid는 0입니다: 회사 prefab 서술자 어디에도 `UnloadRigid` spawn point가 없습니다(진단 실행에서 셈). 자리 59개는 서술자 spawn point가 없는 회사 prefab(`custom_depot_base_un_0-1`·`_1-1`·`_minim`, 서술자 spawn point 0개)에 지도가 직접 놓은 자리라 `ppd_type`이 null입니다. 연구 목록의 서술자 spawn point 합(5,388)과 지도 자리 합(5,447)의 차 59가 이것입니다.
- ✔ 입구: 807곳 중 755곳에 하나 이상(입구 889개; 회사 수로 `node_joins_road` 338, `node_joins_prefab` 279, `prefab_exit` 211). 그중 31곳은 10 m로 넓혀 찾았습니다(NBFC 13, 공사장 `ground*` 9, `quarry_sc_02` 4, `wind_powerplant_const` 3, `container_plaza_sc_var_3` 2). 연구 규칙 그대로(이름 `Light`, 3 m)는 666곳이었습니다.
- ✔ `--near -24414,-23781`(sector 4개, 17 s)의 kaarfor 리옹 파일이 지도 전체로 낸 파일과 `created` 말고 같습니다. `--company kaarfor.lyon`은 그 item 하나를 고릅니다.
- ✔ `--yard-selftest` 18항목 통과.
- ✔ 기존 점검(이 기능은 `Program.cs`에 옵션 두 줄과 `World.Index`만 더함): 수정 전 빌드(HEAD)와 새 빌드의 `--junction-selftest --out`(차로 파일 35개)과 `--sign-selftest --out`(4개)이 stdout(시간 칸 말고)과 차로 파일 모두 바이트 단위로 같고 실패 0입니다. `--game-route-selftest` 통과, `--route-selftest`(새로 만든 캐시) 12항목 통과.
- ✔ 문: 지도 전체 회사 윤곽 30 m 안의 `Gate` item은 70개입니다. 연구 7곳에는 없습니다.

**입구가 없는 52곳**(서술자별; 대표 서술자를 진단 출력으로 열어 본 결과)

| 까닭 | 서술자(회사 수) | 내용 |
|---|---|---|
| 서술자에 야드가 없음 | `custom_depot_base_un_0-1`(10), `_1-1`(3), `_minim`(2) | 서술자에는 6–11 m 크기 None 색 다각형 하나뿐이고 spawn point도 없습니다. 자리 59개는 지도에 직접 놓였고 마당은 둘레 지도가 그립니다. 서술자로는 꺼낼 수 없습니다(지도 쪽 형상은 이 기능 밖) |
| 바닥 다각형 색이 None | `farm_plant_01_fr`(8), `farm_livestock_01_fr`(3), `supermarket_01_blke`(2), `animal_farm_balt`(1) | 부지 전체 크기(한 변 110–207 m)의 다각형이 색 None, road_over 꺼짐이고 그 안에 밭(Green)·건물(Dark)이 있습니다. Light 다각형이 없습니다. "Light가 없으면 가장 큰 None 다각형" 규칙을 더하면 잡히겠지만 계약의 윤곽 뜻을 넓히는 것이라 넣지 않았습니다 △ |
| 바닥 다각형 없음 | `gas_plaza_01_fr_company`(7), `gas_plaza_01_it_company`(1), `volvo_fabric_plaza_sc`(1), `wood_logging_rus`(1) | 주유소 광장 회사는 None+8·Dark 다각형만 있고(트럭 내비 곡선 34–37개가 있어 곡선으로 들어갈 수 있음), Volvo 공장 광장은 Green·Dark만, 벌목장은 다각형이 없습니다 |
| 후보가 윤곽에서 멂 | `quarry`(8) | 도로에 이어진 node와 출구점이 Light 다각형들에서 40 m 떨어져 있습니다(진입로가 바닥 다각형 밖) |
| 후보가 10 m 밖 | `volvo_truck_dealer_big_01_company`(3) | 출구점 10.8 m, node 18.9 m(이어지지 않음) |
| node가 이어지지 않음 | `marina_plaza_01_fr`(10곳 중 1), `marina_plaza_sc`(3곳 중 1) | 윤곽 1.0–1.1 m의 node 옆 15 m 안에 도로가 있지만 그 node가 아무 item에도 이어지지 않았습니다(prefab이 도로 옆에 놓이기만 함). 출구점은 18 m 밖 |

**한계**

- 게임 안에서 야드 파일의 자리·입구로 들어가 본 적은 없습니다 △. 자리 기준점(트레일러 뒤끝)과 방향은 연구 A1(S23 정적 분석, 도크 자리의 건물 거리)에 기댑니다.
- 윤곽·장애물은 UI 지도 다각형이라 대략입니다(연구 A2: 부다페스트 어려움 자리는 건물 윤곽 안 0.8 m). 울타리·기둥·장식 물체는 없습니다(docs/41 D9).
- 10 m로 넓혀 찾은 입구 31곳은 후보와 윤곽 사이 3.4–9.5 m를 바닥으로 볼지 계획이 정해야 합니다(`outline_gap_m`). 이런 야드에서 계획해 본 적은 없습니다 △.
- 문(`gates`)과 trigger는 찾은 그대로 적을 뿐이고 문이 열리는 조건이나 trigger의 뜻은 보지 않았습니다.
- 지도 전체를 읽는 실행은 이 PC에서 다른 학습과 함께 돌아 1.5–3분 걸렸습니다(지도 열기 76–156 s).

## 야드 라이브러리(`--export-yard-library`, 2026-12-04, S39)

지도 전체의 회사 야드 파일(C6)을 한 폴더에 한 번에 냅니다. 형식은 [docs/42](../../docs/learning/42_trajectory_yard_sample_contracts.md)의 C8입니다. 주행 스택(S38 `planning/yard_library.hpp`, S43 노드)이 `bridge/recordings/yards/<게임 판>/`을 읽습니다. 코드는 `YardExport.cs`(폴더 쓰기, `index.json`), `YardLanes.cs`(입구의 차로), `LaneGraph.cs`의 `BuildArea`(둘레 차로 그래프)입니다. 게임이 필요 없습니다.

**폴더 쓰기**

- 지도 전체를 한 번 읽어 회사 item마다 C6 파일(`--export-yard`와 같은 이름·내용에 입구의 차로를 더함), `companies.csv`(`--export-yard-catalog`의 목록 끝에 `has_surfaces` 열 0/1을 더한 것), `index.json`(마지막에 씀, 항목마다 `has_surfaces`)을 `<뿌리>/<게임 판>.tmp-<pid>/`에 쓰고 이름을 `<게임 판>`으로 바꿉니다. 노면 칸은 일꾼 스레드(코어 수의 절반, 1–8개)가 계산하고 파일을 씁니다. 지도·archive는 주 스레드만 읽습니다.
- `<뿌리>/<게임 판>/index.json`이 형식 `ets2-yard-index`, `version` 1, 같은 `game_version`이면 지도를 읽지 않고 `"status":"up to date"`를 찍고 0으로 끝냅니다. 그 밖의 경우(색인 없음, 읽을 수 없음, 다른 색인 판)와 `--force`는 다시 쓰고, 있던 폴더를 `<게임 판>.old-<지역 시각 yyyyMMdd-HHmmss>`(같은 이름이 있으면 `-2`, `-3` ...)로 옮깁니다. 옛 폴더는 지우지 않습니다.
- 쓰다 실패하면 임시 폴더를 지우고 있던 라이브러리는 그대로 둡니다. 마지막 이름 바꾸기가 실패하면 옮긴 옛 폴더를 되돌립니다.
- 게임 판은 `bin/win_x64/eurotrucks2.exe`의 파일 판입니다. 없으면 `unknown` 폴더에 쓰고 경고만 합니다(버전 게이트 없음).
- `index.json`의 `provider`는 `map_lane_provider <InformationalVersion> built <dll 시각>`입니다(지금 `1.0.0`, git 커밋은 들어가지 않음). 항목의 `bbox`는 파일에 적힌 반올림 값으로 만든 윤곽 꼭짓점(윤곽이 없으면 회사 점)·자리·입구 점의 상자입니다(여유 없음). `spots`는 `index`, `depot`, `difficulty`, `x`, `y`, `yaw`입니다.
- 끝에 요약 JSON 한 줄: `library`, `status`, `game_version`, `yards`, `old`, `summary`(입구 차로 통계, 파일 바이트, 지도 읽기 ms), `ms`.

**입구의 차로**(`entrances[].lanes_in`, `lanes_out`)

차로는 C1 차로입니다. 입구 둘레(닿는 node와 입구 점에서 70 m 안에 표본점·node가 있는 도로와 prefab, 야드 prefab 자신은 빼고)를 `LaneGraph.BuildArea`로 만듭니다. `BuildArea`는 띠(`--export-lane-graph`)와 같은 `AddRoad`·`Include`·`CurveLanes`·`Connect`를 쓰므로 id(`r:<uid>:f|b:<번호>`, `j:<uid>:<곡선>`)·너비·중심선 점·연결이 띠와 같습니다. 다른 점은 경로 없이 둘레의 도로(양방향)와 곡선 있는 prefab을 모두 넣는 것, 곡선 없는 prefab(사이트·페리가 아니고 둘 이상에 이어진 것)을 띠의 곡선 없는 통과(`x:` 차로)처럼 어느 node에서 들어와도 건너는 것입니다. 띠 실행은 바뀌지 않습니다(아래 확인).

차로가 입구에 닿는 기준(앞의 것이 있으면 뒤의 것은 보지 않음):

| `touch` | 기준 | 점 |
|---|---|---|
| `node` | 야드 prefab의 node(입구의 `node_uid`)에 이어진 그려진 도로(AI 차로가 있음) 또는 그 node에 트럭 곡선이 드나드는 그려진 prefab. 그 node에서 끝나는 차로가 `lanes_in`, 시작하는 차로가 `lanes_out`. walker도 여기서 끝납니다(`site_entry`, P1-14) | 닿는 점 = 그 node |
| `way` | 야드 node가 차로 없는 길(AI 차로 없는 도로 모양, 게임이 그리지 않는 도로나 prefab, 사이트·페리가 아닌 곡선 없는 prefab)에 이어지면, 그 길을 따라 1,000 m·item 64개까지 가서 그려진 도로·prefab이 붙는 node마다 위와 같이. `way_m` = 야드 node에서 그 node까지 길의 길이. walker는 사이트로만 이어지는 그런 길의 시작에서 끝납니다(P1-14) | 그 node |
| `node`(선) | 위 길이 게임이 그리지 않지만 차로가 끝까지 있는 선이고, 그려진 item에서 이 선으로 오는 walker가 선을 따라가면(선이 그려진 item으로도 이어짐: `Sites.Into` null, P1-14 규칙 3) walker는 야드 node까지 옵니다. 그때는 야드 node에서 그 선의 차로가 `node`이고 `drawn` false입니다 | 야드 node |
| `dead_end` | 입구가 출구점(`prefab_exit`, node 없음)이면 먼저 15 m 안의 야드 prefab node(이어진 것) 둘로 위 둘을 찾고, 없으면 출구점 15 m 안의 그려진 item(차로 있음) node 가운데 아무것에도 이어지지 않거나 야드에만 이어진 것(옛 depot의 `dock_entrance`, 열린 교차로 팔) | 그 node |
| `passes` | 위가 없거나 위의 node에 차로가 하나도 닿지 않으면(교차로 팔에 트럭 곡선이 없음), 입구 점 15 m 안을 지나는 그려진 item의 차로를 가장 가까운 점에서 자름: 거기까지가 `lanes_in`, 거기부터가 `lanes_out` | 가장 가까운 점 |

- **점**: C1 중심선(닿는 차로와 C1 연결로 이어진 차로)을 따라 2 m 간격, 40 m. `lanes_in`은 바깥 40 m에서 시작해 닿는 점에서 끝나고, `lanes_out`은 닿는 점에서 시작합니다. 막다른 곳·같은 차로가 다시 나오는 곳에서는 짧습니다. 끝점이 마지막 2 m 점에서 5 mm 안이면 넣지 않습니다(파일은 1 mm로 반올림). 두 점 사이 곧은 거리는 선이 꺾이는 곳에서 2 m보다 짧습니다(지도 전체 최소 1.70 m). C1 연결이 떨어진 두 차로를 잇는 곳(도로 → prefab 4.6 m, 같은 등급 6 m 안)에서는 점이 그 틈을 곧게 건넙니다. 1.70 m는 폴라리스라인 킬의 도로 차로 0에서 4.5 m 옆 진입 곡선으로 가는 연결입니다.
- **갈래**: 연결이 갈라지면 갈래마다 원소 하나입니다. `lanes_out`은 앞으로, `lanes_in`은 뒤로(합류하는 차로마다) 갈라집니다. C1 연결은 도로에서 prefab으로 들어갈 때 walker가 고르는 진입 곡선 하나만 가리키므로, 같은 node에서 그 곡선 시작점 1 m 안에서 시작하는 다른 진입 곡선(한 차로에서 좌회전·우회전)도 갈래로 봅니다. 원소는 입구 하나의 같은 쪽에 8개까지이고 넘는 수는 요약 `branches_cut`에 셉니다(지도 전체 0). 같은 id 줄은 한 번만, 점이 2개 미만인 원소는 넣지 않습니다.
- **원소의 칸**: C8의 `lane`(닿는 차로), `width_m`, `pts`에 더해 `lane_ids`(점이 지나는 C1 차로 id, 점 순서), `touch`, `gap_m`(닿는 점에서 입구 `x, y`까지), `way_m`(`way`만, 아니면 null), `drawn`(원소의 차로가 모두 게임이 그리는 item 위인지).
- **id와 C1·walker**: id는 같은 판·같은 provider의 `--export-lane-graph` 띠와 같은 코드로 만듭니다. 한 번 실행·`--follow`의 차로 파일(docs/37 이전의 walker 파일)에는 C1 id가 없고 점만 있으므로, walker와는 점으로 비교했습니다(아래 확인).
- 진단 출력: 환경 변수 `YARD_LANES_DEBUG=1`이면 입구마다 길을 따라간 item, 닿는 곳, 원소 수를 stderr에 씁니다.

```powershell
research/tools/dotnet10/dotnet.exe <빌드 폴더>/map_lane_provider.dll --export-yard-library bridge/recordings/yards
py -3 bridge/map_lane_provider/yard_check.py --library bridge/recordings/yards/1.62.3.3 --yards bridge/recordings/yards/1.62.3.3 --catalog bridge/recordings/yards/1.62.3.3/companies.csv
```

`yard_check.py --library`는 색인 머리(형식, 판 1, 폴더 이름 = `game_version`), 색인이 파일마다 한 번씩 있는지, 항목이 파일의 칸을 되풀이하는지, `bbox`가 정확한지, 파일의 게임 판, `companies.csv` 줄을 봅니다. 입구 차로마다 C1 id 형식, 너비, 점 2개 이상, `lane_ids`가 닿는 차로로 끝나는지(`lanes_in`)·시작하는지(`lanes_out`), 곧은 간격 1.5–2 m(먼 끝은 더 짧아도 됨), 길이 40 m 이하, 120° 넘는 꺾임 없음, `gap_m`, `touch`와 `way_m`, 지나가는 차로가 한 점에서 갈리는지를 봅니다. 닿는 점이 node이고 10 m 안이면 그 점의 방향을 `yaw_in`과 견주어 다르면 note로 적습니다(실패 아님). `--graph <C1 파일> ...`은 id가 그 파일에 모두 있는 원소의 점이 그 차로들 위 0.05 m 안인지, 뒤로 가지 않는지, 그 차로를 따라 2 m 간격인지(0.01 m), 닿는 차로의 너비가 같은지를 봅니다. 너비는 그 파일에서 도로 차로에서 온 값일 때만 견줍니다(C1 교차로 차로의 너비는 같은 파일에서 이어진 도로 차로의 너비이고, 띠에 그 도로가 없으면 4.5 m라서 띠마다 다를 수 있음).

**지도 전체 통계**(1.62.3.3, 지도 DLC 3개)

- 야드 807곳 중 입구가 있는 755곳 모두에 입구 차로가 하나 이상 있습니다. 입구 889개 중 879개에 차로가 있습니다(`lanes_in` 있음 875, `lanes_out` 있음 878, 둘 다 874). 원소는 `lanes_in` 1,667개, `lanes_out` 1,737개, 갈래 상한으로 뺀 것은 0입니다.
- 닿는 기준(입구 수, 한 입구에 둘 이상일 수 있음): `node` 619, `dead_end` 160, `way` 99, `passes` 1. `dead_end`는 모두 출구점 입구(`prefab_exit`)이고 거의 옛 depot의 `dock_entrance` prefab입니다.
- `gap_m`(원소 수 기준, 중앙값/최대): `node` 2.25/13.67 m, `dead_end` 2.52/8.67 m, `way` 37.8/300.6 m, `passes` 9.3/13.8 m. `way_m` 중앙값 42.7 m, 최대 468.9 m(itcc 도르트문트).
- `drawn` false 원소 30개(야드 15곳): 그려지지 않는 선 위 차로(`node` 21, 함부르크 컨테이너 항구, 뒤스부르크 itcc 등)와, 닿는 곳 뒤로 이어지는 그려지지 않는 도로(`way` 9).
- 40 m보다 짧은 원소 113개(`node` 98, `way` 13, `dead_end` 2). 104개는 먼 끝이 prefab 곡선(`j:`)입니다. C1 연결이 더 없는 곳(앞뒤가 없는 곡선, 막다른 도로)이나 같은 차로가 다시 나오는 곳(돌아 나오는 고리)에서 멈춘 것으로 보이지만, 하나씩 열어 보지는 않았습니다 △.
- 한쪽만 있는 입구 5개: 일방통행 팔(`cesare_smar` 사사리 0·`costruzi_hal` 제노바 0·`han_expo` 하노버 1은 나가는 것만, `han_expo` 하노버 0은 들어오는 것만), `posped` 베로나 0(`dead_end`, 나가는 것만).
- 차로가 없는 입구 10개: `rt_log` 함부르크 1–4·트라베뮌데 0–3(AI 차로 없는 `unr` 도로 149 m + 72 m가 아무것에도 이어지지 않은 node에서 끝남), `ika_bohag` 킬 1(그려지지 않는 12 m 도로의 다른 끝이 이어지지 않음), `lkwlog` 뉘른베르크 1(출구점 15 m 안에 그려진 차로가 없음: 그려지지 않는 도로 10.2 m, 교차로 차로 19.2 m). 지도에 연결이 없어 꺼낼 수 없는 것입니다.
- 파일 807개 + `companies.csv` + `index.json`, 24.2 MB(24,197,644 B). 혼자 돌 때 152.8 s(지도 읽기 83 s), 다른 실행과 함께 돌 때 229.6–257.9 s(지도 읽기 110–145 s). 같은 빌드로 두 번 낸 폴더는 `created`·`provider` 말고 같았습니다.

**확인**(✔ 2026-12-04, 1.62.3.3, 게임 없이 설치 지도로)

- ✔ 실제 폴더 `bridge/recordings/yards/1.62.3.3`: `yard_check.py --library --yards --catalog` 통과. 연구 야드 7곳·목록 항목은 S33과 같은 수로 통과하고, 라이브러리 6항목과 입구 차로 1항목이 더해졌습니다. note 10개는 아래 `yaw_in` 건입니다. `companies.csv`가 S33의 `--export-yard-catalog` 출력과 바이트 단위로 같습니다(입구 있는 회사 755/807 그대로). 연구 야드 7곳의 파일은 S33 출력과 `created`·`lanes_in`·`lanes_out` 말고 같습니다.
- ✔ 다시 실행하면 지도를 읽지 않고 `up to date`입니다(색인 확인 0.13 s, 프로세스 3 s). 임시 사본에서 `--force`는 옛 폴더를 `1.62.3.3.old-<시각>`으로 옮기고 새로 썼습니다. 두 폴더는 `created`와 아래 고친 파일 하나 말고 같았습니다.
- ✔ C1 띠와 대조(`--export-lane-graph --from`, 8곳의 입구 차로 첫 점에서 150 m씩 32개 띠, `yard_check.py --lanes --graph`): 원소 53개 중 id가 모두 띠에 있는 41개가 같은 id의 C1 차로 위 0.05 m 안, 같은 방향, 차로를 따라 2 m 간격이고 너비도 같습니다. 닿는 기준 넷이 모두 들어 있습니다(`node` 리옹 kaarfor 입구 둘·하노버 han_expo 일방통행 팔 둘·리옹 batisse 뒤로 세 갈래·킬 폴라리스라인, `way` 리옹 trameri 16.9 m, `dead_end` 버밍엄 bcp, `passes` 카발라 syschema, 그려지지 않는 선 위 `node` 뒤스부르크 itcc 입구 1). 비교하지 못한 12개는 띠가 앞으로만 가서 들어 있지 않은 뒤쪽 갈래와 고르지 않은 입구입니다.
- ✔ walker(한 번 실행, `--follow`와 같은 walker)와 대조: `lanes_in` 닿는 점 10 m 앞에서 출발하면, 도로로 닿는 입구(뒤스부르크 itcc 0, 바스티아 mvm_carriere, 킬 폴라리스라인 차로 둘)는 닿는 점에서 0.00 m에 끝나고 `site_entry`(이 야드, 입구 node)입니다. 버밍엄 bcp(`dead_end`)는 닿는 점에서 0.00 m에 `road_end`입니다. 하노버 han_expo는 walker가 `lanes_in` 위를 0.01 m 안으로 달려 닿는 점을 지나 야드의 트럭 곡선으로 들어갑니다(트럭 곡선이 있는 시설은 들어감, P1-14). `lanes_out` 첫 점에서 출발한 walker는 8곳 가운데 6곳에서 갈래 하나와 0.001 m 안으로 겹칩니다. 카발라(지나가는 차로를 중간에서 자름)는 0.9 m 안, 킬 폴라리스라인은 4.4 m(위의 4.5 m 연결에서 walker는 옆 차로로 옮겨 감)입니다.
- ✔ 띠는 바뀌지 않음: 수정 전(HEAD) 빌드와 새 빌드의 `--export-lane-graph --from`(README 예 30 km, 리옹 600 m)이 `created` 말고 바이트 단위로 같고 stdout도 경로·시간 말고 같습니다. `--junction-selftest --out` 차로 파일 35개와 `--sign-selftest --out` 4개가 바이트 단위로 같고 실패 0, `--game-route-selftest` 27항목 통과(출력은 기록 줄의 시각만 다름).
- ✔ `--yard-selftest` 33항목 통과(S33의 18항목에 15항목을 더함). 입구 차로 잇기(갈래, 뒤로 40 m, 막다른 곳, 지나가는 차로 자르기, 고리, 40 m 너머 갈래, 갈래 상한, 2 m 다시 뽑기, 끝 5 mm)와 라이브러리 폴더(임시 폴더를 거쳐 쓰고 남기지 않음, up to date, `--force`가 쓰는 동안 옛 폴더를 두고 끝에 옮김, 다른 색인 판, 다른 게임 판, 쓰다 실패) 항목입니다.
- 고친 것: 첫 전체 실행에서 노보고로드 eskadra의 `lanes_in` 하나에 같은 점이 두 번 있었습니다(길이가 2 m의 배수에서 0.0001 m 남음). 5 mm 안의 끝점을 넣지 않게 고쳤습니다.
- note(실패 아님): `yaw_in`과 닿는 차로 방향이 반대인 입구 5개(오슬로 ms_stein, 바스티아 mvm_carriere, 옌셰핑 nord_sten, 함부르크 cont_port 1, 오슬로 cont_port 1). 앞의 셋은 `lanes_in` 끝 방향이 회사 점·자리 쪽이고 `yaw_in`은 가장 가까운 윤곽의 중심 쪽이라, C6 입구가 자리 있는 마당이 아닌 다른 Light 다각형에 붙은 것으로 보입니다(S33 규칙, 이번에 바꾸지 않음) △. → S45에서 앞의 셋을 차로로 고쳤습니다(아래 "장애물 규칙·표시점·입구 방향").

**한계**

- 게임 안에서 이 차로로 야드에 들어가 본 적은 없습니다 △.
- `way`는 차로 없는 길을 1,000 m·item 64개까지 따라가 첫 그려진 차로에 닿습니다. 길 위의 경로(어느 갈래로 야드에 닿는지)는 파일에 없고 `way_m`(길이)만 있습니다. 길 자체는 계획이 야드 길·윤곽으로 다뤄야 합니다.
- `passes`와 `dead_end`의 기준(15 m)과 둘레(70 m)는 지도 전체 결과를 보고 정한 값입니다. `passes`는 지도 전체에서 카발라 하나만 남았습니다.
- 그려지지 않는 선 위의 차로(`drawn` false)는 walker가 그 선을 따라갈 때만 냅니다. `--from`은 그 선 위에서 시작하지 못하므로 walker로는 확인하지 않았습니다 △.
- 입구가 없는 52곳은 S33 그대로입니다(줄이는 규칙은 넣지 않음).

## 장애물 규칙·표시점·입구 방향(2026-12-04, S45)

S40 대량 시험([research/yard_parking/report/mass_test.md](../../research/yard_parking/report/mass_test.md))에서 게임에서는 트럭이 서는 자리·입구를 C6 장애물이 막은 것이 실패의 큰 몫이었습니다. 그 규칙을 C6 파일에 넣고, 칸 넷을 더했습니다(`version` 1 그대로, 읽는 쪽 S38 `yard_map.hpp`는 모르는 칸을 무시함). 코드는 `YardExport.cs`(`DropWhy`, `Classify`, `TurnByLanes`, `CompOff`)와 `Program.cs`의 `World.CompOff`(회사 prefab 모델을 TruckLib.Models로 열어 locator를 읽음)입니다. `--export-yard`와 `--export-yard-library`가 같은 코드로 씁니다.

**장애물 규칙**(UI 지도에서 Light가 아닌 다각형 가운데 빼는 것; 빼는 다각형은 지우지 않고 `dropped_obstacles`에 적음)

| `why` | 기준 | 지도 전체(1.62.3.3) |
|---|---|---|
| `spot` | `ppd_type`이 custom이 아닌 자리의 축 위 점(자리점에서 `yaw` 방향 2, 6.8, 11.6 m) 3개 중 2개 이상을 품음 | 240개 |
| `entrance` | 입구 점에서 `yaw_in` 방향 0.5, 1.5, 2.5, 3.5, 4.5 m 점 중 하나라도 품음(`yaw_in`은 아래 차로로 고친 값) | 24개 |
| `custom_spot` | `ppd_type`이 custom인 자리에 `spot`과 같은 축 규칙 | 26개(18곳: `oil_storage_balt` 16, `construction_site_02_blkw` 4, `car_factory_01_de` 2, `chem_oil_industry_01_poc` 2, `building_mat_store_rus` 1, `sugar_beet_factory_01_lux` 1) |
| `spot_box` | 어느 자리든 차량 상자(자리점 뒤 0.3 m부터 앞 21.5 m, 좌우 1.6 m, 69.76 m²)의 40 % 이상을 덮음 | 11개(`rafinery_01_it` 4곳의 5번 자리 옆 판, 입구 없는 `gas_plaza_01_fr_company` 7곳의 None+8 바닥) |
| `marker` | 표시점(`marker`, 아래)을 품음 | 25개(입구 있는 곳은 `car_factory_01_at` 4곳의 색 10 띠뿐; 나머지 21개는 입구 없는 `custom_depot_base_un_*` 12·`gas_plaza_*` 8·`animal_farm_balt` 1) |

- 위에서부터 보고 처음 맞는 것을 적습니다. 안에 드는지는 짝홀 규칙입니다(`Inside`, S40은 matplotlib `contains_point`; 지도 전체에서 결과가 같음). 남은 다각형과 빠진 다각형은 원래 순서를 지킵니다.
- 지도 전체 다각형 5,499개 중 326개가 빠져 5,173개가 남고, 바뀐 야드는 201곳(입구 있는 곳 166)입니다. `spot`·`entrance`는 S40 `mass_test.py rule`의 사본(`research/yard_parking/out/mass/yards_rule/`)과 야드마다 같은 다각형입니다(164곳).

**더한 칸**

| 칸 | 내용 |
|---|---|
| `obstacle_colors` | `obstacles`와 같은 순서의 UI 지도 색(정수, 비트 묶음 Light 1, Dark 2, Green 4, 넷째 비트 8; 위 "윤곽 색"). Light(아래 3비트가 1)는 없습니다 |
| `dropped_obstacles` | `[{"points":[[x,y],...],"color":int,"why":<이름>}]`. 위 규칙으로 뺀 다각형이고 `why`는 위 표의 이름(`spot`, `entrance`, `custom_spot`, `spot_box`, `marker`) |
| `marker` | `{"x","y","z","source"}`, ROS world(x = SCS X, y = −SCS Z, z = SCS Y), m. 난이도 선택 화면이 열리는 표시점(아래). 회사 item마다 있어 null은 나오지 않습니다 |
| `entrances[].yaw_in_by` | `outline`(S33 규칙: 가장 가까운 윤곽의 안쪽 법선) 또는 `lanes`(아래에서 뒤집음) |

**표시점(`marker`)**: S41 정적 분석(research/job_target/README.md §9.4, `6E3EF0`·`6E5A80`)으로 게임은 회사 prefab 모델(.pmd/.pmg)의 locator `comp_off`를 prefab 자세로 놓은 점이 트랙터 경계 상자(x, z) 안에 들고 속력이 1.5 m/s 아래일 때 선택 화면을 엽니다(Enter).

- `source` `comp_off`: 서술자와 같은 이름의 모델(`model_desc`, 표는 `prefab-model-cache.json`에 캐시)을 TruckLib.Models 0.4.2(pmd v4, pmg v21)로 열어 모든 part의 locator 중 첫 `comp_off`를 찾고 `PrefabView.ToWorld`(서술자 좌표 = 모델 좌표)로 놓습니다.
- `source` `company_point`: 모델에 `comp_off`가 없으면 회사 item 위치(`company_point`, `height_m`)입니다. 위 함수에서 locator를 찾지 못하면 오프셋이 0으로 남아 표시점이 회사 item 위치가 된다고 읽은 것입니다(정적 분석, 게임에서 확인 안 함 △).
- 지도 전체: `comp_off` 9곳(모두 `ika_01_fr`), `company_point` 798곳. 회사 prefab 모델 가운데 `comp_off`가 있는 것은 `ika_01_fr` 하나였습니다.
- 자리가 그럴듯한지(✔ 지도 전체): 입구 있는 755곳 모두 표시점이 바닥 윤곽 안이고, 가장 가까운 입구까지 중앙값 6.5 m, p90 17.5 m, 741곳이 30 m 안입니다(먼 14곳은 `logistic_company_sc_03` 5곳 등 큰 부지, 최대 232 m). `ika_01_fr`의 `comp_off`는 입구에서 21 m, 자리에서 48 m인데 회사 item 위치는 그 점에서 141 m 떨어져 있어, 이 모델에서는 locator가 회사 item 위치를 대신한다는 읽기와 맞습니다. 연구 야드 7곳은 모두 `company_point`이고 입구에서 5.1–19.0 m입니다.

**입구 방향(`yaw_in`)**: 입구 node에 닿는(`touch` `node`) 차로 가운데 `gap_m` 10 m 안이고 점이 2개 이상인 것이 하나 이상 있고, 그 모두가 `yaw_in`과 반대로 가면(cos ≤ −0.5; `lanes_in`은 마지막 구간, `lanes_out`은 첫 구간을 뒤집어 봄) `yaw_in`을 π 돌리고 `yaw_in_by`를 `lanes`로 적습니다. 지도 전체에서 3개(오슬로 ms_stein, 바스티아 mvm_carriere, 옌셰핑 nord_sten)가 바뀝니다. 셋 다 `quarry_sc_03`입니다. 입구 후보 node에서 마당 윤곽(937 m²)과 그 옆의 작은 Light 다각형(81 m²)까지 거리가 같아(2.09 m) 부동소수 차로 어느 쪽이 골라지는지가 갈렸고, 작은 다각형이 골라진 이 셋에서 S33 규칙이 그 다각형의 안쪽(마당 밖)을 가리켰습니다. 같은 prefab의 다른 3곳(보르도·르망·포르토베키오)은 마당 윤곽이 골라져 원래 맞았습니다. 고친 뒤 6곳 모두 첫 자리에 대한 `yaw_in`이 −139°로 같습니다. 함부르크·오슬로 cont_port 1은 차로 일부만 반대라 그대로입니다(위 note).

**규칙을 고른 시험**(S40의 `research/yard_parking/build-s40/mass_yard.exe`, 측정 모형, 읽고 돌리기만 함; 결과는 이 PC의 임시 폴더)

- `spot`·`entrance`(S40 규칙)를 넣은 뒤 남은 실패는 자리 옆·앞만 덮는 다각형이었습니다. 후보 규칙마다 C6 사본을 만들고, 그 규칙이 바꾸는 야드(입구 있는 곳)의 모든 자리(내리는 자리는 주차, 싣는 자리는 연결과 나가기)를 앞뒤로 돌렸습니다. 셋 다 성공이 실패로 바뀐 것이 없어 넣었습니다.

| 후보 | 바뀐 야드(입구 있음) | 실행 | 성공 앞 → 뒤 | 성공 → 실패 |
|---|---|---|---|---|
| `custom_spot` | 18 | 215 | 148 → 214 | 0 |
| `spot_box`(40 %, `custom_spot`과 겹치지 않는 야드) | 4(`rafinery_01_it`) | 52 | 48 → 52 | 0 |
| `marker` | 4(`car_factory_01_at`) | 36 | 33 → 36 | 0 |

- `spot_box`의 40 %: 입구 있는 야드에서 `spot`·`entrance`·`custom_spot` 뒤에 남은 다각형 가운데 차량 상자를 가장 많이 덮는 것이 `rafinery_01_it` 판(43 %), 그다음이 `chemical_factory_01_blkw`(26 %)·`quarry_blke`(25 %)·`oil_storage_sc_01`(24 %)라서 그 사이에 둔 값입니다. 다른 지도 판에서는 다시 봐야 합니다.
- `marker` 띠(`car_factory_01_at` 색 10, 374 m²)는 1번 싣는 자리 앞에 있고 2번 내리는 자리의 뒤끝에 걸칩니다. 빼기 전에는 연결 1번 4곳 중 3곳이 시간 끝이었고, 주차 쉬움 2번은 성공해도 10.7–17.4 s 걸렸습니다(빼고 0.5–0.9 ms). S40 표본(규칙 사본)에서는 이 2번 주차 둘(bcp 뮌헨·슈투트가르트)이 시간 끝으로 실패했습니다.
- 표시점을 품은 다각형을 빼는 것은 표시점 자리(`company_point` 대체)가 맞다는 데 기댑니다 △.

**S40 측정 장면 전체를 새 C6로 다시 돌림**(1,234개, 3샤드 낮은 우선순위, 848 s; 앞은 S40의 `results/shard*.csv`)

| 장면 | 실행 | S40(S39의 C6) | S40 규칙 사본(S40의 계산) | S45 C6 |
|---|---|---|---|---|
| 주차 쉬움 | 754 | 706 (93.6 %) | 741 (98.3 %) | 749 (99.3 %) |
| 주차 보통 | 120 | 111 (92.5 %) | 118 (98.3 %) | 119 (99.2 %) |
| 주차 어려움 | 120 | 101 (84.2 %) | 112 (93.3 %) | 115 (95.8 %) |
| 연결 | 120 | 114 (95.0 %) | 118 (98.3 %) | 120 (100 %) |
| 나가기 | 120 | 106 (88.3 %) | 115 (95.8 %) | 117 (97.5 %) |
| 합 | 1,234 | 1,138 (92.2 %) | 1,204 (97.6 %) | **1,220 (98.9 %)** |

- 실패 → 성공 82, 성공 → 실패 0입니다. 계획 입력(장애물·윤곽·자리·입구)이 바뀐 야드 169곳의 274개가 194 → 269(+75)이고, 바뀐 야드에서 둘 다 성공한 194개의 첫 계획 시간 비(뒤/앞)는 중앙값 0.60, p90 0.91입니다. 안 바뀐 야드의 960개 중 7개는 S40에서 20 s 시간 끝으로 실패했던 것이 이번에 5.1–19.6 s에 끝난 것으로, 규칙과 관계없는 계산 시간 차입니다(규칙만의 몫은 1,213, 98.3 %).
- 남은 실패 14개: 시간 끝 12(`ika_01_fr` 4번 자리 3곳·5번 1곳·나가기 1곳, `generic_warehouse_01_at` 5번 어려움 2곳(`transinet` 만하임·`gnt` 크리스티안산), `vitas_pwr` 로스토크, `charmey` 제네바, `fcp` 베를린 8번, `ns_oil` 올보르, `wgcc` 만하임), 길 없음 2(`oil_storage_sc_01` 나가기 1번, `huilant` 보르도·라크). S40 보고서가 계획기 설정(시간·목표 거리)과 시작 둘레로 본 것들이고, 장애물 다각형 규칙으로 더 줄이지 않았습니다.
- 같은 C6 입력에서는 S40과 결과가 같았습니다(S40 규칙 사본과 겹치는 13개 모두 같음).

**확인**(✔ 2026-12-04, 1.62.3.3, 게임 없이 설치 지도로)

- ✔ `--yard-selftest` 43항목 통과(S39의 33항목에 10항목을 더함: 자리 축 셋, custom 자리, 차량 상자 겹침 넓이(안·반·옆·오목·돌림), `spot_box` 문턱, 표시점, 남김·뺌의 순서와 색, 차로로 `yaw_in` 뒤집기, `comp_off` 찾기).
- ✔ `yard_check.py`: 새 항목 `c6 extras`가 `obstacle_colors`(길이, 정수, Light 없음), `dropped_obstacles`(점 3개 이상, 색, `why`), `marker`(칸, `source`, `company_point`일 때 `company_point`·`height_m`과 같음), `yaw_in_by`를 보고, 장애물 규칙을 파일의 반올림 값으로 다시 계산합니다(빠진 다각형마다 같은 `why`, 남은 다각형은 어느 규칙에도 맞지 않음; 모서리 5 mm 안의 점과 문턱 ±0.05 m²는 양쪽을 허용). 연구 야드 대조는 `obstacles`와 `dropped_obstacles`를 원래 순서로 합쳐 연구 `blocks`와 견줍니다.
- ✔ 연구 야드 7곳: 자리·입구 대조는 S33·S39와 같은 값으로 통과하고, 7곳 모두 빠진 다각형이 없어 장애물 43개가 그대로입니다.
- ✔ `spot`·`entrance`로 빠지는 다각형이 S40 `yards_rule/`과 야드마다 같습니다(264개, 164곳; 이 둘만 넣은 첫 빌드로 비교).
- ✔ 차로로 `yaw_in`을 뒤집은 입구는 3개뿐이고, `yard_check.py --lanes`의 `yaw_in` note가 10개에서 2개(cont_port 둘)로 줄었습니다.
- ✔ 기존 점검: 수정 전 빌드와 새 빌드의 `--junction-selftest --out`·`--sign-selftest --out` 차로 파일이 바이트 단위로 같고 stdout도 같으며 실패 0, `--game-route-selftest` 통과(기록 줄의 시각만 다름).
- ✔ 실제 폴더 `bridge/recordings/yards/1.62.3.3`를 `--export-yard-library --force`로 다시 냈습니다(133.9 s, 지도 읽기 63 s). 옛 폴더는 `1.62.3.3.old-20261204-123410`으로 옮겨졌습니다(지우지 않음). `yard_check.py --library --yards --catalog` 70항목 통과, note 2개(cont_port 둘). 옛 폴더와 견주면 바뀐 것은 모든 파일의 새 칸 셋(`obstacle_colors`, `dropped_obstacles`, `marker`)과 `entrances[].yaw_in_by`, 201개 파일의 `obstacles`(새 `obstacles`와 `dropped_obstacles`를 합치면 옛 `obstacles`와 같음), 3개 파일의 `yaw_in`뿐이고, `index.json`(`created`·`provider` 말고)과 `companies.csv`는 같습니다. 24.3 MB(24,336,727 B).

**한계**

- 게임에서 확인한 규칙은 없습니다 △. 다각형을 통째로 빼므로 빠진 다각형 안의 실제 막힌 것도 같이 사라집니다. 예: `light_factory`(11곳)의 입구 띠(`entrance`)는 prefab 모델 충돌 형상으로 보면 입구 축 위에 1.85 × 4.6 × 6.2 m 고체 상자(경비 초소로 보임)가 있고 트럭 차로는 그 양옆(±3.5 m)으로 들어옵니다. 띠를 빼면 계획이 초소를 지나갈 수 있습니다(S40 규칙 그대로 둠). 모델 높이로 가르는 규칙은 도크 다각형에도 높은 형상이 있어 쓸 수 없었습니다.
- `spot_box` 40 %는 이 지도 판의 분포로 정한 값입니다.
- `company_point` 표시점과 `marker` 규칙은 정적 분석으로 읽은 대체 동작에 기댑니다 △. 표시점이 바닥 윤곽 밖인 야드는 입구 없는 52곳 중 39곳입니다.
- `comp_off`가 있는 모델은 `ika_01_fr` 하나였습니다. 다른 모델의 locator 이름은 세지 않았습니다.

## 야드 노면(`surfaces`, 2026-12-08)

C6 야드 파일과 C8 라이브러리의 야드 파일에 바닥 종류 다각형을 넣습니다. 방법은 연구 시제품 [research/yard_surface](../../research/yard_surface/README.md)와 같고, 내보낼 때 Python은 쓰지 않습니다. 코드는 `YardSurface.cs`입니다. 칸은 선택이고 C6 `version`은 1 그대로입니다.

**칸**

- `surfaces[]`: `{kind, outer, holes, area_m2}`. `kind`는 `asphalt`, `concrete`, `pavers`, `curb`, `grass`, `gravel`, `dirt`, `vegetation`, `other`, `structure` 중 하나입니다. `outer`는 닫는 점을 되풀이하지 않는 반시계 고리, `holes`는 시계 고리입니다. 좌표는 C6와 같은 월드 좌표(x = SCS X, y = −SCS Z, m, 소수 둘째 자리), `area_m2`는 구멍을 뺀 넓이(소수 첫째 자리)입니다. 1 m² 미만 고리는 버립니다.
- `surface_overhead[]`: 바닥 위 3.5 m보다 높은 지붕·차양. 같은 형식에 `kind`만 없습니다.
- `surface_source`: `{model, cell_m, rules, blend}`(야드 prefab 모델 경로, 칸 크기 0.25, 규칙 이름, 섞기 규칙 `alpha-second`).
- 바닥 면이 하나도 없는 야드는 세 칸을 쓰지 않습니다. 라이브러리 `index.json`의 `yards[].has_surfaces`, `companies.csv`의 `has_surfaces` 열(0/1)이 이를 알립니다. `--export-yard`의 stdout 줄에도 `has_surfaces`가 있습니다.
- 세 칸은 파일의 마지막에 붙습니다. 나머지 내용은 노면을 넣기 전과 바이트 단위로 같습니다(아래 확인).

**쓰는 쪽(계획기)**

- 막힌 곳은 `obstacles`로 먼저 막고, 노면은 그 밖에서만 씁니다. 바닥 면 없이 지붕만 있는 건물은 지붕 아래가 땅(지형·도로 띠)으로 칠해지므로 노면만으로는 막히지 않습니다.
- `structure`는 바닥에서 0.4–3.5 m 높이에 면이 있는 칸(상자 윗면, 낮은 벽, 바닥 면 없는 높은 지붕)입니다. 밟을 수 있는 땅이 아닙니다.
- `curb`는 3 m 안의 가장 낮은 곳보다 0.08–0.4 m 높은 포장 칸입니다. 연석·섬이며, 넘을 수는 있지만 피할 곳으로 봅니다.

**방법**(시제품과 같음)

- 모으기: 야드 prefab 모델 상자에 둘레 25 m(`--margin-m`)를 더한 창 안의 prefab 모델(`.pmd`/`.pmg`의 보이는 부분, 충돌용 `coll*` 부분 뺌) 가운데 거의 수평인 삼각형(|법선 Y| ≥ 0.6), 창에 걸친 도로의 look 차로 너비 띠와 양옆 지형 quad, 지형 item, prefab node 지형입니다.
- 종류: 재질(`.mat`)의 텍스처 이름 규칙으로 정합니다. `effect`가 decal·투명이면 바닥으로 보지 않습니다. `weight.weight` 셰이더는 두 텍스처를 꼭짓점 알파로 섞으므로 알파 128 미만은 첫째, 그 밖은 둘째 텍스처의 종류입니다. 지형 재질은 `terrain_material*.sii`의 텍스처로 정합니다. 물은 `other`로 씁니다.
- 높이: 칸마다 가장 낮은 바닥 면을 땅으로 보고(빈 칸은 이웃 평균으로 채움), 그 위 0.4 m 안의 가장 높은 면이 노면, 0.4–3.5 m 면은 `structure`, 3.5 m 위 면은 `surface_overhead`입니다.
- 칠하는 순서: 모델 면, 그다음 도로 띠(uid 순, 덮어씀), 지형 quad(빈 칸만), 지형 item, prefab node 지형. 마지막에 같은 종류 이웃이 1개 이하인 외톨이 칸을 둘레 8칸 중 6칸 이상의 종류로 바꿉니다.
- 다각형: 같은 종류 4-연결 영역의 경계를 칸 변의 가운데 점으로 따라가고, 0.6칸(0.15 m) Douglas-Peucker로 줄입니다.

**옵션**

- `--export-yard`, `--export-yard-library`는 노면을 늘 넣습니다. `--export-yard-catalog`의 `companies.csv`는 바뀌지 않습니다(라이브러리의 `companies.csv` = 그 목록 + `has_surfaces` 열).
- `--export-surface --prefab-uid <hex>[,<hex>...] --out <폴더> [--near x,y] [--margin-m m] [--surface-cells]`: 회사가 아닌 prefab(톨게이트, 항만)도 노면만 `prefab_<uid>.surface.json`(`format` `ets2-surface`, `prefab_uid`, `descriptor`, 위 세 칸)에 씁니다. `--surface-cells`는 다각형 전의 칸 판정(`label`, base64 바이트, `kinds` 순서, 아래 행부터)을 `prefab_<uid>.cells.json`에 씁니다.
- 처음 실행은 prefab·모델 정의 캐시를 빌드 폴더에 만듭니다(약 22 s). 그 뒤 prefab 하나에 모으기 0.7–4.6 s, 계산 0.2–1.9 s(측정, 아래 8곳).

**확인**(2026-12-08)

- ✔ 칸 판정이 시제품(`research/yard_surface/surface.py`, 같은 원자료 덤프를 다시 계산)과 같습니다: 8곳 중 7곳 100 %, kaarfor 리옹 1,437,901칸 중 4칸(`structure` → `other`)만 다름. 4칸은 창 아래 끝 줄 0–3에 대각선으로 늘어선 칸으로, 칸 가운데가 삼각형 변 위에 놓여 위쪽 면이 칸에 드는지가 갈립니다(추정: 시제품 float64, provider float32 좌표의 경계 판정). 대조 스크립트는 `research/yard_surface/compare_provider.py --rebuild --cells`입니다.
- ✔ 다각형을 칸에 다시 칠해 시제품의 `*.surface.json`과 견준 같은 종류 비율: kaarfor 리옹 0.9953, stokes 칼레 0.9921, globeur 보르도 0.9971, 함부르크 cont_port 0.9964, eco 보르도 0.9949, ms_stein 오슬로 0.9895, agronord 에스비에르 0.9910, 톨게이트 `04df141890370001`(`--margin-m 30`) 0.9964. 다른 칸은 모두 다각형 만들기에서 나옵니다(칸 판정은 같음). 칸 판정과 견주면 provider 다각형이 0.9843–0.9964, 시제품 다각형이 0.9818–0.9925로 provider 쪽이 칸에 더 가깝습니다. 차이의 대부분은 창 가장자리(시제품 contour는 끝 칸 가운데에서 끊고 provider는 칸 끝까지 감)와 작은 고리(톨게이트 다각형 274개 대 160개)입니다. 지붕 IoU 0.9856–1.0.
- ✔ 시제품의 게임 자료 대조를 provider 출력으로 다시 돌린 값이 시제품과 같거나 0.01 안입니다: 자리 상자 포장 비율(kaarfor·stokes·globeur·cont_port 1.0, eco 0.914, ms_stein·agronord는 자갈·흙 야드), 입구 차로 끝 8 m(1.0, agronord 0.3 포장·0.9 포장+자갈흙), 둘레 prefab 내비 곡선(0.993–1.0), 톨게이트 내비 곡선 0.9995, UI 지도 다각형 색별 비율.
- ✔ C6 7곳(`--export-yard`)에서 세 칸을 잘라 낸 내용이 수정 전 빌드 출력과 바이트 단위로 같습니다(`created` 말고).
- ✔ `--yard-selftest`: 합성 입력 6항목(텍스처 이름 규칙, 섞기 짝, 연석 섬·상자·잔디·섞기 반쪽·지붕 아래, 넓이, 고리 방향, 도로 띠와 지형 quad; 기대값은 손으로 푼 값)과 게임 폴더가 있으면 게임 자료 3항목(kaarfor 리옹·stokes 칼레의 모든 자리 상자 표본이 포장, 톨게이트 내비 곡선 점의 99 % 이상이 포장), 모두 53항목 통과.
- ✔ 기존 점검: 수정 전 빌드와 새 빌드의 `--junction-selftest --out`(차로·scene 파일 14개)과 `--sign-selftest --out`(4개)이 바이트 단위로 같고 실패 0, stdout은 시간·임시 파일 경로·캐시 줄 말고 같습니다. `--follow-selftest`, `--route-selftest`, `--game-route-selftest` 통과.

**한계**

- 게임 안에서 본 것과 맞춰 본 것은 없습니다 △. 규칙은 텍스처 이름과 높이로만 가릅니다.
- 섞기 짝에 투명 텍스처가 있거나 두 종류가 같으면 섞지 않습니다. 도로가 겹치면 uid 순서로 뒤의 것이 덮습니다.
- 바닥 면 없이 지붕만 있는 건물은 지붕 아래가 땅으로 나옵니다(위 "쓰는 쪽").
- 노면을 넣은 라이브러리 전체 내보내기는 아직 끝까지 돌리지 못했습니다. 첫 시도는 PC 메모리가 모자라 중간에 멈췄습니다(파일 475개까지 약 9분). 지도 전체 시간과 최대 메모리는 재지 않았습니다.

## 한계·미검증

- 실게임 주행으로 확인한 곳은 프랑스 고속도로뿐입니다. 일반도로·교차로·DLC 지역은 오프라인 snapshot으로만 확인했습니다.
- `--route`가 없으면 내비게이션 경로를 모릅니다. 교차로에서는 본선, 없으면 방향 변화가 가장 작은 쪽을 따라갑니다. 운전자가 다른 방향으로 꺾으면 차로에서 멀어진 뒤(약 3.4m) 새 경로를 만듭니다. `--route`의 한계는 "SD 지도 경로"에 있습니다.
- 신호등은 위치만 `events`(와 follow의 scene 파일)로 알립니다. 신호 상태와 정지는 제어기 몫입니다.
- 교차로 회전 곡선은 반경 5–10m입니다. 트럭이 그대로 따라갈 수 없는 곳이 있습니다.
- 좌측통행(영국) look은 감사로만 확인했고, 좌측통행 지역의 왼쪽부터 센 차로 순서 규칙은 검증하지 않았습니다.
- look 전환의 단차 흡수와 prefab 합류는 지도에 실제 형상이 없어 만든 S자입니다. 게임 안 차로 표시와 다를 수 있습니다.
- 내비 곡선이 없는 3노드 이상 prefab(지도에서 Road에 붙은 335개)은 가장 곧은 Node로 건넙니다. 실제 형상은 확인하지 않았습니다.
- 이 provider는 GPL-2.0 구성요소(TruckLib)와 연결된 별도 프로세스로 유지합니다.

## 참고 소스·라이선스

- [TruckLib](https://github.com/sk-zk/TruckLib/tree/c42dbe4f2d6b): 지도 format 907(게임 1.59~1.61), Road Hermite 곡선, HashFS/모델/SII/PPD 의존성. 기존 소스를 직접 참조하며 수정하지 않습니다.
- [ETS2LA](https://github.com/ETS2LA/ETS2LA/tree/cf0fc395b0d0): `ETS2LA.Game/Data/Classes.cs`의 lane curve·prefab 좌표 변환·내비 곡선 탐색, `Data/Utils.cs`의 roadlook·내비 곡선 Hermite 해석을 참고했습니다. 4.5m 차로 격자는 지도 전체 감사로 다시 확인했습니다. 양방향 비대칭 look의 중심 이동 같은 ETS2LA 규칙은 감사와 맞지 않아 쓰지 않습니다.

TruckLib와 연결된 TruckLib.HashFs/Models/Sii는 GPL-2.0 라이선스 구성요소입니다. provider의 해당 라이선스 사본은 [LICENSE](LICENSE)에 보존합니다. 배포할 때 이 CLI와 연결된 라이브러리의 라이선스 및 해당 소스를 함께 보존해야 합니다. 다른 제품 프로세스에는 JSON 파일로 연결합니다.

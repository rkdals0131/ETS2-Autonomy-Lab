# 실행 관리 앱

`launcher.py`는 Windows UI와 Job Object로 Foxglove 서버·릴레이 노드·지도 provider·GT 주행 노드·기록기를 소유합니다. pixi 환경에서 실행돼야 하며(`pixi run launcher`) 자식 프로세스는 그 환경을 물려받습니다. 상태는 릴레이의 1 Hz stdout JSON(발행 묶음, 수집, 일시정지, ACC/LCC 소유, 명령 나이)으로 표시하며 rclpy를 쓰지 않습니다. `bag_recording.py`는 런처 안에서 rosbag2 기록기를 시작·종료합니다. `cpu_layout.py`는 시작할 때 CPU 토폴로지(물리 코어·L3 묶음)를 읽어 게임 메인 스레드에 코어 하나를 주고 자식 프로세스(Job affinity)와 Foxglove 뷰어를 다른 L3 묶음으로 보내며, 중지할 때 되돌립니다(런처가 강제 종료됐으면 다음 시작이나 `--restore`가, 아래 "종료"). 운전 판단과 제어 알고리즘은 `ros2/src/ets2_autonomy`에 있습니다.

## 화면

**시작**을 누릅니다. 같은 버튼이 실행 중에는 **중지**입니다. 릴레이는 설정의 rig로 뜨고, 주행 보조와 센서는 함께 쓸 수 있습니다(2026-10-21 전에는 주행 보조와 센서 수집이 서로 배제되는 모드였습니다).

- **주행 방식과 목표 속도(P1-15, 기본 목적지 자율주행):** 주행 보조를 어떻게 켤지 고릅니다. 마지막 선택은 아래 판단 체크와 같은 `launcher.local.json`에 남습니다.
  - **목적지 자율주행(정지에서도 켬, 기본):** `drive_speed engage:=autopilot`. 게임 안에서 패드 LB+RT를 누르면(`drive_speed`가 XInput으로 패드를 직접 읽음) 서 있어도 켜집니다. 시동이 꺼져 있으면 켜고, 주차 브레이크를 풀고, D로 넣은 뒤(automatic은 R→N→D `gearup` 두 번) ACC에 출발을 줍니다. 앞에 선 차나 크리프 한계(8 m) 안의 정지선이 있으면 켜진 채 서 있다가 그것이 비키면 출발합니다. 목표 속도는 그 길의 제한속도에 아래 목표만큼 더한 값이고 트럭 최고 속도 90 km/h를 넘지 않습니다. 제한은 게임 값(SDK)이 먼저이고, 없으면 차로 파일의 지도 제한, 둘 다 없으면 40 km/h입니다. 곡선·교차로·제한속도 예고·정지 지점·앞차는 그대로 아래로 겁니다. 게임 GPS 목적지가 있으면 그 경로로 가고, 판단 노드가 목적지 정지를 냅니다(교통 규칙 체크를 꺼도 자율주행이면 `destination_stop:=true`). 목적지에 서면 1 s 뒤 주차 브레이크를 걸고 해제합니다(`destination_arrived`). 목적지가 없으면 차로만 따라갑니다(교차로에서는 본선이나 가장 덜 꺾이는 쪽). 끄는 것은 LB+RT를 다시 누르기, 브레이크, 3 s 넘는 조향입니다. 움직이는 중에는 게임 크루즈 버튼도 켜고 끕니다(패드가 없을 때).
  - **크루즈 속도로 ACC·LCC(기존):** `engage:=cruise`. 게임 크루즈를 켠 속도로 ACC·LCC를 잡습니다(아래 주행 보조 설명).
  - **목표 속도:** "제한속도 +" 숫자와 단위(% 기본, km/h)입니다. 기본은 +10 %입니다(2026-12-01 사용자 결정). %는 0–50, km/h는 0–30까지이고 밖의 값은 끝값으로 맞춥니다. `drive_speed`에는 `speed_offset_percent`·`speed_offset_kmh` 두 실수로 가고 고르지 않은 쪽은 0입니다. 크루즈 방식에서는 쓰지 않아 비활성입니다.
  - 주행 보조가 켜져 있을 때 목표 속도를 바꾸면 도는 `drive_speed`에 `ros2 param set`으로 보냅니다(결과는 `param: 주행 노드 speed_offset_percent=15.0 설정함`). 주행 방식을 바꾸면 판단 노드를 다시 띄우고, `drive_speed`는 게임이 축을 잡고 있지 않다고 보고하면 바로, 잡고 있으면 해제된 뒤 새 방식으로 다시 띄웁니다.
  - 상태 줄은 자율주행 대기 중이면 목적지가 있는지(provider의 `follow-lane.route.json`을 2 s마다 읽음)와 마지막 해제 이유를, 켜져 있으면 `자율주행 중 · ACC 켜짐 · LCC 켜짐`을 보여 줍니다. 켜기 시도와 시작 순서의 각 단계는 `drive.log`의 `Autopilot: ...`·`Pad LB+RT: ...` 줄로 남고 창의 로그 칸에도 보입니다.
- **주행 보조(늘 켜짐):** 연결되면 위에서 고른 방식의 대기를 자동으로 켭니다. provider `--follow`(`bridge/recordings/gt-path/follow-lane.json`)와 `drive_speed`(`engage:=autopilot` 또는 `engage:=cruise`)를 함께 띄워 둡니다. 크루즈 방식에서는 게임 크루즈(LB+RT)를 켜면 그 속도로 ACC와 LCC(트럭이 지도 차로 위일 때)를 잡고 다시 누르면 끕니다. 브레이크나 3 s 넘게 이어진 조향은 ACC와 LCC를 함께 끄고(LB+RT로 다시 켬), 짧은 조향에는 LCC가 비켜 주며, 방향지시등을 켜 두면(미리 켜 두어도) 옆 차로가 빌 때 차로를 바꿉니다([브리지 문서](../../bridge/README.md#게임-크루즈-버튼으로-켜기-engagecruise)). 대기는 축을 잡지 않으므로 켜 두어도 직접 운전에 영향이 없습니다. 대기 노드가 끝나면 다시 띄우지 않으며, 중지 후 시작으로 새로 엽니다. provider는 게임 GPS 경로를 읽어(`--game-route`, `follow-lane.route.json`) 교차로마다 그 경로의 출구로 차로를 잇습니다(`--route`. GPS 목적지가 없으면 본선이나 가장 덜 꺾이는 쪽). 판단 노드 `planner`도 함께 뜹니다. 행동 트리와 차선 변경 상태기계가 지금 무엇을 하려는지 Foxglove **Behavior board** 패널에 보여 주고, 명령 모드(`command:=true`)로 경로 출구에 필요한 차선 변경의 깜빡이를 켭니다. 그 깜빡이로 `drive_speed`가 3 s 뒤 간격이 비면 차로를 옮깁니다. 추월은 아래 **판단** 체크를 켜지 않으면 제안만 합니다([docs/32](../../docs/32_behavior_planner.md)). 점유 노드 `occupancy`도 뜹니다. 라이다를 켜면 전체 점군을 받아 GT 차량으로 설명되지 않는 장애물(사고·랜덤 인카운터 등)을 찾고, Foxglove에 `/ets2/perception/occupancy`(점유 격자)와 `/ets2/perception/obstacles`(빨강 설명 안 됨, 회색 GT 차량)를 냅니다. 라이다가 꺼져 있으면 아무 일도 하지 않습니다.
- **판단(체크 네 개와 학습 정책, 야드 자동 말고는 기본 꺼짐):** 판단 노드 `planner`와 `drive_speed`가 스스로 하는 일을 고릅니다.
  - **교통 규칙(신호·정지·양보·회전 깜빡이·요금소 결제·제한속도 예고·교차로 감속)**를 켜면 `planner`에 `signals:=true`, `barriers:=true`, `destination_stop:=true`, `yields:=true`, `turn_blinkers:=true`, `toll_activate:=true`, `stop_signs:=true`, `yield_junction_speed_cap:=true`를, `drive_speed`에 `limit_preview:=true`, `junction_speed_cap:=true`를 줍니다. 적색 신호, 닫힌 차단기(톨게이트·건널목), 정지 표지판(완전히 섰다가 양보 판단으로 출발), 교차로의 양보(양보 표지판이면 우선권이 같은 흐름에도 양보), 게임 GPS 경로의 끝 중 가장 가까운 곳에 정지 지점을 내고 `drive_speed`가 그 앞에 섭니다. 교차로에서 도는 쪽으로 깜빡이도 켜고, 수동 요금소에서는 게임의 Enter를 눌러 결제합니다. `drive_speed`는 차로 파일의 앞쪽 제한속도를 보고 낮은 제한에 표지판 전에 맞춥니다. 교차로 감속은 차로 파일의 교차로 구간에서 실제로 달리는 경로의 가장 작은 반경 R(맞춤 없이, 30 m 아래인 회전만)로 속도를 max(8 km/h, √(1.0 m/s²·R)) 아래로 두고(반경 8.5 m에서 10.5 km/h), 그 전에는 곡선 속도와 같은 0.45 m/s²로 줄입니다([docs/36](../../docs/36_junction_turn_path.md) P2-4a). 양보 판단도 같은 속도로 교차로를 지난다고 보고 시간을 셉니다. 목적지에 서면 상황판에 `arrived at the destination: take over`가 나오고, 그때부터는 운전자가 몹니다.
  - **추월·복귀 자동**을 켜면 `overtake_policy:=auto`를 줍니다. 느린 앞차를 스스로 추월하고, 추월 뒤 오른쪽 차로로 스스로 돌아옵니다. 끄면 둘 다 제안만 합니다.
  - **교차로에서 크게 돌기(시험)**(교통 규칙과 따로, 기본 꺼짐)를 켜면 `drive_speed`에 `junction_paths:=true`를 줍니다. 교차로 구간이 앞범퍼 100 m 안에 들면 트레일러가 안쪽 모서리를 덜 깎도록 바깥으로 0–1.5 m 옮긴 경로를 계획하고(차로 파일이나 주변 지도 파일 `follow-lane.scene.json`이 바뀔 때만 다시), 그 경로가 자기 차로 밖으로 쓰는 공간에 교통 GT 차량(주차 차 포함)이 트럭이 지날 때까지 들어오지 않을 때만 따라갑니다. 아니면 차로를 그대로 따라갑니다. 옮기기 시작하기 3 m 전부터는 고른 것을 바꾸지 않습니다. 고른 결과는 `drive.log`에 `junction <uid>: wide turn +1.25 m right, ...` 또는 `junction <uid>: lane as is, ...`로 남습니다. 게임에서 아직 확인하지 않았습니다(docs/36 G5).
  - **야드 자동(연결·나가기·주차)**(목적지 자율주행에서만, 기본 켬, S43)은 `drive_speed`에 `yard:=true|false`, `yard_library:=bridge/recordings/yards`, `yard_game_version:=<게임 exe 버전>`(`bin/win_x64/eurotrucks2.exe`의 파일 버전, provider가 폴더 이름에 쓰는 것과 같음)을 줍니다. 회사 야드 안, 차로 밖에서 패드 LB+RT를 누르면 일감이 있고 트레일러가 안 걸려 있을 때 킹핀 밑으로 후진해 들어가 연결을 누른 뒤 야드를 나가 차로에 올리고, 걸려 있으면 나가기만 합니다. 차로에 올라 차로 추종이 자리를 잡으면 이어서 자율주행이 켜집니다. 목적지 입구에 서면 자율주행이 주차 브레이크를 걸고 넘기고, 사람이 회사 표시까지 몰고 가 Enter로 자리(난이도)를 고른 뒤 서서 LB+RT를 누르면 고른 자리로 후진 주차하고 검사 범위 안에서 트레일러를 뗍니다(고르면 바로 시작하는 `yard_auto_start_parking`은 기본 꺼짐). 하는 동안 LB+RT를 다시 누르거나, 브레이크를 밟거나, 게임이 운전자 인계로 축을 놓으면 멈추고 주차 브레이크를 겁니다. 계획한 경로는 그 경로를 따라가는 동안 HUD 길바닥에 선으로 그리고(지금 구간 굵게, 방향이 바뀐 뒤 구간 가늘게), 상태 전이와 실패 이유는 `drive.log`의 `Yard: ...` 줄로 남아 로그 칸에도 보입니다. 야드 목록(docs/42 C8)은 `bridge/recordings/yards/<게임 exe 버전>/index.json`이 없으면 시작할 때 지도 provider `--export-yard-library`를 뒤에서 돌려 만듭니다(약 3분, `yards.log`). `drive_speed`는 목록을 10초마다 다시 찾고, 그 버전 폴더가 없으면 가장 새 폴더를 경고와 함께 씁니다(거절하지 않음). 실행 중에 바꾸면 도는 `drive_speed`에 `ros2 param set /ets2_drive_speed yard true|false`만 보냅니다. 게임에서 아직 확인하지 않았습니다.
  - **학습 정책**(끔 / 기록만(섀도 모드) / 차선 변경에 적용)은 학습한 전술 정책 모델 `apps/learn/models/policy-lane.onnx`([docs/38](../../docs/38_policy_contract.md))을 `planner`에 `policy:=shadow|command`, `policy_model:=<그 경로>`로 줍니다. 그 파일이 없으면 이 선택은 비활성이고 옆에 "모델 파일 없음"이 뜨며, 남아 있던 선택이 있어도 `planner`는 정책 없이 뜹니다.
    - 기록만(섀도 모드, `policy:=shadow`): 트리가 지금처럼 판단합니다. 정책은 1초마다 고르기만 하고, 그 결정(관측, 마스크, logits, 고른 행동, 그때 트리가 원한 쪽, 일치 여부)을 `/ets2/planning/policy`(JSON 한 줄의 `std_msgs/String`)로 냅니다. 기록에 들어가고, 상황판 판단 문장 끝에 일치 수가 붙습니다.
    - 차선 변경에 적용(`policy:=command`): 정책이 원하는 쪽으로 차선을 바꿉니다(깜빡이는 명령 모드의 기존 경로). 추월·복귀 가지는 쓰지 않으므로 "추월·복귀 자동"과 상관없이 정책의 차선 변경은 자동입니다. 긴급, 보조 꺼짐, 운전자 깜빡이, 경로 출구, 정지 판단은 그대로 먼저입니다. 모델을 읽지 못하면 차로 유지만 합니다.
    - 설정 속도·시간 간격 행동은 적용하지 않습니다(planner 기본 `policy_actions:=lane`).
  - 마지막 선택은 `bridge/config/launcher.local.json`에 남아 다음 런처 실행에서도 그대로입니다(git에 올라가지 않음). 릴레이가 읽는 `bridge.local.json`과는 따로 둡니다. 릴레이가 모르는 키를 받지 않기 때문입니다.
  - 주행 보조가 켜져 있을 때 바꾸면 `planner` 프로세스만 새 인자로 다시 띄웁니다. `drive_speed`·provider·릴레이는 계속 돕니다. 정지를 끄고 다시 띄운 `planner`는 처음 3초 동안 정지 취소를 보내, 이전 `planner`가 남긴 정지가 `drive_speed`에 남지 않게 합니다. 교통 규칙 체크가 바뀌었으면 도는 `drive_speed`에 `ros2 param set /ets2_drive_speed limit_preview true|false`와 `junction_speed_cap true|false`를 보냅니다(`param.log`). 교차로에서 크게 돌기만 바꾸면 `planner`는 다시 띄우지 않고 `drive_speed`에 `junction_paths true|false`만 보냅니다. 이미 고른 회전(시작 3 m 전을 지난 것)은 끄더라도 끝까지 그대로 갑니다. 로그 칸에 적용한 내용이 한 줄 나오고, 설정마다 결과가 `param: 주행 노드 limit_preview=true 설정함` 또는 `설정 실패(이유)`로 나옵니다. `ros2 param set`은 노드를 10초까지 기다리고(`--timeout 10`; 기본 1초는 데몬이 없는 첫 호출에서 떠 있는 노드도 "Node not found"로 놓쳤습니다), 실패하면 2초 뒤 다시, 모두 세 번까지 보냅니다. 한 매개변수에는 한 번에 하나만 보내고, 그사이 스위치를 다시 누르면 앞의 것이 끝난 뒤 새 값을 보냅니다.
- **센서(카메라·라이다 체크, 기본 꺼짐):** 비용이 드는 선택은 게임 안 렌더링과 readback뿐이라 이것만 고릅니다. 켜 둔 센서는 Foxglove 패널이나 센서 포함 기록이 구독할 때만 렌더링하고, 꺼 둔 센서는 구독이 있어도 렌더링하지 않습니다. 실행 중에 바꾸면 `ros2 param set /ets2_relay camera_enabled|lidar_enabled`로 적용하고, 릴레이 1 Hz 줄의 `sensors.enabled`가 같아질 때까지 세 번까지 다시 보냅니다. 릴레이를 띄운 뒤 첫 1 Hz 줄부터 3초 동안은 비교하지 않습니다(첫 줄은 명령줄의 선택을 읽기 전의 기본값 "켬"을 보여, 필요 없는 설정을 보냈습니다). 라이다는 미러 뷰의 depth로 만들므로 카메라를 꺼도 그 뷰는 렌더링합니다. 현재 트럭이 rig 보정과 다르면 릴레이는 센서 없이 계속 돌고(`sensors.available` false), 체크를 막고 이유를 보여 줍니다.

ACC·LCC 선택 체크는 없앴습니다. 시험용으로 LCC만 끄려면 `ros2 param set /ets2_drive_speed lcc_enabled false`를 씁니다.

상태 줄은 게임 SDK 연결, 브리지 단계(운전 명령 전달·지연 폐기 수, 센서를 수집한 적이 있으면 수집 여부·발행 묶음·큐 누락·50 ms 넘은 발행 수), 게임이 보고한 실제 ACC/LCC 켜짐(`drive.axes` 1=LCC, 2=ACC)과 `drive_speed`의 마지막 알림, Foxglove 서버(`ws://127.0.0.1:8765`)를 보여 줍니다.

**기록**은 **차량 상태 기록**과 **센서 포함 기록**(카메라나 라이다를 켰을 때, 시작할 때 켜진 센서의 토픽만) 중 하나로 시작하고 **기록 종료**로 마무리합니다. MCAP 청크를 zstd로 압축합니다(`--storage-preset-profile zstd_fast`). Foxglove와 `mcap` Python 리더가 그대로 읽습니다. 표시용 토픽(`/ets2/hud/markers`, `/ets2/overlay/path`, `/ets2/overlay/style`)은 기록하지 않습니다. 첫 주행 기록(2026-12-01)으로 다시 써 보면 1분에 115.5 MB이던 것이 7.5 MB입니다. bag 경로와 실행 로그 폴더는 각각 **복사**로 클립보드에 넣습니다.

기록 토픽은 `bag_recording.py`에 묶음으로 있습니다(릴레이, 릴레이의 추가 게임 상태, `drive_speed`, `planner`, 판단 이유, 지도 파일. 새 토픽은 그 묶음에 더함). 주행 뒤에 왜 그렇게 움직였는지를 기록만으로 다시 볼 수 있게 셋을 함께 남깁니다(P1-10).
- `/ets2/drive/debug`: `drive_speed`가 켜져 있는 동안 50 ms마다 JSON 한 개(`std_msgs/String`). 속도 상한 하나하나(설정 속도, 제한속도, 곡선, 교차로 감속, 제한속도 예고, 차로 끝, 정지선, 앞차)와 이긴 것, ACC 모드와 따라가는 앞차·가상 차의 간격, 조향(MPC 상태, MPC를 썼는지, 기준 조향각), 쓰는 차로(path, revision, 어느 파일, provider s, `end_reason`)와 provider 파일이 그 차로를 잇지 못한 이유, 차선 변경 대기 이유, planner의 정지 지점, 그 프레임 계산 시간. 대기 중에는 0.5 s마다, 꺼질 때는 이유와 함께 한 번 냅니다. 자율주행이면 프레임 기록에 `autopilot`(목표 속도를 만든 제한과 그 출처 `game`·`map`·`none`, 최고 속도로 깎였는지, 시작 단계 `start`와 한 일 `steps`, ACC 출발을 줬는지 `started`와 기다리는 이유 `wait`, 도착 단계 `arrival`)이, 대기 기록에 `autopilot`(패드 연결과 슬롯, 목적지가 있는지, 마지막 켜기 시도 `last_attempt`의 트리거·결과·거절 이유)이 붙습니다. `AssistState`(`/ets2/drive/assist`)에 있는 값은 되풀이하지 않습니다.
- `/ets2/planning/debug`: `planner`의 틱(10 Hz)마다 JSON 한 개. 정지 종류마다 판단과 어느 것이 왜 적용되는지(나머지는 정지 아님·꺼져서 보여 주기만·더 멂), 차로 위 신호등마다 게임 상태(목록에 있는지, 남은 시간), 교차로 양보가 살핀 교차로·충돌점·흐름과 그 흐름의 차마다 진입·이탈 시각과 판정, 요금소 결제, 차선 변경 바람(트리·경로·옆 차로 간격·정책).
- `/ets2/map/lane_file/{main,left,right}`, `/ets2/map/route`, `/ets2/map/scene`: 노드 `map_files`가 provider 출력 파일이 바뀔 때마다 그 내용 전체를 냅니다(latched, 0.1 s마다 확인, `map.log`에 1분마다 판 수와 크기). 기록을 중간부터 읽어도 그때까지의 최신 판이 있습니다.

셋째 주행(2026-12-01, 16.4분)의 위치로 provider를 다시 돌려 잰 지도 파일 토픽은 1분에 원본 1.93 MB(대부분 scene, 1분에 약 32판·판마다 평균 57 KB), zstd 청크 MCAP으로 0.17 MB입니다.

점유 노드 출력 `/ets2/perception/occupancy`(점유 격자)와 `/ets2/perception/blocked_m`(경로 위 첫 장애물까지 거리)은 두 profile 모두 기록합니다. 점유 노드가 라이다 점을 받을 때만(라이다를 켰을 때) 나옵니다.

**센서 포함 기록의 라이다**는 전체 점군(`/ets2/lidar/{L_F,L_PL,L_PR}/points`, 10 Hz 약 79 GB/h) 대신 **무손실 공간 차분·바이트 셔플 거리 영상**과 **빔 방향표**를 기록합니다(실시간 장애물 정지용 `/points`는 메모리에서 그대로 10 Hz 유지).
- `/ets2/lidar/<이름>/range/compressed`: `sensor_msgs/CompressedImage`, `format = "16UC1; delta_zigzag_shuffle;<행>x<열>"`. 행마다 인접 빔의 모듈러 `int16` 차분을 ZigZag 인코딩한 뒤 하위·상위 바이트 평면을 분리해 MCAP `zstd_fast` 청크 압축 효율을 높입니다(cm 반올림 기준 100% 무손실). 표준 Foxglove 확인용 `/ets2/lidar/<이름>/range`(`sensor_msgs/Image`, `16UC1`)도 구독 시 제공합니다.
- `/ets2/lidar/<이름>/beams`: `sensor_msgs/PointCloud2`(x, y, z float32), 빔마다 단위 방향(라이다 좌표계). latched라 기록마다 한 번 들어갑니다.
- **동작·정차 연동 녹화 주기(`bridge/config/bridge.local.json`)**:
  - `"lidar_range_hz"` (기본 `2.0` Hz, 0.5 s 간격 — BEV 세계 모델 C7 v3·C10 표본 주기와 일치). 10 Hz 전량 녹화가 필요하면 `10.0`으로 올립니다.
  - `"lidar_range_still_hz"` (기본 `0.5` Hz, 2.0 s 간격 — 이동 `< 0.10 m` 및 회전 `< 1.0°`인 신호 대기·야드 정차 중 자동 감속). 세 대 라이다는 같은 시뮬레이션 시각(`sim_us`) 단위로 동기화되어 함께 기록됩니다.
- **실측 용량 비교**(2026-12-07 14:51 3대 라이다 기록 기준, MCAP `zstd_fast`, 복원 오차 최대 5.0 mm · p50 2.5 mm):
  - 전체 점군 `PointCloud2` (10 Hz): **79.0 GB/h** (22.0 MB/s)
  - 단순 `16UC1` 거리 영상 (10 Hz): **3.62 GB/h** (102.9 KB/스캔, 22배 절감)
  - `delta_zigzag_shuffle` 무손실 (10 Hz): **1.58 GB/h** (44.9 KB/스캔, 50배 절감)
  - `delta_zigzag_shuffle` 기본 주기 (**2.0 Hz 주행 / 0.5 Hz 정차**): **0.32 GB/h 주행 (~320 MB/h, 약 250배 절감) / 0.08 GB/h 정차**
- 점 다시 만들기: `apps/learn/bev/lidar_range.py`의 `points(range_image(메시지), beam_table(방향))` (`Image` `16UC1`과 `CompressedImage` `delta_zigzag_shuffle` 모두 자동 디코드).
- 디버깅으로 전체 점군도 남기려면 `bridge/config/bridge.local.json`에 `"sensor_recording_lidar_points": true`를 넣습니다(기본 꺼짐).
- **카메라 녹화 참고**: 카메라 4대까지 함께 켜서 녹화할 때는 `bridge.local.json`의 `"preview_hz"`를 `2.0` 정도로 낮추면 JPEG 용량 폭증을 막을 수 있습니다. 향후 전주기 멀티카메라 mapless 학습 단계에서는 NVENC HEVC(`.mp4` 사이드카 + 타임스탬프 인덱스)로 분리합니다.

실행 시간·카메라·라이다·미리보기 주기·CPU 배치·게임 미러 렌더는 `bridge/config/bridge.local.json`에서만 바꿉니다(**설정 파일 열기**). 창은 다음 시작에 읽을 값을 요약해 보여 주고, 파일을 저장하면 바로 갱신합니다.

## 실행 로그

시작할 때마다 `bridge/recordings/logs/<YYYYMMDD-HHMMSS>/`를 만들고 자식 출력을 `<source>.log`(`relay`, `foxglove`, `follow`, `drive`, `hud`, `planner`, `occupancy`, `map`, `param`, 야드 목록을 만들 때 `yards`)에 줄마다 시각(ms)을 붙여 남깁니다. `drive.log`에는 `drive_speed`의 1 Hz 상태 줄이 모두 남고, `relay.log`의 1 Hz 상태 JSON은 5초에 한 줄만 남깁니다. 런처 자체의 알림과 오류는 `launcher.log`에 남습니다. 창의 로그 칸은 사건만 보여 주며 1 Hz 상태 줄, `drive_speed`의 이유 줄(`Speed set by ...`: 속도를 정한 상한이 1 s 넘게 바뀌었을 때, 비상은 바로; `LCC MPC: ...`: 조향 중 MPC 상태가 1 s 넘게 바뀌었을 때), provider 진행 줄과 `map.log`의 1분 요약은 파일에만 있습니다. `drive_speed`가 provider 파일이 지금 차로를 잇지 못해 옛 차로를 계속 쓰거나 다른 파일의 차로로 옮길 때 남기는 `Lane file: ...` 줄과, `planner`가 적용하는 정지가 바뀔 때의 `Stop in force: ...`(거리·필요 감속·이유)와 양보를 시작할 때의 `Yield at junction ...`(상대 차와 두 진입·이탈 시각) 줄은 창에도 보입니다. 기록기 출력은 bag 폴더의 `recorder.log`에 따로 남습니다.

어시스트가 꺼질 때마다(운전자 브레이크·조향·인계, 크루즈 버튼, 차로 끝, 게임 일시정지, 상태·GT 끊김 같은 오류, 켜지다 실패한 경우 포함) `drive_speed`가 같은 폴더의 `disengage.jsonl`에 한 줄을 씁니다. bag을 따지 않아도 남습니다.
- 내용: 이유 코드(`reason`: `driver_takeover`, `driver_brake`, `driver_steering`, `cruise_button_off`, `cruise_button_reengage`, `axes_disabled`, `lane_end`, `game_paused`, `relay_release`, `node_stopped`, `acc_fault`(ACC MPC 출력이 유한하지 않아 제어를 놓음, `detail` "ACC MPC output not finite"), 자율주행의 `pad_button_off`(패드 조합을 다시 누름), `autopilot_start_failed`(시작 순서나 차로 기다리기가 실패, `detail`에 이유: 예 "the parking brake is still on after 2 parkingbrake presses (the game window in front?)", 차로 밖에 서서 켜면 "not on a lane (…): drive onto the lane, then engage"), `destination_arrived`(목적지나 경로 끝에 서서 주차 브레이크를 걸고 넘김), `autopilot_no_lane`(주행 중 아무도 조향하지 않아 세우고 주차 브레이크를 걸고 넘김, P1-16; 자율주행의 `lane_end`도 주차 브레이크 뒤), `error`)와 `detail`(오류 문구 등), 켜져 있던 시간, 설정 속도, 끝난 순간의 릴레이 drive 상태와 게임 상태·GT 나이(`at_end`), 직전 10초의 0.1초 표본(`history`: 속도·목표, 가감속 목표, 명령과 적용 조향, 운전자 페달·조향, LCC 상태, 차로 오프셋, 앞차 거리, 게임 크루즈 속도, 축, 상태 나이, 그리고 P1-10부터 속도를 정한 상한 `limit`과 따라간 앞차 종류 `lead_kind`, 쓰던 차로 `lane_path_id`·`lane_revision`·`lane_side`·`lane_distance`, provider 파일이 차로를 잇지 못한 이유 `file_problem`, 정지 지점 `stop_reason`·`stop_ahead`)입니다. `drive.log`의 해제 요약 줄에도 마지막 표본의 상한·차로·정지 지점과 직전 2초의 `file_problem`이 붙습니다.
- 같은 때 `drive.log`와 창의 로그 칸에 `Disengaged: <이유> after N s at V km/h; last 2 s: driver throttle/brake/steering …` 요약 한 줄이 나옵니다. 런처는 이유 코드를 번역하지 않고 그대로 보여 줍니다.

## 종료

자식 종료는 모두 정상 경로를 먼저 씁니다. 릴레이와 GT 노드는 이름 있는 stop event(`--stop-event`)를 기다리고, 기록기는 숨긴 자기 콘솔에서 실행돼 CTRL_C로 MCAP을 마무리합니다. GT 노드가 3 s 안에 끝나지 않으면 `ros2 run` 래퍼(ros2.exe → python → `drive_speed.exe`)의 자식까지 노드부터 종료합니다. 래퍼만 죽이면 노드는 Job이 닫힐 때까지 계속 운전 명령을 보냈습니다. Foxglove 서버와 provider는 Job 종료로 끝납니다. 창을 닫으면 이번 실행의 프로세스를 모두 종료합니다.

CPU 배치는 프로세스 밖에 남는 설정이라(게임 재시작 전까지 메인 스레드가 코어 하나에 묶임), 바꾸기 전에 게임과 뷰어의 원래 affinity(뷰어는 우선순위도)를 PID·시작 시각과 함께 `bridge/recordings/state/cpu_layout.json`에 적고 중지할 때 그 값으로 되돌린 뒤 지웁니다. 런처가 강제 종료되면 파일이 남고, 다음에 런처를 열 때 같은 프로세스(PID와 시작 시각이 같을 때)가 아직 돌고 있으면 먼저 되돌립니다. 런처 없이 되돌리려면 `py -3 apps/launcher/cpu_layout.py --restore`입니다.

지도 provider 빌드(`bridge/build/map_lane_provider`)나 `research/tools/dotnet10`이 없으면 주행 보조만 끄고 로그 칸에 빌드 명령을 남깁니다. 릴레이와 Foxglove는 계속 돌고, 빌드한 뒤 중지·시작하면 주행 보조가 켜집니다.

공개 진입점은 [apps/launch.cmd](../README.md)입니다. `bridge/config/bridge.local.json`, `ros2/install`, `bridge/recordings` 위치를 사용합니다. 실행 중인 이전 런처는 정상 종료 후 다시 열어 새 코드를 사용합니다.

현재 GT 지도 provider는 `bridge/map_lane_provider`에 있고 `research/tools/dotnet10` 및 고정 TruckLib 소스를 사용합니다. 이 의존성과 GPL 라이선스는 [provider 문서](../../bridge/map_lane_provider/README.md)를 따릅니다.

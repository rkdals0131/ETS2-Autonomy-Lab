# Windows 브리지

[실행](../docs/README.md) · [런처](../apps/launcher/README.md) · [지도](map_lane_provider/README.md) · [토픽](../docs/base/16_ros2_bridge.md)

`ets2_relay`가 [게임 플러그인](../ot/README.md)의 상태와 센서 데이터를 ROS에 발행하고 운전 명령을 전달한다. C++ 소스는 `windows`, 패키지 정의는 `ros2/src/ets2_relay`다.

## 최초 준비

플러그인과 ROS를 [설치 순서](../docs/README.md)에 따라 빌드한다. `pixi run python bridge/configure.py --rig scania-s`는 Scania S 2016용 `config/bridge.local.json`을 최초 한 번 만든다. `--rig fh4`는 Volvo FH4다. 기존 설정은 보존한다. 차량이 다르면 카메라와 라이다 자세를 사용할 수 없으므로 차량과 리그를 대조한다.

런처는 설정을 읽고 `relay.local.json`을 만들어 전달한다. 단독 실행은 `pixi run relay bridge/config/bridge.local.json`이다. 상태 공유 메모리의 판독기는 한 번에 하나가 소유하므로 같은 게임에 릴레이 두 개를 띄우지 않는다. 평소에는 앱에서 세션 전체를 시작·종료한다.

## 운전 명령 API

`ot_drive`는 SCS Input SDK 장치다. 설치본의 `ot_runtime/ot_config.json`에 `singleplayer_research`, `allow_drive`와 활성 `controls.sii`의 절대 경로 `drive_controls_path`가 필요하다. 조작 프로필과 사용자 바인딩은 개별 PC의 설정이다. 기본 저장소는 운전을 허용하지 않는다.

| 창구 | 역할 |
|---|---|
| `/ets2/drive/control` | `DriveControl` 서비스가 소유자와 epoch, arm, 축을 정한다. `arm=false`로 반납한다. |
| `/ets2/drive/command` | `DriveCommand`에 소유자, epoch, 증가하는 sequence, QPC 기반 `sent_steady_ns`와 조작값을 보낸다. 릴레이는 수신 및 전달 때 오래된 요청을 버린다. |
| `/ets2/drive/state` | 승인 sequence, 축, 수동 입력·적용값과 해제 이유를 보여 준다. |

요청 비트는 조향 1, 페달 2, 보조 제동 4다. 보조 제동에는 페달 소유가 필요하다. 요청 0은 기존 기본 축 요청이고 상태 0은 해제다. 방향지시의 `left_signal_presses`와 `right_signal_presses`는 같은 소유자·epoch의 누적 횟수다. 운전 해제와 재시작 사이에 누름을 재사용하지 않는다.

## 시각화와 기록

Foxglove는 `ws://127.0.0.1:8765`에 연결한다. [레이아웃](config/foxglove.json)은 하나이고 `주행`, `ACC·LCC`, `정책 계산`, `센서` 탭으로 나뉜다. 구독이 렌더 비용을 바꾼다. 게임의 HUD 오버레이는 ROS 경로와 스타일을 통해 별도로 제어한다. MCAP과 세션 로그는 [분석](../apps/audit/README.md)과 [재생](../apps/replay/README.md)에서 사용한다.

경로 표시의 높이는 `/ets2/map/scene`의 지도 선분(점마다 z가 있음)에서 얻는다. 트럭에서 가까운 점부터 이웃 점의 높이를 기준으로 8 m 안, 높이 차 3 m 안의 가장 가까운 선분을 골라 보간하므로 고가와 그 아래 도로를 구분한다. 지도 밖에서는 트럭 자세의 기울기로 연장한다. HUD 표시는 [hud_scene.hpp](../ros2/src/ets2_autonomy/src/control/hud_scene.hpp)가, `MPPI final path`와 `MPPI optional sample paths`는 레이아웃의 User Script가 같은 방식으로 계산한다. bag을 재생할 때도 `/ets2/map/scene`과 `/ets2/ground_truth/ego/pose`가 있으면 적용된다.

`주행` 탭은 [속도계와 조향 패널](../apps/foxglove/behavior-board/README.md)을 쓰고 ACC 요구 가속도, 적용 스로틀, 적용 제동(리타더 별도), jerk를 각각 다른 그래프로 보여 준다. jerk는 최근 0.4초 가속도에 맞춘 직선의 기울기다.

`주행` 탭의 3D 창은 트럭 뒤쪽에서 본다. 하늘색 선이 선택된 궤적이고, 그 위의 막대 높이가 0.5초 간격의 예상 속도(1 m/s당 0.3 m)다. 회색 선은 후보, 빨간 선은 점수가 0이라 탈락한 후보, 주황색 선은 점수가 가장 낮은 후보다. 후보는 이 창이 구독하는 동안에만 최대 5 Hz로 나온다. 정책이 응답하지 않는 동안(일시정지 등)에는 갱신되지 않는다. 레이아웃의 User Script는 `SceneUpdate` 형식을 `@foxglove/schemas`에서 가져온다. `./types.ts`의 `Message<"foxglove.SceneUpdate">`는 접속한 쪽이 그 형식의 토픽을 내보낼 때만 컴파일된다.

# ETS2 교통 규칙과 주행 기록

게임이 부과한 벌금, 제어기가 계산한 목표 속도, 차량이 실제로 정지선을 통과했는지를 따로 기록한다. 예를 들어 빨간불에 정지선을 넘어도 벌금이 기록되지 않을 수 있다. [SCS 설정 문서](https://modding.scssoft.com/wiki/Documentation/Engine/Configuration_variables)는 `g_police=0`에서 벌금이 비활성화된다고 설명한다. 이 문서는 구판이므로 주행 시 게임 버전과 프로필의 실제 설정을 확인한다.

## 게임에서 관측하는 위반

### 벌금 기록

#### REQ-ETS-GAME-FINE

게임이 알린 위반 종류와 벌금액을 주행 기록에 보존

[게임 이벤트 변환](../ot/native/game_events.hpp)

SDK에서 `player.fined`를 전달하면 JSON 변환 후에도 이벤트 ID, 순번, 수신 프레임, 게임 시각, 위반 종류와 벌금액이 입력과 일치해야 한다. 신호 위반 시험 입력은 `fine.offence = red_signal`, `fine.amount = 300`이다. 금액은 게임 통화 단위의 정수로 보존한다.

300은 변환 시험에 넣은 값이다. 실제 주행의 벌금액은 수신한 이벤트에서 읽는다. [SCS Telemetry SDK](https://modding.scssoft.com/wiki/Documentation/Engine/SDK/Telemetry)의 공용 헤더 `include/common/scssdk_telemetry_common_gameplay_events.h`는 다음과 같은 위반 코드를 정의한다. 게임별로 해당 이벤트가 발생하는지는 실제 로그에서 확인한다.

| 확인할 상황 | SDK의 위반 코드 | 함께 확인할 주행 자료 |
|---|---|---|
| 신호 위반 | `red_signal` | 신호 상태, 앞범퍼와 정지선 사이의 거리 |
| 과속 | `speeding`, `speeding_camera` | 트럭에 적용된 제한속도와 실제 속도 |
| 역주행 | `wrong_way` | 차로 진행 방향과 차량의 이동 방향 |
| 충돌 | `crash` | 접촉 시각과 상대 차량 위치 |
| 전조등을 켜지 않음 | `no_lights` | 게임 시각과 전조등 상태 |

신호등이 있는 교차로에서는 [정지와 재출발](learning/56_interactive_policy.md#req-ets-stop)과 [정지선 통과 횟수](learning/56_interactive_policy.md#req-ets-red)를 기존 기준으로 판정한다. 같은 위반에 대한 벌금 이벤트가 있는지는 별도 관측값으로 남긴다.

## 속도 제어

### 제한속도 변경

#### REQ-ETS-LIMIT-PREVIEW

제한속도가 낮아지기 전에 감속하고 상향 적용은 게임 신호까지 보류

[전방 제한속도 계산](../ros2/src/ets2_autonomy/src/control/speed_limit_preview.hpp) [목표 속도 적용](../ros2/src/ets2_autonomy/src/drive_speed/session.cpp)

80 km/h 구간에서 경로상 500 m 지점부터 60 km/h로 바뀌면 앞범퍼가 498 m 지점에 도달했을 때 새 제한속도에 해당하는 목표 상한을 적용한다. 다음 표지가 없으면 차량 기준점이 505 m에 도달할 때까지 이 상한을 유지하고 그 지점에서 지도에 의한 제한을 해제한다. 60 km/h에서 80 km/h로 바뀔 때는 게임이 아직 60 km/h를 보고하는 동안 목표 상한을 높이지 않는다.

시험 조건은 앞범퍼와 기준점 사이 거리 6 m, 제어 주기 20 ms, 감속도 설정 0.45 m/s²이다. [SCS의 도로 표지 규칙 설명](https://modding.scssoft.com/wiki/Games/ETS2/Modding_guides/1.9)은 표지에 속도 제한 등의 의미가 연결됨을 설명한다. 표지 전 2 m와 통과 후 5 m는 이 프로젝트의 제어 설정이다.

| 60 km/h 표지의 시험 설정 | 목표 상한 |
|---|---:|
| 기본 단위 시험 설정, 속도 보정률 9%, 차감량 0.3 m/s | 64.32 km/h |
| 보정률과 차감량 모두 0 | 60.00 km/h |

실제 제한속도 준수 여부를 평가할 때는 적용된 주행 모드와 속도 보정값을 기록하고, 차량의 실제 속도와 해당 구간의 트럭 제한속도를 비교한다. 위 단위 시험은 목표 상한의 변경 시점을 검증한다.

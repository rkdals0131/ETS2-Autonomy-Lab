# 차량 기능과 검증 기준

## 톨게이트

#### REQ-ETS-TOLL

[부스 형상 내보내기](../bridge/map_lane_provider/LaneGraph.cs) · [부스별 개방과 통과 판정](../apps/sim/src/city/city_sim.cpp) · [실제 진입 차로별 개발 계획](../apps/sim/python/reproduction_plan.py)

같은 출구로 이어지는 개방된 경로 중 트럭용 수동 또는 자동 부스를 우선한다. 닫힌 차단기 앞에서 정지하고 개방을 확인한 뒤 통과한다. 결제 기능이 켜져 있고 수동 부스의 정지 조건을 만족할 때만 Enter를 요청하며 트럭 이용이 금지된 부스에는 요청하지 않는다.

접근 중에는 현재 진입 차로에서 같은 출구로 이어지는 트럭 부스를 선택해 두고, 차로를 다시 계산해도 도달 가능한 동안 그 부스를 유지한다. [진입로](../ros2/src/ets2_autonomy/src/control/path_following.hpp)에서 먼저 차로를 바꿔야 하는 출구가 없다면 [계획기](../ros2/src/ets2_autonomy/src/planning/planner_core.cpp)의 [행동 트리](../ros2/src/ets2_autonomy/src/planning/behavior.cpp)가 새 차로 변경을 보류하고 [주행 제어](../ros2/src/ets2_autonomy/src/control/drive_core.cpp)가 선택한 경로를 따른다. 이미 시작한 변경은 계속한다. 대기 중 앞차가 부스를 통과하는 동안에는 그 차에 대한 개방으로 정지선을 해제하지 않는다.

지도에서 확인한 트럭용 수동 시간제 부스에서는 결제 응답이 없어도 7초 동안 개방을 기다린다. 그 뒤 정차 확인 시간까지 지나고 여전히 닫혀 있을 때만 재시도한다. 실제 정지·결제·재개방은 [부스 시험](../ros2/src/ets2_autonomy/test/barrier_destination_test.cpp)과 [지연 합류 계획](../apps/sim/python/reproduction_plan.py)으로 확인한다.

닫힌 부스의 [대기열 판정](../apps/sim/src/city/city_sim.cpp)은 진입 차로가 같은 곡선 번호로 이어질 때도 [주변 차량](../apps/sim/src/city/city_traffic.cpp)의 실제 차체를 기준으로 한다. 정지한 차량의 앞범퍼가 있는 부스만 개방하고 그 차량의 후미가 지나면 다시 닫는다.

[부스 선택](../bridge/map_lane_provider/Program.cs) · [지도 추종 시험](../bridge/map_lane_provider/FollowCheck.cs) · [차단기 상태](../apps/sim/src/city/signals.hpp) · [정지 판단](../ros2/src/ets2_autonomy/src/planning/barrier_stop.cpp) · [결제 조건](../ros2/src/ets2_autonomy/src/planning/toll_activate.hpp) · [도시 모의시험](../apps/sim/tests/city_test.cpp)

## 자동주차

### 주차 위치 식별

#### REQ-ETS-BAY

선택한 주차면 찾기

[주차장 검색](../ros2/src/ets2_autonomy/src/planning/yard_library.hpp)

주차장 목록에서 목표 위치와 방향에 맞는 주차면을 찾는다. 기준 데이터에서 5 cm와 0.5° 차이는 같은 주차면으로 찾고 10 cm 벗어난 위치는 거부한다.

트럭 차로가 없으면 [지도 제공기](../bridge/map_lane_provider/YardExport.cs)가 시설의 서비스 위치와 방향, 입구와 도로 차로를 [야드 지도](../ros2/src/ets2_autonomy/src/planning/yard_map.cpp)에 담는다. [야드 세션](../ros2/src/ets2_autonomy/src/planning/yard_session.cpp)은 도착한 프리팹과 위치가 맞으면 일감 없이도 빈 자리까지 계획한다. 회사의 일감과 주차면 선택은 유지한다. 시설 안에서 출발하면 차로가 이어진 출구를 찾는다. [세션 시험](../tests/yard_session_test.cpp)은 목적지 식별과 단독 출차를 다룬다.

### 주차 경로 생성

#### REQ-ETS-OBSTACLE

건물과 겹치는 출발점이나 목표점 거부

[경로 계획](../ros2/src/ets2_autonomy/src/planning/yard_planner.cpp)

출발 자세나 목표 자세에서 차량이 건물과 겹치면 계획을 중단한다. 충돌 위치가 출발점인지 목표점인지 구분해 반환한다.

#### REQ-ETS-YARD-SEEN

주차가 끝날 때까지 본 장애물 기억

[점유 격자](../ros2/src/ets2_autonomy/src/occupancy_node.cpp) · [야드 기억](../ros2/src/ets2_autonomy/src/drive_speed/yard.cpp) · [장애물 칸](../ros2/src/ets2_autonomy/src/planning/yard_map.cpp)

라이다로 본 장애물은 야드 안에서 10분 동안 기억하고, 라이다가 그 자리를 다시 비어 있다고 보면 지운다. 격자는 트레일러 뒤 20 m까지 만든다. 아직 보지 못한 곳은 비어 있다고 보고 계획하되 달리면서 계속 확인한다. 주차 자리 바닥에 놓인 물체도 장애물이다. 자리 뒤쪽 0.5 m와 옆 0.275 m는 하역장 벽과 연석으로 보고 뺀다.

### 전진과 후진 제어

#### REQ-ETS-REPLAN

주차 경로를 벗어나면 다시 계획

[경로 추종](../ros2/src/ets2_autonomy/src/control/yard_follow.hpp)

합성 주차장에서 추종 중 차량을 옆으로 1 m 이동시키면 새 경로를 한 번 이상 요청하고 주차를 마쳐야 한다.

#### REQ-ETS-YARD-AROUND

남은 주차 경로가 막히면 이어서 다시 계획

[남은 경로 확인](../ros2/src/ets2_autonomy/src/planning/yard_guard.hpp) · [주차 진행](../ros2/src/ets2_autonomy/src/planning/yard_session.cpp) · [경로 이어 타기](../ros2/src/ets2_autonomy/src/control/maneuver.cpp)

움직이는 동안 0.1초마다 남은 경로를 라이다 장애물, 서 있는 차, 지나가는 차와 비교한다. 막히면 앞쪽 한 지점에서 시작하는 새 경로를 계산해 이어 타고, 그때까지 접촉 1 m 앞을 넘지 않는다. 지나가는 차는 비킬 때까지 기다린다. 30초 동안 길이 없으면 이유를 알리고 운전자에게 넘긴다. 빈자리 주차에서 고른 자리가 차 있으면 다른 빈자리로 바꾼다.

시험은 전진 경로의 드럼통, 후진 중에야 보이는 드럼통, 자리에 놓인 물체, 앞을 가로지르는 차를 놓는다. 차체와 장애물이 한 번도 닿지 않아야 한다.

### 트레일러 굴절각 제어

#### REQ-ETS-HITCH

굴절각이 허용 범위를 벗어나면 후진 제한

[경로 계획](../ros2/src/ets2_autonomy/src/planning/yard_planner.cpp) [방향 전환](../ros2/src/ets2_autonomy/src/control/maneuver.hpp)

굴절각 61°에서 출발하는 시험에서는 후진 허용 각도를 넘는 후진 구간을 만들지 않는다. 전진으로 자세를 바로잡거나 후진 제한 때문에 경로를 만들 수 없다고 알려야 한다.

#### REQ-ETS-DIRECTION

전진과 후진에 서로 다른 굴절각 한계 적용

[방향 전환](../ros2/src/ets2_autonomy/src/control/maneuver.hpp)

후진 제한을 5°로 설정한 시험에서 굴절각이 8°가 되면 후진은 중단하고 전진은 유지한다. 16°가 되면 전진도 중단한다.

### 주차 완료 판정

#### REQ-ETS-PARK

트레일러 후단을 목표 위치와 방향에 맞춰 정차

[경로 추종](../ros2/src/ets2_autonomy/src/control/yard_follow.hpp) [차량 형상](../ros2/src/ets2_autonomy/src/control/rig_model.hpp) [주차 연구](../research/yard_parking/README.md)

추종기가 주차를 마치고 트레일러 후단의 위치 오차와 방향 오차가 모두 해당 주차면의 허용값 이내일 때 성공으로 판정한다. 위치 오차는 종방향과 횡방향 오차를 합성한 거리다.

#### REQ-ETS-PRECISION

합성 주차장에서 정렬 오차 제한

[경로 추종](../ros2/src/ets2_autonomy/src/control/yard_follow.hpp)

합성 주차 시험에서는 완료 판정에 더해 횡방향 오차 0.30 m 이하, 종방향 오차 0.50 m 이하, 방향 오차 3° 이하를 확인한다. 부다페스트 주행에는 주차면별 기준을 적용한다.

## 자율주행

### 운전자 개입과 차로 소실

#### REQ-ETS-FALLBACK

운전자에게 조향을 넘기고 차로를 잃으면 차로 추종을 중단한다

[조향 상태](../ros2/src/ets2_autonomy/src/control/lcc_state.hpp) [해제 기록](../ros2/src/ets2_autonomy/src/control/disengage_log.hpp) [운전 모드 전환 근거](safety_basis.md#운전-모드-전환)

차로 유지 중 운전자가 조향하면 즉시 양보한다. 시험 입력에서 조향 개입 후 499 ms에는 양보를 유지하고 500 ms에는 해제한다. 인계 시간을 3초로 설정하면 지속적인 조향 입력이 3초에 도달할 때 운전자 인계를 요청한다. 순항 중 유효한 차로가 없으면 재탐색 상태로 돌아간다. 브레이크로 해제한 경우 사건 기록과 요약에 같은 해제 사유를 남긴다.

주행 중 룰베이스 자율주행을 켜거나 다시 시작할 때는 [제어권을 요청하기 전](../ros2/src/ets2_autonomy/src/gt_drive_node.cpp)에 현재 차로에서 조향을 시작할 수 있어야 한다. 인수 중에 자세가 달라져 [첫 제어 주기](../ros2/src/ets2_autonomy/src/control/drive_core.cpp)에 조향할 수 없으면 주행 명령을 보내지 않고 해제한다. 정차 출발은 기존대로 조향을 기다리며 직접 제어 정책은 차로 밖에서도 조향할 수 있다.

[도로 제어 주기](../ros2/src/ets2_autonomy/src/drive_speed/session.cpp)는 지도 파일 읽기를 기다리지 않는다. 한 주기에서는 같은 차로 파일에서 얻은 경로와 제한속도, 교차로 정보를 사용한다. 새로 읽은 파일에 차로 소실이 명시되면 다음 차로 갱신에서 반영한다. [명령 유효 시간](base/16_ros2_bridge.md)은 해당 주기의 입력을 확정한 시각부터 계산한다.

게임 상태가 0.2초 넘게 늦으면 [마지막 바퀴 각도와 제동을 유지](../ros2/src/ets2_autonomy/src/control/stale_hold.hpp)하고 가속은 0.2초 뒤 끊는다. 위치와 주변 차량 없이 게임이 0.5초를 넘게 흐르면 해제한다. 게임이 멈춰 있던 시간은 세지 않는다. 차량 상태가 1초를 넘게 오지 않거나 명령이 게임에 제때 닿지 못해 풀리면 일시정지로 다룬다. 3초 안에 상태가 돌아오고 운전자 입력이 없으면 다시 제어한다.

측정 대상은 조향 상태와 인계 요청, 해제 기록이다. 센서 이상으로 차로를 잃은 뒤 감속해 정차하는 과정은 [추가 주행 시험](scenarios.md)에서 다룬다.

### 경로에 맞는 차로 선택

#### REQ-ETS-ROUTE

목표 차로까지 한 차로씩 이동

[주행 판단](../ros2/src/ets2_autonomy/src/planning/behavior.hpp)

경로가 두 차로 오른쪽으로 이어지면 차로 변경을 두 번 수행한다. 각 이동 전에 방향지시등을 켜고 두 이동 사이에 신호를 해제한다. 출구로 가는 차로가 앞에서 새로 생기면 [그 차로가 나올 때까지 기다린다](../ros2/src/ets2_autonomy/src/planning/world.hpp). 그 전에 옆에 보이는 차로는 갈라지거나 다시 합쳐지는 다른 도로의 차로다.

### 차로 유지

#### REQ-ETS-CENTER

직선 주행 중 차로 중앙으로 복귀

[횡방향 제어](../ros2/src/ets2_autonomy/src/control/lateral_controller.hpp)

차로 중심에서 1 m 벗어난 상태로 초속 15 m와 25 m에서 각각 주행한다. 중앙을 지나 반대편으로 벗어난 거리는 8 cm 미만, 안정된 후 중심에서 벗어난 거리는 5 mm 미만이어야 한다.

### 속도 제어

#### REQ-ETS-CURVE

전방 곡선에 맞춰 감속 계획

[곡선 속도 계산](../ros2/src/ets2_autonomy/src/control/curve_speed.hpp)

300 m 앞에서 반경 130 m의 곡선이 시작되는 시험에서 진입 전 감속 거리를 반영하고 곡선 안에서는 허용 횡가속도로 속도를 제한한다. 직선에만 있는 차량에는 곡률에 따른 속도 제한을 적용하지 않는다.

### 비상 상황 대응

[항만 진입로에서 장애물 앞 정지](safety_basis.md#req-ets-port-obstacle)

#### REQ-ETS-BLOCK

한 번의 장애물 관측만으로 비상 동작을 시작하지 않기

[주행 판단](../ros2/src/ets2_autonomy/src/planning/behavior.hpp)

초속 25 m로 직진하는 모의 주행에서 60 m 앞 장애물이 한 번 감지되고 다음 0.1초 주기에 사라지면 차로 유지 상태를 계속한다.

#### REQ-ETS-STATIC-WORLD

길을 막은 고정 물체 앞에서 정지

[고정 물체](../apps/sim/src/city/static_world.hpp) · [가상 라이다](../apps/sim/src/city/near_sensor.hpp) · [장애물 정지](../ros2/src/ets2_autonomy/src/planning/obstacle_stop.hpp)

경량 시뮬은 게임 지도의 벽과 구조물을 가상 라이다로 본다. 차로를 가로막은 벽 앞에서는 닿지 않고 멈춘다. 라이다를 끄면 앞범퍼가 벽에 닿는 자리에서 주행이 끝난다. 4.6 m 높이의 지붕과 0.15 m 턱은 지나가고, 밀리는 고깔은 치고 지나간 기록만 남긴다.

### 선행차 추종

#### REQ-ETS-CUT-IN

끼어드는 차량을 추종 대상으로 선택

[끼어들기 근거](safety_basis.md#주행-상황별-근거) [선행차 선택](../ros2/src/ets2_autonomy/src/control/lead_selection.hpp)

앞쪽에 같은 방향으로 주행하는 차량 한 대가 있고 높이 차이가 없을 때, 차로 중심 또는 트럭의 주행 위치에서 상대 차량 중심까지의 횡거리 중 작은 값이 두 폭(차로 폭과 상대 차량 폭)의 합의 절반 이하면 추종 대상으로 선택한다. 경계를 벗어난 차량과 마주 오는 차량은 제외한다.

경계 밖의 차라도 지금 속도와 회전을 이어갈 때 [2초 안에 그 중심이 차로 안으로 들어오면](../ros2/src/ets2_autonomy/src/control/cut_in.hpp) 미리 앞차로 선택한다. 도는 차는 차로와 나란해지면 회전을 멈춘다고 본다. 길이 꺾이는 곳에서 차로와 어긋나는 쪽으로 도는 차는, 길 자체가 도는 만큼은 제 차로를 따라가는 것으로 본다. 사이에 다른 차로가 있으면 그 차로에 먼저 들어온다고 보고 제외한다. 4초 안에 닿을 곳에서 그 차로가 새로 생길 때도 같다. 진입로의 차는 비스듬히 와서 새로 생긴 차로에 선다. 차로를 바꾸는 동안에는 들어갈 차로의 앞차도 처음부터 선택 대상에 넣는다.

추월 뒤 우측 차로로 복귀할 때는 우측 차로뿐 아니라 그 오른쪽 진입로에서 곧 합류할 느린 차도 앞을 막는 차로 센다.

#### REQ-ETS-FOLLOW

앞차가 감속하면 간격을 유지하며 감속

[앞차 추종 근거](safety_basis.md#주행-상황별-근거) [차간 거리 제어](../ros2/src/ets2_autonomy/src/control/acc_mpc.hpp)

앞차가 시속 80 km에서 40 km로 감속하는 시험에서 최소 간격은 20 m를 넘어야 한다. 최종 속도는 앞차 속도와 0.5 m/s 이내, 최종 간격은 목표 간격과 6 m 이내로 맞춘다.

사용 차로 중심에서 차로 반폭을 벗어난 동안에는 MPC가 트럭의 실제 진행 방향과 차체 폭을 기준으로 앞차를 찾는다. 정차 차량과의 간격이 정지 여유 거리와 상대속도에 따른 제동 거리의 합 이내라면 외부 가속 요청에도 최소 1.25 m/s² 감속을 요청한다.

이동하는 앞차를 따라잡을 때는 [차간 거리 보호](../ros2/src/ets2_autonomy/src/control/acc_leads.hpp)가 상대속도에 따른 반응 거리와 차량별 제동 거리, 정지 간격의 합을 확인한다. 이 거리 안에서는 직접 제어의 가속보다 감속을 우선하며 더 강한 제동은 유지한다. 앞차가 더 빨라져 간격이 벌어지면 이 제한을 해제한다.

정지선과 앞차 가운데 [더 낮은 속도를 요구하는 쪽](../ros2/src/ets2_autonomy/src/control/acc_leads.hpp)을 따른다. 정지선을 따르는 동안에도 앞차의 감속을 계속 재고, 감속 중인 앞차는 지금 있는 곳이 아니라 설 곳까지의 거리로 비교한다.

[동적 궤적의 가속 요청](../ros2/src/ets2_autonomy/src/control/policy_drive.hpp)은 변화율을 제한한다. 커질 때의 제한값은 5 m/s 이하에서 5 m/s³, 20 m/s 이상에서 2.5 m/s³이고 그 사이는 선형으로 잇는다. 작아질 때는 4 m/s³로 제한한다. 2.5 m/s² 이상의 감속 요청, 차간 거리 보호와 커브·회전 대기의 감속, ACC 비상 제동은 제한하지 않고 바로 전달한다. 앞차나 정지선까지 반응 거리를 빼고 1.25 m/s²를 넘는 감속이 필요할 때도 같다.

합류 차로의 차는 3 m/s² 이하의 감속으로 그 뒤에 설 수 있을 때만 앞차로 따른다. 트럭이나 트레일러 옆을 나란히 달리는 차가 합류점까지 빠져나가지 못하면, 합류점에서 그 차 뒤에 정지 간격이 생기도록 2 m/s² 이하로 미리 감속한다. 트럭이 있는 차로가 끝날 때도 차로를 옮기는 데 필요한 4초를 남기고 같은 방법으로 감속한다. 반대쪽 차로가 비어 있고 합류점까지 7초 넘게 남았으면 감속하기 전에 그 차로로 옮길 수 있다.

#### REQ-ETS-RESUME

앞차가 출발할 때까지 정차한 뒤 다시 추종

[차간 거리 제어](../ros2/src/ets2_autonomy/src/control/acc_mpc.hpp)

정지한 앞차 뒤에서 기능을 켜면 앞차가 출발할 때까지 기다린다. 앞차가 20초에 출발하는 시험에서 26초 전에 움직이고 최소 간격은 3.5 m를 넘어야 한다. 비상 제동은 작동하지 않아야 한다.

### 차로 변경과 추월

[두 차량이 동시에 같은 차로로 진입하는 상황](safety_basis.md#req-ets-merge-conflict)

#### REQ-ETS-GAP

옆 차로의 트레일러까지 고려해 진입 공간 판단

[차로 변경 근거](safety_basis.md#주행-상황별-근거) [차로 변경](../ros2/src/ets2_autonomy/src/control/lane_gap.hpp) [주변 차량 판단](../ros2/src/ets2_autonomy/src/planning/world.hpp)

옆 차로 트랙터가 충분히 앞서 있어도 트레일러가 내 차와 나란히 있으면 차로 변경 공간이 부족하다고 판단한다. 경로 계획과 주행 제어가 같은 결론을 내려야 한다.

[직접 주행 후보](../apps/learn/traj/cruise.py)는 조향을 시작하기 전에 인접 차로 앞뒤 차량과의 거리, 접근 속도와 연결한 트레일러의 후단을 고려한다. 간격이 부족한 방향의 진입 후보는 부족한 거리와 예상 횡이동량에 비례해 순위를 낮춘다. 점등하지 않은 채 옆 차로에 있을 때 기준 차로의 앞뒤 간격이 부족하면 모든 후보가 현재 차로를 유지하고, 간격이 생기거나 돌아갈 방향으로 점등하면 복귀한다. 점등한 뒤에도 트럭이 아직 원래 차로에 있고 기준 차로에 나란한 차가 있으면 그 차가 지나갈 때까지 원래 차로를 유지한다. 옆 차로가 현재 차로로 합쳐질 때 합류점 전에 트레일러 끝까지 앞지를 수 없는 차는 앞차로 보고 따른다. 실제 차로 전환 시에는 제어기가 다시 간격을 확인한다.

#### REQ-ETS-TRAJECTORY

제어기가 선택한 궤적을 따라 목표 차로 유지

[차량 시뮬레이터](../apps/sim/src/city/city_sim.cpp)

[V3](../apps/learn/traj/v3.py)와 [V4](../apps/learn/traj/v4.py)의 주행 후보는 필수 출구 진입과 추월, 진행 중인 차로 변경에만 인접 차로를 목표로 삼는다. 그 외에는 옆 차로가 열려도 차로 안에서 횡위치를 보정한다. 필수 출구 진입은 건너야 할 차로마다 제한속도로 45초를 달리는 거리(260~1,500 m)부터 시도한다. [지도 제공기](../bridge/map_lane_provider/Program.cs)는 이 거리가 항상 보이도록 차로를 1,500 m 이상 앞까지 준다. 옮길 옆 차로가 나란해지면 두 차로 이상 남았을 때도 바로 점등하고, 한 번 켠 방향지시는 간격을 기다리는 동안 유지한다. 기다리는 동안에는 가장 먼저 닿는 틈에 맞춰 속도를 조절한다. 출구 접근 감속은 남은 차로마다 약 260 m를 두고 시작하며, 옮길 차로에 있는 차들의 평균 속도보다 2 m/s 넘게 느려지지 않는다. 흐름보다 느려지면 뒤차가 더 빨리 다가와 틈이 오히려 줄기 때문이다. 틈이 끝까지 없으면 출구를 지나치고 경로를 다시 찾는다. 저속 구역은 관측 범위 밖에 있어도 [장면](../ros2/src/ets2_autonomy/src/planning/neural_scene.hpp)이 시작 거리와 속도를 전하고, [첫 1초 목표 속도](../apps/sim/src/v3_observation.cpp)가 계획기와 같은 감속도로 낮아진다.

[V3 Hybrid](../apps/learn/traj/v3_driver.py)는 목표 속도를 초과한 상태에서 관측 끝까지 정지할 거리만 부족하면 현재 차로에서 곡선과 제한속도를 반영한 속도까지 감속한다. 정지선이나 접촉, 도로 경계 초과로 사용할 수 없는 궤적에는 이 예외를 적용하지 않는다.

기록된 궤적이 옆 차로로 이동하면 그 차로를 추종하고, 제어기가 직진을 선택하면 우측 복귀를 뺀 규칙 기반 차로 변경 요청이 있어도 원래 차로를 유지한다. 두 차로 중심에서 최종 횡방향 오차는 각각 0.3 m 미만이어야 한다.

V3가 주행 중이고 현재 요청과 실제 자동 방향지시등이 일치하면, 기존 차로의 경계를 지나 해당 방향의 평행한 인접 차로 안에 들어온 트럭은 3초가 지나기 전에도 그 차로로 전환할 수 있다. 대상 차로의 방향과 전후 간격을 확인한다. 진입 전에는 기존 3초 규칙을 유지한다. [차로 변경](../ros2/src/ets2_autonomy/src/control/lane_change_request.hpp) 승인 전후 어느 때에 진입해도 직접 조향이 유효하고 목표 차로에 안착하면 변경을 마친다. 하나의 연속된 점등으로 두 번째 변경을 시작하지 않는다.

[정책 방향지시](../apps/learn/traj/v3_driver.py)는 5초 예측 중 인접 차로 중심 부근에 연속 0.5초 진입할 때 변경을 요청한다. 점등 후 감속으로 중심에 못 미쳐도 예측 마지막 0.5초 내내 같은 인접 차로 안에 있으면 방향을 유지한다. 반대 방향, 사라진 차로, 오래된 응답이나 전 후보 탈락으로 점등을 연장하지 않는다.

[우측 복귀](../ros2/src/ets2_autonomy/src/planning/behavior.cpp)는 규칙이 정하고, 제어기가 차로를 유지하는 동안 그대로 실행한다. 오른쪽 차로 앞 150 m 안에 20초 안에 따라잡을 차가 없고 앞뒤 간격이 비면 6초 뒤 점등한다. 경로를 보는 거리(1500 m) 안에서 왼쪽으로 합쳐지며 끝나는 차로로는 복귀하지 않는다. 20초는 독일 우측 통행 의무의 [경험칙](https://www.auto-motor-und-sport.de/verkehr/ausnahme-vom-rechtsfahrgebot-kennen-sie-die-20-sekunden-regel/)이다. 우측 복귀는 현재 속도로 점등 대기 시간이 지나기 전에 목적지의 차로 변경 금지 구간에 도달하면 새로 요청하지 않는다. 이 조건은 필수 출구와 이미 시작한 변경에는 적용하지 않는다.

추월은 앞차가 멀어지지 않고, [옆 차로의 앞차](../apps/learn/traj/cruise.py)가 10초 뒤 지금 앞차보다 20 m 넘게 앞설 때만 한다. 그래서 비슷한 두 차로 사이를 오가지 않는다. 출구 반대쪽으로는 추월한 뒤 돌아오기 시작할 거리에 20초를 더한 것보다 출구가 멀 때만 추월한다. 옆 차로가 놓치는 출구도 [같은 거리](../ros2/src/ets2_autonomy/src/planning/neural_scene.hpp)보다 멀면 그 차로를 경로로 본다.

도로 주행 Hybrid의 [측면 접촉 검사](../apps/learn/traj/v3.py)는 추월 차량의 방향지시등이 꺼져 있고 차체가 1초 동안 관측된 인접 차로 안에 있을 때 [도로 곡률과 상대 횡속도](../apps/learn/traj/cruise.py)를 함께 반영한다. 차로가 끊기거나 방향지시등 상태가 불명확하면 직선 투영을 유지한다. 자차가 옆 차로를 침범하는 후보도 계속 검사한다.

[지도 제공기](../bridge/map_lane_provider/Program.cs)가 도로 중간에서 경로를 다시 시작할 때 [차로 파일](../bridge/map_lane_provider/README.md)의 `rear_points`가 있으면 [정책 장면](../ros2/src/ets2_autonomy/src/planning/neural_scene.hpp)은 이전 경로의 번호와 관계없이 같은 도로의 후방 형상을 포함한다. [차로 추종](../ros2/src/ets2_autonomy/src/control/path_following.hpp)의 진행 거리와 이벤트 원점은 변경하지 않는다.

게임과 도시 시뮬레이터는 [DriveCore](../ros2/src/ets2_autonomy/src/control/drive_core.cpp)에서 한 주기의 차로 선택, 선행차와 정지점 판단, [정책 제어권](../ros2/src/ets2_autonomy/src/control/policy_drive.hpp), 조향과 페달을 계산한다. 서로 다른 차량의 주기를 교차 실행해도 각 차량의 명령은 단독 실행과 비트 단위로 같아야 한다. 같은 관측, 응답 시각, 설정과 제어기 상태에서 제어권 판정과 조향, 가속 페달, 브레이크, 리타더 단계, 엔진 브레이크 명령이 같아야 한다. [ACC](../apps/control/matlab/acc/generated/ACC_Controller.cpp)가 비상 제동을 시작하는 주기부터 외부 가속 요청을 배제한다. 사용 차로가 없는 탐색 상태도 직접 제어를 허용하며, 차로 이탈 후 정책의 미래 궤적만으로 사용 차로를 교체하지 않는다.

[주행 노드](../ros2/src/ets2_autonomy/src/drive_speed/drive_node.hpp)는 차량마다 [제어 상태](../ros2/src/ets2_autonomy/src/control/drive_core.hpp)를 하나씩 보관한다. [대기 중](../ros2/src/ets2_autonomy/src/gt_drive_node.cpp)과 [야드 주행 중](../ros2/src/ets2_autonomy/src/drive_speed/yard.cpp)에도 방향지시등과 상호작용 버튼의 누적 입력을 유지한다. 도로 주행을 다시 시작하면 [세션](../ros2/src/ets2_autonomy/src/drive_speed/session.cpp)의 정책 응답과 현재 교통을 사용하고, 차로 변경과 조향 제어기의 이력은 초기화한다. [시작 차로 탐색](../ros2/src/ets2_autonomy/src/drive_speed/drive_node.cpp)과 주행 중 갱신에는 같은 [지도 파일 입력](../ros2/src/ets2_autonomy/src/drive_speed/road_files.hpp)을 쓴다. 계산한 명령은 [게임 메시지](../ros2/src/ets2_autonomy/src/drive_speed/drive_adapter.hpp)와 [시뮬레이터의 차량 입력](../apps/sim/src/city/drive_adapter.hpp)으로 값의 변경 없이 전달한다.

[PlannerCore](../ros2/src/ets2_autonomy/src/planning/planner_core.cpp)는 [계획 노드](../ros2/src/ets2_autonomy/src/planner_node.cpp)의 [게임 어댑터](../ros2/src/ets2_autonomy/src/planner/adapter.hpp)와 [도시 SIL](../apps/sim/src/city/planner_adapter.hpp)에서 같은 관측과 시각에 같은 행동 트리, 정지점, 방향지시등과 [정책 장면](../ros2/src/ets2_autonomy/src/planning/neural_scene.hpp)을 산출한다. 차로와 경로를 구분하고 차량별로 정책 응답과 교통 이력을 유지한다. [도시 교통](../apps/sim/src/city/city_traffic.cpp)의 [AI 차량 상태](../apps/sim/src/city/city_traffic.hpp)에서 방향지시등은 좌회전 1, 우회전 2, 꺼짐 0으로 전달하며 [V3 관측](../apps/learn/traj/v3_obs.py)은 이를 미관측 128과 구분한다.

직접 제어의 첫 유효 관측에서 전방 관측 범위 밖 출구를 위한 새 점등은 정책 응답을 한 주기 기다린다. 다음 주기까지 응답이 없으면 규칙이 점등한다. 관측 범위 안의 필수 출구, 운전자의 신호, 진행 중인 변경, 교차로 회전 신호와 부스 접근 시 규칙 제어는 유지한다.

[주유소·쉼터·계근대의 목적지](../bridge/map_lane_provider/ServiceStop.cs)는 현재 차로에서 트럭이 진입해 자리를 거쳐 나갈 수 있는 경우에만 [차로](../bridge/map_lane_provider/Program.cs)를 그 자리까지 잇는다. 목적지에 가장 가까운 종류의 자리 중 도달할 수 있는 곳을 거리순으로 고른다. 주차 활성 구역이 있으면 그 안에서 멈출 지점을 찾는다. [저속 구역](../ros2/src/ets2_autonomy/src/planning/low_speed_zone.hpp)과 정지점은 차로 끝까지 이어진다. 시설 안에서는 [고정 물체까지의 좌우 거리](../bridge/map_lane_provider/ServiceClearance.cs)를 차로 구간별로 전달하고 [RigPath](../ros2/src/ets2_autonomy/src/control/rig_path.cpp)가 트랙터와 트레일러에 야드와 같은 여유를 적용한다. 도로와 내부 차로가 끊겼거나 차로가 서비스 자리에 닿지 않는 주유소와 쉼터는 [실제 차로 위 입구](../bridge/map_lane_provider/YardLanes.cs)에서 야드 주행으로 넘긴다. [시설 지도](../bridge/map_lane_provider/YardSolid.cs)는 높이를 보간하기 전의 바닥을 사용하고, 바닥 삼각형이 없는 구간에서는 지형 면과 트럭 차로 폭을 반영한다. 시설 격자에서 바닥이 사방을 닫고 있는 미확인 영역은 고정 물체나 구조물, 물, 식생이 없을 때만 채운다. 고정 물체와 이동 가능한 장애물은 이 범위에서 뺀다. 회사는 계속 입구에서 야드 주행으로 넘긴다.

[차량별 경로 추적](../ros2/src/ets2_autonomy/src/planning/planner_core.hpp)은 입체 교차점에서 경로 순서를 유지한다. [목적지 정지점](../ros2/src/ets2_autonomy/src/planning/destination_stop.cpp)과 정책은 같은 잔여 거리를 사용한다. 차로 변경 없이 도달할 수 있는 다음 출구를 구간별로 표시하고, 필요한 출구를 놓친 차로에는 그 너머의 목적지 정지선을 두지 않는다. 도시 SIL에서 차량이 실제로 위치한 [교통 차로](../apps/sim/src/city/graph.hpp)를 확인할 때 제어 차로와의 거리를 도로 이탈로 세지 않는다. 차로가 어긋나 이어지는 지점에서는 [지도 규격](game/37_lane_graph_file.md)에 따라 [진입로별 중심선](../apps/sim/src/city/graph.cpp)을 사용한다.

[주변 차량](../apps/sim/src/city/city_traffic.cpp)이 `next_offset_m`이 지정된 이음을 통과할 때 차체 앞뒤, 회전 속도 상한과 점유 예측은 지나온 진입 차로와 앞으로 지날 분기에 맞는 연결선을 따른다. 같은 교차로로 들어오는 다른 진입로는 각자의 중심선을 유지한다.

[실측 자세로 시작하는 도시 주행](../apps/sim/src/city/city_options.cpp)은 [실행 파일](../apps/sim/src/city/city_main.cpp)과 DLL 모두 차로에 맞춰 위치와 방향을 바꾸지 않는다. `base_link`에서 태그축 접지에 따른 유효 뒤축으로 변환하고 적용 조향과 시작 기어를 보존한다. 연결된 트레일러의 굴절각을 지정하면 최초 관측과 차량 모델에 같은 각도를 적용한다. SDK 제한속도를 지정하면 첫 정책 관측부터 운전자 보정을 적용하고 다음 제한속도 표지를 지나면 지도 값을 따른다. [재현 계획](../apps/sim/python/reproduction_plan.py)은 시작 프레임의 값만 사용한다. [주행 요약](../apps/sim/python/closed_loop.py)에서 트레일러 연결과 태그축 접지를 각각 구분한다.

[도시 SIL 실행기](../apps/sim/src/city/city_main.cpp)의 `--ets2-parity`는 직접 제어, 정책 주기 0.1초, 추론 지연 48 ms, 명령 전달 지연 18 ms를 선택하고 운전자 가속 입력을 끈다. [실행 설정](../apps/sim/src/city/city_sim.hpp)과 차량 구성을 결과와 함께 남긴다. 도시 SIL에서 [전진 플랜트](../apps/sim/src/longitudinal.hpp)는 제어기의 페달과 보조제동 출력을 사용한다. [가상 정책 시계](../apps/sim/src/city/policy_clock.hpp)는 진행 중인 응답을 완료 시각 이후에만 전달하고 대기 장면은 최신 하나만 유지한다. 10 Hz 장면, 50 Hz 제어, 처리 시간 48 ms가 일정하면 연속 구간에서 응답 나이는 60, 80, 100, 120, 140 ms 순으로 반복한다. 기본 허용 나이 300 ms를 넘긴 응답은 직접 제어에 사용하지 않는다.

녹화 지연 재현에서는 고정 48 ms 대신 장면 생성 시각과 직전 응답 완료 시각 중 늦은 때부터 현재 응답까지 걸린 시간을 사용한다. 대기 중 교체된 장면에 처리 시간을 배정하지 않는다. [도시 풀](../apps/sim/src/city/vector_pool.cpp)의 각 분기는 같은 순서에서 시작해 독립적으로 시간을 소비한다. [요약](../apps/sim/python/city_batch.py)은 이 조건을 고정 지연과 구분하고 대기 중 교체 횟수와 직접 제어에 쓰인 응답 나이를 남긴다.

[주행 기록 재생](../apps/sim/python/sil_replay.py)에서 [차량 응답](../apps/sim/src/plant_replay.cpp)은 활성 구간을 3초마다 초기화해 비교한다. 2026-12-17의 023144·033429 각각에서 적용 조향 RMSE는 0.03, 요 각속도와 연결된 트레일러의 관절각 RMSE는 각각 0.05 rad/s와 0.05 rad, 속도 RMSE는 0.8 m/s 이하여야 한다. 0~15 km/h 스로틀과 미세 제동(0.001~0.05)의 가속도 MAE는 같은 두 기록의 보정 전보다 작아야 한다. [실측 표](vehicle/31_plant_parameters.md)의 단독 타력·리타더 1~5단·엔진 브레이크와 20.3 t 제동 기준점 4개의 감속도 오차는 각각 0.08 m/s² 이하다.

[관측과 실제 응답](../apps/sim/python/replay_drive.py)을 [동일 제어기에 재생](../apps/sim/src/drive_replay.cpp)한다. 기록에 차로 파일이 아직 없거나 장애물 정지·차로 이탈·정지차 보호가 달라진 구간은 따로 집계한다. 나머지 진단 표본에서 직접 제어권 판정은 99% 이상 일치하고, 직접 제어 시 조향 목표와 가속 요청 MAE는 각각 0.005, 0.05 m/s² 이하여야 한다. 최종 액추에이터 명령의 오차도 별도로 기록한다.

V3 규칙 병용 모드는 속력 2 m/s 이하로 관측한 차량의 등속 점유 영역과 트럭 또는 연결 차체가 겹치는 후보를 제외한다. 차체 전체보다 뒤에서 같은 방향으로 접근하고 8초간 중심이 자차 폭 안에 머무르는 뒤차는 현재 위치에서 충돌을 검사한다. 더 빠른 차는 앞범퍼를 완전히 지나갈 때까지 1초 앞의 측면 접촉을 검사한다. 두 V3 모드 모두 모든 후보가 0점이면 현재 조향을 유지하고 정지한다. 4 m/s 이상이거나 앞차·정지선에 필요하면 4 m/s²까지 감속하고, 그보다 느리면 약 1초에 멈추는 감속을 쓴다. 느린 정지로 주변 차에 닿으면 속도와 관계없이 4 m/s²로 멈춘다.

[회전 판단](../ros2/src/ets2_autonomy/src/control/junction_turn.cpp)이 계산한 가속도 상한은 [직접 제어](../ros2/src/ets2_autonomy/src/control/policy_drive.hpp)의 가속 요청에도 적용한다. 더 강한 감속 요청은 유지한다. 정지 상태에서 요청이 0 이하이면 정지 제동을 유지한다.

V3 Stage 5와 V4 도로 앵커의 [주행용 제안과 선호도](../apps/learn/traj/cruise.py)는 [공통 패커](../apps/sim/src/v3_observation.cpp)가 계산한 현재 및 1초 앞의 설정 속도를 사용한다. 도로 제한속도에 대한 운전자 설정을 구역 제한에 가산하지 않는다. 빈 도로에는 관측 끝에서 정지할 여유를 남긴 가속 후보를 제공하고, 앞차가 느리거나 합류 중이면 상대속도와 간격에 맞춰 감속한다. 차체 여유와 진행에 따른 순위 보정은 탈락 후보를 되살리지 않으며 평가 속도와 5 cm 이탈 기준을 변경하지 않는다. 걷는 속도에서는 모퉁이를 지날 때 피할 수 없는 차로 이탈을 서 있는 후보에도 똑같이 매겨, 앞이 비었는데 계속 서 있지 않게 한다.

정책 기록의 `choice_terms.zero_mask`는 후보 순서대로 각 안전 항이 0인 경우를 나타낸다. 접촉(`clear`) 1, 도로(`drivable`) 2, 신호(`signal`) 4, 속도(`speed_cap`) 8을 더한다. 예를 들어 6은 도로와 신호 항이 함께 0인 경우다.

#### REQ-ETS-PROGRESS

나란한 차로의 경로 진행률 계산 일치

[경로 평가](../apps/learn/traj/v3_teacher.py) [신경망 입력 계산](../apps/learn/traj/v3.py)

필수 출구가 가까워지면 [주행 계획](../apps/learn/traj/cruise.py)은 목표 방향의 차로가 실제로 시작하는 지점부터 출구까지의 거리와 필요한 변경 횟수에 맞춰 접근 속도를 정한다. 여러 차로를 옮길 때는 현재 위치에서 진입할 수 있는 인접 차로부터 선택한다.

룰베이스의 [출구 접근](../ros2/src/ets2_autonomy/src/planning/exit_approach.hpp)은 출구 차로가 열리는 곳에서의 속도를 정하고 그곳까지 0.45 m/s²로 미리 줄인다. 나란한 구간을 지나는 시간이 차로마다 4초, 자리 잡기 2초, 틈을 기다리는 4초를 더한 것보다 길어야 한다. 옆 차로의 흐름보다 4 m/s 느린 속도로도 [차로를 바꿀 틈](../ros2/src/ets2_autonomy/src/control/lane_gap.hpp)이 제때 오면 그보다 더 줄이지 않는다. 옆 차들이 지금 속도를 지킨다고 보고, 틈이 온 뒤에도 차로를 모두 건널 거리가 남아야 제때로 친다. [차로 변경 대기](../ros2/src/ets2_autonomy/src/control/lane_change_request.hpp)는 남은 시간이 20초보다 짧은데 옆이나 앞의 차에 막히면 그 차보다 4 m/s 느리게 뒤로 물러난다.

차로 폭이 3.5 m인 시험에서 현재 경로와 횡방향으로 0 m, 3.5 m, 8 m 떨어진 세 궤적을 비교한다. 두 계산 방식이 현재 차로를 경로에 포함할 때는 각각 100%, 60%, 0%를, 옆 차로만 경로일 때는 0%, 100%, 0%를 산출해야 한다.

[지도 검사](../apps/sim/python/map_sanity.py)로 플레이어 경로를 확인한다. 유효한 출구까지 260 m 이내에서 두 차로 이상 옮겨야 할 때 [분기 수집](../apps/learn/traj/v3_stage5_branches.py)과 교사는 첫 이동 방향을 공유한다. 기한까지 진행한 거리의 인정 비율은 목표 방향 한 차로 100%, 직진 50%, 반대 방향 0%다. 경로 정보가 없으면 기존 계산을 유지한다.

### 교차로 통과

[신호에 따른 정지와 재출발](learning/56_interactive_policy.md#req-ets-stop)과 [신호 위반 집계](learning/56_interactive_policy.md#req-ets-red)를 따로 확인한다.

[상대 차량 예측](../ros2/src/ets2_autonomy/src/prediction/predict.cpp)은 게임의 계획 곡선을 따라가고, 계획에 곡선이 없으면 주변 차로에서 방향이 맞는 갈래를 찾는다. 둘 다 없으면 현재 방향을 쓴다. 주행 중 감속하는 차량은 등속으로 가는 경우와 감속이 2.5초마다 절반으로 줄어드는 경우를 함께 본다. 감속을 유지하면 충돌 지점 전에 멈출 수 있더라도 그 지점을 지나는 예측을 양보 판단에서 빼지 않는다. 속도가 0에 닿으면 그 자리에 머문다. 정지한 차나 주차 차량이 트럭의 실제 통과 경로를 막으면 그 앞에 정지한다.

교차로 양보 기능을 켜면 [주행 노드](../ros2/src/ets2_autonomy/src/control/junction_turn.cpp)가 상대 차량의 우선권을 교차 지점마다 따로 판단한다. 같은 점유 구간에서 한 차량이 여러 교차 지점의 흐름과 맞으면 상대에게 가장 유리한 우선권을 적용한다. 다른 흐름을 따르는 차의 예측 여유만 합류 구역에 걸치면 그 합류로의 우선권을 적용하지 않는다. 차체가 직접 걸리거나 트럭이 다른 차로를 침범할 때는 이 예외를 두지 않는다. 신호 상태와 양보 표지를 반영하고, 경로를 잠시 놓치면 같은 지점에서 확인한 우선권만 유지한다.

[진입 판단](../ros2/src/ets2_autonomy/src/prediction/st_plan.cpp)은 경로를 따라 트랙터와 트레일러 중 어느 한쪽이라도 다른 차의 공간에 걸친 연속 구간을 한 자리로 본다. 두 흐름 사이에 차체 전체가 들어가면 다음 자리 앞에서 따로 양보할 수 있다.

상대가 빠진 뒤 트럭이 닿거나 트레일러 끝이 빠진 뒤 상대가 닿을 때 1초 이상 간격이 있으면 진행한다. 그렇지 않아도 상대가 반응 시간 1초 뒤 3 m/s² 이하로 감속해 멈출 수 있으면 진행한다. 상대 우선과 동등 우선에서는 트럭이 겹치는 구간을 차지할 때부터, 트럭 우선이거나 이미 그 자리에 진입한 경우에는 지금부터 잰다. 그 시점의 상대 속도를 v, 예측 경로를 따라 겹침까지 남은 거리에서 반응 중 이동 거리를 뺀 값을 D라 하면 필요한 감속은 D가 양수일 때 v²/(2D)다.

각 자리에서 지금 진행할 수 있으면 가속을 제한하지 않는다. 양보해야 하면 같은 자리의 모든 상대와 겹치지 않고 들어갈 수 있는 가장 이른 시각 T를 지금부터 초 단위로 구한다. 한 차량 뒤로 진입을 미룰 때마다 다른 차량도 다시 확인한다. 예측 범위 안에 기회가 없거나 정지 차량이 경로를 막으면 T는 무한대다.

트럭 속도가 v, 차체 전체가 설 수 있는 위치까지 거리가 d일 때 d > vT/2이면 가속도 상한은 2(d − vT)/T²이다. 그 밖에는 −v²/(2d)로 정지한다. 여러 자리 중 가장 작은 상한에 정책 요청과 같은 변화율 제한을 적용하고 [제어기](../apps/control/matlab/acc/generated/ACC_Controller.cpp)가 MPC 요청과 비교해 더 작은 값을 쓴다. 정책의 요청과 양보 상한은 각각 변화율을 제한한다. 양보 위치는 관측에 남기고 가상 앞차로 만들지 않는다. 트럭이 이미 설 곳을 지났으면 그 자리를 통과한다. 경로를 막은 정지 차량, 신호와 차단기 앞에서는 계속 정지한다.

넓게 돌며 다른 차로를 지날 때는 [다른 차들의 앞날](../ros2/src/ets2_autonomy/src/prediction/predict.hpp)을 예측해 먼저 갈지 기다릴지 정한다. 같은 길에서 앞에 있는 차를 지나쳐 오는 차는 없다고 본다. 따라서 양보하려고 선 차 뒤로 새 차가 다가와도 그 차 때문에 더 기다리지 않는다.

#### REQ-ETS-MAKE-ROOM

회전 중 두 차량이 서로 막고 있을 때 후진 공간 확인

[후진 판단](../ros2/src/ets2_autonomy/src/control/make_room.hpp)

회전 구역에서 서로 길을 막은 두 차량이 5초간 정지하면 기존 주행 경로를 따라 한 번에 최대 8 m, 한 회전에서 합계 16 m까지 후진을 계획한다. 뒤차가 있으면 후진 거리를 줄인다. 공간이나 주행 기록이 부족하면 후진하지 않는다. 후진을 시작한 후에도 뒤에서 접근하는 차량을 식별한다.

### 경로 추종

학습한 모델은 주변 차량이 없는 경로에서 [차체가 도로를 벗어나지 않는 조건](learning/58_v3_unified_spec.md#req-ets-edge)을 만족해야 한다.

### 교통이 있는 도로에서 주행

#### REQ-ETS-TRAFFIC

다른 차량이 있는 도로에서 충돌과 신호 위반 없이 목적지 도착

[학습 모델](../apps/learn/traj/v3_driver.py) [주행 평가 기준](learning/58_v3_unified_spec.md) [공식 평가 전용](learning/README.md)

신경망 단독 주행에서 완주율은 90% 이상, 충돌과 신호 위반은 각각 0건이어야 한다. 시뮬레이터가 도착을 기록하고 GPS 경로 진행률이 99%를 넘으며 앞범퍼가 목적지에서 10 m 미만일 때 완주로 센다.

## 트레일러 연결

### 연결 위치로 접근

#### REQ-ETS-COUPLE

연결 가능한 위치와 각도로 접근 경로 생성

[경로 계획](../ros2/src/ets2_autonomy/src/planning/yard_planner.cpp) [연결 위치 측정](../research/job_target/README.md)

연결 경로의 끝에서 트랙터 연결판과 트레일러 킹핀 사이 거리는 1 m 이하, 두 차량의 굴절각은 108° 이하여야 한다. 실제 체결 여부는 이 경로 계산 시험의 측정 대상에 포함되지 않는다.

### 체결 동작

#### REQ-ETS-ATTACH

연결판이 킹핀에 맞을 때 체결 시도

[연결 동작](../ros2/src/ets2_autonomy/src/control/maneuver.hpp)

정렬된 상태에서는 체결을 요청한다. 킹핀이 옆으로 0.8 m 벗어난 시험에서는 체결을 요청하지 않고 다음 경로를 기다린다.

## 차량 모델

### 트레일러 운동학

#### REQ-ETS-AXLE

보조 차축의 접지 상태에 맞는 회전 모델 선택

[차량 형상](../ros2/src/ets2_autonomy/src/control/rig_model.hpp)

[도시 차량 모델](../apps/sim/src/city/truck_plant.hpp)은 단독 트랙터에서는 트레일러의 관절각과 점유 영역을 제외한다. 싱글 트레일러에서는 태그축 접지 상태에 맞는 축거와 연결점으로 선회한다.

차축을 올린 기록과 내린 기록에서 각각 맞는 모델을 선택한다. 두 기록에서 계산한 곡률의 크기는 측정값과 3% 이내로 일치해야 한다.

### 다른 트럭과 트레일러의 제원

#### REQ-ETS-VEHICLE

게임에서 받은 제원으로 차량 형상과 구동계를 맞춘다

레퍼런스 스카니아는 실측 모델을 그대로 쓴다. 다른 트럭은 축 위치·연결점·기어비와 충돌 상자에서 [차량 형상](../ros2/src/ets2_autonomy/src/control/truck_rig.hpp)과 구동계를 정하고, 트레일러 축간거리와 총질량은 주행 중 다시 추정한다. 구동축이 둘이면 가장 앞의 구동축을 기준축으로 삼는다. 값의 출처는 [차량 제원](vehicle/31_plant_parameters.md)에 있다.

- 전송: [센서 기준축](../ot/include/mount_layout.hpp) · [구동계 제원](../bridge/windows/vehicle_profile.hpp) · [토픽 목록](../bridge/common/topics.hpp)
- 적용: [트럭·트레일러 크기](../ros2/src/ets2_autonomy/src/control/vehicle_geometry.hpp) · [차량 구성](../ros2/src/ets2_autonomy/src/control/rig_configuration.hpp) · [제어 입력](../ros2/src/ets2_autonomy/src/control/frame_inputs.hpp) · [ACC 생성 코드](../apps/control/matlab/acc/generated/ACC_Controller.h) · [주차 제어](../ros2/src/ets2_autonomy/src/drive_speed/yard.hpp) · [HUD](../ros2/src/ets2_autonomy/src/hud_node.cpp) · [점유 격자](../ros2/src/ets2_autonomy/src/occupancy_node.cpp)

## 실시간 성능

### 차량 제어 주기

#### REQ-ETS-CTRL-LATENCY

50 Hz 주기 안에 가속과 조향 명령 계산

[차간 거리 제어](../ros2/src/ets2_autonomy/src/control/acc_mpc.hpp) [차로 유지 제어](../ros2/src/ets2_autonomy/src/control/lcc_mpc.hpp)

Release 빌드에서 ACC MPC와 LCC MPC 각각 한 번의 연산에 걸리는 시간은 99백분위수 5.0 ms 이하, 평균 2.0 ms 이하여야 한다. 유한하지 않은 출력은 0건이어야 한다. 50 Hz 제어 노드의 한 주기는 20 ms다.

각 제어기를 20회 예열한 뒤 200회 측정한다. ACC는 내부 연산 주기 50 ms마다 새 출력을 계산하므로 이전 값을 유지하는 호출은 제외한다. LCC는 20 ms마다 연산한다. 입력 준비와 출력 검사는 측정 구간에서 제외한다. 99백분위수는 오름차순으로 정렬한 200개 값 중 198번째 값이다.

### 신경망 추론과 GPU 메모리

#### REQ-ETS-INFER-LATENCY

주변 차량을 반영하는 주행 궤적을 10 Hz로 계산

[추론 구현](../apps/learn/traj/v3_driver.py) [실게임 동시 실행 예산](learning/58_v3_unified_spec.md)

V3Driver를 단독 실행할 때 배치 1, FP16 CUDA Graph, empty=False 조건에서 추론 시간의 99백분위수는 연속 호출 시 25.0 ms 이하, 10 Hz 호출 시 40.0 ms 이하여야 한다. GPU 메모리 사용량 증가는 400 MiB 이하이며 유한하지 않은 출력은 0건이어야 한다.

주변 차량이 있는 합성 장면으로 20회 예열하고 연속 100회와 0.1초 간격 30회를 측정한다. 준비된 관측값을 GPU로 복사하는 시점부터 결과를 CPU로 가져와 반환할 때까지 측정한다. 호출 사이의 대기 시간과 장면 전처리는 제외한다. 모델을 불러오기 전과 예열 및 두 측정 구간 직후의 GPU 메모리 사용량을 비교한다. 게임과 함께 실행할 때는 별도 기준인 1.0 GiB와 80 ms를 적용한다.

## 게임 규칙

### 벌금 기록

[게임 내 벌금 이벤트 보존](game_rules.md#req-ets-game-fine)

### 제한속도 변경

[전방 표지에 따른 감속과 제한속도 상향](game_rules.md#req-ets-limit-preview)

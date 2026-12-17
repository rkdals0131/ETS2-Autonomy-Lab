# 교차로 신호와 주행 시험

[V3 판정](README.md) · 이전 기록은 `git show d83ecea:docs/learning/56_interactive_policy.md`에서 확인한다.

### 신호등이 있는 교차로 통과

#### REQ-ETS-STOP

빨간불에 정지하고 초록불에 재출발

[교차로 신호 근거](../safety_basis.md#주행-상황별-근거) [교통 제어](../../apps/sim/src/city/city_sim.cpp) [정지점](../../ros2/src/ets2_autonomy/src/control/stop_point.hpp)

교차로에 빨간불이 켜지면 정지선 앞에서 완전히 멈춘다. 초록불로 바뀌고 교차로가 비어 있으면 다시 출발한다.

[신호 정지 판단](../../ros2/src/ets2_autonomy/src/planning/signal_stop.cpp)은 같은 신호가 녹색에서 황색으로 바뀐 순간에도 정지 가능 거리를 확인한다. 현 속도로 황색 전체 시간 동안 움직여도 정지선에 닿지 못하면 반응 거리를 뺀 뒤 차량별 적색 제동 한계 안에서 멈출 수 있을 때 정지를 요청한다. 신호 잔여 시간은 사용하지 않는다.

[공용 제어기](../../ros2/src/ets2_autonomy/src/control/drive_core.cpp)는 신호 정지선을 따라 HOLD에 들어간 뒤 정책의 양의 가속 요청만으로 재출발하지 않는다. 정지한 선행차나 정지선이 유지되는 동안 재출발 요청이 없으면 [ACC](../../ros2/src/ets2_autonomy/src/control/acc_mpc.hpp)의 정지 제동이 외부의 미세 감속 요청보다 우선한다. 신호가 풀리거나 운전자가 출발을 요청하면 기존 재출발 조건을 따른다.

프랑스 일반 차량의 적색 정지 기준은 [Code de la route R412-30 제1호, 2019-12-12 시행본](https://www.legifrance.gouv.fr/codes/article_lc/LEGIARTI000039478725)이다. 정지선이 표시된 경우 그 한계를 지켜 완전히 정지해야 한다. 녹색 전환 후 진행은 교차로가 비어 있는 합성 시험의 추가 요구다.

[CityEgoStopsAtRedLight](../../apps/sim/tests/city_test.cpp)는 적색 40초 후 속도 0.05 m/s 미만과 앞범퍼의 정지선 전방 잔여 거리 0~5 m(양 끝 제외)를 검사한다. 녹색 전환 뒤에는 x > 20 m, 충돌과 신호 위반 각각 0건을 확인한다. 이 수치는 시뮬레이터 시험 허용값이다.

#### REQ-ETS-RED

정지선에 멈춰 있는 동안 신호 위반 중복 집계 방지

[교통 제어](../../apps/sim/src/city/city_sim.cpp)

같은 경로에서 빨간불일 때 앞범퍼가 정지선 앞에서 선에 닿거나 선을 넘으면 신호 위반 1건으로 센다. 선에 계속 닿아 있어도 다시 세지 않는다.

정지 목표 여유와 목적지 오차는 별도다. `4da0d82`에서 궤적 채점·정지 준수 지표·게임용 MPPI의 일반 및 GPU 계산을 시뮬레이터의 도달 경계에 맞췄다. 기존 MPPI는 원래 허용 거리가 0 m였고 정확히 닿을 때의 비교만 달라졌다. 정지 준수 지표는 관측 당시 정지선을 기준으로 삼으므로 통과 당시 실제 적색 집계와 다르다.

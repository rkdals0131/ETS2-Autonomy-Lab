# 비교 기준의 도로 주행

[전체 구성](../README.md) · [MPPI](../../apps/learn/mppi/README.md) · [관절 차량](../vehicle/31_plant_parameters.md)

## 한 주기의 판단

[planner](../../ros2/src/ets2_autonomy/src/planner_node.cpp)는 약 10 Hz로 차로 파일과 GT, 점유·제어 상태를 읽는다. [행동 트리](../../ros2/src/ets2_autonomy/config/behavior.xml)의 앞부분이 신호·차단기·목적지·정지표지·양보·장애물에서 정지 후보를 만든다. 뒤에서는 위험, 보조 해제, 운전자 방향지시, 출구, 차로 끝, 자발적 변경과 차로 유지를 순서대로 처리한다. [차로 변경 상태기계](../../ros2/src/ets2_autonomy/src/planning/lane_change_fsm.hpp)가 변경 요청과 실행 상태를 구별한다.

- **신호** — 적색과 적황은 새 정지에 필요한 감속이 3.2 m/s² 이하면 정지한다. 황색은 반응 0.6초 동안의 이동을 반영하고 2.5 m/s² 한계를 쓴다. 신호가 누락된 경우에는 신선도와 관측 범위를 함께 본다. [SignalStop](../../ros2/src/ets2_autonomy/src/planning/signal_stop.hpp)이 유지하는 정지 지시를 MPPI가 남은 시간만 보고 먼저 풀지 않는다.
- **교차로** — [충돌 구역](39_junction_conflicts.md)에서 트레일러 뒤끝이 빠지는 시각까지 자차 점유를 계산한다. 상대가 수용할 감속과 대기 시간에 관한 가정은 ETS2 기준의 조정값이다. 양보와 추종의 시간 여유를 같은 물체에 중복 적용하면 급제동이 생길 수 있다.
- **변경과 합류** — 출구와 차로 끝처럼 경로상 필요한 이동은 추월·복귀보다 우선한다. 진입 허가 전에는 옆 차로를 MPPI 탐색에 열지 않는다. 허가 후에는 방향지시 출력, 실제 이동 시작과 차로 전환까지 따로 기록한다. 종전 선택기 비교에서 방향지시 연결만 바꿔도 접촉 유무가 달라졌다.
- **저속 공간** — GT 차로와 거리 영상 기반의 장애물 점유를 함께 쓴다. 회사 내 연결·주차는 [야드 지도와 궤적](../learning/42_trajectory_yard_sample_contracts.md)을 사용한다. 트럭 중심선이 통과해도 마지막 트레일러는 안쪽에 걸릴 수 있다.

## 계획과 적용의 경계

`mppi=off`는 규칙 운전, `shadow`는 관찰, `drive`는 직접 제어다. `drive`에서 MPPI의 조향은 조향 응답 모형을 거치고 가속 요청은 페달·보조 제동으로 배분된다. 비상이나 응답 지연에 따른 대체 제어, 운전자 개입은 실제 적용 로그로 확인한다. `policy=command`는 기존 전술 ONNX가 자발적 변경을 선택하는 별도 경로다.

회전 시 뒤차체의 안쪽 궤적은 [회전 경로](../figures/04_mpc_junction_turn_swept_path.png), [차로 변경](../figures/05_mpc_highway_lane_change_trajectory.png), [후진 주차](../figures/06_articulated_reverse_parking_maneuver.png) 그림을 참고한다. 현재 실증 범위는 [B더블 회귀](../learning/55_recorded_regression.md)에 있다.

## 기준선을 유지하는 범위

장면별 대기·간격을 추가로 조정하지 않는다. 기존 조사에서 [SUMO](https://sumo.dlr.de/docs/Simulation/Intersections.html)와 [Autoware](https://github.com/autowarefoundation/autoware_universe/tree/main/planning/behavior_velocity_planner)의 충돌 구역 시간 비교와 비슷한 구조를 확인했다. 정지 차량 무시, 뒤차 간격과 대기 중의 감속 허용량은 별도 가정이다. 값의 보편성은 검증되지 않았다. 차량 형상, 잘못된 위치·정지 정보, 실행기 연결과 평가점 오류는 재현 후 고친다. 사례별 개선은 [세 가지 모델 비교](../learning/README.md)에서 판단한다.

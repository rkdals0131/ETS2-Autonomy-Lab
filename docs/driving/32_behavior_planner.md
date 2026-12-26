# 도로 주행 판단과 제어

[전체 구성](../README.md) · [신경망](../../apps/learn/README.md) · [관절 차량](../vehicle/31_plant_parameters.md)

## 한 주기의 판단

[planner](../../ros2/src/ets2_autonomy/src/planner_node.cpp)는 약 10 Hz로 차로 파일과 GT, 점유·제어 상태를 읽는다. [행동 트리](../../ros2/src/ets2_autonomy/config/behavior.xml)의 앞부분이 신호·차단기·목적지·정지표지·장애물에서 정지 후보를 만든다. 뒤에서는 위험, 보조 해제, 운전자 방향지시, 출구, 차로 끝, 자발적 변경과 차로 유지를 순서대로 처리한다. [차로 변경 상태기계](../../ros2/src/ets2_autonomy/src/planning/lane_change_fsm.hpp)가 변경 요청과 실행 상태를 구별한다.

- **신호** — 적색과 적황은 새 정지에 필요한 감속이 3.2 m/s² 이하면 정지한다. 황색은 반응 0.6초 동안의 이동을 반영하고 2.5 m/s² 한계를 쓴다. 신호가 누락된 경우에는 신선도와 관측 범위를 함께 본다. [SignalStop](../../ros2/src/ets2_autonomy/src/planning/signal_stop.hpp)이 유지하는 정지 지시를 신경망이 남은 시간만 보고 먼저 풀지 않는다.
- **교차로** — 주행 노드가 양보 여부를 정하고 `/ets2/drive/junction_wait`로 대기선을 보낸다. 플래너는 현재 경로에 있는 대기선을 정지 후보와 차로 변경 판단에 반영한다. [충돌 구역](39_junction_conflicts.md)에서 트레일러 뒤끝이 빠지는 시각까지 자차 점유를 계산한다. 상대가 수용할 감속과 대기 시간에 관한 가정은 ETS2 기준의 조정값이다. 양보와 추종의 시간 여유를 같은 물체에 중복 적용하면 급제동이 생길 수 있다.
- **변경과 합류** — 출구와 차로 끝처럼 경로상 필요한 이동은 추월·복귀보다 우선한다. 진입 허가 전에는 옆 차로를 신경망에 열지 않는다. 허가 후에는 방향지시 출력, 실제 이동 시작과 차로 전환까지 따로 기록한다. 종전 선택기 비교에서 방향지시 연결만 바꿔도 접촉 유무가 달라졌다.
- **저속 공간** — GT 차로와 거리 영상 기반의 장애물 점유를 함께 쓴다. 회사 내 연결·주차는 [야드 지도와 궤적](../learning/42_trajectory_yard_sample_contracts.md)을 사용한다. 트럭 중심선이 통과해도 마지막 트레일러는 안쪽에 걸릴 수 있다.

## 계획과 적용의 경계

[런처](../../apps/launcher/README.md)는 룰베이스로 게임을 실행한다. 신경망은 개발용 시뮬레이터에서 실행한다. 신경망은 따라갈 선과 가속 요청을 낸다. 차로 위에서는 조향 제어기가 그 선을 [차로 안의 경로](61_rig_path.md)로 다듬어 따라간다. 게임과 도시 SIL의 궤적 모델 적용 조건은 [직접 제어 계약](../requirements.md#req-ets-trajectory)을 따른다. `policy=command`는 [전술 ONNX](../learning/38_policy_contract.md)의 자발적 차로 변경 경로다.

회전 시 뒤차체의 안쪽 궤적은 [회전 경로](../figures/04_mpc_junction_turn_swept_path.png), [차로 변경](../figures/05_mpc_highway_lane_change_trajectory.png), [후진 주차](../figures/06_articulated_reverse_parking_maneuver.png) 그림을 참고한다. 현재 실증 범위는 [B더블 회귀](../learning/55_recorded_regression.md)에 있다.

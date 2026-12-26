# 차량 운동과 장면 처리

게임의 [C++ 룰베이스](../../../docs/learning/60_rules_to_network.md)와 분리된 실험용 패키지다. 학습과 녹화 분석에서 장면 구성과 차량 운동을 공유한다.

- [차량 운동](dynamics.py)은 조향 지연과 가속 응답, 트랙터와 두 트레일러의 관절 운동을 계산한다. [차량 모델](rig.py)은 보조축과 연결한 트레일러의 실제 치수를 사용한다.
- [도로 좌표](road.py)와 [근거리 격자](near.py)는 도로 경계와 거리, 차체가 지나는 영역을 계산한다.
- [네이티브 어댑터](native.py)는 `SIM_WORLD_DLL` 또는 `apps/sim/build/sim_world.dll`에서 [C++ 장면 처리](../../../ros2/src/ets2_autonomy/src/planning/sim_world.hpp)를 불러온다.
- [녹화 재생](../../replay/README.md)과 [도시 시뮬레이션](../../sim/README.md)에서 체크포인트를 지정해 추론한다. 이전 GPU 측정 자료는 `apps/learn`에서 `python -m sim_world budget-report <폴더>`로 읽을 수 있다.

저장소 루트에서 `pixi run verify learn apps/learn/sim_world`로 차량 운동, 공간 계산과 네이티브 어댑터를 시험한다.

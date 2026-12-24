# 교차로 회전과 트레일러 궤적

[회전 경로 시험](../../tests/turn_path_test.cpp)은 합성 회전과, 로컬에 차로가 있을 때 실제 지도 회전에서 차체가 교차로 차로를 얼마나 넘는지 검사한다. `out/turns.csv`와 `out/results.csv`는 실험 시점의 기준값이다. [궤적 그림](out/swept_paths.png)에서 견인차가 중심선을 추종해도 트레일러가 안쪽으로 들어오는 차이를 볼 수 있다.

- 프랑스·독일 지도 회전 47개와 기준 원호 4개를 평가했다. 4.5 m 차로, 반경 6.7–12 m인 직각 회전 19개에서 10 km/h MPC 견인차 최대 횡오차는 0.09–0.34 m였다. 트레일러 마지막 축은 같은 종류의 회전에서 중심선보다 1.7–2.5 m 안으로 들어왔다.
- 실측 파라미터를 쓴 과거 시뮬레이션에서 반경 6 m 미만, 차로 폭 4.5 m일 때 허용 횡가속도를 2.0에서 1.0 m/s²로 낮추자 최대 추종 오차가 0.69에서 0.40 m로 줄었다. 트레일러의 안쪽 경계 침범은 남았다. [속도](../../ros2/src/ets2_autonomy/src/control/junction_speed.hpp)와 차량 전체의 통과 공간을 따로 본 근거다.
- 이 수치는 단일 트레일러를 둔 과거 시뮬레이션 결과다. 같은 실험의 당시 코드, 설정과 세부 결과는 `8c7553e:research/junction_turn`에 있다. 새 폐루프 평가는 [공용 시뮬레이터](../../apps/sim/README.md)를 사용한다.

저장소 루트에서 `ETS2_DIR`이 게임 설치 폴더를 가리키고 지도 제공기와 이식성 시험 빌드가 있으면 다음과 같이 확인한다.

```powershell
py -3 research/junction_turn/make_lanes.py --game $env:ETS2_DIR
pixi run ctest --test-dir tests/build -R turn_path --output-on-failure
```

`recorded_turns.py <출력 폴더> <bag 폴더> ...`는 단일 트레일러의 녹화 회전 구간에서 히치 오프셋·유효 축간거리의 두 가정을 비교한다. 녹화 원본은 바꾸지 않는다.

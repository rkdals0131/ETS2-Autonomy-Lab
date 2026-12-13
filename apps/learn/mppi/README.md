# 도로 MPPI 기준선

[실행](../../../docs/README.md) · [규칙 스택](../../../docs/driving/32_behavior_planner.md) · [고정 장면 회귀](../../../docs/learning/55_recorded_regression.md)

게임과 지도 시뮬레이터가 [정책 프로세스](../../sim/python/traj_policy.py)를 공유한다. `planner.py`가 현재 장면에서 정지·진행·허가된 옆 차로 갈래에 조향과 가속 시퀀스를 배분하고, `rig.py`의 차량과 관절을 시간에 따라 전개한다. 속도는 각 궤적에 포함된다. 기본 실험은 전체 2,048개, 0.1초 간격 80단계다. 이전 해를 이어 쓰되 새 에피소드에서는 초기화한다.

- `road.py`가 경로 좌표, 차로와 물체 가설을 정리한다. 같은 방향 합류와 교차 물체의 시간 여유가 다르다. 도로 정지 의무에는 상위 판단의 정지점이 포함된다.
- `native.py`는 `MPPI_WORLD_DLL` 또는 `apps/sim/build/mppi_world.dll`을 찾는다. 없으면 NumPy로 장면을 만든다. [하나의 C++ 구현](../../../ros2/src/ets2_autonomy/src/planning/mppi_world.hpp)이 게임과 실험의 기본 장면 준비에 쓰인다.
- `near.py`와 GPU 계산은 근거리 격자, 차체·트레일러, 진행·제어 비용을 평가한다. CUDA 캐시 생성과 정상 추론 시간을 분리한다. 응답 시간은 장면 조립과 프로세스 통신을 포함해 재생에서 측정한다.
- 게임의 `drive`는 첫 조향·가속을 직접 적용하며 제어권과 비상 판단은 `drive_speed`에 남는다. `shadow`는 요청을 기록한다. [레이아웃](../../../bridge/config/foxglove-mppi.json)은 후보를 실제로 구독한 경우에만 다발을 보여 준다. 후보 수집 비용은 별도 측정한다.

## 게임 없는 실행

`apps/learn`에서 실행한다. `road-static`에는 [재생](../../replay/README.md)의 장면 덤프와 MPPI 로그가 함께 있어야 한다.

```powershell
$py = '.venv-cuda/Scripts/python.exe'
& $py -m mppi warm --samples 2048
& $py -m mppi road-static ../replay/out/turn-recheck --at 01:43:30 --stationary --distance 60 --seconds 25
& $py -m unittest mppi.test_mppi mppi.test_road mppi.test_near
```

`road-toll`은 실제 도로 계획기를 합성 요금소에서 실행한다. 게임을 사용자가 켠 뒤 런처가 `shadow` 모드이면 `python -m mppi shadow-budget`으로 계획을 켠 구간과 끈 구간의 응답 지연·GPU 메모리·게임 프레임 시간을 수집한다. `python -m mppi budget-report <폴더>`로 읽는다. 과거 별도 저속 최적화기와 합성 GPU 부하 비교는 `8c7553e`에서 재현한다.

고정 장면은 시간이 지나도 움직이는 교통과 신호를 재현하지 않는다. [지도 폐루프](../../sim/README.md)와 게임 주행을 구분한다. 컴파일 캐시가 다르면 작은 수치 차이도 이후 선택에 영향을 줄 수 있다.

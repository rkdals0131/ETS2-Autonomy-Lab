# 야드 주차와 연결 회귀

실제 경로는 [지도 제공기](../../bridge/map_lane_provider/YardExport.cs) → [야드 점유 공간](../../ros2/src/ets2_autonomy/src/planning/yard_map.hpp) → [Hybrid A*](../../ros2/src/ets2_autonomy/src/planning/yard_planner.cpp) → [방향별 추종](../../ros2/src/ets2_autonomy/src/control/yard_follow.hpp)이다. 트레일러 연결각과 조향 속도, 방향 전환 시 정차를 고려한다. 게임 측정 방법은 [계측 안내](../../apps/sysid/README.md)에 있다.

## 확인한 것

- [야드 7곳](report/yards.png)의 [초기 결과](report/results.csv)를 주행 스택으로 옮겨 확인했다. 같은 연구 모형의 52개 사례에서 계획 길이와 방향 전환 횟수가 같았다. 6개는 시간 제한으로 탐색량이 달랐다.
- 과거 `ebc3d3d`의 운동학 폐루프 시험에서 입구가 있는 회사 755곳을 대상으로 1,234회 중 1,138회 성공했다. [실패](report/mass/failures.png) 96건은 시작·목표 및 주변 격자가 막힌 70건, 탐색 시간 초과 26건이었다. [성공 예](report/mass/successes.png)도 같은 모형에서 나왔다.
- 입구 축과 주차 자리에 놓인 일부 지도 다각형을 제외하고 실패를 다시 풀자 66건이 통과했다. 기존 성공 중 영향을 받는 60건은 유지됐다. 이는 지도 표현이 원인이었던 사례다. UI 지도에는 실제 장애물이 빠지거나 바닥이 장애물로 표시될 수 있다. 게임에서 97.6 %가 성공한다는 의미로 쓸 수 없다.
- 측정 이전의 S24 동역학과 첫 해를 택하던 시험 옵션은 `8c7553e:tests/yard_parking_test.cpp`에서 재현한다. 당시 스크립트와 선택 시드 40, 물리 조건, 전체 표는 `8c7553e:research/yard_parking`에 있다. 당시 `mass_test.py`는 임시 경로의 지도 제공기와 고정된 스택을 참조한다. 새 빌드와의 직접 비교에는 동일한 야드·입구·모형을 고정한다.

## 현재 실행

`pixi run test-portable`에 합성 야드 회귀가 들어 있다. 아래는 기존 연구 야드의 독립 격자와 현재 계획기를 비교하는 방법이다. 루트에서 실행한다. 지도 제공기를 빌드한 뒤 `ETS2_DIR`을 설치 폴더로 지정한다. `out/scen`이 이미 있으면 마지막 명령만 실행할 수 있다.

```powershell
$dotnet = "research/tools/dotnet10/dotnet.exe"
& $dotnet build research/yard_parking/extract -c Release
& $dotnet research/yard_parking/build/extract/Release/net10.0/yard_extract.dll --game $env:ETS2_DIR --catalog research/yard_parking/out/companies.csv --yards "40c8c804fe4f1977,40e3269052cf0001,40c8c804cd8f0eff,002935dec6108589,002935ded3d05db0,002935deacf0c2d2,04a675511e0b0001" --out research/yard_parking/yards
apps/learn/.venv-cuda/Scripts/python.exe research/yard_parking/make_scenarios.py
tests/build/yard_parking_test.exe --study research/yard_parking --out research/yard_parking/out/current.csv
```

`extract`와 `make_scenarios.py`도 [지도 제공기 비교](../../bridge/map_lane_provider/yard_check.py)에 쓰이므로 독립 구현을 유지한다.

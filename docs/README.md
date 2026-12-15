# 실행과 데이터 흐름

[연구 목표](../README.md) · [실험 결과](learning/56_interactive_policy.md) · [학습 연구](learning/README.md)

**[통합 주행 모델 v2 설계 검토안](learning/57_integrated_policy_v2.md)**에서 빈 도로부터 전체 배송까지 같은 정책을 사용하는 설계와 첫 실험의 한계를 검토한다. 아래는 현재 실행되는 경로다.

## 현재 실행되는 구조

게임 버전은 ETS2 1.62.3.3, 실행 환경은 Windows x64, DX11과 ROS 2 Jazzy다. 아래는 현재 비교 기준 A의 경로다.

```text
게임 SDK · GT · 렌더 깊이 → OT → ets2_relay → ROS 2 → occupancy
                                ├─ 녹화               ↓
게임 지도 · GPS → map_lane_provider → 차로 · 경로 → planner
                                                ├─ 규칙 · 허용 차로 · 정지
                                                └─ MPPI → 시간별 조향 · 가속
                                                       ↓
게임 입력 SDK ← OT ← ets2_relay ← drive_speed (추종 · 비상 개입)
```

- **관측** — SDK 상태와 렌더 프레임의 시각은 다르다. [좌표와 시각](base/04_sensors_and_data.md), [토픽](base/16_ros2_bridge.md), [GT의 출처와 한계](game/41_gt_inventory.md)를 참고한다. 주변 차량의 실제 미래는 학습 표적과 사후 평가에만 사용한다.
- **경로** — [지도 제공기](../bridge/map_lane_provider/README.md)가 차로 연결·제한·[경로](game/37_lane_graph_file.md)를 만든다. 도로 주행, 회사 안의 저속 경로와 후진 주차는 제어 조건이 다르다.
- **판단과 제어** — [규칙](driving/32_behavior_planner.md)이 경로·허가·정지 의무를 정한다. 도로 [MPPI](../apps/learn/mppi/README.md)는 조향과 가속을 함께 시간축으로 샘플링한다. 직접 제어에서는 선택한 요청이 제어기에 들어간다. 규칙 운전, 제어 대체와 비상 개입을 구별해 기록한다. [차량 형상과 실측](vehicle/31_plant_parameters.md)은 계획·제어·모의실험에서 공통으로 참고한다.
- **학습** — 녹화, 시뮬레이터 결과와 [장면·궤적 형식](learning/42_trajectory_yard_sample_contracts.md)을 사용한다. 런처의 선택형 [전술 ONNX](learning/38_policy_contract.md)는 차로 행동을 낸다. [통합 모델 v1과 v2](../apps/learn/README.md#통합-모델-v2-첫-실험)는 시뮬레이터에서 동적 궤적을 낸다. 런처에 연결하지 않았다.

## 최초 준비

저장소 루트의 PowerShell에서 실행한다. Visual Studio C++ Build Tools, pixi, Python 3.13, .NET 10, 게임 설치본이 필요하다. SCS SDK와 TruckLib 등 [로컬 입력](../SOURCES.md)을 준비한다. ROS용 pixi와 CUDA용 가상 환경의 Python을 섞지 않는다.

```powershell
pixi install --locked
pixi run build
research/tools/dotnet10/dotnet.exe build bridge/map_lane_provider/map_lane_provider.csproj -c Release --disable-build-servers
if (!(Test-Path bridge/config/bridge.local.json)) { pixi run python bridge/configure.py --rig scania-s }
```

[게임 플러그인](../ot/README.md)의 빌드와 설치는 ROS 설치와 별도다. [브리지](../bridge/README.md)에서 차량에 맞는 카메라 설정과 입력 장치 구성을 확인한다. MPPI는 [학습 환경](../apps/learn/README.md)을 쓰며 [시뮬레이터](../apps/sim/README.md)의 `mppi_world.dll`이 없으면 장면 준비가 NumPy로 돌아간다. 게임 실행 전에 해당 Python으로 캐시를 예열할 수 있다.

## 게임에서 한 배송 기록

1. 사용자가 게임을 실행하고 지도에서 목적지를 지정한다. [apps/launch.cmd](../apps/launch.cmd)를 열고 **시작**을 누른다. [런처](../apps/launcher/README.md)의 로그에서 지도와 주행 노드의 기동을 확인한다.
2. **기록 시작**을 누른다. 주행 보조는 게임 크루즈 버튼(LB+RT)으로 전환한다. 설정을 바꾸기 전 기록과 주행을 종료한다. 카메라·라이다 구독과 주행 보조를 별개로 확인한다.
3. `bridge/recordings/<주행>/bag`의 MCAP와 `bridge/recordings/logs/<세션>`의 로그를 함께 본다. Foxglove 연결은 `ws://127.0.0.1:8765`다. [MPPI 레이아웃](../bridge/config/foxglove-mppi.json)은 후보를 수집한 기록에 쓴다.

설정 없는 새 런처는 `mppi=off`, `policy=off`다. 12월 13일 이후 고정한 연구 구성은 `bridge/config/launcher.local.json`의 `engage=autopilot`, `mppi=drive`, `policy=off`, `stops=true`, `overtake_auto=true`, 속도 보정 +9%다. 분석할 때 실제 명령과 로그를 우선한다. 로컬 설정을 공유하거나 덮어쓸 필요가 없다.

## 게임 없이 작업하기

| 확인하려는 것 | 경로 | 관찰 가능한 결과 |
|---|---|---|
| 개입·손상과 당시 상황 | [감사](../apps/audit/README.md) | 기록 시각, 제어권과 실제 명령, 전후 장면 |
| 동일 관측에서 판단 변화 | [재생](../apps/replay/README.md) · [13일 회귀](learning/55_recorded_regression.md) | 실제 planner 응답과 지연. 트럭과 상대의 위치는 녹화에 고정 |
| 다른 선택이 다음 상태에 미치는 영향 | [시뮬레이터](../apps/sim/README.md) | 제어기와 교통이 반응하는 폐루프. 목적지·교통·시드·예산을 맞춘 비교 |
| 반사실 데이터와 학습 | [학습](../apps/learn/README.md) | 동일 초기 상태의 두 결과, 학습과 검증의 분리, 추론 |
| 빌드·설치와 기본 회귀 | [ROS](../ros2/README.md) · `pixi run test` | ROS 설치본, 게임 없는 C++ 및 Python 시험. [시뮬레이터를 포함한 회귀 검증](../tools/catalog/README.md)은 `pixi run ci`, GPU 시험은 `pixi run test-learn` |

기존 실험의 상세 명령과 폐기한 구현은 정리 전 커밋 `8c7553e`에 있다. 예를 들어 `git show 8c7553e:docs/learning/56_interactive_policy.md`로 당시 조건을 확인한다. 재현할 때에는 별도 작업 트리에서 같은 시점의 소스와 바이너리를 함께 사용한다. 녹화·캐시·가중치는 로컬 자료가 필요하다.

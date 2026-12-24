# 실행과 데이터 흐름

Windows x64에서 ETS2(DX11)와 ROS 2 Jazzy를 실행한다. ROS 도구는 pixi, 정책 학습과 추론은 Windows 네이티브 [PyTorch 환경](../apps/learn/README.md)을 쓴다.

## 현재 실행되는 구조

- 게임의 [센서](base/04_sensors_and_data.md)·[GT](game/41_gt_inventory.md) → OT·릴레이 → [ROS 2](base/16_ros2_bridge.md) → 점유·판단 → drive_speed → 게임 입력
- [지도 제공기](../bridge/map_lane_provider/README.md) → [차로 그래프](game/37_lane_graph_file.md)·GPS 경로 → [행동 계획](driving/32_behavior_planner.md)
- [도시 SIL](../apps/sim/README.md)은 도로·교통과 차량을 C++로 모사한다. 신경망의 직접 제어는 게임과 [같은 C++ 코드](requirements.md#req-ets-trajectory)를 쓴다. PyTorch GPU 병렬 환경은 개발 목표다.

### 부르는 이름

| 이름 | 하는 일 |
|---|---|
| 룰베이스 | C++ 규칙이 어디로 어떻게 달릴지 판단한다 |
| 신경망 | 학습한 모델이 같은 판단을 대신한다. Python에서 추론하고 C++가 받는다 |
| 제어 | 판단을 조향, 가속, 제동 명령으로 바꾼다. C++에 있다 |
| 안전 제한 | 누가 판단하든 C++가 막는다. 신호와 차단기, 앞차 보호, 충돌 직전 제동, 제어권 반환이다 |

판단은 룰베이스와 신경망 가운데 하나가 맡고, [런처](../apps/launcher/README.md)에서 고른다. 신경망이 `cruise.py`의 규칙을 함께 쓰는 지금 상태와 이를 나누는 순서는 [설계 문서](learning/60_rules_to_network.md)에 있다.

이름은 계층과 원리로 짓는다. 버전, 단계, 날짜는 이름에 넣지 않고 git으로 구분한다.

## 최초 준비

저장소 루트의 PowerShell에서 [외부 자료](../SOURCES.md), MSVC, pixi, Python 3.13과 .NET 10을 준비한다.

```powershell
pixi install --locked
research/tools/dotnet10/dotnet.exe build bridge/map_lane_provider/map_lane_provider.csproj -c Release --disable-build-servers
if (!(Test-Path bridge/config/bridge.local.json)) { pixi run python bridge/configure.py --rig scania-s }
```

- 실주행은 [ROS 빌드](../ros2/README.md), [게임 플러그인 설치](../ot/README.md), [브리지 설정](../bridge/README.md) 후 게임을 켜고 [런처](../apps/launcher/README.md)에서 기록·주행 모드를 선택한다.
- 게임 없이 [기록 재생](../apps/replay/README.md)이나 [워크벤치 검증·시뮬레이션](../tools/catalog/README.md)을 진행한다. [주행 판정](learning/README.md)과 [남은 시험 조건](scenarios.md)을 참고한다.

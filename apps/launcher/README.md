# 런처

저장소의 [apps/launch.cmd](../launch.cmd) 또는 `pixi run launcher`로 연다. `--host-only`는 [브리지](../../bridge/README.md)만 띄우는 명령행용 옵션이다. [최초 설치](../../docs/README.md)를 먼저 확인한다.

## 화면

도로에서는 C++ 룰베이스가 속도와 차로, 양보를 결정하고 ACC와 조향 MPC가 명령을 실행한다. 런처에서 Python 정책을 실행하거나 별도 추론 로그를 쌓지 않는다.

**시작**은 릴레이와 지도 제공기, ROS 주행 노드와 선택한 센서를 준비한다. 보조의 실제 활성화는 게임에서 크루즈 버튼을 눌러 한다. 기본 목적지 모드(`autopilot`)에서는 정차 상태에서도 켤 수 있다. **기록 시작**을 누른 시점부터 저장하며 **기록 종료**로 마무리한다. 센서 설정과 구독에 따라 카메라·라이다가 추가된다. 녹화를 하지 않아도 세션 로그는 남는다.

| 로컬 파일 | 역할 |
|---|---|
| `bridge/config/bridge.local.json` | 차량 리그, 세션 기간과 센서 설정 |
| `bridge/config/launcher.local.json` | 목표 속도 보정, `engage`, `stops`, `overtake_auto`, `policy`, `driving`, 교차로와 야드 설정 |
| `bridge/config/relay.local.json` | 시작할 때 만든 릴레이 설정 |

이전 `policy`, `driving`, `mppi`, `neural_policy`와 체크포인트 설정은 운전 모드에 영향을 주지 않는다. 설정을 다시 저장하면 `policy`는 `off`로, `driving`은 `rules`로 기록된다. 주행 방식과 속도 보정값은 유지한다.

## 실행 로그와 종료

`bridge/recordings/logs/<세션>`에 노드별 로그와 `disengage.jsonl`을 둔다. `bridge/recordings/<주행>/bag`에는 ROS MCAP을 기록한다. 제어권 해제와 축별 조작은 [감사 도구](../audit/README.md)에서 따로 본다.

**중지**는 기록기와 노드에 정상 종료를 요청한 뒤 자식 작업을 정리한다. 상태 메모리, 녹화 종료와 CPU 배치 복구가 끝날 때까지 기다린다. 게임의 프로세스는 사용자가 관리한다. 인터페이스 변경 시 `tests/python`의 런처 시험과 실제 생성한 명령을 함께 확인한다.

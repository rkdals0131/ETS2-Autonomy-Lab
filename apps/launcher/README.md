# 런처

저장소의 [apps/launch.cmd](../launch.cmd) 또는 `pixi run launcher`로 연다. `--host-only`는 [브리지](../../bridge/README.md)만 띄우는 명령행용 옵션이다. [최초 설치](../../docs/README.md)를 먼저 확인한다.

## 화면

**시작**은 릴레이와 지도 제공기, ROS 주행 노드와 선택한 센서를 준비한다. 보조의 실제 활성화는 게임에서 크루즈 버튼을 눌러 한다. 기본 목적지 모드(`autopilot`)에서는 정차 상태에서도 켤 수 있다. **기록 시작**을 누른 시점부터 저장하며 **기록 종료**로 마무리한다. 센서 설정과 구독에 따라 카메라·라이다가 추가된다. 녹화를 하지 않아도 세션 로그는 남는다.

| 로컬 파일 | 역할 |
|---|---|
| `bridge/config/bridge.local.json` | 차량 리그, 세션 기간과 센서 설정 |
| `bridge/config/launcher.local.json` | 목표 속도 보정, `engage`, `stops`, `overtake_auto`, `policy`, `mppi`, 교차로와 야드 설정 |
| `bridge/config/relay.local.json` | 시작할 때 만든 릴레이 설정 |

저장한 값이 없으면 `launcher.py`의 `DEFAULT_CHOICES`를 쓴다. `mppi`는 `off`, `shadow`, `drive`다. CUDA Python이 없을 때는 실제 실행 모드를 로그에서 확인한다. `policy`는 독립적인 전술 모델이다. 실행 구성을 조사할 때에는 `planner_command`와 `drive_speed_command`에 같은 설정을 준다.

### V3 궤적 제어

런처를 닫고 `bridge/config/launcher.local.json`의 기존 설정에 다음 항목을 반영한다.

```json
{
  "mppi": "shadow",
  "mppi_policy": "v3-hybrid",
  "v3_checkpoint": "apps/learn/runs/v3-stage5/v3/r0_s5/best.pt"
}
```

`mppi_policy`를 생략하거나 `mppi`로 지정하면 RoadMppi를 사용한다. `v3-hybrid`는 규칙을 병용하고 `v3-raw`는 신경망만 사용한다. 체크포인트는 저장소 루트 기준 상대 경로나 절대 경로로 지정한다. 숫자 `v3_value_weight`를 생략하면 체크포인트의 종단 가치 가중치를 사용한다. 모델 파일이 없으면 런처에 이유를 표시하고 두 노드에서 MPPI를 끈다.

먼저 `shadow`로 1~2분간 주행하며 런처 로그의 정책과 모델 경로, `bridge/recordings/logs/mppi`의 자식 프로세스 로그와 `.jsonl.gz` 기록을 확인한다. 각 응답의 `branch`, `inference_ms`, `lever`로 정책, 추론 시간, 방향지시등 요청을 확인할 수 있다. 적용하려면 런처를 닫고 `mppi`만 `drive`로 바꿔 다시 시작한다. 이때 최신 응답의 차로 변경 요청과 조향·가감속이 적용 조건에 따라 사용된다. 배송 전체 기록은 런처의 녹화 기능으로 별도 저장한다.

## 실행 로그와 종료

`bridge/recordings/logs/<세션>`에 노드별 로그와 `disengage.jsonl`을 둔다. `bridge/recordings/<주행>/bag`에는 ROS MCAP을 기록한다. 제어권 해제와 축별 조작은 [감사 도구](../audit/README.md)에서 따로 본다.

**중지**는 기록기와 노드에 정상 종료를 요청한 뒤 자식 작업을 정리한다. 상태 메모리, 녹화 종료와 CPU 배치 복구가 끝날 때까지 기다린다. 게임의 프로세스는 사용자가 관리한다. 인터페이스 변경 시 `tests/python`의 런처 시험과 실제 생성한 명령을 함께 확인한다.

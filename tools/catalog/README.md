# 검증 워크벤치

루트에서 `tools\workbench.cmd`를 연다. **검증**에서 시험·이력을 조회하고 **시뮬레이션**에서 [개발 계획](../../apps/sim/scenarios/)과 모델을 골라 재생한다. F5는 새로 읽기, 중지는 GPU 작업 종료다. [화면 안내](../../apps/sim/viewer/README.md)를 참고한다.

## 조회와 관찰

```powershell
pixi run workbench
pixi run workbench 요구사항 --search 신호
pixi run workbench REQ-ETS-RED --filter "통합 시험"
pixi run workbench --id REQ-ETS-RED
pixi run workbench 시나리오 --filter "검증 필요"
pixi run workbench 재검증
pixi run workbench 이력 --search p99_ms --limit 5
pixi run observe --plan apps/sim/scenarios/policy_demo.json
```

관찰은 [SIL](../../apps/sim/README.md)의 현재 빌드를 사용한다. `--view-model`로 체크포인트를 바꿀 수 있다. 관찰 결과는 `apps/sim/out/observations`에 따로 보관한다.

## 요구사항과 판정

[기능별 요구사항](../../docs/requirements.md)의 장과 절이 탐색 트리의 상위 기능과 하위 기능입니다. 세부 요구사항은 REQ로 시작하는 고유 ID를 제목으로 쓰고 그 아래에 이름, 구현 링크, 판정 기준을 적습니다. 다른 문서에 원문이 있다면 해당 절을 링크합니다. 같은 절을 여러 기능에서 참조할 수 있습니다. 외부 규정을 적용할 때는 원문 판본과 조항, 적용 범위도 적습니다.

GoogleTest는 시험 바로 위의 문서 주석에, Python은 시험 함수의 docstring에 요구사항 절로 가는 상대 링크를 적습니다. 링크 이름은 실제 시험 수준에 따라 단위 시험, 구성요소 시험, 통합 시험, 시스템 시험으로 구분합니다. CTest는 등록한 CMake 파일의 `LABELS`에 시험 이름, 검증 수준, 해당 요구사항 ID를 붙입니다. CMake 구성을 갱신하면 워크벤치와 실행기가 같은 등록 정보를 읽습니다.

- 머리말에 기본 검증 수준을 적는다. Python은 모듈 문서의 상대 링크, C++는 `/// @covers ../src/control/acc_mpc.hpp`로 구현을 연결한다. 개별 시험 링크가 우선이다.
- CTest는 실행 대상과 직접 연결한 라이브러리 소스를 사용한다. ROS 시험에서 구현을 생략하면 패키지 src의 직접 포함 헤더를 사용한다.
- [차체 이탈](../../docs/learning/58_trajectory_contract.md#req-ets-edge)과 [교통 주행](../../docs/requirements.md#req-ets-traffic)의 `공식 평가 전용` 링크를 유지한다. 구성요소 시험과 공식 기록은 구분하며 공식 실행은 별도 승인 대상이다.

## 시험 실행

저장소 루트에서 실행합니다. `verify`는 기존 빌드를 사용합니다. C++를 수정했다면 해당 대상을 먼저 빌드합니다.

| 확인할 내용 | 명령 |
|---|---|
| 옆 차로 트레일러 감지 | `pixi run verify REQ-ETS-GAP` |
| 시뮬레이터 개별 시험 | `pixi run verify city -R "^CityTrajKeepsTheTargetLane$"` |
| 주차 시험 | `pixi run verify portable -R "^yard_parking$"` |
| GoogleTest 개별 시험 | `pixi run verify gtest drive_logic_test --gtest_filter=LaneGap.TrailerBesideTheTruckBlocksAlone` |
| 일반 Python 시험 | `pixi run test-python` |
| 학습·GPU | [학습 환경과 검증](../../apps/learn/README.md) |

요구사항 ID는 직접 연결된 시험만 실행한다. JUnit은 `apps/sim/out/verification`에 저장한다. GoogleTest는 ROS 빌드 폴더의 XML도 읽는다.
제어 지연은 Release에서, GPU 지연은 단독으로 측정한다. **실행 이력 → 같은 시험만 → 비교 기준 고정**에서 측정값 차이(선택 − 기준)를 확인한다. XML 전체 소요 시간과 연산 p99를 구분한다.

## 변경 확인

- `pixi run verify-links`로 요구사항·구현·시험 연결을 확인한다. 일반 문서 링크는 별도로 확인한다.
- `pixi run verify-inventory`로 pytest와 GoogleTest의 개별 시험 ID, CTest 등록과 실행 명령을 대조한다. 매개변수만 다른 pytest 사례는 원래 함수로 묶는다.
- `pixi run verify-changed`는 변경에 직접 연결된 시험 명령을 출력한다. 간접 의존성은 별도로 확인한다.
- [Windows CI](../../.github/workflows/verification.yml)는 기본 회귀 결과를 XML로 보관한다. GPU 시험은 main에서 수동 선택한다.

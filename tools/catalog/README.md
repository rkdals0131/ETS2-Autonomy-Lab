# ETS2 검증 워크벤치

저장소 루트에서 `pixi install --locked` 후 `tools\workbench.cmd`를 실행합니다. 이 PC에서는 루트의 **검증 워크벤치.lnk**로도 열 수 있습니다.

시험이나 시뮬레이션을 시작하지 않습니다. 창을 열거나 다시 활성화할 때, 감시 중인 원본이 변경될 때 백그라운드에서 수집합니다. 읽기 실패 시 직전 화면에 갱신 보류가 표시됩니다. 새 폴더를 추가했거나 파일 알림이 누락됐다면 F5로 다시 읽습니다.

## 탐색과 비교

- **시험 탐색 → 테스트 소스 후보**에서 Python, C++, ROS 2로 필터링합니다.
- 현재 목록에서 Ctrl+F로 검색합니다. 전체 검색은 왼쪽의 전체 목록을 선택합니다.
- 표에서 ↑ ↓로 행, ← → 또는 Ctrl+Tab으로 탭을 전환합니다. 표 머리글로 정렬하고 경계를 드래그해 크기를 조절합니다.
- 비교 기준을 고정한 뒤 같은 분류의 다른 실행을 고릅니다. 수치 차이는 선택값에서 기준값을 뺀 값입니다. 시험 조건에서 함께 바뀐 입력을 확인합니다.
- **관측값 복사**는 측정값과 원본 경로를 Markdown으로 복사합니다.
- **추적성 → 요구사항 추적표**에서 요구사항, 연구 질문, 내부 판정, 회귀 조건, 시험 범위를 구분으로 필터링합니다.
- **연결 추적**에서 행을 더블클릭하거나 Enter를 누르면 관련 항목으로 이동합니다. Alt+←로 돌아옵니다. 변경 영향은 원본에서 명시적으로 연결한 범위만 다룹니다.

## 요구사항과 판정

[Automotive SPICE 4.0](https://vda-qmc.de/wp-content/uploads/2023/12/Automotive-SPICE-PAM-v40.pdf)의 SWE.1, SWE.6, MLE.4를 참고해 요구사항과 시험 결과를 양방향으로 연결합니다.

기존 `docs` 문서의 해당 절에 `### REQ-...`로 고유 ID를 붙입니다. 첫 줄에 제목을 쓰고 본문에 적용 조건과 판정 기준을 둡니다. 구현은 상대 링크로 연결합니다. 외부 규정을 적용할 때는 원문 판본과 조항, 적용 범위를 함께 적습니다. 시험 연결이 없는 요구사항도 추적표에 표시됩니다.

CTest에서는 시험을 등록한 CMake 파일의 `LABELS`에 요구사항 ID를 붙입니다. CMake 구성 후 `pixi run ctest --test-dir apps/sim/build -L "^REQ-ETS-STOP$" --output-junit <새 XML 절대경로>`로 해당 요구사항의 시험을 실행합니다. XML은 `apps/sim/out/verification`에 저장합니다.

[Stage 1~2 진급 기준](../../docs/learning/58_v3_unified_spec.md#req-ets-edge)에서 RAW 주행을 선택하면 `apps/learn/runs/v3-stage12-locked`의 결과와 차체 경계 초과 구간을 확인할 수 있습니다. 비교 정책은 별도로 표시합니다. 진급 결정은 [학습 기록](../../docs/learning/README.md)에 남깁니다.

## 읽는 자료

- [주차 실행법](../../apps/sim/viewer/README.md)에 따라 `apps/sim/out/yard-study` 아래에 `parking.csv`와 궤적 파일을 함께 저장합니다. [야드 연구](../../research/yard_parking/README.md)의 `out/current.csv`와 `out/repeat.csv`도 읽습니다. 후진 주차의 저장 판정은 CSV의 success를 따릅니다. 별도 fixture 검사는 연구 야드에 적용하지 않습니다.
- [교통 실행 계획](../../apps/sim/viewer/traffic.json)과 `apps/sim/out/interactive/<실행 폴더>/<사례>/metrics.json`을 함께 봅니다. 같은 폴더를 재사용하면 기존 실행기가 결과를 건너뛸 수 있으므로 다시 실행할 때는 새 경로를 지정합니다.
- 정책 평가는 `apps/learn/runs/*/traffic-*.json`과 각 계획의 확장자를 뺀 폴더에 저장된 기록을 사용합니다. 정책, 시드, 모델과 차량 배치가 비교 가능한지 시험 조건에서 확인합니다. 종료 사유, 정차, ACC 개입, 충돌은 별개로 표시합니다.
- 저장소의 시험 소스 후보, 현재 빌드의 CTest 등록 정보, `apps/sim/out/verification/*.xml`의 실행 이력을 구분합니다.

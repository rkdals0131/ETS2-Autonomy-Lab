# ETS2 검증 워크벤치

저장소 루트에서 `pixi install --locked` 후 `tools\workbench.cmd`를 실행합니다. 이 PC에서는 루트의 **검증 워크벤치.lnk**로도 열 수 있습니다.

시험이나 시뮬레이션을 시작하지 않습니다. 창을 열거나 다시 활성화할 때, 감시 중인 원본이 변경될 때 백그라운드에서 수집합니다. 읽기 실패 시 직전 화면에 갱신 보류가 표시됩니다. 새 폴더를 추가했거나 파일 알림이 누락됐다면 F5로 다시 읽습니다.

## 탐색과 비교

- **요구사항별 검증**을 선택하면 요구사항마다 직접 연결된 시험 수가 표시됩니다. 단위, 구성요소, 통합, 시스템 시험과 주차 시뮬레이션, 주행 평가를 구분합니다. 빈칸은 연결된 시험이 없다는 뜻입니다. 실패 열은 현재 결과가 실패인 시험 수입니다. 위쪽 필터로 실패한 시험이 있는 요구사항이나 시험이 연결되지 않은 요구사항을 찾습니다.
- 요구사항 이름을 더블클릭하거나 Enter를 누르면 연결된 시험과 비교 실험이 열립니다. 시험 수를 더블클릭하면 해당 열의 시험만 표시됩니다. Alt+←로 돌아옵니다.
- 왼쪽에서 기능을 펼치면 세부 기능과 요구사항을 선택할 수 있습니다. 기능을 선택하면 여러 요구사항이 공유하는 시험도 한 번만 표시됩니다. **요구사항 보기**에서 원문과 구현 파일을 확인합니다.
- **전체 자료**를 펼치면 전체 실험, 시험 목적과 기준, 시험과 구현 코드를 찾을 수 있습니다. **시험과 구현 코드 → 요구사항과 연결되지 않은 시험**에서 아직 분류되지 않은 시험을 확인합니다. 비교 실험의 완주 여부는 요구사항의 합격 판정에 포함하지 않습니다.
- Ctrl+F로 현재 목록을 검색합니다. 전체 검색은 **전체 자료**를 선택합니다.
- 표에서 ↑ ↓로 행, ← → 또는 Ctrl+Tab으로 탭을 전환합니다. 표 머리글로 정렬하고 경계를 드래그해 크기를 조절합니다.
- 비교 기준을 고정한 뒤 같은 분류의 다른 실행을 고릅니다. 수치 차이는 선택값에서 기준값을 뺀 값입니다. 시험 조건에서 함께 바뀐 입력을 확인합니다.
- **관측값 복사**는 측정값과 원본 경로를 Markdown으로 복사합니다.
- **전체 자료**에서 기능을 선택합니다. **시험과 구현 코드**에서는 개별 시험, 빌드에 등록된 시험, 시험 소스 파일, 변경된 구현을 찾습니다.
- **관련 항목**에서 행을 더블클릭하거나 Enter를 누르면 관련 항목으로 이동합니다. Alt+←로 돌아옵니다. 변경 영향은 원본에서 명시적으로 연결한 범위만 다룹니다.

## 실행 이력

왼쪽 **실행 이력**에서 최근 기록부터 확인합니다. 행을 선택하고 **같은 시험만**을 누른 뒤 **비교 기준 고정**을 선택하면 다른 실행과의 측정값 차이와 변경된 조건을 볼 수 있습니다. 코드 버전은 실행 당시 체크아웃의 커밋입니다. 수정 있음은 Git이 추적하는 파일에 변경이 있었다는 뜻입니다. 이전 실행 파일이 어떤 소스로 빌드됐는지는 빌드 기록에서 확인합니다.

pytest와 기본 시험 명령은 실행별 XML을 남깁니다. pytest에서 출력 위치를 직접 지정하면 그 설정을 우선합니다. 외부 경로에 저장한 보고서는 아래 검증 폴더에 복사하면 읽을 수 있습니다. 콘솔에만 출력한 명령은 따로 수집하지 않습니다.

시뮬레이션은 실행기마다 별도의 JSONL 파일에 완료된 주행을 한 줄씩 추가합니다. 대규모 개발 실험에서는 아래 요약 옵션을 사용합니다. 주행 궤적, 학습 표본, 영상이나 GPS 재평가가 필요할 때는 기본 저장 방식을 유지합니다. 보존 기간에 따라 기존 파일을 지우는 기능은 없습니다.

기록 위치는 `apps/sim/out/verification`입니다. 같은 경로와 교통 상황을 모아 시드와 제어 방식에 따른 차이를 비교합니다. `closed_loop.py`와 `city_batch.py`에서 `run --summary-only`를 지정하면 해당 실행이 만든 임시 주행 자료를 정리합니다. 기존 실험의 이어달리기와 공식 평가에는 사용하지 않습니다. 실행 오류가 발생하면 종료 코드와 로그 끝부분도 요약에 남깁니다.

```powershell
apps/learn/.venv-cuda/Scripts/python.exe -E apps/sim/python/closed_loop.py run --plan apps/sim/viewer/traffic.json --out apps/sim/out/dev --case open --jobs 1 --summary-only
```

기존 배치는 `run_times.jsonl`을 기준으로 찾습니다. `apps/sim/out/<실행 폴더>/metrics.json`만 남아 있는 경우에는 파일 저장 시각으로 표시하며 덮어쓴 결과는 복구할 수 없습니다. 신경망 주행 계획이 있는 행에서만 GUI로 같은 조건의 주행을 시작할 수 있습니다.

## 요구사항과 판정

[Automotive SPICE 4.0](https://vda-qmc.de/wp-content/uploads/2023/12/Automotive-SPICE-PAM-v40.pdf)의 SWE.1, SWE.6, MLE.4를 참고해 요구사항과 시험 결과를 양방향으로 연결합니다.

[기능별 요구사항](../../docs/requirements.md)의 장과 절이 탐색 트리의 상위 기능과 하위 기능입니다. 세부 요구사항은 REQ로 시작하는 고유 ID를 제목으로 쓰고 그 아래에 이름, 구현 링크, 판정 기준을 적습니다. 다른 문서에 원문이 있다면 해당 절을 링크합니다. 같은 절을 여러 기능에서 참조할 수 있습니다. 외부 규정을 적용할 때는 원문 판본과 조항, 적용 범위도 적습니다.

GoogleTest는 시험 바로 위의 문서 주석에, Python은 시험 함수의 docstring에 요구사항 절로 가는 상대 링크를 적습니다. 링크 이름은 실제 시험 수준에 따라 단위 시험, 구성요소 시험, 통합 시험, 시스템 시험으로 구분합니다. CTest는 등록한 CMake 파일의 `LABELS`에 시험 이름, 검증 수준, 해당 요구사항 ID를 붙입니다. CMake 구성을 갱신하면 워크벤치와 실행기가 같은 등록 정보를 읽습니다.

## 시험 실행

저장소 루트에서 실행합니다. `verify`는 기존 빌드를 사용합니다. C++를 수정했다면 해당 대상을 먼저 빌드합니다.

| 확인할 내용 | 명령 |
|---|---|
| 목표 차로 추종 시험 3개 | `pixi run verify REQ-ETS-TRAJECTORY` |
| 옆 차로 트레일러 감지 | `pixi run verify REQ-ETS-GAP` |
| 학습 모델의 경로 진행률 계산 | `pixi run verify REQ-ETS-PROGRESS` |
| 시뮬레이터 개별 시험 | `pixi run verify city -R "^CityTrajKeepsTheTargetLane$"` |
| 주차 시험 | `pixi run verify portable -R "^yard_parking$"` |
| GoogleTest 개별 시험 | `pixi run verify gtest drive_logic_test --gtest_filter=LaneGap.TrailerBesideTheTruckBlocksAlone` |
| 일반 Python 시험 | `pixi run test-python` |
| 학습용 Python 시험 | `pixi run verify learn apps/learn/test_interaction.py` |

요구사항 ID로 실행하면 직접 연결한 시험만 선택합니다. 저장된 공식 평가와 비교 실험은 실행 대상에서 제외합니다. 시험 도구가 쓴 JUnit XML을 실행마다 새 이름으로 `apps/sim/out/verification`에 보관합니다. 빌드 경로의 ROS 2 GoogleTest XML도 읽습니다. 실행 파일을 직접 호출해 콘솔에만 출력한 결과는 남지 않습니다.

## 실시간 성능

**요구사항별 검증 → 실시간 성능**에서 제어 주기와 신경망 추론을 선택합니다. 오른쪽 위 구분 필터는 단위 시험, 구성요소 시험, 통합 시험, 시스템 시험 순서로 각 수준에 연결된 시험 수를 표시합니다.

```powershell
pixi run cmake --build ros2/build/ets2_autonomy --target control_latency_test
pixi run verify REQ-ETS-CTRL-LATENCY
pixi run verify REQ-ETS-INFER-LATENCY
```

제어기는 Release 빌드에서만 시간을 판정합니다. ROS 2를 처음 빌드할 때는 먼저 `pixi run build`를 실행합니다. GPU 시험은 별도 프로세스에서 단독 실행합니다. CUDA 또는 `apps/learn/runs/v3-stage3-v3/r1_s3/best.pt`가 없으면 건너뜁니다. 가중치가 없을 때 `ETS2_LATENCY_RANDOM=1`을 지정하면 무작위 초기값으로 실행하고 `random_weights=1`을 기록합니다. 이 결과는 기준 모델과 구분합니다. GPU 0의 메모리 사용량은 기존 벤치마크와 같이 nvidia-smi로 측정하므로 다른 GPU 작업이 없는 상태에서 비교합니다.

워크벤치는 JUnit의 `testcase` 아래 `properties/property`와 GoogleTest의 사용자 정의 속성에서 숫자를 읽습니다. 이름 끝의 `_ms`, `_mib`, `_m`, `_pct`, `_hz`는 각각 ms, MiB, m, %, Hz로 표시합니다. `p99_ms`는 제어기 한 번의 연산 시간 분포에서 구한 값입니다. XML의 `time`은 시험 전체 소요 시간으로 분리합니다.

측정 항목에 마우스를 올리면 원본 속성 이름을 확인할 수 있습니다. **실행 이력**에서 `p99_ms` 또는 `GPU 메모리 증가량`으로 검색하고 **같은 시험만 → 비교 기준 고정**을 누른 뒤 다른 커밋의 행을 선택합니다. **측정 결과**의 차이는 선택값에서 기준값을 뺀 값입니다.

## 회귀 검증과 CI

`pixi run ci`는 ROS 2 빌드와 시험, 일반 Python 시험, 독립 C++ 시험, 도로 시뮬레이터 빌드와 시험을 실행합니다. `pixi run test-city`로 시뮬레이터만 빌드하고 시험할 수 있습니다.

`pixi run test-learn`은 별도로 학습 모델 시험을 실행합니다. [CUDA 환경](../../apps/learn/requirements-cuda.txt)에 pytest를 설치합니다. 기본 인터프리터는 `apps/learn/.venv-cuda/Scripts/python.exe`입니다. 다른 환경을 사용하면 `ETS2_LEARN_PYTHON`에 인터프리터의 절대 경로를 지정합니다. 시험에 필요한 로컬 가중치나 데이터가 없으면 해당 시험이 건너뛰기로 남습니다.

[GitHub Actions](../../.github/workflows/verification.yml)는 main 브랜치에 변경을 올리거나 풀 리퀘스트를 열 때 Windows 회귀 시험을 실행하고 XML을 보관합니다. GPU 시험은 main에서 수동 실행할 때 gpu 옵션으로 선택합니다. 별도 Windows x64 실행기에 `ets2-gpu` 레이블을 지정하고 Pixi, CUDA와 작업 디렉터리 밖의 학습 환경을 준비합니다. 이 실행기에는 `ETS2_LEARN_PYTHON`이 필요합니다.

## 주행 판정과 관찰

[도로 이탈](../../docs/learning/58_v3_unified_spec.md#req-ets-edge)은 빈 도로에서 학습 모델별로 비교합니다. [주변 차량이 있는 도로](../../docs/requirements.md#req-ets-traffic)는 완주율, 충돌, 신호 위반을 확인합니다. `apps/learn/runs/*-locked`의 실행 계획과 `summary.json`은 주행 이름으로, `footprint.json`은 주행의 base 값으로 연결합니다. 결과 표에는 평가 결과를 표시하고 우측에는 시뮬레이터 종료 사유를 따로 표시합니다.

V3 주행을 선택하면 **시뮬레이터 열기**로 같은 모델과 시드, 주행 조건을 사용해 관찰할 수 있습니다. [실행 준비](../../apps/sim/viewer/README.md)를 마친 뒤 사용합니다. 관찰은 현재 빌드로 새로 실행하고 별도 폴더에 저장합니다. 공식 평가 재실행이나 모델 선정에 사용하지 않습니다.

## 읽는 자료

- [주차 실행법](../../apps/sim/viewer/README.md)에 따라 `apps/sim/out/yard-study` 아래에 `parking.csv`와 궤적 파일을 함께 저장합니다. [야드 연구](../../research/yard_parking/README.md)의 `out/current.csv`와 `out/repeat.csv`도 읽습니다. 후진 주차의 저장 판정은 CSV의 success를 따릅니다. 별도 fixture 검사는 연구 야드에 적용하지 않습니다.
- [교통 실행 계획](../../apps/sim/viewer/traffic.json)과 `apps/sim/out/interactive/<실행 폴더>/<사례>/metrics.json`을 함께 봅니다. 같은 폴더를 재사용하면 기존 실행기가 결과를 건너뛸 수 있으므로 다시 실행할 때는 새 경로를 지정합니다.
- 정책 평가는 `apps/learn/runs/*/traffic-*.json`과 각 계획의 확장자를 뺀 폴더에 저장된 기록을 사용합니다. 정책, 시드, 모델과 차량 배치가 비교 가능한지 시험 조건에서 확인합니다. 종료 사유, 정차, ACC 개입, 충돌은 별개로 표시합니다.
- 저장소의 시험 소스 후보, 현재 빌드의 CTest 등록 정보, `apps/sim/out/verification/*.xml`의 실행 이력을 구분합니다.

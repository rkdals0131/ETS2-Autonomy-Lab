# ETS2 검증 워크벤치

저장소 루트에서 `pixi install --locked` 후 `tools\workbench.cmd`를 실행합니다. 이 PC에서는 루트의 **검증 워크벤치.lnk**로도 열 수 있습니다.

시험이나 시뮬레이션을 시작하지 않습니다. 창을 열거나 다시 활성화할 때, 감시 중인 원본이 변경될 때 백그라운드에서 수집합니다. 읽기 실패 시 직전 화면에 갱신 보류가 표시됩니다. 새 폴더를 추가했거나 파일 알림이 누락됐다면 F5로 다시 읽습니다.

## 같은 워크벤치를 명령줄에서 조회하기

창과 명령줄은 `tools/catalog/workspace.py`에서 같은 탐색 트리, 표, 검색, 판정, 측정값 비교를 사용합니다. 명령줄은 호출할 때 현재 파일을 읽어 JSON을 반환합니다. 조회로 시험을 시작하지 않습니다.

```powershell
pixi run workbench
pixi run workbench 요구사항 --search 신호
pixi run workbench REQ-ETS-RED --filter "통합 시험"
pixi run workbench --id REQ-ETS-RED
pixi run workbench 시험 --search CityRedLineCountsOnce --detail
pixi run workbench 시나리오 --filter "검증 필요"
pixi run workbench 재검증
pixi run workbench 이력 --search p99_ms --limit 5
```

인수 없이 실행하면 각 목록의 ID와 부모, 항목 수를 확인할 수 있습니다. `--id`는 개별 항목을, 요구사항 ID를 위치 인수로 전달하면 연결된 시험을 보여줍니다. 실행 전에는 조건과 기준을 확인하고, 실행 후에는 동일한 시험 ID의 기록과 측정값을 확인합니다.

```powershell
pixi run verify REQ-ETS-RED
$runs = pixi run workbench 이력 --search ControlLatency.LccCurve --limit 2 | ConvertFrom-Json
if ($runs.total -ge 2) {
    pixi run workbench 이력 --same $runs.rows[0].id
    pixi run workbench --id $runs.rows[0].id --compare $runs.rows[1].id
}
```

비교할 측정값은 이름과 단위로 대응합니다. `comparison.measurements`의 열은 항목, 기준값, 선택값, 차이, 단위 순서입니다. `comparison.conditions`는 같은 두 실행의 조건을 보여줍니다.

## 탐색과 비교

- **검증 방법 없음**은 공식 평가 전용을 제외하고 직접 연결한 시험이 없는 요구사항입니다. **재검증 필요**는 Git 작업 트리에서 변경된 구현 파일을 직접 참조하는 요구사항입니다. 실행 이력의 과거 판정은 그대로 보존합니다.
- **시험 현황**은 Python과 GoogleTest의 시험 정의, CTest의 실행 대상을 셉니다. CTest 하나가 여러 unittest를 실행할 수 있으므로 합계는 고유 시험 수와 다릅니다. **기록 없음**은 선택한 시험 단위의 XML을 찾지 못한 경우입니다.
- **시험 현황 → 개별 목적 검토**에서 파일 설명만 있는 시험을 찾습니다. 파일별로 시험을 선택하면 실행 명령과 판정 코드를 확인할 수 있습니다. **목적 설명 없음**과 따로 검토합니다. 연결을 추가할 때 실제 판정식이 요구사항의 어느 조건을 검사하는지 확인합니다.
- **주행 시나리오**에는 실제 주차 기록과 개발용 주행 계획, [추가 확인 조건](../../docs/scenarios.md)이 표시됩니다. 검토할 조건은 시험 수와 통과율에 포함하지 않습니다.

- **요구사항별 검증**을 선택하면 요구사항마다 직접 연결된 시험 수가 표시됩니다. 단위, 구성요소, 통합, 시스템 시험과 주차 시뮬레이션, 주행 평가를 구분합니다. 빈칸은 연결된 시험이 없다는 뜻입니다. 실패 열은 현재 결과가 실패인 시험 수입니다. 위쪽 필터로 실패한 시험이 있는 요구사항이나 시험이 연결되지 않은 요구사항을 찾습니다.
- 요구사항 이름을 더블클릭하거나 Enter를 누르면 연결된 시험과 비교 실험이 열립니다. 시험 수를 더블클릭하면 해당 열의 시험만 표시됩니다. Alt+←로 돌아옵니다.
- 왼쪽에서 기능을 펼치면 세부 기능과 요구사항을 선택할 수 있습니다. 기능을 선택하면 여러 요구사항이 공유하는 시험도 한 번만 표시됩니다. **요구사항 보기**에서 원문과 구현 파일을 확인합니다.
- **전체 자료**를 펼치면 전체 실험, 시험 목적과 기준, 시험과 구현 코드를 찾을 수 있습니다. **시험과 구현 코드 → 요구사항과 연결되지 않은 시험**에서 직접 연결이 없는 시험을 확인합니다. 내부 계산이나 자료 형식을 검사하는 시험도 여기에 포함됩니다. 비교 실험의 완주 여부는 요구사항의 합격 판정에 포함하지 않습니다.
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
apps/learn/.venv-cuda/Scripts/python.exe -E apps/sim/python/closed_loop.py run --plan apps/sim/scenarios/traffic.json --out apps/sim/out/dev --case open --jobs 1 --summary-only
```

개발용 주행은 `city_dev_*.jsonl`에 저장됩니다. 기존 `city_*.jsonl` 중 개발 자료로 분리되지 않은 파일과 학습 출력 폴더는 자동으로 열지 않습니다. 별도 개발 배치는 `apps/sim/out/development/<실험>/plan.json`과 같은 폴더의 실행 시각 및 결과를 읽습니다.

디종에서 정지한 앞차에 접근하는 조건을 실행하려면 게임 지도 파일과 지도 제공 모듈을 준비하고 다음 명령을 사용합니다.

```powershell
pixi run python apps/sim/python/city_batch.py run --plan apps/sim/scenarios/stopped.json --out apps/sim/out/verification --jobs 1 --summary-only
```

충돌과 비상 제동 횟수를 관찰합니다. 15초 관찰 종료와 목적지 완주는 구분합니다.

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

`pixi run verify-inventory`는 빌드된 실행기와 워크벤치가 같은 시험을 가리키는지 확인합니다. 일반 Python과 학습 환경의 pytest 수집 결과, 각 ROS 2 대상의 GoogleTest 목록을 개별 ID로 대조합니다. 매개변수만 다른 pytest 사례는 원본 함수 단위로 묶고, 상속한 시험은 실행 클래스마다 구분합니다. CTest는 등록 목록을 직접 읽고 실행 명령 유무를 확인합니다. 이 단계는 시험 본문을 실행하지 않습니다.

`pixi run ci`는 기본 회귀와 전체 목록 검사를 실행합니다. 학습 시험 수집에는 Python 3.13과 [CPU 환경](../../apps/learn/requirements.txt) 또는 [CUDA 환경](../../apps/learn/requirements-cuda.txt)이 필요합니다. `ETS2_LEARN_PYTHON`으로 지정한 인터프리터를 우선하고, 없으면 apps/learn 아래 .venv-cuda와 .venv 순으로 찾습니다. CPU 환경에서는 다음과 같이 준비합니다.

```powershell
py -3.13 -m venv apps/learn/.venv
apps/learn/.venv/Scripts/python.exe -m pip install -r apps/learn/requirements.txt --extra-index-url https://download.pytorch.org/whl/cpu
```

부분 점검은 `pixi run verify-inventory cpu`로 학습 환경을 제외하거나 `pixi run verify-inventory learn`으로 학습 시험만 선택합니다. 병합 전에는 전체 목록을 확인합니다.

[게임 규칙](../../docs/game_rules.md)과 [안전 기준](../../docs/safety_basis.md)의 요구사항을 선택하면 오른쪽에 참고 자료와 실행 명령이 나옵니다. 항만 시험은 최초 관측부터 정지 요청까지의 시간과 **계획된 정지 위치**를 기록합니다. 속도 표지 시험에서는 보정 전후의 상한을 비교합니다.

- `pixi run verify-changed`는 변경된 파일에서 명시적으로 연결된 시험을 찾습니다. 간접 의존성은 추정하지 않습니다.
- `pixi run verify-links`는 요구사항 중복, 끊어진 구현과 시험 링크, 변경된 시험의 목적 누락, 새 요구사항의 실행 시험 누락 등을 검사합니다. 로컬 비교 기준은 HEAD이며 `VERIFY_BASE`로 Git 기준 커밋을 지정합니다. CTest 등록은 빌드 폴더에서 읽으므로 CMake 변경 후 다시 구성합니다.
- Python은 함수의 문서 문자열, GoogleTest는 시험 바로 위의 `/// @brief`나 요구사항 링크, CTest는 `LABELS`에 검사 목적을 적습니다. 파일 머리말만 있는 시험은 신규와 기존 모두 연결 검사에서 실패합니다.
- GitHub Actions의 Windows 작업은 기본 회귀와 연결 검사를 함께 실행합니다. 병합을 차단하려면 저장소 관리자가 대상 브랜치 규칙에서 해당 작업을 필수 상태 검사로 지정해야 합니다.

`pixi run ci`는 ROS 2 빌드와 시험, 일반 Python 시험, 독립 C++ 시험, 도로 시뮬레이터 빌드와 시험을 실행합니다. `pixi run test-city`로 시뮬레이터만 빌드하고 시험할 수 있습니다.

`pixi run test-learn`은 별도로 학습 모델 시험을 실행합니다. [CUDA 환경](../../apps/learn/requirements-cuda.txt)에 pytest를 설치합니다. 기본 인터프리터는 `apps/learn/.venv-cuda/Scripts/python.exe`입니다. 다른 환경을 사용하면 `ETS2_LEARN_PYTHON`에 인터프리터의 절대 경로를 지정합니다. 시험에 필요한 로컬 가중치나 데이터가 없으면 해당 시험이 건너뛰기로 남습니다.

[GitHub Actions](../../.github/workflows/verification.yml)는 main 브랜치에 변경을 올리거나 풀 리퀘스트를 열 때 Windows 회귀 시험을 실행하고 XML을 보관합니다. GPU 시험은 main에서 수동 실행할 때 gpu 옵션으로 선택합니다. 별도 Windows x64 실행기에 `ets2-gpu` 레이블을 지정하고 Pixi, CUDA와 작업 디렉터리 밖의 학습 환경을 준비합니다. 이 실행기에는 `ETS2_LEARN_PYTHON`이 필요합니다.

## 주행 판정과 관찰

[도로 이탈](../../docs/learning/58_v3_unified_spec.md#req-ets-edge)과 [교통 주행](../../docs/requirements.md#req-ets-traffic)은 요구사항에 **공식 평가 전용** 링크로 구분합니다. 목표와 관련된 구성요소 시험을 실행해도 공식 주행 판정에는 포함하지 않습니다. 워크벤치의 **공식 평가 기록 (읽기 전용)** 에서는 저장된 평가 요약과 차체 이탈 기록을 평가 단계별로 비교합니다. 실행 계획은 주행 조건을 확인하는 데만 씁니다. 기본 CI와 변경 영향 검사는 공식 결과를 읽지 않습니다. 공식 평가는 별도 승인과 전용 실행 경로가 필요합니다.

[개발 시나리오](../../apps/sim/scenarios/)의 JSON 계획을 자동으로 읽습니다. [다섯 장면](../../apps/sim/scenarios/stage5_demo.json)을 차례로 보려면 저장소 루트에서 `pixi run observe --plan apps/sim/scenarios/stage5_demo.json`을 실행합니다. 모델을 바꿀 때는 `--view-model` 뒤에 체크포인트 경로를 지정합니다.

창의 **시뮬레이션** 탭에서 개발용 V3 계획 전체 또는 한 장면을 고릅니다. 계획 기본 모델을 쓰거나 **모델 선택**으로 다른 개발용 `.pt`를 지정한 뒤 **재생**을 누릅니다. **검증** 탭에서 V3 항목의 **시뮬레이터 열기**를 누르면 해당 조건을 바로 재생합니다. 탭을 열기만 하면 주행이나 GPU 작업을 시작하지 않습니다. `pixi run workbench`는 기존처럼 명령줄 조회에 사용합니다.

재생 중에 1×, 2×, 최대 속도를 바꿀 수 있습니다. **일시정지** 후 **재생**으로 이어 보거나 **다음 장면**으로 이동합니다. **PNG 저장**은 해당 장면 폴더에 화면을 저장합니다. 재생 완료 후에는 모델과 설정이 같은 정책을 다시 불러오지 않습니다. **중지** 또는 창 종료로 관찰 프로세스와 GPU 메모리를 해제합니다.

[실행 준비와 화면 읽는 법](../../apps/sim/viewer/README.md)을 확인하세요. 관찰은 현재 빌드로 실행하며 계획과 결과를 `apps/sim/out/observations/<실행시각>`에 분리합니다. 검증 이력과 공식 평가에 합산하지 않습니다.

## 읽는 자료

- [주차 실행법](../../apps/sim/viewer/README.md)에 따라 `apps/sim/out/yard-study` 아래에 `parking.csv`와 궤적 파일을 함께 저장합니다. [야드 연구](../../research/yard_parking/README.md)의 `out/current.csv`와 `out/repeat.csv`도 읽습니다. 후진 주차의 저장 판정은 CSV의 success를 따릅니다. 별도 fixture 검사는 연구 야드에 적용하지 않습니다.
- [교통 실행 계획](../../apps/sim/scenarios/traffic.json)은 실행 기록의 시드, 주행 인자, 모델과 정책 설정이 일치할 때만 결과를 연결합니다. 실행 계획이 없는 과거 `interactive` 기록은 실행 이력에서만 봅니다. 같은 폴더를 재사용하면 기존 실행기가 결과를 건너뛸 수 있으므로 다시 실행할 때는 새 경로를 지정합니다.
- 개발용 정책 평가는 `apps/sim/out/development/*/traffic-*.json`과 각 계획의 확장자를 뺀 폴더에 저장된 기록을 사용합니다. 정책, 시드, 모델과 차량 배치가 비교 가능한지 시험 조건에서 확인합니다. 종료 사유, 정차, ACC 개입, 충돌은 별개로 표시합니다.
- 저장소의 시험 소스 후보, 현재 빌드의 CTest 등록 정보, `apps/sim/out/verification/*.xml`의 실행 이력을 구분합니다.

## 시험 분류와 변경 영향

GUI와 명령행에서 같은 시험 목록을 사용합니다.

- `pixi run workbench 시험/서브시스템별`에서 기능을 고른 뒤 검증 수준으로 좁힙니다. 예를 들어 `pixi run workbench "시험/서브시스템별/제어 (ROS 2)/단위 시험"`을 사용합니다.
- `pixi run workbench "시험/검증 수준별/통합 시험"`으로 모든 기능의 통합 시험을 확인합니다. 시스템 시험은 시뮬레이터에서 완결된 주행 과제를 평가합니다.
- `pixi run workbench 기록/REQ-ETS-EDGE`와 `pixi run workbench 기록/REQ-ETS-TRAFFIC`은 저장된 공식 결과만 비교합니다. 요약이 없는 실행은 집계하지 않습니다.

파일의 기본 검증 수준은 머리말에 ‘검증 수준: 구성요소 시험’처럼 적습니다. Python 모듈 문서 문자열에는 `[제어](controller.py)`, C++ 머리말에는 `/// @covers ../src/control/acc_mpc.hpp`처럼 파일 기준 상대 경로를 씁니다. 개별 시험의 구현 링크와 요구사항 링크에 적힌 검증 수준이 우선합니다. CTest는 실행 대상과 직접 연결한 라이브러리의 소스를, ROS 2 시험은 명시한 구현이 없을 때 패키지 src의 직접 포함 헤더를 사용합니다.

`pixi run verify-changed`는 변경된 구현과 연결된 시험 명령을 출력합니다. 같은 파일이나 빌드 대상에 속하는 시험은 함께 검토할 후보입니다. 간접 의존성은 추론하지 않습니다.

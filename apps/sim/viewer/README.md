# 주행 시뮬레이션 관찰

시나리오는 [scenarios](../scenarios/)에 저장한다. 뷰어는 실행 중인 차량, 주변 교통과 계획 경로를 표시한다. 실제 게임은 실행하지 않는다.

## 준비

Windows에서 저장소 루트 기준으로 `pixi install --locked`를 실행하고 학습용 CUDA 가상환경과 [시뮬레이터 빌드](../README.md), 지도 제공 모듈, 계획에 지정한 지도와 모델을 준비한다. 그림은 Pixi 환경의 PySide6로 그린다. 기존 MinGW 빌드와 `figure.exe`는 더 이상 사용하지 않는다.

## 워크벤치에서 관찰

[검증 워크벤치](../../../tools/catalog/README.md)의 **시뮬레이션** 탭에서 계획 전체 또는 한 장면을 고른다. **모델 선택**으로 개발용 궤적 모델 체크포인트를 지정하거나 계획 기본 모델을 사용한다. **재생** 전에는 시뮬레이터와 GPU 워커를 시작하지 않는다. 검증 목록의 궤적 모델 항목에서 **시뮬레이터 열기**를 누르면 그 한 장면을 바로 재생한다.

- 한 장면을 2×2 또는 2×4로 실행하면 첫 시드부터 하나씩 늘린다. 묶음은 계획 순서대로 배치한다. 여러 슬롯을 재생하는 도중에도 격자 크기와 표시할 슬롯을 고를 수 있다. 타일을 클릭하면 후보 분석을 열고 Esc로 돌아간다.
- Space로 일시정지·재생하고 ←·→로 기록을 한 프레임씩 이동한다. 배속은 0.25배부터 4배까지 선택한다. 최대 속도는 표시 대기를 생략한다. 눈금은 사건의 시작이며 종류를 고른 뒤 이전·다음으로 이동할 수 있다.
- 청록색 실선은 선택한 경로다. 후보 행을 누르면 점선으로 그 후보를 강조한다. 교통 예측은 선택한 계획에 대한 응답이다. 진한 선일수록 확률이 높다. 경계 초과량이 5cm를 넘으면 차체를 붉게 표시한다.
- 라이브 단일 화면이나 확대 화면에서 최신 시점에 일시정지하고 **분기 비교**를 누른다. A의 선택을 유지하면서 B에 지정 후보를 첫 1초 동안 적용하거나 A는 신경망 단독, B는 안전 제한 적용로 계속 달린다. 두 분기는 별도 기록에 남는다. **원본 복귀**를 누르면 같은 시점에서 다시 비교하거나 원주행을 계속할 수 있다. 저장된 프레임에서는 새 분기를 만들 수 없다.
- **기록 열기**에서 `apps/sim/out/observations` 아래의 [주행 파일](replay.py) `drive.b3` 또는 `branch-*.b3`를 고른다. 기존 평가의 `summary.json` 또는 개별 `metrics.json`도 열 수 있다. 예전 기록은 저장된 시각의 차량 상태와 점수만 표시한다.
- **PNG**로 현재 화면을 저장한다. **중지**나 창 종료 시 워커와 해당 작업 객체를 해제한다. CLI 화면과 영상은 [같은 Qt 렌더러](canvas.py)에 [기존 관찰 자료](city.py)를 전달한다.

## CLI에서 별도 창으로 연속 실행

~~~powershell
pixi run observe --plan apps/sim/scenarios/policy_demo.json --view-model apps/learn/runs/checkpoints/03210062be70.pt
pixi run observe --plan apps/sim/scenarios/policy_demo.json --view-model apps/learn/runs/checkpoints/0935031d2e22.pt
~~~

[다섯 장면](../scenarios/policy_demo.json)은 디종의 옆 차로가 비어 있거나 막힌 상황(`open`, `blocked`), 칼레의 선행차 추종과 정지 차량 접근(`follow`, `stop`), 신호 교차로(`city`) 순으로 진행된다. 한 장면만 보려면 `--case city`처럼 지정한다. [기존 네 장면](../scenarios/traffic.json)은 시작 위치와 주변 차량 조건이 다를 수 있다. [정지 차량 접근 시험](../scenarios/stopped.json)은 규칙 기반 제어용이며 [city_batch 실행법](../../../tools/catalog/README.md)을 따른다.

`observe`는 `closed_loop.py run --view gui --jobs 1 --view-speed 2`를 호출한다. 모델을 생략하면 계획에 지정된 가중치를 사용한다. 같은 모델과 설정이 이어지면 정책과 창을 유지한다. 장면마다 새 시뮬레이터를 시작하고 관측 이력, 궤적과 화면 시계를 초기화한다. 모델이나 정책 설정이 달라지면 창과 정책을 다시 시작한다. S 키로 현재 장면의 그림을 저장한다.

관찰을 시작할 때마다 `apps/sim/out/observations/<실행시각>/plan.json`에 실제 실행 조건을 저장한다. 워크벤치와 CLI 기본 관찰은 실행별로 폴더를 분리한다. 관찰 결과는 개발 시험 이력이나 공식 평가에 추가하지 않는다.

## 배치 실행과 녹화

~~~powershell
$python = "apps/learn/.venv-cuda/Scripts/python.exe"
& $python apps/sim/python/closed_loop.py run --plan apps/sim/scenarios/traffic.json --out apps/sim/out/batch1 --jobs 1
& $python apps/sim/python/closed_loop.py run --plan apps/sim/scenarios/traffic.json --out apps/sim/out/view1 --jobs 1 --view gui --case open
& $python apps/sim/python/closed_loop.py run --plan apps/sim/scenarios/traffic.json --jobs 1 --view capture --case stop --capture-frame 50 --capture-frame 100
~~~

화면 없이 실행할 때는 `--out`이 필요하다. 기존 출력 폴더를 지정하면 완료한 주행을 건너뛴다. `--view-model`로 모델을 바꿀 때는 새 폴더를 사용한다. `--view-speed 0`은 화면 표시를 위한 대기를 없앤다.

녹화할 때만 ffmpeg가 필요하다. PATH에 추가하거나 `$env:FFMPEG`에 실행 파일의 전체 경로를 지정한다. 녹화는 장면별로 초당 10장의 영상을 만든다. PNG도 필요하면 0부터 세는 프레임 번호를 `--capture-frame`으로 지정한다.

## 후진 주차

주차는 별도의 기존 시험이다. 아래 명령은 연구용 격자와 현재 주차 시험 실행 파일을 사용한다.

~~~powershell
$python = "apps/learn/.venv-cuda/Scripts/python.exe"
$yard = "apps/sim/out/yard-study"
New-Item -ItemType Directory -Path $yard
tests/build/yard_parking_test.exe --study research/yard_parking --modes park --yards budapest --trace-dir $yard --out "$yard/parking.csv"
& $python research/yard_parking/plot_reverse.py $yard
~~~

# 주행 시뮬레이션 관찰

시나리오는 [scenarios](../scenarios/)에 저장한다. 뷰어는 실행 중인 차량, 주변 교통과 계획 경로를 표시한다. 실제 게임은 실행하지 않는다.

## 준비

Windows에서 Pixi 환경, 학습용 CUDA 가상환경, 시나리오에 지정한 지도와 모델, [시뮬레이터 빌드](../README.md)가 필요하다. 뷰어를 처음 사용하거나 프레임 형식이 바뀌면 MinGW g++가 있는 PowerShell에서 아래 명령으로 다시 빌드한다. 모든 명령은 저장소 루트 기준이다.

~~~powershell
.\apps\sim\viewer\build.ps1
~~~

## 한 창에서 연속 실행

~~~powershell
pixi run observe --plan apps/sim/scenarios/stage5_demo.json --view-model apps/learn/runs/v3-stage4-b/v3/r0_s4/best.pt
pixi run observe --plan apps/sim/scenarios/stage5_demo.json --view-model apps/learn/runs/v3-stage5/v3/r0_s5/best.pt
~~~

[다섯 장면](../scenarios/stage5_demo.json)은 디종의 옆 차로가 비어 있거나 막힌 상황(`open`, `blocked`), 칼레의 선행차 추종과 정지 차량 접근(`follow`, `stop`), 신호 교차로(`city`) 순으로 진행된다. 한 장면만 보려면 `--case city`처럼 지정한다. [기존 네 장면](../scenarios/traffic.json)은 시작 위치와 주변 차량 조건이 다를 수 있다. [정지 차량 접근 시험](../scenarios/stopped.json)은 규칙 기반 제어용이며 [city_batch 실행법](../../../tools/catalog/README.md)을 따른다.

`observe`는 `closed_loop.py run --view gui --jobs 1 --view-speed 2`를 호출한다. 모델을 생략하면 계획에 지정된 가중치를 사용한다. 같은 모델과 설정이 이어지면 정책과 창을 유지한다. 장면마다 새 시뮬레이터를 시작하고 관측 이력, 궤적과 화면 시계를 초기화한다. 모델이나 정책 설정이 달라지면 창과 정책을 다시 시작한다. S 키로 현재 장면의 그림을 저장한다.

관찰을 시작할 때마다 `apps/sim/out/observations/<실행시각>/plan.json`에 실제 실행 조건을 저장한다. 워크벤치의 **시뮬레이터 열기**는 선택한 한 건을 같은 실행기에 전달한다. 기존 결과는 유지하며 현재 빌드를 사용한다.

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

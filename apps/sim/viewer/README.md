# sim_city에서 V3 관찰하기

## 한 창에서 여러 장면 실행하기

뷰어를 처음 사용하거나 `figure.cpp`가 바뀌면 `apps/sim/viewer/build.ps1`로 다시 빌드한다. `closed_loop.py run --view gui --jobs 1`은 같은 모델과 정책 설정을 쓰는 장면을 순서대로 실행하면서 창과 GPU에 올린 모델을 유지한다. 모델 또는 정책 설정을 바꾸면 창과 정책을 다시 시작한다. 녹화와 개별 주행도 기존 실행 명령을 사용한다.

각 장면에서 `sim_city.exe`를 새로 실행하고 정책의 관측 이력, 화면에 표시할 주행 궤적과 재생 시계를 초기화한다. S 키로 저장한 그림은 해당 장면의 결과 폴더에 들어간다.

## Stage 5A 개발 장면 다섯 개를 차례로 보기

Pixi와 학습용 CUDA 가상 환경, 지도, 모델, 시뮬레이터와 뷰어가 준비된 PC에서 저장소 루트의 PowerShell을 열고 실행한다.

~~~powershell
.\apps\sim\viewer\Demo.cmd
~~~

기본 모델은 Stage 4B E2다. 디종에서 옆 차로가 열려 있을 때와 막혀 있을 때를 각각 25초씩 비교한다. 칼레에서는 저속 선행차와 정지한 차량을 각각 30초씩 관찰하고, 마지막으로 신호등 앞에서 정지했다가 출발하는 장면을 40초 동안 본다. 다섯 장면의 주행 시간은 총 150초다. 하나의 창에서 2배속으로 계산 과정을 보여 주며 마지막 장면이 끝나면 닫힌다. 차량이 실제로 추월할지, 어디에서 멈출지는 모델이 결정한다.

~~~powershell
.\apps\sim\viewer\Demo.cmd v3
.\apps\sim\viewer\Demo.cmd e2 --case city
.\apps\sim\viewer\Demo.cmd --view-model "apps\learn\runs\v3-stage5\v3\r0_s5\best.pt" --case open
~~~

`--case` 뒤에 `open`, `blocked`, `follow`, `stop`, `city` 중 하나를 지정하면 그 장면만 실행한다. 모델 경로는 저장소 루트 기준 또는 절대 경로로 지정한다. 실행 계획과 기록은 매번 `apps/sim/out/observations/` 아래에 실행 시각으로 구분해 저장한다. 이 데모는 실제 게임을 실행하지 않는다.

## 기존 교통 시나리오와 뷰어 빌드

처음에는 MinGW g++가 있는 PowerShell에서 apps/sim/viewer/build.ps1을 실행한다. Traffic.cmd의 기본 사례는 blocked이며 open, follow, stop도 지정할 수 있다. 프로젝트 루트에서 아래처럼 실행한다.

~~~powershell
$python = "apps/learn/.venv-cuda/Scripts/python.exe"
& $python apps/sim/python/closed_loop.py run --plan apps/sim/viewer/traffic.json --out apps/sim/out/batch1 --jobs 1
& $python apps/sim/python/closed_loop.py run --plan apps/sim/viewer/traffic.json --out apps/sim/out/view1 --jobs 1 --view gui --case open
& $python apps/sim/python/closed_loop.py run --plan apps/sim/viewer/traffic.json --out apps/sim/out/film1 --jobs 1 --view capture --case stop
~~~

기존 배치 실행기는 완료된 결과를 건너뛴다. 재실행하려면 새 출력 폴더를 선택한다. --view-speed 0은 GUI 대기를 없앤다. S는 현재 화면을 저장한다. 녹화에는 PATH 또는 로컬 SimulationTools의 ffmpeg.exe가 필요하다. 이 플랜의 요청 주기는 0.1초이고 영상도 초당 10장이다. 녹화할 때는 장면별로 별도의 인코더를 시작한다.

Traffic.cmd는 디종과 칼레의 개발용 시나리오 4개 중 하나를 최근 교통 평가에 사용한 모델 `v3-stage3-v3/r1_s3/best.pt`로 실행한다. 실행에 사용한 계획은 `apps/sim/out/observations`의 새 폴더에 저장한다. 기존 주행을 재현하기 위해 traffic.json 자체에는 원래 모델 `v3-stage3/r0_s3/best.pt`를 유지한다. 직접 실행할 때는 --view-model로 다른 모델을 지정할 수 있다.

워크벤치에서는 주행 행을 선택하고 **시뮬레이터 열기**를 누른다. 이 기능은 V3 제어기에서 사용할 수 있다. 선택한 행의 모델, 시드, 지도, 주변 차량, 제어 옵션을 그대로 복사해 새 폴더에서 현재 빌드로 주행한다. 실행 계획과 로그는 `apps/sim/out/observations` 아래에 남는다. 이 폴더는 평가 집계에서 제외한다.

예제 네 건은 교사 재채점과 장면 덤프는 껐다. 같은 시드의 디종 두 조건만 옆 차량 유무를 비교한다. 칼레는 초기 속도와 시드가 달라 독립 사례다. 회색 도로 폭은 시각화용이다.

주차는 별도의 기존 시험이다. 아래 명령은 연구용 격자와 현재 주차 시험 실행 파일을 사용한다.

~~~powershell
$yard = "apps/sim/out/yard-study"
New-Item -ItemType Directory -Path $yard
tests/build/yard_parking_test.exe --study research/yard_parking --modes park --yards budapest --trace-dir $yard --out "$yard/parking.csv"
& $python research/yard_parking/plot_reverse.py $yard
~~~

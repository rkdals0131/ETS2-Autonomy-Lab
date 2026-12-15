# sim_city에서 V3 관찰하기

처음에는 MinGW g++가 있는 PowerShell에서 apps/sim/viewer/build.ps1을 실행한다. Traffic.cmd의 기본 사례는 blocked이며 open, follow, stop도 지정할 수 있다. 프로젝트 루트에서 아래처럼 실행한다.

~~~powershell
$python = "apps/learn/.venv-cuda/Scripts/python.exe"
& $python apps/sim/python/closed_loop.py run --plan apps/sim/viewer/traffic.json --out apps/sim/out/batch1 --jobs 1
& $python apps/sim/python/closed_loop.py run --plan apps/sim/viewer/traffic.json --out apps/sim/out/view1 --jobs 1 --view gui --case open
& $python apps/sim/python/closed_loop.py run --plan apps/sim/viewer/traffic.json --out apps/sim/out/film1 --jobs 1 --view capture --case stop
~~~

기존 배치 실행기는 완료된 결과를 건너뛴다. 재실행하려면 새 출력 폴더를 선택한다. --view-speed 0은 GUI 대기를 없앤다. S는 현재 화면을 저장한다. 녹화에는 PATH 또는 로컬 SimulationTools의 ffmpeg.exe가 필요하다. 이 플랜의 요청 주기는 0.1초이고 영상도 초당 10장이다. 비상주 V3 워커에서 사용한다.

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

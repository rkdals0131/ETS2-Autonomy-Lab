# sim_city에서 V3 관찰하기

처음에는 MinGW g++가 있는 PowerShell에서 apps/sim/viewer/build.ps1을 실행한다. Traffic.cmd의 기본 사례는 blocked이며 open, follow, stop도 지정할 수 있다. 프로젝트 루트에서 아래처럼 실행한다.

~~~powershell
$python = "apps/learn/.venv-cuda/Scripts/python.exe"
& $python apps/sim/python/closed_loop.py run --plan apps/sim/viewer/traffic.json --out apps/sim/out/batch1 --jobs 1
& $python apps/sim/python/closed_loop.py run --plan apps/sim/viewer/traffic.json --out apps/sim/out/view1 --jobs 1 --view gui --case open
& $python apps/sim/python/closed_loop.py run --plan apps/sim/viewer/traffic.json --out apps/sim/out/film1 --jobs 1 --view capture --case stop
~~~

기존 배치 실행기는 완료된 결과를 건너뛴다. 재실행하려면 새 출력 폴더를 선택한다. --view-speed 0은 GUI 대기를 없앤다. S는 현재 화면을 저장한다. 녹화에는 PATH 또는 로컬 SimulationTools의 ffmpeg.exe가 필요하다. 이 플랜의 요청 주기는 0.1초이고 영상도 초당 10장이다. 비상주 V3 워커에서 사용한다.

traffic.json은 기존 v3-stage3/traffic-raw.json의 디종·칼레 네 사례와 r0_s3/best.pt를 사용한다. 교사 재채점과 장면 덤프는 껐다. 같은 시드의 디종 두 조건만 옆 차량 유무를 비교한다. 칼레는 초기 속도와 시드가 달라 독립 사례다. 회색 도로 폭은 시각화용이다.

주차는 별도의 기존 시험이다. 아래 명령은 연구용 격자와 현재 주차 시험 실행 파일을 사용한다.

~~~powershell
$yard = "apps/sim/out/yard-study"
New-Item -ItemType Directory -Path $yard
tests/build/yard_parking_test.exe --study research/yard_parking --modes park --yards budapest --trace-dir $yard --out "$yard/parking.csv"
& $python research/yard_parking/plot_reverse.py $yard
~~~

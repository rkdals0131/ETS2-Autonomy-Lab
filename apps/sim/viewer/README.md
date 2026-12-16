# 주행 시뮬레이션 관찰

시나리오는 [scenarios](../scenarios/)에 저장한다. 뷰어는 실행 중인 차량, 주변 교통과 계획 경로를 표시한다. 실제 게임은 실행하지 않는다.

## 준비

Windows에서 저장소 루트 기준으로 `pixi install --locked`를 실행하고 학습용 CUDA 가상환경과 [시뮬레이터 빌드](../README.md), 지도 제공 모듈, 계획에 지정한 지도와 모델을 준비한다. 그림은 Pixi 환경의 PySide6로 그린다. 기존 MinGW 빌드와 `figure.exe`는 더 이상 사용하지 않는다.

## 워크벤치에서 관찰

[검증 워크벤치](../../../tools/catalog/README.md)의 **시뮬레이션** 탭에서 계획 전체 또는 한 장면을 고른다. **모델 선택**으로 개발용 V3 체크포인트를 지정하거나 계획 기본 모델을 사용한다. **재생** 전에는 시뮬레이터와 GPU 워커를 시작하지 않는다. 검증 목록의 V3 항목에서 **시뮬레이터 열기**를 누르면 그 한 장면을 바로 재생한다.

- **일시정지** 후 **재생**으로 이어서 본다. 1×, 2×, 최대 속도는 실행 중에도 바꿀 수 있다. 최대 속도는 화면 표시를 위한 대기를 생략한다.
- **다음 장면**은 현재 주행을 중단하고 다음 조건으로 넘어간다. 건너뛴 주행은 `run_times.jsonl`에 `skipped`로 구분한다. 중간에 중지한 주행은 파일이 불완전할 수 있다.
- **PNG 저장**은 현재 화면을 해당 장면 폴더에 저장한다. 오른쪽이 자차 전방이고 위쪽이 왼쪽이다. 차로 중심선 위에 목표 경로, 실제 주행과 계획 궤적을 표시한다. 상단에는 현재 조향각과 속도, 차량이 보고한 방향지시등과 전방 신호 정보를 표시한다.
- 재생 완료 후 같은 정책 설정과 모델로 다시 재생하면 GPU 워커를 재사용한다. 묶음에서는 같은 설정의 다음 장면 하나만 별도 지도 제공 프로세스로 미리 준비한다. 추론은 한 워커가 순서대로 수행한다. **중지**, 실행 오류 또는 창 종료 시 해당 관찰의 프로세스를 모두 종료한다.

[city.py](city.py)가 정책 입력과 응답에서 화면에 필요한 좌표를 추출한다. 실시간 화면은 [공유 메모리](frames.py)의 최신 프레임만 읽는다. 녹화는 모든 프레임을 순서대로 파이프로 보낸다. 워크벤치와 CLI, 영상 모두 [같은 Qt 그리기 코드](canvas.py)를 사용한다.

## CLI에서 별도 창으로 연속 실행

~~~powershell
pixi run observe --plan apps/sim/scenarios/stage5_demo.json --view-model apps/learn/runs/v3-stage4-b/v3/r0_s4/best.pt
pixi run observe --plan apps/sim/scenarios/stage5_demo.json --view-model apps/learn/runs/v3-stage5/v3/r0_s5/best.pt
~~~

[다섯 장면](../scenarios/stage5_demo.json)은 디종의 옆 차로가 비어 있거나 막힌 상황(`open`, `blocked`), 칼레의 선행차 추종과 정지 차량 접근(`follow`, `stop`), 신호 교차로(`city`) 순으로 진행된다. 한 장면만 보려면 `--case city`처럼 지정한다. [기존 네 장면](../scenarios/traffic.json)은 시작 위치와 주변 차량 조건이 다를 수 있다. [정지 차량 접근 시험](../scenarios/stopped.json)은 규칙 기반 제어용이며 [city_batch 실행법](../../../tools/catalog/README.md)을 따른다.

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

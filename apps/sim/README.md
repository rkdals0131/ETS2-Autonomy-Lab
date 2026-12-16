# 경량 시뮬레이터

[실행 구조](../../docs/README.md) · [학습](../learn/README.md) · [비교 결과](../../docs/learning/56_interactive_policy.md)

- `ets2sim.dll`과 `python/ets2sim.py`는 합성 도로에서 같은 초기 교통의 행동 쌍을 빠르게 수집한다. 차량 상태와 반응을 바꿔 볼 수 있다. `ETS2SIM_DLL`로 다른 빌드를 선택할 수 있다.
- `sim_city.exe`는 설치된 지도에서 뽑은 차로·신호·GPS 경로와 반응형 AI를 쓴다. [제공기](../../bridge/map_lane_provider/README.md)와 실제 주행의 계획·제어 코드를 공유한다. 게임 프로세스, 렌더러와 센서 물리는 필요하지 않다.
- `mppi_world.dll`은 [MPPI의 장면 준비](../learn/mppi/README.md)를 수행한다. 시뮬레이터 바이너리와 Python의 장면·정책 버전을 맞춘다.

## 실행 환경

ETS2, ROS 2 Jazzy, 지도 제공기, 런처와 검증 워크벤치는 Windows에서 실행한다. 차량과 교통 시뮬레이션은 기존 C++ 코드를 사용하고 정책 학습과 추론은 PyTorch를 사용한다. GPU에서 여러 환경을 동시에 계산하는 기능도 Windows용 PyTorch를 기준으로 개발한다.

[개발 시나리오](scenarios/)에 초기 조건을 저장하고 [공통 실행기](python/closed_loop.py)에서 시뮬레이션을 진행한다. [뷰어](viewer/README.md)는 실행 중인 장면을 표시한다.

## 도시 주행의 차량과 가상 시간

[도시 플랜트](src/longitudinal.hpp)는 전진 주행에서 가속 페달, 브레이크, 리타더와 엔진 브레이크로 속도를 적분한다. [차량 실측](../../docs/vehicle/31_plant_parameters.md)의 공차 토크와 제동 표를 사용한다. 저속 클러치, 변속 문턱과 적재 시 제동력은 근사값이다. 고속도로 합성 실험의 가속도 상한과 저속 양보 후진은 별도 모델을 유지한다.

| sim_city 옵션 | 설정 |
|---|---|
| `--rig single` | 기본값. 태그축을 올린 싱글 트레일러, 공차 20,300 kg |
| `--rig single-lowered` | 태그축이 접지한 싱글 트레일러 |
| `--rig solo` | 단독 트랙터, 공차 11,967 kg |
| `--mass-kg` | 차량 전체 질량. 생략하거나 0이면 해당 구성의 공차 질량 |
| `--start-gear` | SDK 2~13단은 표시 1~12단에 해당한다. 기본값 0은 시작 속도에 따라 선택한다. |
| `--policy-latency-ms` | 추론 한 건의 가상 처리 시간. 기본값 0 |
| `--actuation-delay-ms` | 조향과 종방향 명령 전달 시간. 20 ms 제어 주기 단위로 올림하며 기본값은 0 |

실측 중앙값을 비교하려면 `closed_loop.py plan`의 `--policy-sim-args`에 `--direct-control --sample-every 0.1 --policy-latency-ms 48 --actuation-delay-ms 18 --no-driver-taps`를 전달한다. 5단 공회전 접근에는 `--rig solo --start-gear 5 --start-speed 5.33`을 추가한다.

[가상 시계](src/city/policy_clock.hpp)는 작업 중 들어온 장면 중에서 가장 최근 것만 보관한다. 추론을 시작할 수 있는 시각부터 지연을 계산하고 제어기는 원래 장면 시각부터 응답 나이를 계산한다. 실제 GPU 실행 시간은 처리량에만 영향을 준다. `metrics.json`의 `policy.age_ms`는 직접 제어가 적용된 프레임의 나이별 건수, `policy.dropped`는 대기 중 교체된 장면 수다. `episode.jsonl`의 `powertrain`은 SDK 기어, rpm, 적용 스로틀, 적용 브레이크, 리타더 단계, 엔진 브레이크, 경사각(rad) 순이다.

## 빌드와 시험

저장소 루트에서 실행한다. 첫 빌드에는 [pixi](../../docs/README.md)와 MSVC가 필요하다.

```powershell
pixi run cmake -S apps/sim -B apps/sim/build -G Ninja -DCMAKE_BUILD_TYPE=Release
pixi run cmake --build apps/sim/build
pixi run ctest --test-dir apps/sim/build --output-on-failure
pixi run apps/sim/build/sim_baseline.exe --seeds 1,2
```

경로 생성과 배치 주행에는 런처와 같은 `bridge/build/map_lane_provider/Release/net10.0/map_lane_provider.dll`을 쓴다. 이전 지도의 결과를 재현할 때는 같은 게임 자료와 당시의 `--provider`를 지정한다.

별도 빌드 폴더에 `-DETS2_SIM_ACC_AVX2=ON`을 주면 지원 CPU에서 ACC만 최적화한다. `-DETS2_SIM_TRAFFIC_INDEX=ON`은 수백 대가 있는 대형 지도에서만 효과를 확인했다. 두 설정의 기본값은 꺼짐이다.

## 동일 교통에서 판단 비교

궤적 추종 실험에서는 `--policy-sim-args`에 `--traj-yaw`를 추가할 수 있다. 시뮬레이터의 LCC가 계획 시각에 해당하는 위치와 방향각을 참조하고 전방 곡률을 궤적의 방향 변화와 이동 거리에서 구한다. 점마다 실제 방향각이 있어야 한다. 로컬 경로는 현재 자차 기준, 월드 경로는 지도 기준 라디안이다. 기존 차로 투영은 차로 유지·변경 상태에 계속 쓰인다. 옵션을 생략하면 이전 추종을 재현한다. 직접 제어와 게임 동작은 유지한다.

이 PC의 `out/maps-s42` 예시다. 새 지도가 필요하면 `pixi run python apps/sim/python/city_strips.py make --route <경로.json> --name <이름> --maps <폴더>`로 `*.strip.json`과 관련 파일을 만든다. 게임 설치 경로가 다르면 `--game`을 지정한다. GPU 계획에는 [CUDA 환경](../learn/README.md)을 준비한다.

```powershell
$loop = 'apps/sim/python/closed_loop.py'
$d = 'apps/sim/out/example'
pixi run python $loop plan --maps apps/sim/out/maps-s42 --strips s42-de-city-2500 --turns none --seeds 16000,27100 --seconds 60 --policies mppi --policy-sim-args "--direct-control --sample-every 0.1 --route-ahead 250 --lane-radius 150 --object-radius 120" --mppi-args="--samples 2048" --out "$d/plan.json"
pixi run python $loop run --plan "$d/plan.json" --out $d --jobs 1 --resident-mppi
pixi run python $loop summary --plan "$d/plan.json" --out $d --baseline mppi --route-root .
```

[통합 모델 v1](../learn/README.md#통합-모델-v1)을 비교하려면 루트에서 `$ck = 'apps/learn/runs/integrated-v1/fit/best.pt'`처럼 가중치를 지정하고 새 출력 폴더를 쓴다. 위 계획 명령의 `--policies mppi`를 `--dump --policies "mppi,tracking,learned=$ck,refined=$ck,rescored=$ck"`로 바꾼다. `mppi`와 `refined`는 직접 제어하고, 나머지는 자동으로 직접 제어 옵션을 빼고 궤적을 추종한다. 기존 세 구간을 그대로 비교할 때는 이 PC의 `apps/learn/runs/integrated-v1/complete.json`을 `run`과 `summary`의 `--plan`으로 지정한다. 해당 계획에는 로컬 가중치 경로가 들어 있다.

- 같은 입력을 비교하려면 `--from-plan`에 정책을 붙이기 전의 `city_batch.py` 계획을 주고 매번 별도 출력 경로를 쓴다. `run`은 기존 완료분을 건너뛴다. 위 60초 실행은 작동 확인용이다.
- 통신·정책 예외가 나면 실행은 실패로 종료하고 해당 회차의 `metrics.json`을 발행하지 않는다. 옛 결과에 `policy_error:`나 `provider_error:`가 있으면 기록을 보존하고 다른 출력 폴더에서 다시 실행한다. 주행 중 일어난 충돌·교착·경로 이탈은 실패 사례로 집계에 포함한다.
- 상주 실행은 같은 설정에서 Python·CUDA·모델 예열을 재사용한다. 실행 중 같은 위치의 가중치를 교체하지 않는다. 독립 실행은 `--resident-mppi`를 뺀다. GPU worker는 1개로 시작한다. 첫 호출을 포함한 풀이 시간, 가속 요청 총변동과 재계획 거리 비교에는 `plan --dump`가 필요하다. 장면을 저장하지 않은 경우 `summary.md`의 해당 항목은 비어 있다. 각 `policy.log`는 첫 호출과 이후 지연을 구분한다.
- `summary.json`에서 누락·종료 원인과 실제 GPS 진행을 먼저 본다. 대기 중 종료, 목표 외 정지와 접촉을 포함해 정책별로 비교한다. 지연·조작·저크·주변 제동과 합류·변경의 완료/시도를 함께 본다. 주행 시간은 공통 성공에서만 비교한다.
- 시뮬레이터의 잘못된 제동·정체와 교통 밀도는 실제 ETS2와 다를 수 있다. [비교 한계](../../docs/learning/56_interactive_policy.md)를 따라 희망 속도와 교통 반응을 고정한 결과끼리 비교한다.

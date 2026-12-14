# 데이터와 학습

[연구 설계](../../docs/learning/README.md) · [기존 결과](../../docs/learning/56_interactive_policy.md) · [시뮬레이터](../sim/README.md) · [MPPI](mppi/README.md)

여기서 직접 실행할 수 있는 것은 녹화 변환, 궤적 및 교통 반응 분석, 기존 전술·궤적 모델과 반사실 선택 학습이다. 통합 모델 v1은 궤적과 행동 가치를 함께 학습하고 시뮬레이터에서 실행한다. 주행과 파생 시드를 먼저 분리한다. 운전자가 개입한 미래, 당시 차가 실제로 선택한 미래 경로와 제어 입력을 추론 입력으로 사용하지 않는다.

## v3 Stage 1~2 실행

[결과와 판정](../../docs/learning/README.md) · 아래 명령은 `apps/learn`에서 새 실험을 시작할 때 사용한다. 기존 P0와 Step 0의 `teacher.json`, `teacher-r3`, `mppi` 및 뮌헨 1차 `teacher`의 장면 기록이 필요하다. 이전 계약의 데이터와 모델은 커밋 `1795072`에서 사용한다. 출력 경로는 `runs/v3-road-v2`다. 기존 학습 폴더를 덮어쓰지 않는다. 캐시와 주행은 기존 파일을 재사용하므로 입력이나 모델이 바뀌면 별도 실험 폴더에서 실행한다.

```powershell
$py = '.venv-cuda/Scripts/python.exe'
$env:OMP_NUM_THREADS = '1'
$env:OPENBLAS_NUM_THREADS = '1'
& $py -m traj.v3_road_eval runs/v3-road-v2 alignment
& $py -m unittest test_interaction test_traj.ScorerTest
& $py -m traj.v3_road_eval runs/v3-road-v2 p0
& $py -m traj.v3_road_eval runs/v3-road-v2/preflight/untrained.pt standalone
```

정합성, 누출·물리·CUDA Graph 테스트, P0 회귀와 단독 지연을 확인한 뒤 [교사 데이터 수집](#v3-무교통-교사-데이터-수집)을 실행한다. `corridor`는 후방 30 m부터 전방 260 m까지 1 m 간격이다. 열은 x, y, cos, sin, s, 폭, 좌우 경계, 좌우 차로 오프셋(없으면 0), 현재·좌·우 내비게이션 연결, 감속 여유 적용 상한, 관측 여부, 진행률 정규화용 원래 상한이다. `corridor_meta`는 관측 끝, 활성 정지선, 목적지, 자차 속도, 목적지 외 정지선 순이다. 선이 없는 경우 10,000 m로 표시한다. C7 리플레이와 Forecast는 기존 `P0_SHAPES`만 사용한다.

```powershell
& $py -m traj.v3_road_eval runs/v3-road-v2 corners
& $py -m traj.v3_road_data runs/v3-collection-v2/train runs/v3-road-v2/train
& $py -m traj.v3_road_data runs/v3-collection-v2/dev runs/v3-road-v2/dev
& $py -m traj.v3_road_train --round 0 --epochs 12
```

시뮬레이터 명령은 저장소 루트 기준이다. 각 명령이 정상 종료된 후 다음 명령을 실행한다.

```powershell
function Invoke-RoadDrive([string]$Name, [int]$Jobs, [switch]$Report) {
    Push-Location ../..
    try {
        $loop = 'apps/sim/python/closed_loop.py'
        $python = 'apps/learn/.venv-cuda/Scripts/python.exe'
        $out = 'apps/learn/runs/v3-road-v2'
        & $python $loop run --resident-mppi --jobs $Jobs --plan "$out/$Name.json" --out "$out/$Name"
        if ($LASTEXITCODE) { throw "Drive failed $Name" }
        if ($Report) {
            & $python $loop summary --plan "$out/$Name.json" --out "$out/$Name" --baseline v3 --route-root .
        }
    } finally { Pop-Location }
}
```

`--v3`는 CUDA가 필요하다. `--v3-hybrid`를 지정하면 물리 제약을 사용하고, `--v3-audit`는 결정 후 교사 점수와 실측 차체 이탈을 기록한다. `mppi.jsonl.gz`의 `inference_ms`는 입력 변환부터 선택 궤적과 제어열 반환 준비까지다. `solve_ms`에는 사후 채점도 들어간다. 각 라운드에서 Dev-Val로 체크포인트를 선택한 다음에만 12/13 회귀를 평가한다.

```powershell
$selected = 0
& $py -m traj.v3_road_runs eval $selected
& $py -m traj.v3_road_eval "runs/v3-road-v2/r$selected" diagnose
& $py -m traj.v3_road_eval "runs/v3-road-v2/r$selected" regression
& $py -m traj.v3_road_eval "runs/v3-road-v2/r$selected/best.pt" standalone
Invoke-RoadDrive "r$selected/raw" 5 -Report
Invoke-RoadDrive "r$selected/hybrid" 5 -Report
Invoke-RoadDrive "r$selected/munich-fixed" 1 -Report
```

DAgger는 R0의 전체 RAW 재생 합법률 90% 이상, 구간 이탈 해소, 4초 minADE 1.72 m 이하를 확인한 다음에만 직전 모델의 RAW 주행으로 시작한다. 매 라운드 평가 후 Dev-Val이 악화되면 승격하지 않는다.

```powershell
$n = 1
& $py -m traj.v3_road_runs visits $n
Invoke-RoadDrive "visited$n" 4
& $py -m traj.v3_road_data "runs/v3-road-v2/visited$n" "runs/v3-road-v2/dagger$n"
& $py -m traj.v3_road_train --round $n --epochs 4
```

## v3 Step P0 실행

`apps/learn`에서 실행한다. 기존 `runs/interaction-v1/game`의 C7 녹화와 `paired-input`의 TrafficNet 표본을 수신 시각과 차량 슬롯으로 결합한다. 이 캐시에는 `arrival`이 필요하다. 캐시를 새로 만들 때는 아래 장면 Transformer 절의 `traj.interaction_data` 출력을 `paired-input`에 둔다. 대조 모델은 `scene-linked-0`부터 `scene-linked-2`까지다.

```powershell
$py = '.venv-cuda/Scripts/python.exe'
$env:OMP_NUM_THREADS = '1'
& $py -m traj.v3_recordings --jobs 3
& $py -m traj.v3_train --epochs 16
& $py -m traj.v3_eval val
& $py -m traj.v3_eval dev
$sample = (Get-ChildItem 'runs/v3-p0/val/*.npz').FullName
& $py -m traj.v3_bench --steps 600 --checkpoint runs/v3-p0/fit/best.pt --sample $sample
```

기존 학습 결과를 보존하려면 `v3_train`과 `v3_eval`에 같은 새 `--run` 경로를 지정하고 벤치마크의 체크포인트 경로도 맞춘다. 검증 손실로 체크포인트를 확정한 뒤에만 평가 전용 녹화를 변환하고 아래 두 명령을 실행한다.

```powershell
& $py -m traj.v3_recordings --regression
& $py -m traj.v3_eval regression
```

`traj.v3_obs.observe(raw, previous, plan)`은 관측 사전과 차량 ID 목록을 반환한다. `previous`는 과거 장면, `plan`은 직전 장면과 그때 선택한 궤적의 쌍이다. 없는 채널은 유효 마스크로 구분한다. `poses` 순서는 자차, 차체 4개, 주변차 32대, 차로 96개, 신호 24개다. `signal_type`으로 신호·표지·충돌점·목적지를 구분한다. 차로 연결은 원자료의 `on_route`를 사용한다. C7에서는 추종 중인 차로만 표시하므로 전체 네비게이션 경로의 연결 정보를 복원할 수 없다.

`traj.v3.V3().load_p0(checkpoint)`는 A와 C의 모든 가중치를 동일한 이름과 형태로 읽는다. B와 D는 초기값 상태다. P0에서 관측한 자차 미래는 C 단독 예측의 조건으로만 사용한다. 전체 모델은 B가 생성한 후보를 C에 넣는다. 배포 경로는 관련 차량 12대를 고르고 P0는 평가 표본을 빠뜨리지 않도록 같은 장면 인코딩에서 TrafficNet의 주변차 31개 슬롯을 한꺼번에 질의한다.

## v3 무교통 교사 데이터 수집

저장소 루트에서 `sim_city`를 다시 빌드하고 실행한다. 계획 생성기는 허용된 스트립의 파일만 직접 연다. 24개 Train 스트립과 5개 Dev-Val 스트립은 서로 다른 폴더에 저장한다. 이 명령은 학습을 실행하지 않는다.

```powershell
pixi run cmake --build apps/sim/build --target sim_city
$py = 'apps/learn/.venv-cuda/Scripts/python.exe'
$env:PYTHONPATH = (Resolve-Path apps/learn).Path
$env:OMP_NUM_THREADS = '1'
$out = 'apps/learn/runs/v3-collection-v2'
foreach ($role in 'train','dev') {
    & $py -m traj.v3_collect $role --output $out
    if ($LASTEXITCODE) { break }
    & $py apps/sim/python/closed_loop.py run --resident-mppi --jobs 5 --plan "$out/$role.json" --out "$out/$role"
    if ($LASTEXITCODE) { break }
    & $py -m traj.v3_collect $role --output $out --report
    if ($LASTEXITCODE) { break }
}
```

각 주행의 `grid-*.npz`에는 최대 64장면을 담는다. 장면 `i`의 입력은 `v3_obs.SHAPES`의 키로 읽고, 가변 길이 후보는 `offsets[i]:offsets[i+1]` 범위에서 읽는다. `winner`, `anchor_best[16]`, `diverse[3,8]`는 그 범위 안에서의 상대 인덱스다. 값이 −1인 칸은 결측이므로 인덱싱 전에 제외한다.

- `paths[80,4]`는 전개된 x, y, yaw, 속도이고 `controls[80,2]`는 전륜 각속도와 종가속 요청이다. 모든 후보에 `safety[4]`, `quality[4]`, `total_score`를 저장한다.
- `mode`는 최초 4초 평균 가속 요청의 다섯 구간과 4초 시점에 가장 가까운 현재·좌·우 차로를 조합한다. 종단 속도가 0.1 m/s 미만이면 정지 모드를 쓴다. `anchor_best`는 해당 모드에서 양의 점수가 가장 높은 후보이고 `winner`는 동결 교사가 실제 선택한 후보다. 전부 0점인 경우에도 점수와 선택 결과를 보존한다.
- `group`은 안전 네 항목의 최솟값으로 구분한다. 1이면 안전, 0.2 초과 1 미만이면 경계, 0.2 이하면 명백한 위반으로 분류한다. `diverse`는 각 집단에서 총점 순으로 최대 8개를 균등한 순위 간격으로 뽑는다. 이는 저장·표본 추출 기준이며 교사 점수에는 영향이 없다.
- `flags` 순서는 신호, 곡률, 교차로, 목적지, B더블, 목적지 200 m 이내다. `--report`가 해당 분할의 파일을 읽고 교사 호출과의 대응, NaN·Inf, 교통 유무, 분포와 용량을 `<role>-stats.json`에 집계한다.

## v3 Step 0 실행

[설계 계약](../../docs/learning/58_v3_unified_spec.md) · [검증 결과](../../docs/learning/README.md)

저장소 루트에서 [시뮬레이터](../sim/README.md)를 다시 빌드한 뒤 실행한다. 아래는 Dev-Val 디종 한 경로의 예다. 같은 조건으로 칼레, 에르푸르트, 뮌헨, 카셀을 실행하려면 지도 폴더와 스트립을 각각 `maps-s47/s47-sd-calais`, `maps-s56/s56-erfurt`, `maps-s57/s57-munchen`, `maps-s63/s63-kassel`에 맞추고 새 출력 폴더를 사용한다.

```powershell
$py = 'apps/learn/.venv-cuda/Scripts/python.exe'
$loop = 'apps/sim/python/closed_loop.py'
$out = 'apps/learn/runs/v3-step0/dijon'
& $py $loop plan --maps apps/sim/out/maps-s42 --strips s42-sd-dijon --seeds 451000 --turns none --auto-share 1 --seconds 420 --common-args='--set-speed 90 --max-standing-s 120 --sample-every 0.1 --no-traffic --direct-control' --policies mppi,v3-teacher --mppi-args='--samples 2048' --dump --out "$out/plan.json"
& $py $loop run --plan "$out/plan.json" --out $out --jobs 1 --resident-mppi
& $py $loop summary --out $out --baseline mppi --route-root .
```

`mppi`는 직접 제어하고 `v3-teacher`는 `--traj-yaw`로 추종한다. 교사는 MPPI 해 1개, 차로별 속도 상한 추종과 가감속·정지 격자, 무작위 변형 8개를 같은 식으로 채점한다. 10 Hz로 전개하고 차체와 주변차의 점유는 0.5초 간격으로 비교한다. 미관측 꼬리에서 남은 거리로 정지할 수 없는 후보는 도로 점수가 0이다. 전 후보가 0점이면 총 이동거리가 가장 짧은 후보를 실행한다. 이 경우도 `mppi.jsonl.gz`에 0점으로 남긴다.

활성 정지표지판과 목적지 정지선은 기존 정지 판단에서 가져온다. 신호 점수는 잔여 시간을 가린다. 직전 계획과의 오차는 현재 좌표계에서 같은 시각의 위치 간 거리로 계산하고 처음 2초의 평균을 쓴다. 교통이 있으면 기존 차로 기반 예측으로 점유를 비교한다. 반사실 분기 자료가 없을 때 양보 점수는 후보마다 동일하게 1로 두며 이를 유발 감속의 학습 정답으로 사용하지 않는다. ACC 비상은 실행 후 기록으로만 확인할 수 있다.

### 더미 GPU 벤치마크

다른 실험 프로세스를 종료하고 ETS2 도심 주행 중 다음 명령을 실행한다. 더미 모델은 게임에 명령을 보내지 않는다.

```powershell
Push-Location apps/learn
try { .venv-cuda/Scripts/python.exe -m traj.v3_bench --steps 600 }
finally { Pop-Location }
```

배치 1, FP16, CUDA Graph로 예열한 뒤 10 Hz로 호출한다. 합성 입력의 CPU→GPU 복사부터 상대좌표 어텐션, 16개 후보의 B더블 물리 전개, 차량 12대의 3개 미래 모드, 후보 선택, CPU로의 궤적·제어 복사까지 잰다. 조향·가속 노트 보간과 차체 중심 간격으로 계산량을 근사한다. 실제 장면 구성, 완전한 박스 판정, ROS 통신과 제어기 지연은 빠져 있어 배포 종단 지연을 확정할 수 없다. `device_delta_mib`는 GPU 0의 실행 전 대비 표본 최대 점유 변화로 게임 자체의 변동도 포함한다. PyTorch의 할당·예약 피크는 별도다.

## 환경

루트에서 Python 3.13으로 설치한다. 기존 가상 환경과 로컬 가중치가 있다면 그대로 쓴다. CUDA 환경은 런처와 재생에도 사용한다.

```powershell
py -3.13 -m venv apps/learn/.venv-cuda
apps/learn/.venv-cuda/Scripts/python.exe -m pip install -r apps/learn/requirements-cuda.txt --extra-index-url https://download.pytorch.org/whl/cu132
```

CPU만 쓰는 PC에서는 `requirements.txt`와 PyTorch의 CPU 인덱스를 사용한다. 다음 명령들은 `apps/learn`에서 실행한다.

## 녹화와 반응

```powershell
$py = '.venv-cuda/Scripts/python.exe'
& $py -m bev.bag_scene ../../bridge/recordings/20261207-021022-6a40681f ../../bridge/recordings/20261213-014145-c8320b7b --out runs/regression --jobs 2
& $py -m unittest -v bev.test_bag_facts
& $py -m traj.vehicle_response --help
& $py -m traj.response --help
```

`bev.bag_scene`은 `bag/*.mcap`에서 [장면](../../docs/learning/42_trajectory_yard_sample_contracts.md)을 추출한다. 위 두 기록은 `runs/regression`에서 회귀 전용으로 관리한다. 게임 기록을 다시 변환할 때 기존 데이터셋을 보존하려면 새 `--out`을 지정한다. `converter_version` 7부터는 관측 시각과 일시정지 처리가 달라졌으므로 이전 텐서·격자 캐시를 섞지 않는다. `traj.vehicle_response`는 실제 명령과 자차 응답을, `traj.response`는 선행차 관측이 뒤차 예측에 미치는 영향을 본다. `traj.scene`과 `traj.scorer`에서 현재 관측과 사후 채점용 미래를 구분한다.

### 장면 Transformer와 교통 반응 비교

[장면 예측기](traj/interaction.py)는 현재와 과거 1초에서 차량별 0.5~4초 뒤 위치·속도를 예측한다. 학습에 사용할 입력 목록은 [OBS](traj/interaction_data.py)다. 현재 조향각과 방향지시등은 관측에 포함한다. 연결 차체마다 중심 위치·방향·관절각·치수를 별도 입력(`bodies`)으로 만들고 같은 가중치로 인코딩한다. 이 배열이 없는 이전 캐시는 C7 녹화에서 다시 만든다. 미래의 운전자 조작, 정답, 뒤차 선별 정보와 재생용 트럭 속도는 신경망에 전달하지 않는다. 자차 외 31개 객체, 차로·신호 48개를 담는다. 예측 대상 차량을 기준으로 가까운 도로와 차량을 각각 최대 12개씩 번갈아 참조한다. `--independent`는 각 차량의 이력과 현재 상태만 참조하는 대조군이다.

`apps/learn`에서 실행한다. `$d`에는 새 출력 폴더를 쓴다. 아래는 이 PC의 녹화 목록이다. 같은 배송에 속하는 파일을 한 그룹에 둔다. 10일 밤과 11일은 같은 배송이고 13일은 회귀 전용이다.

```powershell
$py = '.venv-cuda/Scripts/python.exe'
$d = 'runs/interaction-example'
$bags = Get-ChildItem ../../bridge/recordings -Directory | Where-Object Name -Match '^202612(07-(145353|161436|213520)|08-|09-|10-|11-)'
& $py -m bev.bag_scene @($bags.FullName) --jobs 3 --out "$d/game"
$drives = @(Get-ChildItem "$d/game" -Directory | Select-Object -ExpandProperty FullName)
& $py -m traj.interaction_data @drives runs/regression/20261213-014145-c8320b7b --out "$d/linked" --jobs 3
$sets = Get-ChildItem "$d/linked" -Filter '*.npz'
$train = @($sets | Where-Object Name -Match '^2026120[89]-' | Sort-Object Name | Select-Object -ExpandProperty FullName)
$val = ($sets | Where-Object Name -Like '20261210-023651-*').FullName
$test = @($sets | Where-Object Name -Match '^202612(07-|10-235039|11-|13-)' | Sort-Object Name | Select-Object -ExpandProperty FullName)
foreach ($seed in 0,1,2) {
    $scene = "$d/scene-linked-$seed"
    $own = "$d/own-linked-$seed"
    & $py -m traj.train_interaction fit --train @train --val $val --seed $seed --run $scene
    & $py -m traj.train_interaction fit --train @train --val $val --seed $seed --run $own --independent
    & $py -m traj.train_interaction eval @test --run $scene --independent $own --out "$d/eval-linked-$seed"
}
```

각 주행 JSON의 `all`은 해당 시각까지 추적한 차량, `truck_leads`는 관측 시점에 트럭이 앞차인 경우다. `continuous`는 2초 동안 같은 뒤차가 유지되고 제한속도를 아는 경우다. 이 집단의 `idm_recorded_leader`에만 관측 이후의 트럭 속도를 준다. [실험 결과](../../docs/learning/56_interactive_policy.md)에는 해당 조건의 한계도 기록했다.

### 트럭 속도 계획에 따른 뒤차 반응

위 명령으로 만든 캐시와 시드 0의 장면 모델을 쓴다. `driven`과 `arrival`이 없는 캐시는 `traj.interaction_data`부터 새 폴더에 다시 만든다. 과거 모델을 재사용해도 학습·검증 녹화 이름은 체크포인트에서 읽는다. 데이터 폴더에는 위 14개 녹화만 둔다. 나머지 녹화를 모두 평가에 쓰기 때문이다.

```powershell
$plans = @(Get-ChildItem ../../bridge/recordings -Directory | Where-Object Name -Match '^202612(10-235039|11-|13-)' | Select-Object -ExpandProperty FullName)
& $py -m traj.plan_response --data "$d/linked" --encoder "$d/scene-linked-0" --out "$d/issued" --plans @plans
```

[학습 코드](traj/plan_response.py)는 녹화에서 뽑은 관측을 같은 초기 상태로 두고 두 가지 연속값 가속 명령열을 전개한다. 결과 폴더에 녹화별 장면·차량 인덱스, 명령열과 실제 전개 속도, 뒤차 속도와 최소 간격(`.npz`), 조건·초기값별 모델(`.pt`), 녹화별 `metrics.json`을 쓴다. `--plans`를 생략하면 주행 당시 계획과의 비교만 빠진다. `game_mae`는 실제로 실현된 자차 속도를 제공하는 사후 진단이고 `issued_mae`는 당시 도착한 MPPI 계획이 있는 구간에서 측정한다. 같은 구간의 사후 진단은 `realized_mae`다. `effect_mae`는 모의 행동 쌍의 뒤차 속도 차이에 대한 오차다. [결과 해석](../../docs/learning/56_interactive_policy.md#자차-계획에-따른-뒤차-반응)을 참고한다.

### 차량별 예측과 점유 평가

`bev.train_agents`는 과거 자차·객체와 차로 토큰에서 차량별 미래 궤적과 확률을 낸다. 평가 때만 그 결과를 격자로 옮긴다. `bev.cache <주행 폴더>`로 정답 격자를 만들고 `bev.train_agents tensorize` → `train --val <검증 주행> --run <폴더>` → `baselines` → `eval` → `report` 순서로 실행한다. 공통으로 `--root`에 주행 폴더들의 상위 경로, `--tensors`에 해당 자료의 전용 폴더를 지정한다. `train` 이후에는 같은 `--run`을 사용한다. 기준선은 등속, 차로를 따른 외삽, 현재 점유 유지다. 학습·검증 양쪽에 예측할 주변 차량의 유효 미래가 있어야 한다. 검증 주행은 모델 선택에 쓰므로 일반화 평가에서 분리한다. 모델 비교에는 거리 오차, 점유와 차량별 지표를 함께 쓴다.

이 PC에서 `runs/bev/agents/k6r/best.pt`와 대응하는 동적 배치 파일은 `onnx-parity/k6r.onnx`다. 상위의 `k6r.onnx`는 배치 1 전용이다. 13일 회귀 자료 18장면(유효 객체 339개)에서 CPU로 대조한 PyTorch와 동적 배치 ONNX의 최대 궤적 좌표 차이는 0.046 mm였다. 두 실행 방식의 수치 일치만 확인한 결과다. 이 예측 모델에는 자차가 선택할 미래 행동이 들어가지 않는다. 0.5 m 점유 격자를 직접 예측하던 모델과 재현 방법은 `8c7553e`에 남겨 뒀다.

## 통합 모델 v2 첫 실험

`apps/learn`에서 아래 v1 예시와 동일한 17개 원본 주행을 고른다. 여기서는 기존 분할의 파일명만 재사용한다. v1 가중치와 검색 정답은 가져오지 않는다. [구조와 결과](../../docs/learning/56_interactive_policy.md#v2-첫-실험)

```powershell
$py = '.venv-cuda/Scripts/python.exe'
$d = 'runs/integrated-v2-replay'
$f = 'runs/interaction-v1/scene-linked-0/following.pt'
$val = @('s57-munchen-own-l0-auto-s510000__mppi','s56-erfurt-own-l0-auto-s470000__mppi')
$names = (Get-ChildItem runs/integrated-v1/search -Filter *.npz).BaseName
$episodes = @(Get-ChildItem runs/decision/cities,runs/decision/route-reg,runs/decision/transfer,runs/decision/common-base -Directory |
    Where-Object { $_.Name -in $names } | Select-Object -ExpandProperty FullName)
& $py -m traj.v2_data @episodes --follower $f --out "$d/pilot" --jobs 4
& $py -m traj.v2_train --data "$d/pilot" --out "$d/fit" --val @val
& $py -m traj.v2_eval --model "$d/fit/best.pt" --follower $f "runs/decision/cities/$($val[1])" "runs/decision/transfer/$($val[0])"
```

원래 결과는 `runs/integrated-v2`에 있다. 루트에서 [시뮬레이터](../sim/README.md#동일-교통에서-판단-비교)의 계획 명령에 `--policies v2=apps/learn/runs/integrated-v2/fit/best.pt`를 쓴다. 10 Hz 원본 장면과 동일한 주기를 사용한다. 기존 3개 구간은 `apps/learn/runs/integrated-v2/complete.json`을 `--plan`으로 지정하고 새 폴더에서 실행한다.

## 빈 도로 교사와 v2 학습

교통을 제거한 MPPI 직접 제어 기록에서 1초마다 24개 연속 계획을 전개한다. 전방 제한을 경로 토큰에 넣고, [도로 제약](traj/road_teacher.py)을 통과한 후보만 모방과 순위의 정답으로 쓴다. 기존 교통 실험의 데이터와 분리한다. [결과와 한계](../../docs/learning/56_interactive_policy.md#빈-도로-교사와-선택-실험)

실험 원본은 이 PC의 `apps/learn/runs/integrated-v2/road-teachers`다. 네 경로와 시드는 기존 `empty/plan.json`을 사용했다. 각 경로에 `mppi`와 `tracking`을 각각 배정하고 전자에만 `--direct-control`을 붙였다. 두 정책 모두 `--no-traffic`, 주입 없음, 10 Hz, MPPI 2,048개 표본, `dump=true`다. 루트에서 `apps/sim/python/closed_loop.py run`에 `--plan apps/learn/runs/integrated-v2/road-teachers/plan.json --resident-mppi --jobs 1`과 새 `--out`을 지정하면 다시 수집할 수 있다.

아래는 `apps/learn`에서 기존 원본을 사용한다. 최초 실행은 MPPI의 GPU 사용과 겹쳐 CPU로 학습했다. 기본 학습 장치는 CUDA를 우선한다.

```powershell
$py = '.venv-cuda/Scripts/python.exe'
$d = 'runs/integrated-v2'
$source = "$d/road-teachers"
$out = "$d/road-replay"
$val = 's42-drive2-exit-142000__mppi'
$episodes = @(Get-ChildItem $source -Directory -Filter '*__mppi' | Select-Object -ExpandProperty FullName)
& $py -m traj.v2_data --empty-road --jobs 2 --out "$out/data" @episodes
& $py -m traj.v2_train --empty-road --data "$out/data" --val $val --out "$out/fit"
& $py -m traj.v2_eval --empty-road --model "$out/fit/best.pt" "$source/s42-sd-koln-141000__mppi" "$source/$val"
```

최초 실행은 `road-data`, `road-fit1/best.pt`를 사용했다. 폐루프는 `road-closed/plan.json`과 `road-filtered/plan.json`에서 같은 v2 체크포인트를 가리킨다. 후자는 `mppi_args`에 `--empty-road-filter`만 더했다. 두 계획을 각각 별도 출력 폴더에 `--resident-mppi --jobs 2`로 실행한다. 이 옵션은 무교통 선택 실험 전용이다. 통과 후보가 없을 때 원래 선택을 실행하며 `mppi.jsonl.gz`의 `eligible`에 0을 기록한다. 게임용 대체 제어는 제공하지 않는다.

### 방문 상태 교정 학습

`sim_city`를 다시 빌드하고 시뮬레이터 인자에 [`--traj-yaw`](../sim/README.md#동일-교통에서-판단-비교)를 넣는다. `road-fit1/best.pt`로 학습에 썼던 쾰른·시내·회전교차로만 무교통, 10 Hz, `dump=true`로 주행했다. 선택 필터는 끈다. 아래 명령은 `apps/learn`에서 그 기록에 교사를 다시 적용한다. 원본과 다른 폴더를 출력으로 쓴다.

```powershell
$py = '.venv-cuda/Scripts/python.exe'
$d = 'runs/integrated-v2'
$runs = @(Get-ChildItem "$d/yaw-visited" -Directory -Filter '*__v2' | Select-Object -ExpandProperty FullName)
& $py -m traj.v2_data --empty-road --relabel "$d/road-fit1/best.pt" --out "$d/replay-visits" @runs
& $py -m traj.v2_train --empty-road --data "$d/road-data" --visits "$d/replay-visits" --batch 106 --out "$d/replay-fit" --val s42-drive2-exit-142000__mppi
& $py -m traj.v2_eval --empty-road --model "$d/replay-fit/best.pt" "$d/road-teachers/s42-drive2-exit-142000__mppi"
```

`--relabel`에는 해당 주행을 생성한 가중치를 지정한다. 1초마다 현재 관측에서 MPPI를 다시 풀고 그 주위의 연속 탐색 18개와 학생 후보 6개를 같은 조건으로 전개한다. 미래 관측 없이 점수를 매길 수 있어 주행 마지막 8초도 포함한다. 이 경로는 교통이 있을 때 사용할 수 없다. `--visits`는 학습 주행과 같은 원본 이름(`__` 앞부분)만 받는다.

이 PC의 교정 데이터와 모델은 `dagger1-visits`, `dagger1-fit`에 있다. `yaw-tracking`, `yaw-visited`와 `holdout-{mppi,original,dagger1}`의 각 `plan.json`으로 재현한다. 사후 비교 `replay-dagger1-filter`는 교정 모델의 `mppi_args`에 `--empty-road-filter`를 추가했다. `closed_loop.py run`에서 학습 모델은 두 슬롯, MPPI는 한 슬롯, 모두 `--resident-mppi`를 사용했다. 다른 PC에서는 계획의 모델 경로를 바꾼다.

### 무교통 후보 선택 분리

앞 교정 학습 명령에 `--rank-feasible`을 더하고 새 출력 폴더를 지정한다. 이 실험은 `dagger1-visits`를 그대로 썼다. 기존 학습은 통과 후보에만 정답 확률을 주면서 **모든 후보**와 점수를 비교한다. 이 옵션은 순위 손실에서 탈락 후보와의 비교도 제외한다. 제안 모방과 결과 예측은 유지한다. 새 체크포인트는 추론에서 무교통 필터를 자동으로 켠다. 전부 탈락하면 실험용 원점수 선택이 남으며 이 경우 순위에 학습 근거가 없다.

```powershell
& $py -m traj.v2_train --empty-road --rank-feasible --data "$d/road-data" --visits "$d/dagger1-visits" --batch 106 --out "$d/feasible-fit" --val s42-drive2-exit-142000__mppi
foreach ($fit in "dagger1-fit","feasible-fit") {
  & $py -m traj.v2_eval --fixed-search --model "$d/$fit/best.pt" "$d/road-data/s42-drive2-exit-142000__mppi.npz"
}
```

`--fixed-search`는 저장된 동일 후보 중 두 개 이상이 통과한 장면에서 교사 최고점과 선택 점수의 차이를 비교한다. `--empty-road` 재생은 각 모델이 직접 생성한 후보의 필터 전 선택을 측정한다. 실제 필터를 거친 폐루프는 `replay-dagger1-filter`와 `replay-feasible`의 계획으로 비교한다.

### 신호 정지선과 직전 계획 비교

신호선은 앞범퍼가 선 앞에서 선에 도달할 때 통과로 센다. 선에 서 있는 동안 새 통과를 세지 않는다. 현재 신호에 대한 정지 의무와 정지 목표 여유를 구분한다. 시뮬레이터는 통과 당시 적색이면 위반으로 집계한다. 계획기는 관측한 신호를 바탕으로 미래의 통과를 예상한다. v2에서는 잔여 시간을 가리므로 적색이 바뀌면 새 관측에서 다시 계획한다.

기존 `road-data`와 `dagger1-visits`의 후보를 고정한 비교에는 `signal-road-data`, `signal-dagger1-visits`를 썼다. 원본 주행별 `policy_scenes.jsonl.gz`의 `scene.t`를 저장한 `t`와 맞추고, 같은 `paths`에 새 `scorer.costs`를 적용해 `outcome[..., 1]`과 `road_teacher.eligible`을 다시 계산했다. 이전 정답과 섞지 않는다. 새 자료를 만들 때는 현재 버전의 `traj.v2_data`를 사용한다.

```powershell
& $py -m traj.v2_train --empty-road --rank-feasible --data "$d/signal-road-data" --visits "$d/signal-dagger1-visits" --batch 106 --out "$d/signal-fit" --val s42-drive2-exit-142000__mppi
& $py -m traj.v2_eval --fixed-search --model "$d/signal-fit/best.pt" "$d/signal-road-data/s42-drive2-exit-142000__mppi.npz"
```

무교통 폐루프에서 `signal-fit-fresh`와 `signal-fit-carry`의 계획은 같은 체크포인트를 사용한다. 후자만 `mppi_args`에 `--carry-plan`을 추가한다. 직전 선택의 횡방향 목표와 가속도 요청을 최초 선택 이후 경과 시간만큼 보간하고 끝에서는 마지막 값을 유지한다. 현재 경로·차량 상태에서 다시 전개해 새 후보와 같은 제약과 점수로 비교한다. 이전 궤적의 세계 좌표가 유지되지는 않는다. `mppi.jsonl.gz`의 `continued`가 재선택 여부다. 최초 계획의 8초가 끝나거나 전체 탈락하거나 에피소드가 바뀌면 이어가지 않는다.

### 직전 계획을 조건으로 한 선택

후보 생성과 장면 인코더는 `signal-fit`으로 고정한다. `--plan-runs`에는 NPZ의 원본 주행 폴더들을 담은 상위 경로를 준다. 각 장면에서 직전에 공개한 계획을 읽어 같은 미래 구간의 평균 가속도와 현재 속도 추종 오차를 계산한다. 1초 간격으로 저장한 학습 행의 바로 전 행을 쓰면 실행 중인 10 Hz 입력과 달라진다.

```powershell
& $py -m traj.v2_train --empty-road --rank-feasible --data "$d/signal-road-data" --visits "$d/signal-dagger1-visits" --batch 106 --out "$d/temporal-fit" --val s42-drive2-exit-142000__mppi --temporal-from "$d/signal-fit/best.pt" --plan-runs "$d/road-teachers" "$d/yaw-visited"
& $py -m traj.v2_eval --fixed-search --plan-runs "$d/road-teachers" --model "$d/temporal-fit/best.pt" "$d/signal-road-data/s42-drive2-exit-142000__mppi.npz"
```

폐루프는 `signal-fit-fresh`와 같은 무교통 조건이다. `temporal-fresh`는 `temporal-fit/best.pt`의 학습한 보정을 쓰고, `explicit-fresh`는 기존 `signal-fit/best.pt`에 `--transition-cost`를 켜서 같은 비용을 점수에서 직접 뺀다. 세 조건 모두 매번 새 후보 6개를 평가한다. 이전 후보를 추가하는 `--carry-plan` 실험과 구분한다.

### 동일 상태에서 두 후보 실행

`yaw-visited`의 무교통 주행 기록을 사용한다. 시작부터 기록된 10 Hz 응답을 재생하고 분기 시점의 장면이 일치하면 새 계획을 한 번 전달한다. 같은 추종기와 ACC로 2초 동안 유지한다. `signal-fit` 필터를 통과한 최고점 후보와 2초 뒤 예상 위치가 이 후보에서 가장 먼 후보를 비교한다. 시점은 0.2초부터 8초 간격으로 찾고 비교할 후보가 없으면 1초 뒤 다시 찾는다.

```powershell
foreach ($set in 'branch-fit-data','branch-emergency-fit') {
  $extra = @()
  if ($set -eq 'branch-emergency-fit') { $extra += '--before-emergency' }
  & $py -m traj.branches --source "$d/yaw-visited" --model "$d/signal-fit/best.pt" --out "$d/$set" @extra
  & $py ../sim/python/closed_loop.py run --plan "$d/$set/plan.json" --out "$d/$set" --jobs 3
}
& $py -m traj.branch_value --data "$d/branch-fit-data" "$d/branch-emergency-fit" --out "$d/branch-joint/best.pt"
```

출력 폴더와 체크포인트는 새 경로를 지정한다. 계획에는 이 PC의 절대 경로가 들어간다. 수집부터 학습까지 원본 체크포인트를 유지한다. `--before-emergency`는 기록된 비상 시작 2초 전만 분기한다. 미래 정보는 시점 선정에만 쓴다. 조기 도착으로 길이가 짧은 쌍은 양쪽 모두 제외한다. `--out`을 생략하면 실행 결과만 집계한다.

회귀용 `branch-emergency-reg`는 원본 주행을 `signal-fit-fresh`로 바꿔 비상 직전만 수집했다. 학습에 넣지 않는다. 전체 폐루프 `branch-fresh`는 `signal-fit-fresh` 계획에서 모델만 `branch-joint/best.pt`로 바꾸고 `--resident-mppi --jobs 2`로 주행한다. [결과와 한계](../../docs/learning/56_interactive_policy.md#두-후보의-실행-결과로-선택-학습)를 참고한다.

같은 네 시점에서 첫 선택만 바꾸는 대조군은 다음과 같다. `--seconds`의 기본 2초는 비상 시점에서 얼마나 거슬러 올라가는지와 후보 위치를 비교하는 시점을 정한다. `--replan-for 4`는 분기부터 4초를 기록하며 두 번째 호출부터 원래 정책을 복원한다. 두 분기는 서로 달라진 관측을 각자 받는다.

```powershell
& $py -m traj.branches --source "$d/signal-fit-fresh" --model "$d/signal-fit/best.pt" --out "$d/branch-replan-reg" --before-emergency --replan-for 4
& $py ../sim/python/closed_loop.py run --plan "$d/branch-replan-reg/plan.json" --out "$d/branch-replan-reg" --jobs 4
& $py -m traj.branch_value --data "$d/branch-replan-reg"
```

### 학습 순서 비교

같은 무교통 데이터와 초기값에서 학습 순서만 바꾼다. 위의 `signal-road-data`와 `signal-dagger1-visits`가 필요하다. 결과는 새 경로에 저장한다. `--order`를 생략하면 기존의 매 epoch 독립 셔플을 유지한다.

```powershell
$d = 'runs/integrated-v2'
$held = 's42-drive2-exit-142000__mppi'
foreach ($seed in 0,1,2) {
  foreach ($order in 'mixed','road-first') {
    $out = "$d/order-$order-$seed"
    & $py -m traj.v2_train --empty-road --rank-feasible --data "$d/signal-road-data" --visits "$d/signal-dagger1-visits" --batch 106 --epochs 15 --val $held --seed $seed --order $order --out $out
    & $py -m traj.v2_eval --fixed-search --model "$out/last.pt" "$d/signal-road-data/$held.npz"
    & $py -m traj.v2_eval --empty-road --model "$out/last.pt" "$d/road-teachers/$held"
  }
}
```

두 조건 모두 훈련 행을 15번씩 복제한 인덱스 전체를 섞는다. `road-first`는 신호·교차로·충돌 구역 토큰이 없는 행을 훈련 집합 크기만큼 앞당긴다. 해당 행이 부족하면 있는 만큼만 옮긴다. 앵커와 정규화는 처음부터 훈련 집합 전체에서 구한다. 매 epoch의 학습 횟수와 학습률은 두 조건이 같다. 검증 손실 최저점 `best.pt`와 별도로 동일한 횟수 학습한 `last.pt`를 비교한다.

폐루프는 `order-{mixed,road-first}-closed/plan.json`에 `signal-fit-fresh`의 모델 경로만 시드 0의 `last.pt`로 바꿔 각각 `closed_loop.py run --resident-mppi --jobs 2`로 실행했다. 여기서 상주 프로세스는 v2 추론을 담당한다. [측정 결과](../../docs/learning/56_interactive_policy.md#무교통-학습-순서-비교).

## 통합 모델 v1

기존 v1 결과는 `9b8f9c2`에서 재현한다. 이후 `traj.experience`는 원본 장면의 전체 경로로 채점한다. 기존 검색 파일과 신규 파일은 별도 폴더에 둔다. [동일 후보 재채점 결과](../../docs/learning/56_interactive_policy.md#원본-경로-재채점)를 참고한다.

`apps/learn`에서 실행한다. 입력은 10 Hz로 저장된 MPPI 직접 제어 주행의 `policy_scenes.jsonl.gz`와 뒤차 반응 가중치다. 아래는 이 PC의 17개 주행을 사용한 예다. 이후 추가된 폴더가 있으면 기존 `runs/integrated-v1/fit/best.pt`의 `train`과 `val` 목록으로 원본을 고른다. 다른 실험은 매번 새 폴더에 쓴다.

```powershell
$py = '.venv-cuda/Scripts/python.exe'
$d = 'runs/integrated-example'
$episodes = @(Get-ChildItem runs/decision/cities,runs/decision/route-reg,runs/decision/transfer,runs/decision/common-base -Directory |
    Where-Object {($_.Name -match '__mppi$|__common-base$') -and $_.Name -notmatch 'koln|hannover|drive4-rb|510001'} |
    Select-Object -ExpandProperty FullName)
& $py -m traj.experience @episodes --follower runs/interaction-v1/scene-linked-0/following.pt --out "$d/search" --jobs 4
& $py -m traj.train_integrated --data "$d/search" --val s57-munchen-own-l0-auto-s510000__mppi s56-erfurt-own-l0-auto-s470000__mppi --out "$d/fit"
```

[수집기](traj/experience.py)는 1초 간격으로 시작 장면을 뽑는다. 기존 계획을 경로 기준으로 변환한 행동, 경로 중심에서 가속 요청 0인 행동, 부드러운 무작위 변형 22개를 전개한다. 미래 관측은 0.5초마다 반응을 추정하고 결과를 채점할 때만 사용한다. [학습기](traj/train_integrated.py)는 훈련 장면의 최고점 행동을 군집화한다. 각 군집에서 얻은 최선의 해를 모방하고 24개 모두에서 가치 회귀·순위·결과 예측을 학습한다. 시드 0, 배치 64, 30 epoch 중 검증 배치별 손실 평균이 가장 낮은 가중치를 `fit/best.pt`에 저장한다.

[폐루프 실행](../sim/README.md#동일-교통에서-판단-비교) · [결과와 한계](../../docs/learning/56_interactive_policy.md#통합-모델-v1)

## 같은 상태에서 행동 결과 수집과 추론

[시뮬레이터 DLL](../sim/README.md)을 빌드한 뒤 게임을 끄고 실행한다. 아래는 새 폴더에서 짧게 동작을 확인하는 예다. 성능을 주장하기 위한 표본 크기가 아니다.

```powershell
$py = '.venv-cuda/Scripts/python.exe'
$d = 'runs/example-options'
& $py -m traj.options collect --first 100 --count 32 --jobs 2 --fit-followers --check-lane-entries --out "$d/train.npz"
& $py -m traj.options fit --data "$d/train.npz" --representation motion --seeds 0 --epochs 3 --out "$d/policy.pt"
& $py -m traj.options drive --first 200 --count 4 --jobs 1 --weights "$d/policy.pt" --policies keep shared --fit-followers --check-lane-entries --out "$d/eval.jsonl"
```

`collect`는 같은 초기 교통에서 유지와 변경 결과를 함께 만든다. `--visit <checkpoint>`로 특정 정책이 방문한 상태를 사용하면 이미 관측한 동일 행동과 후속 명령의 결과만 재사용한다. 시드별 차이와 실패를 포함한다. `--starts`로 관측한 교통을 사용해도 그 반응은 시뮬레이터에서 나온다. 이 자료에 빠진 상대별 미래를 복구하려면 새 수집이 필요하다.

기존 [차로 ONNX](models/README.md)는 런처의 별도 정책이며 위 체크포인트와 호환되지 않는다. 실제로 남겨 둔 비교용 모델은 해당 입출력과 함께 사용한다. 과거 학생·후보 채점기와 속도 제안 실험은 `8c7553e`의 동일 시점 코드를 사용한다.

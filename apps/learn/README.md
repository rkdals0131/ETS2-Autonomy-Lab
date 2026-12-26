# 도로 주행 모델 학습과 추론

[동결 계약](../../docs/learning/58_v3_unified_spec.md) · [주행 결과](../../docs/learning/README.md) · [룰베이스와 신경망을 나누는 설계](../../docs/learning/60_rules_to_network.md) · [게임 설정](../launcher/README.md)

## 환경

루트에서 Python 3.13으로 설치한다. 기존 가상 환경과 로컬 가중치가 있다면 그대로 쓴다. CUDA 환경은 오프라인 추론과 녹화 재생에 사용한다.

```powershell
py -3.13 -m venv apps/learn/.venv-cuda
apps/learn/.venv-cuda/Scripts/python.exe -m pip install -r apps/learn/requirements-cuda.txt --extra-index-url https://download.pytorch.org/whl/cu132
```

CPU 전용은 `requirements.txt`와 PyTorch CPU 인덱스를 사용한다. 신경망 폐루프 주행에는 CUDA가 필요하다. 저장소 루트의 `pixi run test-city`로 공용 관측 패커를 빌드한다. 단건 추론은 `mppi_world.dll`, 도시 풀은 `city_vec.dll`에서 같은 C++ 패커를 호출한다.

## 정책과 데이터

V4는 [차량 운동](mppi/dynamics.py), [학습·개발 경로 구분](traj/splits.py), [분기 주행과 후속 결과](traj/branching.py)를 사용한다. 이전 V3 자료를 읽고 점검하는 도구와 체크포인트 호환은 유지한다. 과거 MPPI 교사로 자료를 다시 수집하려면 당시 코드와 원본 지도가 필요하다.

- [추론 진입점](../sim/python/traj_policy.py)의 `--v3 <경로>`는 V4와 이전 V3 체크포인트를 지원한다. 기본은 RAW다. `--v3-hybrid`는 물리 안전 제한을 적용하고 `--v3-audit`는 선택 후 교사 평가를 기록한다. 예전 `cruise.py` 점수가 포함된 결과를 재현하려면 그때의 코드와 가중치를 사용한다.
- [V3Driver](traj/v3_driver.py)는 단건과 배치 모두 요청한 크기의 CUDA 그래프를 처음 한 번만 준비한다.
- 게임 [런처](../launcher/README.md)는 룰베이스로만 실행한다. 신경망은 [도시 SIL](../sim/README.md)이나 [녹화 재생](../replay/README.md)에서 체크포인트를 지정해 비교한다.
- [장면 표본](../../docs/learning/42_trajectory_yard_sample_contracts.md) → [관측](traj/v3_obs.py) → [모델](traj/v3.py) → [주행](traj/v3_driver.py). [교사](traj/v3_teacher.py)는 학습과 사후 비교에 쓴다.
- 학습은 게임 종료 후 `apps/learn`에서 실행한다. Stage 5A는 [데이터](traj/v3_stage5_data.py) → [학습](traj/v3_stage5_train.py) → [평가](traj/v3_stage5_eval.py) 순이다. 실험별로 `runs/` 아래 새 경로를 사용하고 녹화·가중치를 Git에 넣지 않는다.

## 이전 학습 자료와 캐시

`runs/v3-stage3-v2`의 `train`, `dev-v2`, `dagger1` 아래에 있는 `grid-*.npz`와 대응하는 `*_traffic.json`이 원본이다. `cache` 아래의 [물리 특징](traj/v3_traffic.py)은 이 원본에서 계산한다. V4 추론에는 필요하지 않다. 과거 V3 학습을 재개할 때만 `apps/learn`에서 필요한 역할을 지정해 다시 만든다.

```powershell
& .\.venv-cuda\Scripts\python.exe -m traj.v3_traffic train --cache
```

`dev`는 `dev-v2`에서, `dagger1`은 동명 폴더에서 읽는다. 계산 코드가 바뀌면 특징값도 달라질 수 있다. 별도의 `v3-road-v2` 자료는 구버전의 16개 특징을 사용하므로 현재 코드의 18개 특징으로 대체하지 않는다.

## 검증

저장소 루트에서 실행한다.

```powershell
pixi run verify learn apps/learn/test_interaction.py
pixi run verify REQ-ETS-INFER-LATENCY
```

이전 기록은 `git show d83ecea:apps/learn/README.md`에서 확인한다.

## Stage 5B 균형 수집

루트에서 [수집기](traj/v3_stage5_balance.py)로 학습 경로만 검사한다. 새 출력 경로를 지정하고, 원주행과 분기는 같은 빌드와 가중치를 쓴다.

```powershell
$py = 'apps/learn/.venv-cuda/Scripts/python.exe'
$model = 'apps/learn/runs/v3-stage5/v3/r0_s5/best.pt'
$out = 'apps/sim/out/5b-rehearsal'
& $py apps/learn/traj/v3_stage5_balance.py --out "$out/plan.json" --model $model --rounds 1 --seed 570000
& $py apps/sim/python/vec_eval.py --plan "$out/plan.json" --out "$out/visits" --batch-size 16
& $py apps/learn/traj/v3_stage5_balance.py --visits "$out/visits" --out "$out/pairs" --model $model --cap 13
```

다차로 출구·출발·가감속 반전·트레일러 회전·합류에서 경로별로 돌아가며 뽑는다. 본수집 목표는 각 700쌍이다. 여러 시드의 원주행에서 유형별 부족분을 확인하고 8초 이후 수익이 없는 쌍은 제외한다. 로더에는 `pairs/cache/train/pairs`와 그 원본 목록 `pairs/train-observed.json`을 함께 둔다.

분기 수집 때 `--check-assertive`를 주면 같은 시점에서 양보하지 않는 교통도 실행한다. 순위 역전·동점·미완료를 분리하고 균형 수집에는 두 조건의 우열이 같은 쌍만 넣는다.

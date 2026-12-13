# 데이터와 학습

[연구 설계](../../docs/learning/README.md) · [기존 결과](../../docs/learning/56_interactive_policy.md) · [시뮬레이터](../sim/README.md) · [MPPI](mppi/README.md)

여기서 직접 실행할 수 있는 것은 녹화 변환, 궤적 및 교통 반응 분석, 기존 전술·궤적 모델과 반사실 선택 학습이다. 통합 신경망은 다음 개발 대상이다. 주행과 파생 시드를 먼저 분리한다. 운전자가 개입한 미래, 당시 차가 실제로 선택한 미래 경로와 제어 입력을 추론 입력으로 사용하지 않는다.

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

### 차량별 예측과 점유 평가

`bev.train_agents`는 과거 자차·객체와 차로 토큰에서 차량별 미래 궤적과 확률을 낸다. 평가 때만 그 결과를 격자로 옮긴다. `bev.cache <주행 폴더>`로 정답 격자를 만들고 `bev.train_agents tensorize` → `train --val <검증 주행> --run <폴더>` → `baselines` → `eval` → `report` 순서로 실행한다. 공통으로 `--root`에 주행 폴더들의 상위 경로, `--tensors`에 해당 자료의 전용 폴더를 지정한다. `train` 이후에는 같은 `--run`을 사용한다. 기준선은 등속, 차로를 따른 외삽, 현재 점유 유지다. 학습·검증 양쪽에 예측할 주변 차량의 유효 미래가 있어야 한다. 검증 주행은 모델 선택에 쓰므로 일반화 평가에서 분리한다. 모델 비교에는 거리 오차, 점유와 차량별 지표를 함께 쓴다.

이 PC에서 `runs/bev/agents/k6r/best.pt`와 대응하는 동적 배치 파일은 `onnx-parity/k6r.onnx`다. 상위의 `k6r.onnx`는 배치 1 전용이다. 13일 회귀 자료 18장면(유효 객체 339개)에서 CPU로 대조한 PyTorch와 동적 배치 ONNX의 최대 궤적 좌표 차이는 0.046 mm였다. 두 실행 방식의 수치 일치만 확인한 결과다. 이 예측 모델에는 자차가 선택할 미래 행동이 들어가지 않는다. 0.5 m 점유 격자를 직접 예측하던 모델과 재현 방법은 `8c7553e`에 남겨 뒀다.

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

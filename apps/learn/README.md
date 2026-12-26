# 도로 주행 모델 학습과 추론

[동결 계약](../../docs/learning/58_trajectory_contract.md) · [주행 결과](../../docs/learning/README.md) · [룰베이스와 신경망을 나누는 설계](../../docs/learning/60_rules_to_network.md) · [게임 설정](../launcher/README.md)

## 환경

루트에서 Python 3.13으로 설치한다. 기존 가상 환경과 로컬 가중치가 있다면 그대로 쓴다. CUDA 환경은 오프라인 추론과 녹화 재생에 사용한다.

```powershell
py -3.13 -m venv apps/learn/.venv-cuda
apps/learn/.venv-cuda/Scripts/python.exe -m pip install -r apps/learn/requirements-cuda.txt --extra-index-url https://download.pytorch.org/whl/cu132
```

CPU 전용은 `requirements.txt`와 PyTorch CPU 인덱스를 사용한다. 신경망 폐루프 주행에는 CUDA가 필요하다. 저장소 루트의 `pixi run test-city`로 공용 관측 패커를 빌드한다. 단건 추론은 `sim_world.dll`, 도시 풀은 `city_vec.dll`에서 같은 C++ 패커를 호출한다.

## 정책과 데이터

[공용 관측](traj/observation.py)은 장면을 한 번 배열로 만든다. [추론기](traj/policy_driver.py)는 [신경망](traj/policy_model.py)으로 후보를 선택하고, C++ 제어기가 궤적을 따라간다. [차량 운동과 도로](sim_world/README.md)는 녹화 분석과 시뮬레이션이 공유한다.

- [단건 실행](../sim/python/traj_policy.py)은 `--neural <체크포인트>`를 받는다. 기본은 신경망 단독이다. `--safety-limits`로 안전 제한을 적용한다.
- [배치 실행](../sim/python/vec_eval.py)은 `--model <체크포인트>`와 `--mode neural-only` 또는 `--mode neural-limited`를 받는다. 두 실행 방식은 같은 추론기를 쓴다.
- [장면 표본](../../docs/learning/42_trajectory_yard_sample_contracts.md)에서 [학습 입력](traj/policy_data.py)을 만든다. [분기 수집](traj/branch_collect.py)과 [교통 분기](traj/branch_teacher.py)는 [경로 분할](traj/splits.py)을 지킨다. [학습](traj/policy_train.py)은 게임 종료 후 GPU로 실행한다.
- 가중치는 학습 커밋과 SHA-256으로 식별한다. 학습 커밋을 알 수 없는 과거 파일은 원본 해시만 사용한다. 회귀 시험은 `runs/checkpoints/<해시 앞 12자리>.pt`에서 읽는다. 실행별 새 출력 경로를 쓰고 자료와 가중치를 Git에 넣지 않는다.

## 검증

저장소 루트에서 아래 명령을 실행한다. 추론 시간 시험의 체크포인트는 `ETS2_LATENCY_MODEL`로 지정한다.

```powershell
pixi run verify learn apps/learn --ignore=apps/learn/runs --ignore=apps/learn/.venv-cuda --ignore=apps/learn/.venv
pixi run verify REQ-ETS-INFER-LATENCY
```

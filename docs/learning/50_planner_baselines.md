[문서](../README.md) › [학습과 시뮬레이터](README.md) › 50 공개 플래너와 비교

# 50. 공개 플래너에서 가져올 수 있는 것

[49](49_student_mppi.md)의 학생 표본이 2,400회 중 최저 비용을 차지한 적이 없다는 사실만으로 교사, 신경망, 제어 복원, 평가 비용 중 어디가 문제인지 알 수 없다. 먼저 같은 경로에서 기존 교사의 속도 후보를 공개 구현의 후보로 바꿨을 때 얻는 이득을 확인했다. 주행 기본값은 유지한다.

## 어떤 문제에 어떤 선례를 쓸까

| 질문 | 공개 연구와 구현 | ETS2에서 확인할 차이 |
|---|---|---|
| 교사가 좋은 후보를 만드는가 | [PDM-Closed 논문 표 4](https://arxiv.org/pdf/2306.07962), [구현](https://github.com/autonomousvision/tuplan_garage)에서 횡방향 경로, 종방향 IDM, 환경 예측을 분리해 비교 | 트레일러 추종과 짧게 잘린 경로가 있다. 종방향부터 분리할 수 있다. |
| GT로 판단을 학습할 수 있는가 | [PlanT 2.0](https://github.com/autonomousvision/plant2)의 객체 중심 모델, [PLUTO](https://github.com/jchengai/pluto)의 다중 후보 모방학습 | CARLA·nuPlan의 경로 표현과 감독 신호가 필요하다. 현재 학생에 없는 회전 안내와 신호 정보를 먼저 구분해야 한다. |
| 다른 운전자가 반응하는가 | [Waymax](https://github.com/waymo-research/waymax)의 기록 재생과 IDM 기반 차량, [CaRL](https://github.com/autonomousvision/CaRL)의 폐루프 강화학습 | 상대 반응 모델을 녹화로 검증하기 전에는 교통 흐름 보상에 의존하는 결과를 게임에 일반화하기 어렵다. |
| 센서로 어떻게 옮길까 | [Learning by Cheating](https://arxiv.org/abs/1912.12294)의 GT 교사, [Hydra-MDP](https://arxiv.org/abs/2406.06978)의 사람·규칙 교사 증류와 [코드](https://github.com/NVlabs/Hydra-MDP) | 사람의 운전을 정답으로 쓰지 않는 조건에서 사람 교사 부분은 그대로 적용할 수 없다. 후보별 평가를 학습하는 부분을 별도로 시험할 수 있다. |

실행한 외부 코드는 첫 행의 종방향 정책이다. 나머지는 공개 자료를 바탕으로 한 비교 대상이다.

## PDM-Closed 종방향 후보 비교

- 원본 [설정](https://github.com/autonomousvision/tuplan_garage/blob/b51d5d04fac1bd4389653b9ab2ff73ea88f435a3/tuplan_garage/planning/script/config/simulation/planner/pdm_closed_planner.yaml)의 제한속도 비율 20·40·60·80·100%, 미상 시 15 m/s 기준, 간격 1 m, 차두시간 1.5초, 가속 1.5, 감속 3 m/s²를 사용했다. [BatchIDMPolicy](https://github.com/autonomousvision/tuplan_garage/blob/b51d5d04fac1bd4389653b9ab2ff73ea88f435a3/tuplan_garage/planning/simulation/planner/pdm_planner/proposal/batch_idm_policy.py)를 직접 호출해 0.1초씩 40회 진행했다. 트럭 조건은 가속 상한만 1.2로 낮췄다.
- [ETS2 어댑터](../../apps/learn/traj/pdm_idm.py)는 현재 경로에 겹치는 물체의 속도를 경로에 투영하고 간격을 등속으로 갱신한다. 현재 정지점도 고려하고 후진은 허용하지 않는다. 원본의 지도·예측·횡방향 오프셋·추종 시뮬레이션·채점기는 이식하지 않았다. 원 논문의 폐루프 점수를 재현하는 실험과 범위가 다르다.
- 기존 교사와 두 IDM 후보군을 같은 경로와 0.5초 간격으로 묶어 한 번에 채점했다. 다른 차의 기록된 미래는 채점에만 썼다. 충돌·신호·정지점 위반을 제외한 후보 중 진행 거리에서 기존 비용을 뺀 최고점을 비교했다. 어떤 후보군이든 4초를 채우지 못한 장면과 입력이 부족한 장면은 뺐다. 장면의 시간 구간은 겹친다.
- 비교 전제는 프로젝트의 가속 한도 안에서 유효 후보가 나오는 장면을 잃지 않고 두 주행에서 일관된 이득을 보이는 것이다. 이 전제를 만족하더라도 실제 채택에는 별도 폐루프 검증이 필요하다.

### 결과

12월 10일은 978개 중 679개, 11일은 2,462개 중 2,215개가 비교 가능했다. 두 방식 모두 유효 후보가 있는 장면만 점수 차이에 포함했다. 양수면 IDM 후보군이 유리하다.

| 녹화 | 경로 끝 처리 | 양쪽 유효 | 기존만 유효 / IDM만 유효 | 원 가속 상한에서 IDM 우세 수 / 중앙값 차이 | 트럭 상한에서 IDM 우세 수 / 중앙값 차이 |
|---|---|---:|---:|---:|---:|
| 10일 | 가상 정지 | 657 | 3 / 0 | 413 / +0.57 | 273 / −0.30 |
| 10일 | 가상 정지 제거 | 657 | 3 / 0 | 502 / +0.75 | 325 / −0.08 |
| 11일 | 가상 정지 | 2,208 | 1 / 0 | 242 / −8.98 | 23 / −9.30 |
| 11일 | 가상 정지 제거 | 2,208 | 1 / 1 | 1,405 / +0.65 | 1,013 / −0.24 |

[원본 생성기](https://github.com/autonomousvision/tuplan_garage/blob/b51d5d04fac1bd4389653b9ab2ff73ea88f435a3/tuplan_garage/planning/simulation/planner/pdm_planner/proposal/pdm_generator.py)는 앞이 비면 경로 끝을 정지한 선행차처럼 처리한다. 두 녹화의 전방 경로 길이 중앙값은 약 120 m였다. 속도 중앙값은 각각 2.19와 21.29 m/s였다. 11일의 큰 점수 손실은 경로 끝 가정만 제거해도 대부분 사라졌다. 실제 정지점은 유지했다. 이 비교는 모든 경로 끝을 무시하라는 근거로 쓸 수 없다. 경로가 끝나는 이유를 목적지 도착과 관측 범위 제한으로 구분할 필요가 있다.

트럭 한도에서 기존 후보를 교체할 근거가 부족하다. 이 결과만으로 학생 모델이 낮은 가중치를 받은 이유도 알 수 없다. 다음에 확인할 질문은 동일 장면에서 교사의 우수한 궤적이 제어 복원과 MPPI 재전개를 거쳐도 여전히 우수한가이다. 두 녹화는 이미 사용한 개발 자료이므로 독립 검증용으로 쓰지 않는다.

### 실행

`apps/learn`에서 실행한다. 외부 구현은 Git에서 제외된 실험 경로에 한 번만 받는다. 이 PC에는 이미 해당 리비전이 있다.

```powershell
$repo = 'runs/student/tuplan_garage'
if (!(Test-Path $repo)) {
    git clone --filter=blob:none --no-checkout https://github.com/autonomousvision/tuplan_garage.git $repo
    git -C $repo checkout --detach b51d5d04fac1bd4389653b9ab2ff73ea88f435a3
}
$old = $env:PYTHONPATH
try {
    $env:PYTHONPATH = (Resolve-Path $repo).Path
    $files = (Get-ChildItem runs/student/game/*/samples.jsonl).FullName
    .venv-cuda/Scripts/python.exe -B -m traj.pdm_idm @files
    .venv-cuda/Scripts/python.exe -B -m traj.pdm_idm --open-end @files
} finally { $env:PYTHONPATH = $old }
```

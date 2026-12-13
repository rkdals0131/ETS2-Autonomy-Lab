[문서](../README.md) › [학습과 시뮬레이터](README.md) › 51 PlanT 2.0과 폐루프 비교

# 51. PlanT 2.0과 폐루프 비교

2026-12-12. 현 MPPI 직접 제어를 유지한다. 같은 시뮬레이터에서 도시·출구·회전교차로를 두 시드로 실행했을 때 이 구성만 여섯 구간 모두 정해진 시간까지 달렸고 충돌·적색 위반·ACC 비상은 없었다. 이 결과는 짧은 비교 구간에 한정된다. 전체 운송 성공, ETS2 AI의 실제 반응, 게임과 GPU를 공유할 때의 성능은 확인하지 않았다.

## 36회 비교

교통 시드 16000과 추가 시드 27100을 썼다. 도시 60초, 출구 90초, 회전교차로 90초다. 출발 위치, 차로, 속도 설정과 교통 시드를 맞췄다. 27100은 같은 도로의 다른 교통이다. 기존 MPPI의 직접 제어를 별도 행에 두고 나머지 다섯 개는 같은 `TrajFollow`가 외부 궤적을 추종하게 했다. 각 방식이 보내는 궤적의 길이·시간 간격과 방향지시등 입력은 다를 수 있다. 이 비교에서 조향과 가속 명령을 직접 제공하는 구성은 MPPI 직접 제어뿐이다.

| 방식 | 설정 시간 도달 / 6 | 충돌 | 적색 위반 | ACC 비상 | 차로 제어 상실 | 지도 차로 연결 상실 | 노출 시간(초) |
|---|---:|---:|---:|---:|---:|---:|---:|
| MPPI 직접 제어 | 6 | 0 | 0 | 0 | 0 | 0 | 480.00 |
| MPPI 궤적 추종 | 5 | 0 | 0 | 1 | 0 | 1 | 409.64 |
| [PDM-Closed 이식](52_pdm_closed.md) | 5 | 0 | 0 | 2 | 0 | 1 | 406.44 |
| PlanT 2.0 공개 가중치 | 1 | 1 | 1 | 4 | 0 | 4 | 277.00 |
| [Hydra 방식 점수 모델](53_hydra.md) | 1 | 1 | 0 | 7 | 2 | 2 | 147.14 |
| 정지점만 고려하는 RuleStop | 3 | 1 | 0 | 6 | 2 | 0 | 269.02 |

[시뮬레이터 코드](../../apps/sim/src/city/city_sim.cpp)의 `timeout`은 실행 시간 소진이다. 이 실험에서는 완주와 교착을 판정하지 않는다. `lane_departure`는 이동 중 조향 제어가 끊긴 상태가 이어진 경우다. `left_strip`은 5초 넘게 지도 차로와 연결되지 않았다는 뜻이며, 물리적인 도로 이탈 여부는 이 값만으로 확정할 수 없다. 일찍 끝난 실행이 많아 단순 주행 거리 합계나 사고 건수로 우열을 판단하지 않는다. 총 19,886회 정책 호출에서 예외와 빈 궤적이 없었고 응답 기록 수가 호출 수와 일치했다.

### 주행 거리(m)

각 칸은 시드 16000 / 27100 순서다. 괄호는 시간 소진 전에 끝난 이유다.

| 방식 | 도시 | 출구 | 회전교차로 |
|---|---|---|---|
| MPPI 직접 제어 | 334.0 / 482.3 | 1251.8 / 1246.1 | 864.6 / 749.6 |
| MPPI 궤적 추종 | 326.9 / 478.4 | 159.0(지도) / 1245.8 | 878.2 / 746.4 |
| PDM-Closed 이식 | 628.4 / 472.8 | 1107.3 / 82.8(지도) | 153.3 / 147.1 |
| PlanT 2.0 | 447.4 / 167.1(충돌) | 772.6(지도) / 1183.0(지도) | 238.7(지도) / 204.5(지도) |
| Hydra 방식 | 629.2 / 167.1(충돌) | 75.9(제어) / 76.1(제어) | 210.0(지도) / 216.7(지도) |
| RuleStop | 629.6 / 167.1(충돌) | 40.2(제어) / 40.2(제어) | 917.9 / 755.9 |

- 출구 16000에서 차로 변경 상태가 2.8초 `signal`에서 3.1초 `execute`로 바뀌면서 자차 가까이의 경로점이 약 4.5 m 왼쪽으로 옮겨졌다. 3.1초에 발행한 궤적에서 0.5초에 가장 가까운 점의 횡위치는 Hydra와 RuleStop 4.50 m, PlanT 2.75 m, PDM 0.20 m, 두 MPPI 모두 0.02 m였다. Hydra는 후보를 동일 경로에 얹는다. 종방향 점수 학습만으로는 차로 변경 궤적을 고를 수 없다. 차로 변경 시작 시점도 이 실험에서 공통 스택이 정했다.
- 도시 27100의 세 충돌은 모두 167.1 m에서 같은 적색 신호 대기 차량 1 앞이었다. 마지막 기록의 차간은 0.1 m, 자차 속도는 PlanT 0.63, Hydra 0.69, RuleStop 1.47 m/s였다. 속도 결정과 추종을 분리해 조사할 수 있는 공통 실패 장면이다.
- MPPI 직접 제어에서도 회전교차로 27100의 `ai_for_ego`에 차량 1의 최대 감속 9 m/s²가 기록됐다. 원인 표기는 `stop line`이다. 자차가 무리하게 진입했다고 단정할 수 없다. [반응 모델 비교](54_waymax_carl.md)에서도 기록 재생과 IDM의 접촉 판정이 달라졌다.
- 주행 시간이 다른 상태에서 조향 증분과 페달 부호 전환만 세면 짧은 주행에 유리하다. 직접 제어의 480초에서 조향 증분 반전 336회, ACC 스로틀과 브레이크 차이의 부호 전환 25회였다. 작은 보정도 포함하고 실제 액추에이터와 ACC 기록이 다를 수 있어 채터링을 판정하지 않았다.

## 경로 입력만 바꾸면 어떻게 되는가

2026-12-13. 위 비교에서 관측한 경로 이동과 각 모델의 응답을 분리했다. 출구의 두 시드 모두 MPPI 직접 제어 기록의 3.0초(`wait_gap`)와 3.1초(`execute`)를 사용했다. 한쪽의 `route` 점들을 월드 좌표로 옮긴 뒤 다른 시점의 자차 좌표계로 변환해 바꿔 끼웠다. 물체, 지도, 자차, 신호, 교사 지시와 차로 변경 상태는 각각 원래 장면을 유지했다. MPPI는 입력마다 CPU에서 시드 0과 표본 2,048개로 새로 시작했다. 0.5초 위치는 원점과 궤적의 시간별 좌표 사이를 선형 보간했다. 위 주행 중 측정한 최근접 시각의 위치와 구분한다.

| 방식 | 3.1초 원 경로의 0.5초 뒤 횡위치(m) | 3.0초 경로로 교체한 뒤(m) |
|---|---|---|
| Hydra 방식 | 4.500 / 4.500 | 0.000 / 0.000 |
| PlanT 2.0 | 2.764 / 2.666 | −0.010 / −0.008 |
| PDM-Closed 이식 | 0.199 / 0.201 | 0.000 / 0.000 |
| MPPI | 0.068 / 0.070 | 0.000 / 0.000 |

반대로 3.0초 장면에 3.1초 경로만 넣어도 각 방식은 옆 차로로 움직이기 시작했다. 이 두 장면에서는 이미 주어진 경로가 이동을 유도한다. 이 결과로 독립적인 차로 변경 시점 선택 능력을 평가할 수 없다. 그 판단을 평가할 때는 동일한 목적지와 차로 후보를 주고 변경 시작과 보류를 모델이 직접 고르게 해야 한다. 실행 중인 스택의 지시를 제거하는 것은 별도의 주행 정책 변경이므로 이번 실험에는 적용하지 않았다.

## PlanT 2.0

[논문 부록](https://arxiv.org/pdf/2511.07292)과 [공개 코드](https://github.com/autonomousvision/plant2/tree/6269e5a43c6f6b984d2bd97e3ec4a025ebefbeef/PlanT), [final_1 가중치](https://huggingface.co/SimonGer/PlanT2), [공개 데이터](https://huggingface.co/datasets/SimonGer/PlanT2_Dataset)를 사용했다. [ETS2 어댑터](../../apps/learn/traj/plant2.py)는 시뮬레이터에서만 호출한다.

- 객체의 종류·위치·방향·속도·크기, 경로 20점, 제한속도 4등급과 도로 BEV를 입력한다. 공개 모델은 자차 속도 토큰을 껐다. BERT-medium과 ResNet18을 포함한 파라미터는 37,183,940개다. 객체 예측의 양자화된 위치·방향·속도 교차 엔트로피, 경로 L1의 5배, 시간별 위치 L1을 합쳐 학습한다.
- 원본은 공간 경로 20점으로 횡방향을 제어하고 0.25초 간격 미래 위치 8개 중 세 번째와 네 번째 간 거리로 목표 속도를 정한다. 객체와 지도를 보고 경로 수정과 감속을 함께 배운다. 차로 변경이나 합류 우선권을 직접 출력하는 분류기는 없다. CARLA에서의 학습으로 ETS2 트레일러의 간격 수용 정책까지 배웠다고 볼 수 없다.
- ETS2에서는 C7의 차량·트럭·트레일러 물체를 차량 토큰으로 묶고 좌우 좌표와 각도 부호를 변환한다. 경로상 가까운 적·황·적황 신호는 위치를 경로에 투영한다. 제한속도는 가장 가까운 50·80·100·120 km/h 등급을 쓰며 미상은 첫 등급이다. 128×128 도로 영상은 차로 중심선과 폭으로 그렸다. 원본의 정지 표지, 보행자, 실제 차선 종류, CARLA의 정밀 지도·시작 대기·저속 보정·PID는 재현하지 않았다. 공간 경로의 누적 거리를 목표 속도로 나눠 시간축을 붙였다. 공간 경로가 트럭에 동역학적으로 가능한지 보장하지 않는다.

### RTX 3060 Ti 8GB 실측

시뮬레이터 녹화 `runs/student/v3-actor`의 첫 탐색 주행 450장면을 한 장면씩 처리했다. 초기 한 번을 제외하고 입력 변환부터 CPU로 반환할 때까지 중앙값 34.45 ms, 99백분위 48.88 ms였다. PyTorch 최대 할당은 159.5 MiB였다. CUDA 컨텍스트, 게임, Foxglove를 포함한 전체 GPU 사용량과 다르다.

공개 데이터의 HighwayCutIn 두 경로에서 처음 144프레임씩 읽었다. 원본 데이터 로더에서 증강과 클러스터 전용 필터를 끄고 각 경로의 128개 겹치는 장면을 배치로 사용했다. 모델과 옵티마이저는 경로마다 공개 상태에서 새로 시작했다. 원본 학습 손실과 AdamW로 동일 배치를 두 번 갱신했고 결과 가중치는 배포하지 않았다.

| 경로 | 갱신 전 공간 경로 평균 위치 오차 | 시간별 위치 평균 오차 | 두 갱신의 손실 |
|---|---:|---:|---:|
| Town13_Rep0_1389_6_route0_07_25_09_00_00 | 0.054 m | 9.258 m | 4.84 → 3.51 |
| Town13_Rep0_1586_12_route0_07_25_03_53_58 | 0.053 m | 0.311 m | 1.27 → 5.07 |

첫 경로에는 멈춰 있는 동안에도 기록된 목표 속도가 약 17.78 m/s인 장면이 있다. 두 번째는 원본 결과 점수 100과 수집 로그의 누락 여부를 확인해 골랐다. 두 배치 모두 128×15 객체 인덱스에서 PyTorch 최대 할당 약 3,161 MiB, 예약 3,594 MiB였다. 이 크기의 배치로 학습 단계를 실행할 수 있다. 데이터 전체의 최대 객체 수나 학습 수렴, 게임 동시 실행 성능은 측정하지 않았다. 위 오차는 학습 자료에서 본 두 사례다.

## 재실행

실험 데이터는 Git에서 제외한 `apps/learn/runs`에 둔다. 새 PC에서는 아래 리비전과 환경을 준비한다. 이 PC는 준비가 끝났다.

- `plant/plant2`는 위 Git 리비전이다. 원본 `PlanT/model.py`의 ResNet 초기화만 `pretrained=False`로 바꿨다. 이후 전체 체크포인트를 엄격하게 로드하므로 ImageNet 초기 가중치를 따로 받지 않는다. `plant/bert-medium/config.json`은 [BERT 설정](https://huggingface.co/prajjwal1/bert-medium/blob/ce27ec2944bd32b66ed837edb9c77eb7301b8ecc/config.json)이다.
- `plant/env`는 Python 3.11, torch 2.6.0+cu124, torchvision 0.21.0+cu124, transformers 4.49.0, timm 1.0.19, numpy 1.26.4, omegaconf 2.4.0, scipy 1.17.1, beartype 0.23.1이다.
- `plant/final.ckpt`는 `SimonGer/PlanT2` 리비전 `e81b261f8b92b20225d020fe9b7a0470c1434d96`의 `epoch=029_final_1.ckpt`다. `plant/PlanT2_DS.zip`은 `SimonGer/PlanT2_Dataset` 리비전 `332a4e69eeaa1298ebc4d1407002676b23a54f72`다. 두 파일은 취득 시 LFS SHA-256과 대조했다. `plant/weights.pt`에는 체크포인트의 `state_dict`에서 첫 `model.` 접두사만 떼어 저장했다.
- `apps/sim/python/closed_loop.py plan`의 정책 이름은 `plant2`, `pdm_closed`, `hydra=apps/learn/runs/hydra/hydra.pt`, `mppi`, `rule_stop`이다. `plant2`는 전용 Python으로 실행한다. 직접 제어는 MPPI에만 `--direct-control`을 전달했다. 나머지는 해당 인자를 뺐다.

저장소 루트에서 기존 실행 계획을 새 출력 위치로 재생할 수 있다. `cpu` 계획에 함께 들어 있던 개발 중 PDM 세 건은 제외한다. 본문은 최종 구현으로 재실행한 `matched`의 PDM만 사용했다.

```powershell
$root = 'apps/learn/runs/plant'
$py = (Resolve-Path apps/learn/.venv-cuda/Scripts/python.exe).Path
$plant = (Resolve-Path "$root/env/Scripts/python.exe").Path
foreach ($name in 'plant2','held_plant','matched','held_cpu','held_mppi','direct','cpu') {
    $child = if ($name -in 'plant2','held_plant') { $plant } else { $py }
    $plan = "$root/$name.json"
    if ($name -eq 'cpu') {
        $runs = (Get-Content $plan -Raw | ConvertFrom-Json).runs
        $plan = "$root/hydra-only.json"
        @{runs=@($runs | Where-Object policy -eq 'hydra')} | ConvertTo-Json -Depth 8 | Set-Content $plan -Encoding ascii
    }
    & $py apps/sim/python/closed_loop.py run --jobs 1 --no-resident-provider --python $child --plan $plan --out "$root/repeat-$name"
}
```

원시 결과는 각 계획 이름의 폴더에 있다. 첫 PlanT 실행은 같은 이름의 소스 폴더와 분리해 `public-run`에 두었다. `metrics.json`에 종료 사유와 주행 지표, `policy_scenes.jsonl.gz`에 요청과 응답, `episode.jsonl.gz`에 실제 이동, `policy.log`에 예외와 호출 시간이 있다.


## 설치본과 Foxglove 재생

2026-12-13. 게임을 켜지 않고 `python -m mppi warm`을 실행했다. 설치된 `planner.exe`와 런처의 CUDA Python으로 12월 11일 주행의 +60~125초를 ROS 도메인 86에서 두 번 재생했다. GPS 경로 원본이 없어 provider가 녹화 위치를 따라가게 했다. 주행 판단의 재현성은 여기서 평가하지 않았다.

| 측정 | 후보 구독 및 MCAP 기록 | 후보 구독 없음 |
|---|---:|---:|
| 첫 0.3초 이내 응답까지 재생 시간 | 34.38초 | 14.46초 |
| 공통 구간 응답 수 | 250 | 251 |
| 공통 구간 도착 시 나이 중앙값 | 33.65 ms | 45.70 ms |
| 공통 구간 도착 시 나이 p99 | 80.86 ms | 83.75 ms |
| 공통 구간 300 ms 초과 | 0 | 0 |

첫 응답에는 Python 초기화가 들어가 각각 33.86초, 14.01초 지난 장면이었다. 기존 [제어 조건](../../ros2/src/ets2_autonomy/src/control/mppi_drive.hpp)은 기본 0.3초보다 오래된 답을 거른다. 위 공통 구간은 재생 시작 후 40~65초다. 단일 순차 실행이라 차이로 구독 비용을 추정하지 않는다. 게임과 Foxglove GUI의 렌더링 비용은 포함하지 않았다.

후보 구독 실행의 [MCAP](../../apps/replay/out/plant-preview-1213/foxglove/foxglove_0.mcap)은 로컬 산출물이다. [레이아웃](../../bridge/config/foxglove-mppi.json)을 가져온 뒤 35초 부근부터 보면 된다. 녹화의 TF 4,477건, 플래너 응답 314건, 후보 묶음 153건을 다시 읽었다. 후보는 모두 같은 장면 시각의 응답과 짝이 맞았다. 레이아웃 스크립트를 Node로 실행해 최종 경로 314개, 후보 묶음 153개, 속도·가속 프로파일 314개를 확인했다.

저장소 루트에서 [재생 도구](../../apps/replay/README.md)로 다시 기록할 수 있다. 출력은 비어 있는 새 경로를 쓴다.

```powershell
pixi run python apps/replay/replay.py bridge/recordings/20261211-010236-4a1fdefe --from +60 --to +125 --priority normal --mppi shadow --mppi-samples --domain-id 86 --out apps/replay/out/preview-repeat --no-report
```

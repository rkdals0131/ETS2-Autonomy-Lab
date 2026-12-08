# 판단 정책 학습 파이프라인 (P3-4)

[게임 없는 시뮬레이터](../sim/README.md)에서 이산 전술 정책을 학습하고 평가하는 도구입니다. 구성은 [docs/33](../../docs/33_learned_planner_research.md#추천-구성)의 추천안입니다: 행동 트리 모방으로 초기화, 행동 마스크를 쓰는 PPO, 행동 트리와 IDM+MOBIL 기준선 대비 평가, ONNX 내보내기. RL 프레임워크는 쓰지 않습니다.

표시: ✔는 이 폴더의 명령을 직접 돌려 확인한 것, △는 확인하지 않은 것입니다.

## 환경

pixi 환경과 따로 둔 가상 환경을 씁니다. **기본은 `apps/learn/.venv-cuda`(CUDA용 PyTorch, 2026-12-01부터)**입니다. CUDA GPU가 없는 PC에서는 `apps/learn/.venv`(CPU용 PyTorch)를 씁니다. 두 환경의 명령, 인자, 결과 파일은 같습니다. 저장소 루트에서:

```powershell
py -3 -m venv apps/learn/.venv-cuda
apps/learn/.venv-cuda/Scripts/python -m pip install -r apps/learn/requirements-cuda.txt --extra-index-url https://download.pytorch.org/whl/cu132
# GPU가 없을 때
py -3 -m venv apps/learn/.venv
apps/learn/.venv/Scripts/python -m pip install -r apps/learn/requirements.txt --extra-index-url https://download.pytorch.org/whl/cpu
```

- torch 2.15.0의 CUDA 빌드는 cu132 색인에만 있습니다(cu126·cu128·cu130에는 2.15.0이 없음). CUDA 라이브러리는 torch 휠 안에 들어 있어 nvidia-* 패키지를 따로 깔지 않습니다 ✔(`pip freeze`가 `requirements-cuda.txt`와 같음).
- 시뮬레이터 DLL을 먼저 빌드합니다([apps/sim](../sim/README.md#빌드와-시험)). `vecenv.py`가 `apps/sim/python/ets2sim.py`를 가져오고, 그것이 `apps/sim/build/ets2sim.dll`과 pixi 환경의 BehaviorTree.CPP DLL을 찾습니다. pixi를 켤 필요는 없습니다 ✔.
- Python 3.13.2, torch 2.15.0+cu132(RTX 3060 Ti 8 GB, 드라이버 610.88)와 2.15.0+cpu, onnxruntime 1.32.0, mcap 1.6.0, mcap-ros2-support 0.6.0, matplotlib 3.11.2(`sweep.py report`의 그림)에서 확인했습니다 ✔.
- 장치는 `--device auto`(기본)가 고릅니다: CUDA가 되면 GPU, 안 되면 CPU([장치](#장치devicespy-2026-12-01)). 그래서 `.venv`에서도 같은 명령이 CPU로 돕니다.
- 아래 명령은 모두 `apps/learn`에서 실행합니다. 결과는 `runs/`(git 제외)에 쌓입니다.

## 파일

| 파일 | 내용 |
|---|---|
| `contract.py` | 계약 C2([docs/38](../../docs/38_policy_contract.md))의 Python 쪽 유일한 자리: 관측 118칸과 칸 이름, 행동 번호, 행동 집합(`all`, `lane`), ONNX 이름·모양·opset·마스크 값·메타데이터 |
| `vecenv.py` | 작업 프로세스마다 시뮬레이터 하나. 행동 마스크, 행동 집합, 교사 행동, IDM+MOBIL 질의, 끝난 에피소드의 자동 reset |
| `model.py` | 정책·가치 망. 구조 셋(`mlp`, `slots`, `attn`) × 크기 다섯(약 10k–1M) |
| `devices.py` | 장치 고르기(`--device auto\|cuda\|cpu`), CUDA 오류 판별 |
| `bench.py` | 작업 프로세스 수별 결정 처리량 |
| `bc.py` | 행동 트리 시범 수집(`collect`)과 모방 학습(`train`) |
| `ppo.py` | 마스크 PPO, 기록과 체크포인트 |
| `evaluate.py` | 기준선과 체크포인트를 같은 시드로 비교하는 표 |
| `export_onnx.py` | ONNX 내보내기(메타데이터 포함)와 onnxruntime 대조 |
| `sweep.py` | 신경망 비교 A단계([docs/40](../../docs/40_learned_planner_study.md)): 시범 하나, 구조·크기·데이터 양별 모방, 상황별 열린 루프·닫힌 루프·추론 시간, 표와 그림 |
| `bag_traffic.py` | 주행 기록(MCAP)의 교통 통계, ROS 없이 |
| `data/` | 기록의 교통 통계 JSON(작음, 저장소에 넣음) |
| `models/` | 게임에 주는 모델 `policy-lane.onnx`(런처가 찾는 자리, 저장소에 넣음)와 그 설명 `models/README.md` |
| `test_learn.py` | 빠른 시험 25개(CPU 환경에서는 CUDA 시험 2개를 건너뜀) |
| `traj/` | 벡터 궤적 기준선([아래](#학습-플래너-b단계-traj-2026-12-03), 본 학습은 C단계 BEV로 통합): 장면 표본(C7 v1·v2) 읽기와 캐시(`scene.py`), 벡터 장면 인코더와 궤적 머리·기준선(`nets.py`), 지표(`metrics.py`), 학습·평가·ONNX·추론 시간(`train.py`), 보고서(`report.py`), 픽스처(`fixtures/`) |
| `test_traj.py` | 벡터 기준선 시험 13개(CPU 환경에서는 CUDA 시험 1개를 건너뜀) |
| `bev/` | 의미 BEV 격자 및 Hybrid 세계 모델([아래](#의미-bev-격자-bev-2026-12-07)): C10 v1 래스터(`grid.py`), 게임 bag → C7 v3 변환기(`bag_scene.py`), 압축 캐시(`cache.py`), 눈 확인 그림(`render.py`), LiDAR 거리 영상(`16UC1`·`delta_zigzag_shuffle`) 복원기(`lidar_range.py`), Hybrid BEV 세계 모델·쿼리 궤적 플래너 골격(`world_model.py`), 미래 점유 지표·기준선(`occupancy.py`)과 학습·평가(`train_world.py`, `eval_world.py`, [아래](#미래-점유-학습과-평가-bevtrain_worldpy-beveval_worldpy-2026-12-08), 시험 `test_occupancy.py` 8개), 앞선 시험 34개(`test_grid.py` 20 + `test_bag_facts.py` 7 + `test_lidar_range.py` 6 + `test_world_model.py` 1) |
| `requirements-cuda.txt`, `requirements.txt` | `.venv-cuda`(기본)와 `.venv`(CPU)의 고정 버전 |

## 명령

2026-12-01의 짧은 실행 그대로입니다(행동 집합 `lane`이 기본). GPU가 없는 PC에서는 `.venv-cuda`를 `.venv`로 바꿉니다:

```powershell
cd apps/learn
.venv-cuda/Scripts/python -m unittest -v test_learn                        # 시험 25개
.venv-cuda/Scripts/python -m unittest -v test_traj                         # B단계 시험 13개(아래 B단계 절)
.venv-cuda/Scripts/python bench.py --workers 1,2,4 --seconds 40            # 처리량
.venv-cuda/Scripts/python bc.py collect --decisions 60000 --workers 4 --actions lane --out runs/c2/demos.npz
.venv-cuda/Scripts/python bc.py train --data runs/c2/demos.npz --out runs/c2/bc.pt --epochs 20
.venv-cuda/Scripts/python ppo.py --init runs/c2/bc.pt --actions lane --minutes 4 --episode-s 120 --runs runs/c2 --run ppo_bc
.venv-cuda/Scripts/python ppo.py --init scratch --actions lane --minutes 4 --episode-s 120 --runs runs/c2 --run ppo_scratch
.venv-cuda/Scripts/python evaluate.py --seeds 2 --scenarios 0,1,2,3,4 --minutes 3 --actions lane --checkpoint bc=runs/c2/bc.pt --checkpoint ppo_bc=runs/c2/ppo_bc/final.pt --checkpoint ppo_scratch=runs/c2/ppo_scratch/final.pt --out runs/c2/eval/episodes.csv
.venv-cuda/Scripts/python export_onnx.py --checkpoint runs/c2/ppo_bc/final.pt  # → runs/c2/ppo_bc/policy.onnx, 대조
.venv-cuda/Scripts/python bag_traffic.py ../../bridge/recordings/20261201-010731-6e11b4e7/bag --out data/traffic_20261201-010731.json
```

긴 학습(게임을 끈 뒤, 세션이 시작합니다). 시범 30만 결정, 모방, PPO 200만 결정(작업 프로세스 8개, 우선순위 보통, 도메인 무작위화 켬), 평가, 내보내기 순서입니다:

```powershell
cd apps/learn
.venv-cuda/Scripts/python bc.py collect --decisions 300000 --workers 8 --actions lane --priority normal --out runs/long/demos.npz
.venv-cuda/Scripts/python bc.py train --data runs/long/demos.npz --out runs/long/bc.pt --epochs 20 --threads 4
.venv-cuda/Scripts/python ppo.py --init runs/long/bc.pt --actions lane --workers 8 --decisions 2000000 --priority normal --randomize --save-every 50 --eval-every 50 --eval-seeds 2 --threads 4 --runs runs/long --run ppo_lane
.venv-cuda/Scripts/python evaluate.py --seeds 4 --scenarios 0,1,2,3,4 --minutes 5 --actions lane --workers 8 --priority normal --checkpoint bc=runs/long/bc.pt --checkpoint ppo=runs/long/ppo_lane/final.pt --out runs/long/eval/episodes.csv
.venv-cuda/Scripts/python export_onnx.py --checkpoint runs/long/ppo_lane/final.pt
```

- 예상 시간 △: 시범 30만은 8개로 약 20분(4개에서 175/s), PPO 200만은 320–400/s로 1.4–1.8시간, 평가 약 5분.

- 모든 작업 프로세스는 기본으로 우선순위를 "보통 미만"으로 낮춥니다. 게임이 켜져 있을 때 게임 프레임을 덜 빼앗습니다. 게임을 끄고 돌릴 때는 `--priority normal`입니다.
- 학습 쪽 torch 스레드는 `--threads`(기본 2)입니다. GPU에서는 CPU 쪽 연산(학습률 계산, 기록)에만 씁니다.
- `--device`(`bc.py train`, `ppo.py`, `sweep.py train`·`eval`·`plan`, `evaluate.py`)는 [장치](#장치devicespy-2026-12-01)에 있습니다.
- `--randomize`는 시뮬레이터의 도메인 무작위화를 켭니다(`ppo.py`, `evaluate.py`).

## 장치(`devices.py`, 2026-12-01)

기본은 GPU, 안 될 때만 CPU입니다(사용자 결정, 2026-12-01).

**규칙**

- `--device auto`(기본): `torch.cuda.is_available()`이고 GPU에서 작은 곱셈 하나가 되면 GPU, 아니면 CPU입니다. CPU로 갈 때는 이유(CPU 전용 빌드, 장치 없음, CUDA 오류)를 로그에 한 줄 씁니다. `cuda`는 GPU가 안 되면 오류, `cpu`는 CPU입니다.
- 학습 중 CUDA 오류(게임 같은 다른 프로그램이 GPU 메모리를 가져가 모자란 경우 등): `auto`이면 `bc.fit`이 처음 가중치와 난수 상태로 되돌려 CPU에서 처음부터 다시 학습하고 로그와 결과에 남깁니다(`train.json`의 `device`가 `cpu`, `fallback`에 오류, `fallback_lost_s`에 버린 시간). 보고 표에는 `cpu*`로 나옵니다. GPU 메모리 한도를 몇 KiB로 줄여 실제 메모리 부족 오류로 확인했습니다 ✔(시험 `test_real_out_of_gpu_memory_trains_on_the_cpu`). Windows의 WDDM 드라이버는 VRAM이 모자라면 오류 대신 시스템 메모리를 빌려 느려질 수 있고, 그때는 오류가 없으니 CPU로 가지 않습니다 △.
- 정밀도는 fp32 그대로입니다(TF32 끔, 혼합 정밀도 없음). 망은 CPU에서 만든 뒤 옮기고 배치 순서는 CPU 난수의 `randperm`이라, 같은 시드면 GPU와 CPU의 처음 가중치와 배치가 같습니다. 남는 차이는 반올림뿐입니다(아래).
- GPU에서는 학습 데이터를 처음에 한 번 GPU로 올립니다(48만 결정이 약 0.2 GB). DataLoader나 단계마다의 복사가 없고, 손실 합도 GPU에서 float64로 더해 단계마다 기다리지 않습니다. 배치 크기, 학습률, epoch 규칙은 그대로입니다.
- 체크포인트는 가중치를 CPU로 옮겨 저장하고 CPU로 읽습니다(`map_location`). 어느 장치에서 학습했든 같은 형식입니다 ✔(시험).
- CPU에 두는 것: ONNX 내보내기와 대조(`export_onnx.py`, GPU에 있는 망은 복사해서 씀), 추론 시간 측정(onnxruntime CPU 스레드 1: planner가 도는 경로), 닫힌 루프의 한 관측씩 추론(`evaluate.py --device` 기본 `cpu`, 아래 측정), 시뮬레이터(C++).
- `sweep.py`의 하위 프로세스(spawn)는 부모와 같은 환경을 씁니다 ✔. `train`이 첫 줄에 python 경로와 `--device`를 찍고, 항목마다 `train.json`에 `device`, `device_name`, `torch`(버전), `cuda_peak_mib`를 씁니다. `device`가 없는 `train.json`은 그 필드가 생기기 전에 CPU 빌드로 학습한 항목입니다.
- `ppo.py`는 시작할 때만 고릅니다. 중간에 CUDA 오류가 나면 멈춥니다 △.

**CPU와 GPU의 결과** ✔(`runs/sweep`의 시범, 같은 시드, 항목 하나씩 혼자 실행, CPU는 스레드 2):

| 항목(데이터 3만) | epoch(최선) | 검증 균형 정확도 GPU / CPU | 검증 손실 GPU / CPU | 학습 시간 GPU / CPU |
|---|---|---|---|---|
| `slots-10k-30k` | 14 (11) | 0.93550 / 0.93550 | 0.055449 / 0.055498 | 3.9 s / 7.2 s |
| `mlp-10k-30k` | 16 (13) | 0.93527 / 0.93527 | 0.062288 / 0.062296 | 2.8 s / 1.9 s |
| `attn-10k-30k` | 17 (14) | 0.93572 / 0.93572 | 0.0683253 / 0.0683253 | 10.6 s / 43.5 s |

- GPU로 두 번 돌리면 비트 단위로 같습니다(결정적). CPU 빌드(`.venv`)와 CUDA 빌드의 CPU도 비트 단위로 같습니다.
- GPU와 CPU는 비트 단위로 같지 않고, 반올림 차이가 학습을 거치며 자랍니다. epoch별 학습 손실 차이는 최대 2e-7(`attn`)–1e-4(`slots`), 검증 손실은 5e-7–4e-4, 가중치는 최대 1e-3–8e-2입니다. 세 항목 모두 같은 epoch를 고르고 최종 검증 균형 정확도가 같았지만, `slots-10k`는 중간 epoch 하나에서 균형 정확도가 0.012 달랐습니다. 비교 실험에서 항목 사이의 작은 차이는 이 정도(같은 망을 장치만 바꿔 다시 학습한 차이)를 잡음으로 보고 읽어야 합니다.
- `attn-1m-all`: CPU(4개 동시 × 스레드 2)로 4 epoch까지 간 기록(`runs/sweep/entries/attn-1m-all/train.cpu-stopped.log`)과 GPU 기록이 epoch마다 비슷합니다(검증 균형 정확도 CPU 0.949, 0.942, 0.941, 0.945 / GPU 0.945, 0.939, 0.944, 0.947). epoch당 시간은 CPU 1,220–1,560 s, GPU 17–18 s입니다.

**학습 처리량**(배치 512, 정방향·역방향·Adam, samples/s) ✔. CPU는 `DEFAULT_RATES`(4개 동시 × 스레드 2에서 한 개당), GPU는 `sweep.py plan --measure --device cuda`로 닫힌 루프 평가가 CPU에서 도는 중에 쟀습니다:

| 망 | CPU(4개 동시, 한 개당) | GPU 혼자 | GPU 4개 동시(한 개당) |
|---|---|---|---|
| `mlp-10k` | 223,150 | 110,980 | 103,521 |
| `mlp-1m` | 12,300 | 123,538 | 102,823 |
| `slots-10k` | 39,690 | 90,668 | 56,383 |
| `slots-100k` | 16,700 | 86,848 | 56,350 |
| `slots-1m` | 2,370 | 92,751 | 53,660 |
| `attn-10k` | 7,260 | 48,611 | 20,387 |
| `attn-100k` | 1,690 | 39,710 | 15,497 |
| `attn-1m` | 320 | 25,397 | 6,792 |

- 작은 MLP는 GPU가 커널을 띄우는 시간에 묶여 CPU보다 느립니다. 몇 초짜리라 기본(GPU)을 그대로 둡니다.
- 4개를 동시에 돌리면 GPU 전체 처리량이 혼자보다 1.1배(`attn-1m`, GPU가 꽉 참)–3.7배(`mlp-10k`, Python 쪽에 묶임)입니다. 한 개당 GPU 메모리는 `attn-1m-all`이 최대 846 MiB(데이터 포함, CUDA 컨텍스트 별도)라 4개가 8 GB에 들어갑니다. 게임을 켠 채면 `--jobs`를 줄입니다.
- `torch.optim.Adam(fused=True)`는 0–10% 빨라 기본(foreach)을 그대로 두었습니다.

**한 관측씩 추론**(닫힌 루프처럼 관측 하나를 넣고 argmax까지, torch, 1,000번의 중앙값/p99 µs) ✔:

| 망 | CPU 스레드 1 | GPU |
|---|---|---|
| `mlp-10k` | 124 / 302 | 617 / 1,417 |
| `mlp-1m` | 292 / 631 | 864 / 1,992 |
| `slots-10k` | 316 / 715 | 1,220 / 2,902 |
| `slots-100k` | 332 / 758 | 1,128 / 2,517 |
| `slots-1m` | 495 / 1,086 | 1,284 / 2,604 |
| `attn-10k` | 950 / 1,430 | 2,980 / 5,731 |
| `attn-100k` | 1,107 / 1,730 | 3,621 / 6,811 |
| `attn-300k` | 1,932 / 2,579 | 4,260 / 7,535 |
| `attn-1m` | 2,551 / 3,499 | 4,289 / 7,307 |

- 모든 크기에서 CPU가 1.7–5배 빠릅니다(GPU는 호출마다 커널 띄우기, 복사, 동기화). 그래서 `evaluate.py`와 `sweep.py eval`의 닫힌 루프는 CPU에서 추론합니다. 시뮬레이터가 결정당 약 33 ms(작업 프로세스당 30 결정/s)라 추론은 어느 쪽이든 그보다 작습니다.

**PPO**(`ppo.py --init scratch`, 작업 프로세스 4개, 롤아웃 512 결정, 갱신 16번, 앞 2번을 뺀 중앙값) ✔:

| 망 | 장치 | 롤아웃 s | 갱신 s | 결정/s |
|---|---|---|---|---|
| `slots`(기본, 106k) | CPU | 2.96 | 0.10 | 168 |
| `slots`(기본, 106k) | GPU | 3.50 | 0.17 | 140 |
| `attn-1m` | CPU | 3.36 | 2.34 | 90 |
| `attn-1m` | GPU | 3.81 | 0.50 | 118 |

- 롤아웃에서는 결정마다 관측 4개를 GPU로 보내고 행동을 받아 오는 시간이 붙어 GPU가 0.5 s 느립니다. 갱신은 큰 망에서 GPU가 4.6배 빠릅니다. 기본 망은 CPU가 16% 빠르고 큰 망은 GPU가 32% 빠릅니다. 기본은 규칙대로 `auto`(GPU)입니다.

## 환경(`vecenv.py`)

- `VecEnv(workers, policy, scenarios, seed, action_set="all"|"lane", **시나리오 필드)`. `idm_mobil_actions()`는 작업 프로세스마다 지금 관측에서 IDM+MOBIL이 낼 행동을 돌려줍니다(모방 라벨용). 작업 프로세스는 `spawn`으로 띄우고 파이프로 한 번에 한 결정씩 주고받습니다.
- 작업 프로세스 w의 k번째 에피소드는 시드 `seed + 1,000,003 × w + k`이고 시나리오는 `(seed, w)`로 정한 난수로 `scenarios`에서 고릅니다. 같은 인자면 같은 에피소드 순서입니다.
- 에피소드가 끝나면 작업 프로세스가 바로 reset하고 새 관측을 돌려줍니다. 그 결정의 info에 `episode`(보상 합, 길이, 시나리오, 시드, 지표)와 `final_obs`(시간 제한 끝의 가치 추정용)가 붙습니다.

## 망(`model.py`)

관측 구조(계약 C2, `contract.py`)를 따릅니다. 구조는 셋이고(2026-12-01, [docs/40](../../docs/40_learned_planner_study.md) A단계), 모두 `features(obs)`, 정책 머리 `actor`, 가치 머리 `critic`을 가져 모방·PPO·평가·ONNX가 같은 코드로 다룹니다.

- **`slots`(`PolicyNet`, 지금까지의 망):** 차량 칸 18개(차로 3 × 앞 3·뒤 3, 칸마다 5값)에 같은 가중치의 인코더(5 → w → w, ReLU)를 씁니다. 차로마다(따라가는 차로, 왼쪽, 오른쪽) 차량이 있는 칸만 max-pool합니다. 빈 차로는 0입니다. 칸 순서와 빈 칸의 값은 결과에 영향이 없습니다 ✔(시험). 자차와 앞차 값 28개는 28 → w입니다. 합친 값 위에 정책 머리와 가치 머리(각 → 2w → 2w → 7 또는 1, tanh)를 따로 둡니다. 기본값(64, 64, 128)은 매개변수 106,248개(정책 경로 56,711개)로 전과 같습니다 ✔.
- **`mlp`:** 118칸을 그대로 다층 퍼셉트론(ReLU)에 넣습니다. 가치는 같은 모양의 다른 MLP입니다.
- **`attn`:** 차량 칸 18개와 자차 토큰 하나(자차·앞차 28값)를 토큰으로 둡니다. 칸 토큰은 5값의 선형 임베딩에 칸 자리(차로 × 앞뒤 순서)의 학습 임베딩을 더한 것입니다. 작은 트랜스포머 인코더(pre-norm, 2–4층, 다중 헤드 자기 주의, GELU)를 지나 자차 토큰의 출력(LayerNorm)이 정책·가치 머리로 갑니다. 빈 칸은 키에서 가립니다(가산 마스크 −1e9). 자차 토큰은 가리지 않아 모든 칸이 비어도 행 전체가 가려지는 일이 없습니다 ✔(시험: 빈 칸의 값이 결과를 바꾸지 않고 NaN이 없음). ONNX 내보내기를 위해 PyTorch의 융합 경로 없이 MatMul·Softmax·LayerNormalization으로 썼습니다.
- **크기**(`model.PRESETS`, `build(structure, size)`): 정책 경로(가치 머리만 빼고 전부, `actor_parameter_count`)의 매개변수가 약 10k, 30k, 100k, 300k, 1M입니다 ✔. 시험이 목표의 ±10% 안인지 봅니다.

| 크기 | `mlp`(폭, 층) | 정책 경로 | `slots`(w) | 정책 경로 | `attn`(d, 층, 헤드, FF) | 정책 경로 |
|---|---|---|---|---|---|---|
| 10k | 55, 2 | 10,017 | 26 | 10,199 | 22, 2, 2, 44 | 10,105 |
| 30k | 120, 2 | 29,647 | 46 | 29,999 | 40, 2, 4, 80 | 30,607 |
| 100k | 194, 3 | 100,111 | 86 | 100,799 | 60, 3, 4, 120 | 95,767 |
| 300k | 357, 3 | 300,601 | 150 | 300,607 | 96, 4, 4, 192 | 314,407 |
| 1M | 556, 4 | 999,139 | 275 | 997,982 | 172, 4, 4, 344 | 994,683 |

- 가치 머리를 더한 전체는 `mlp`가 약 2배(같은 모양의 MLP), `slots`가 약 1.9배, `attn`이 3–7% 더 큽니다.
- 체크포인트는 학습한 행동 집합(`action_set`)과 구조·크기(`arch`)를 적습니다. `arch`가 없는 체크포인트(2026-12-01 전)는 기본값의 `PolicyNet`으로 읽습니다 ✔(`runs/c2u/ppo_bc/final.pt`, 시험). `export_onnx.py`가 행동 집합을 메타데이터에 씁니다.
- 마스크된 행동의 로짓은 −1e9입니다. softmax 확률이 정확히 0이라 뽑히지 않습니다 ✔(시험: 4,000개 × 5번 표본).
- ONNX 대조는 세 구조 모두 통과합니다 ✔: 15개 크기 전부(무작위 입력, 배치 1·7·256으로 동적 배치 확인), 시험에서는 구조마다 10k·100k를 정책 출력층을 키워 로짓이 1 정도인 상태로 봅니다.

## 모방(`bc.py`)

- `collect`는 행동 트리가 운전하는 시뮬레이터에서 결정마다 결정 전의 관측·마스크와 라벨을 저장합니다.
- **라벨:** 그 결정 동안 트리가 원한 쪽(`teacher_action`: 그 단계의 planner tick 가운데 차선 변경을 원한 첫 tick의 쪽)입니다. 상태기계가 Signal·WaitGap인 tick과, Idle·Done·Abort에서 트리가 한쪽을 원한 tick을 셉니다. **tick이 시작할 때 상태기계가 Execute(옮기는 중)인 tick은 세지 않습니다**(2026-12-01 바꿈, docs/38 C2). 옮기기는 keep이어도 끝까지 가고, 끝나는 결정에서 같은 쪽을 쥐고 있으면 상태기계가 그쪽으로 한 번 더 바꾸기 때문입니다. 바꾼 자리는 시뮬레이터의 `Sim::plan_tick`(`apps/sim/src/sim.cpp`)이고, 시뮬레이터 시험 `TeacherActionFromTree`가 처음부터 끝까지 Execute인 단계의 라벨이 keep인지 봅니다 ✔(시험 18개 통과, 그 주행에서 그런 단계 10개, 원함 0). 행동이 "지금 원하는 쪽"이라(docs/38) 트리가 원하는 동안의 모든 결정이 같은 라벨입니다. 2026-12-01 전의 시범(`runs/c2`, `runs/c2u`)은 Execute도 센 라벨입니다.
- 트리가 아무 쪽도 원하지 않은 결정은 그 관측에서 IDM+MOBIL이 낼 행동을 라벨로 씁니다(`--mix-idm`, 기본 켬, 결정 전에 물음). 운전은 늘 트리가 하므로 IDM+MOBIL의 라벨은 주행을 바꾸지 않습니다.
- 결정 시점의 마스크가 막은 라벨은 keep으로 바꿉니다(트리가 1초 안에서 간격이 열린 뒤에 원한 경우). 행동 트리는 속도와 시간 간격을 바꾸지 않아서 라벨은 keep, change_left, change_right뿐입니다.
- 관측 칸마다 최소·최대·평균·표준편차를 찍고 `<out>.obs_stats.json`에 씁니다. ±3을 넘는 칸과 늘 같은 값인 칸도 찍습니다.
- 시범 파일은 섞은 라벨(`action`)과 함께 두 출처(`tree_action`, `idm_action`)를 따로 둡니다.
- `train`은 마스크된 로짓의 교차 엔트로피입니다. 클래스 가중치(빈도의 역수, 상한 `--max-weight` 기본 10), 코사인 학습률 감소(끝 5%, `--warmup`이면 앞에 직선 증가), 에피소드 단위 검증 분할(20%)입니다. 학습 루프는 `bc.fit` 하나이고 `sweep.py`도 그것을 씁니다(검증 손실이 가장 낮은 epoch를 남기는 조기 종료 포함).
- `--structure`(`mlp`, `slots`, `attn`, 기본 `slots`)와 `--size`(`10k`…`1m`, 기본은 구조의 기본값)로 망을 고릅니다. `--labels`는 `mixed`(기본: 트리, 트리가 원하지 않으면 IDM+MOBIL) 또는 `tree`(트리만, 원하지 않으면 keep)입니다. `ppo.py`도 `--init scratch`에서 `--structure`, `--size`를 받고, 체크포인트에서 시작하면 그 구조를 씁니다.

## PPO(`ppo.py`)

- CleanRL의 `ppo.py` 형식입니다: GAE(γ 0.99, λ 0.95), 클립 0.2, 가치 클립, 엔트로피 0.01, 롤아웃 4 × 128 결정, 4 epoch × 미니배치 4, Adam 3e-4. 보상은 학습에서만 0.1배입니다.
- 학습률은 실행 길이(`--minutes` 또는 `--decisions`)에 걸쳐 3e-4에서 그 10%(`--lr-final`)까지 직선으로 줄입니다.
- **중간 평가:** `--eval-every`(기본 15) 갱신마다 지금 정책(argmax)이 고정 시드 9000으로 시나리오 0·1·4를 90 s씩 달립니다. 학습 프로세스 안에서 돌아 작업 프로세스를 늘리지 않고 한 번에 약 4.5 s입니다. `eval.csv`에 보상, km/h, 차선 변경, 오른쪽 차로 밖 %, 오른쪽 유지 벌점 시간, 깜빡이만 켠 시간, 차선 변경을 원한 결정의 비율, 충돌 수를 씁니다.
- `--actions`(기본 `lane`)로 행동 집합을 정합니다.
- 마스크는 표본을 뽑을 때와 갱신할 때 모두 씁니다. 엔트로피는 허용된 행동만으로 계산합니다(마스크된 행동의 0 × log 0은 기울기가 NaN).
- 시간 제한이나 도로 끝으로 끝난 에피소드는 마지막 관측의 가치로 이어 받고, 충돌·이탈로 끝난 것은 받지 않습니다.
- `runs/<run>/`에 `progress.csv`(갱신마다: 결정 수, 벽시계, 처리량, 롤아웃·갱신 시간, 결정당 보상, 최근 20개 에피소드 보상, 손실, 엔트로피, KL, 행동 비율), `episodes.csv`(끝난 에피소드마다 지표), `args.json`, `update_NNNNN.pt`, `final.pt`를 씁니다.

## ONNX(`export_onnx.py`)

- 입력 `obs` float32 [N, 118], `mask` float32 [N, 7](1 허용), 출력 `logits` float32 [N, 7](마스크된 행동은 −1e9). 행동은 `argmax(logits)`입니다. 이름과 값은 `contract.py` 한 곳에 있습니다.
- `metadata_props`: `contract`=`ets2-tactical-policy`, `contract_version`=`1`, `obs_size`=`118`, `actions`=행동 이름 7개, `action_set`=체크포인트의 `all` 또는 `lane`, `decision_period_s`=`1.0`.
- opset 17, TorchScript 내보내기(`dynamo=False`)입니다. torch 2.9부터 폐기 예정이지만 2.15에 있습니다. dynamo 내보내기는 cp949 콘솔에서 진행 출력의 이모지 때문에 멈췄고 더 보지 않았습니다.
- 대조: 무작위 입력(배치 1·7·256, 행동 집합의 마스크 적용)과 시뮬레이터 관측 200개에서 허용된 로짓의 최대 차이, argmax 일치, 마스크 값이 정확히 −1e9인지, 입출력 모양, opset, 다시 읽은 메타데이터가 `contract.py`와 같은지 봅니다.

## 평가(`evaluate.py`)

- 정책: `tree`(행동 트리), `idm_mobil`, `keep`(늘 유지), 그리고 `--checkpoint 이름=경로`마다 체크포인트(마스크된 로짓의 argmax, `--sample`이면 표본). `--actions`(기본 `lane`)가 모든 정책의 행동 집합입니다.
- 시드는 모든 정책에 `1000 + k`라 같은 도로와 같은 교통 시작에서 비교합니다.
- 표: 정책·시나리오별 거리(따라가는 차로 중심), 평균 속도, 차선 변경 수, 맨 오른쪽 차로 밖 시간 비율, 오른쪽 유지 벌점이 붙은 시간, 깜빡이만 켜 있던 시간, 최소 TTC(시드 중 최소), 충돌·이탈한 에피소드 수, 보상 합. 에피소드별 값은 `--out`(기본 `runs/eval/episodes.csv`)입니다.
- `--shadow`: 체크포인트마다 같은 시드로 섀도 모드를 더 돌립니다(`shadow_episode`). 트리가 운전하고 체크포인트는 결정마다 고르기만 하며, 트리의 라벨(`teacher_action`, 결정 시점의 마스크가 막으면 keep: 모방 라벨과 같은 규칙)과 비교합니다. 게임 planner의 `shadow`와 같은 비교입니다. 일치율과 트리의 차선 변경에 대한 쪽별 재현율·정밀도를 찍고 `<out 이름>_shadow.csv`에 씁니다 ✔.

## 신경망 비교 A단계(`sweep.py`, 2026-12-01)

[docs/40](../../docs/40_learned_planner_study.md)의 A단계입니다. 구조 셋과 크기 다섯의 망이 시뮬레이터의 행동 트리를 상황별로 얼마나 따라 하는지, 데이터 양에 따라 어디까지 좋아지는지, 열린 루프의 정확도가 닫힌 루프에서 유지되는지, CPU 추론 시간이 얼마인지 봅니다. 2026-12-01에 전체를 돌렸습니다([결과](#전체-실행-결과-2026-12-01)). 학습 21개 중 20개는 CPU 빌드로, 마지막 `attn-1m-all`은 GPU로 학습했습니다.

**전체 실행 명령**(교사를 바꾸는 planner 변경(S1)이 커밋되고 시뮬레이터 DLL을 다시 빌드한 뒤. 시뮬레이터가 planner 헤더를 같이 컴파일하므로 빌드를 빼면 옛 교사로 시범을 모읍니다):

```powershell
pixi run cmake --build apps/sim/build                                  # 저장소 루트에서
cd apps/learn
.venv-cuda/Scripts/python sweep.py plan --plan default                      # 항목 21개와 시간 추정(저장된 처리량)
.venv-cuda/Scripts/python sweep.py collect --run runs/sweep --plan default  # 시범 60만 결정, 약 44분
.venv-cuda/Scripts/python sweep.py train --run runs/sweep                   # 모방 21개, GPU에서 약 9–16분 △(CPU 빌드는 약 2.6–3시간)
.venv-cuda/Scripts/python sweep.py eval --run runs/sweep                    # 열린 루프, 추론 시간, 닫힌 루프, 16분
.venv-cuda/Scripts/python sweep.py report --run runs/sweep                  # runs/sweep/report/
```

- 장치: `train`과 `eval`의 열린 루프는 `--device auto`(GPU, 안 되면 CPU), 추론 시간(onnxruntime)과 닫힌 루프(한 관측씩)는 CPU입니다. 결과 표의 `trained on, s` 칸이 항목마다 학습한 장치와 학습 시간입니다.
- 모든 프로세스가 우선순위 "보통 미만"입니다. 게임을 끄고 돌릴 때는 명령마다 `--priority normal`입니다(처리량은 그만큼 오를 수 있음 △).
- 끊겨도 같은 명령을 다시 돌리면 됩니다. `train`은 `train.json`이 있는 항목을, `eval`은 `open_loop.json`·`latency.json`·`closed.json`이 있는 부분을 건너뜁니다. `collect`는 `split.json`이 있으면 하지 않습니다(`--force`).
- 일부만: `--only "attn-*"`(항목 이름 패턴). `--jobs`, `--threads`(학습), `--workers`, `--seeds`, `--minutes`(닫힌 루프)로 계획 값을 바꿉니다. 계획은 `runs/sweep/plan.json`에 남고 `--plan 파일.json`으로 다른 계획을 줄 수 있습니다.

**계획 `default`**

- 시범: 60만 결정, 작업 프로세스 8개, 시나리오 0·1·2·4, 에피소드 300 s, 행동 집합 `lane`, `bc.py collect` 그대로(IDM+MOBIL의 라벨도 저장). 에피소드의 20%를 시드로 골라 떼어 둡니다(`split.json`). 결정 단위가 아니라 에피소드 단위라 열린 루프 수치가 같은 에피소드의 이웃 결정으로 부풀지 않습니다.
- 항목: 구조 3 × 크기 5를 학습용 전체(약 48만 결정)로, 그리고 `slots`·`attn`의 100k를 3만·10만·30만 결정으로(데이터 양). 합 21개. 이름은 `구조-크기-데이터`(예: `attn-100k-30k`)입니다.
- 데이터 양: 떼어 두지 않은 에피소드를 시드로 정한 순서로 통째로 이어 붙여 그 수에서 자릅니다. 작은 것이 큰 것의 앞부분입니다 ✔(시험). 그 안에서 에피소드의 10%가 조기 종료용 검증입니다.
- 학습(`bc.fit`): 라벨 `tree`(트리의 바람만, 없으면 keep. 마스크가 막으면 keep), 배치 512, Adam, 학습률 `mlp`·`slots` 1e-3, `attn` 5e-4, 앞 3% 직선 증가 뒤 코사인, 클래스 가중치 상한 10. epoch = 300만 ÷ 학습 결정 수를 올림해 4–100 사이(전체 데이터에서 7, 3만에서 100). 검증 손실이 3 epoch 동안 나아지지 않으면 멈추고 가장 좋은 epoch를 남깁니다.
- 평가: 시나리오 0–4 × 시드 4(1000–1003, `evaluate.py`와 같음) × 5분. 기준선 tree, idm_mobil, keep.

**평가 내용**

- 열린 루프(떼어 둔 에피소드): 정확도, 균형 정확도(라벨에 있는 행동별 재현율의 평균), 행동별 재현율·정밀도, 그리고 상황별 결정 수·정확도·균형 정확도. 비교 행: 같은 결정에서 저장된 IDM+MOBIL의 바람, 늘 keep.
- 추론 시간: ONNX로 내보내고(`policy.onnx`) 무작위 입력과 떼어 둔 관측 512개로 대조한 뒤, ONNX Runtime CPU 스레드 1개로 관측 하나씩 50번 데우고 1,000번 잰 중앙값과 p99(µs). 다른 일을 하지 않는 순서로 하나씩 잽니다.
- 닫힌 루프(`evaluate.py`): 망이 운전한 에피소드의 지표(거리, km/h, 차선 변경, 오른쪽 차로 밖 %, 오른쪽 유지 벌점 s, 깜빡이만 켠 s, 최소 TTC, 충돌, 이탈, 보상)와, 같은 시드의 섀도 모드(트리가 운전하고 망은 고르기만 함)에서 트리와의 결정 일치율·균형 정확도·쪽별 재현율과 정밀도.

**상황**(관측 칸만으로, 겹칠 수 있음. `sweep.SITUATIONS`):

| 상황 | 조건 | 근거 |
|---|---|---|
| `no_lead` | 앞차 있음(24)이 0 | |
| `slow_lead` | 100 m(25) 안의 앞차가 설정 속도(1)보다 10 km/h 넘게 느림(앞차 속도 = 0칸 + 26칸) | 트리의 `SlowLead`(`planning/world.hpp`: `range_m` 100, `margin_mps` 10 km/h). 상대 속도(26)만 보면 느린 앞차를 따라갈 때 0 근처라 못 잡음 |
| `side_blocked` | 있는 옆 차로(5, 6)에 상자(중심 ± 길이/2)가 기준점 뒤 23 m–앞 15 m와 겹침 | 트럭·트레일러가 기준점 뒤 12.9 m–앞 5.2 m(`apps/sim` `EgoGeometry`), 앞뒤로 10 m씩 더함. `gap_problem`의 시간 간격 규칙은 아님 |
| `changing` | 상태기계(9–14)가 Signal, WaitGap, Execute | |
| `lane_end` | 1000 m 안에 차로 끝(21 < 1) | 시뮬레이터에는 아직 없어 0개 |
| `keep_right_possible` | 오른쪽 차로(6)가 있고, 위 기준으로 막히지 않았고, 앞 범퍼에서 0–150 m 앞에 뒤끝이 있는 차 가운데 설정 속도보다 10 km/h 넘게 느린 차가 없음 | 트리의 `KeepRight`(`range_m` 150)와 `SlowLead`의 여유 |

**결과 파일**(`runs/sweep/`): `entries/<이름>/`에 `model.pt`, `train.log`, `train.json`, `open_loop.json`, `policy.onnx`, `latency.json`, `closed.json`, `closed_episodes.csv`, `shadow_episodes.csv`. `baselines/closed.json`, `open_loop_references.json`. `report/results.csv`(항목마다 한 줄, 비교 행 포함), `report/results.md`(표), 그림 `size_vs_balanced_accuracy.png`, `size_vs_situations.png`, `size_vs_closed_loop.png`, `size_vs_latency.png`, `data_vs_balanced_accuracy.png`.

**시간 추정**(`sweep.py plan --plan default`, 이 PC: Ryzen 7 3700X 8코어, 게임이 멈춘 채 켜져 있음, 보통 미만) △: 처리량은 짧은 측정(`runs/sweep_rates`)에서 잰 값이고 전체를 돌려 본 것은 아닙니다.

| 단계 | 추정 | 근거(잰 값 ✔) |
|---|---|---|
| collect | 44분 | 작업 프로세스 8개, 300 s 에피소드로 1.6만 결정: 229 결정/s |
| train | 많아야 2.7시간 | 21개 학습 시간의 합 7.2시간을 4개씩 긴 것부터. `attn-1m` 하나가 162분(4개 동시 × 스레드 2에서 320 샘플/s: 정책 경로 100만 × 토큰 19라 `slots-1m`(2,370/s)보다 7배 느림). 조기 종료는 넣지 않은 상한 |
| eval | 약 25분 | 닫힌 루프 27만 결정(망 21개 × 운전·섀도, 기준선 3개 × 시나리오 5 × 시드 4 × 5분)을 작업 프로세스당 30 결정/s × 8개(3분 에피소드로 잼). 열린 루프 2분, 내보내기·추론 시간 3분 |
| 합 | 약 3.8시간 | |

- `attn-1m`이 학습 시간을 정합니다. 스레드를 2개에서 4개로 늘려도 혼자 돌 때 613 → 706 샘플/s뿐이었고, `F.scaled_dot_product_attention`(융합 주의)은 오히려 느렸습니다(10k 12,074 → 10,971, 1M 593 → 554 샘플/s) ✔.
- 위 표는 CPU 빌드의 추정입니다. GPU(`.venv-cuda`)에서는 학습이 4개씩 약 9분(긴 것부터 나눈 값), 하나씩 약 16분으로 줄어듭니다 △(항목마다 실제 epoch 수 × 잰 GPU 처리량. `attn-1m-all` 하나는 추정 127 s, 실제 125 s ✔). 시범 모으기와 닫힌 루프는 시뮬레이터(CPU)라 그대로입니다.

**짧은 실행** ✔(`--plan smoke`, `runs/sweep_smoke`, 57 s): 시범 4,000 결정(작업 프로세스 8개, 60 s 에피소드, 201 결정/s), 에피소드 72개 중 14개(760 결정) 떼어 둠. 항목 6개(`slots`·`attn` × 10k·30k, `mlp-10k`, 데이터 1k의 `attn-10k`) × 2 epoch, 닫힌 루프 시나리오 0–4 × 시드 1 × 30 s. 같은 명령을 두 번 돌리면 같은 수치가 나옵니다(시드 고정). 수치는 뜻이 없고 각 단계가 끝까지 도는지만 봅니다.

- 다시 돌린 `train`은 6개를 모두 건너뛰었습니다(이어 하기). ONNX 대조 6개 모두 통과, 추론 시간 중앙값/p99: `mlp-10k` 20/34 µs, `slots-10k` 47/77 µs, `attn-10k` 132/242 µs, `attn-30k` 151/270 µs.
- 떼어 둔 결정에서 트리 라벨은 keep 720, change_left 40, change_right 0이고, 상황별 결정 수는 `no_lead` 78, `slow_lead` 411, `side_blocked` 444, `changing` 72, `lane_end` 0, `keep_right_possible` 2입니다(트럭이 거의 맨 오른쪽 차로에 있음).
- `report`가 `results.csv`, `results.md`, 그림 5개를 냈습니다.

### 전체 실행 결과 (2026-12-01)

`runs/sweep`, 계획 `default`입니다. 표 전체는 `runs/sweep/report/results.md`, 그림 5개는 같은 폴더에 있습니다 ✔.

- **실행:** collect 60만 결정 2,517 s(238 결정/s, 작업 프로세스 8개), 에피소드 2,005개 중 401개(120,300 결정)를 떼어 둠. train은 CPU 빌드로 4개씩 × 스레드 2를 돌려 20개가 6,152 s에 끝났습니다. 남은 `attn-1m-all`은 4/7 epoch(약 6,240 s)에서 멈추고 GPU로 처음부터 다시 학습했습니다(125 s). eval 969 s: 열린 루프(GPU) 13 s, 내보내기·추론 시간 약 14 s, 닫힌 루프 27만 결정 941 s(작업 프로세스당 36 결정/s). 어느 항목을 어디서 학습했는지는 표의 `trained on, s` 칸입니다.
- **크기별 균형 정확도**(떼어 둔 결정, 학습 데이터 전체). 비교: IDM+MOBIL의 바람 0.388, 늘 keep 0.333. 정확도는 모든 망이 0.981–0.992입니다(늘 keep 0.974).

| 크기 | `mlp` | `slots` | `attn` |
|---|---|---|---|
| 10k | 0.933 | 0.953 | 0.949 |
| 30k | 0.942 | 0.959 | 0.955 |
| 100k | 0.935 | 0.965 | 0.960 |
| 300k | 0.950 | 0.968 | 0.966 |
| 1M | 0.943 | 0.968 | 0.959(GPU) |

- 모든 크기에서 `slots` ≥ `attn` > `mlp`이고, 100k–300k 뒤로는 거의 늘지 않습니다. `mlp`는 크기와 상관없이 0.933–0.950 사이를 오갑니다.
- `attn-1m-all`(GPU로 학습)은 `attn-300k`보다 낮습니다(0.959 대 0.966). change_right 정밀도가 0.40으로 오른쪽을 너무 자주 고릅니다. 가장 좋은 epoch가 7개 중 마지막이라 아직 검증 손실이 내려가던 중이었습니다. 위의 장치 비교에서 장치만 바꿔도 중간 epoch의 균형 정확도가 0.012까지 달랐으므로, 이 차이를 장치 탓으로도 크기 탓으로도 단정할 수 없습니다 △.
- **데이터 양**(100k): `slots` 3만 0.940, 10만 0.938, 30만 0.962, 전체(43만) 0.965. `attn` 3만 0.911, 10만 0.937, 30만 0.964, 전체 0.960. 10만에서 30만 사이에 크게 오르고 그 뒤로는 평평합니다.
- **상황별 약점:** `keep_right_possible`(3,783 결정)의 정확도가 가장 낮습니다: `mlp` 0.71–0.75, `attn` 0.65–0.87, `slots` 0.85–0.88(늘 keep이면 0.726). `slow_lead`(28,912)는 정확도 0.97–0.99지만 균형 정확도가 0.86–0.90으로 모든 망에서 두 번째로 낮습니다. `side_blocked`(75,128) 균형 정확도 0.90–0.96, `changing`(6,560) 0.99, `no_lead`(8,814) 0.93–0.99. `lane_end`는 결정이 없습니다(시뮬레이터에 없음).
- **닫힌 루프**(망이 운전, 시나리오 5 × 시드 4 × 5분): 망 21개의 주행 420개에서 충돌과 이탈이 0입니다. 보상은 273.8–288.2이고 비교는 tree 288.8, idm_mobil 277.8, keep 270.9입니다. 높은 것은 `attn-1m` 288.2(80.6 km/h, 차선 변경 1.65), `attn-300k` 287.4, `slots-1m` 286.1입니다. 맨 오른쪽 차로 밖 비율은 tree 46.8%에 비해 `slots`(데이터 전체)가 59–66%로 높고, 오른쪽 유지 벌점 시간은 1–17 s(tree 5.6 s), 최소 TTC는 6.2–8.0 s(tree 8.0 s)입니다.
- **섀도 모드**(트리가 운전, 망은 고르기만): 일치율 0.979–0.991, 균형 정확도 0.90–0.97(가장 높은 것 `slots-300k` 0.971). 트리의 change_right에 대한 정밀도가 `slots`(데이터 전체) 0.72–0.79인데 `mlp`·`attn`은 0.42–0.68입니다.
- **추론 시간**(ONNX Runtime CPU 스레드 1, 중앙값/p99 µs): `mlp` 20/44–99/268, `slots` 46/92–215/549(100k는 58/89), `attn` 130/252–727/1,295. 21개 모두 대조 통과. 결정 주기 1 s에 비해 모두 작습니다.

## 게임용 모델 (2026-12-01, 관측·마스크를 planner와 한 구현으로 바꾼 뒤)

시뮬레이터가 planner의 `planning/policy_io.hpp`로 관측과 마스크를 만들도록 바꾸고, 계약의 두 점(기다림의 한계 10 s, 1칸을 상한으로 자름)을 넣은 뒤 같은 순서를 다시 돌렸습니다 ✔. 산출물은 `runs/c2u/`, 내보낸 모델은 [`models/policy-lane.onnx`](models/README.md)입니다.

- 바꾸기 전후 비교 ✔: 트리 주행 4개(시나리오 0 시드 1·2, 시나리오 2 시드 3, 시나리오 4 시드 4) × 401 결정 × 행동 집합 2개에서 관측 118칸과 마스크가 비트 단위로 같았습니다. 트리는 간격 대기에 오래 머물지 않아 기다림의 한계가 드러나지 않습니다. 늘 한쪽을 원하는 외부 정책으로 돌리면 밀집 시나리오(2, 시드 2)에서 간격 대기 10.9 s부터 9개 결정의 왼쪽 마스크만 1에서 0으로 바뀌었습니다.
- 시범 6만 결정(373 s, 161/s): 라벨은 지난 실행과 같습니다(keep 54,875, change_left 1,684, change_right 3,441). 모방: 검증 정확도 0.982.
- PPO 4분(모방에서 시작, 3.7만 결정). 평가(시나리오 0–4 × 시드 2, 3분, 50 에피소드 61 s):

| 정책 | 거리 km | km/h | 차선 변경 | 오른쪽 차로 밖 % | 오른쪽 유지 벌점 s | 깜빡이만 켠 s | 최소 TTC s | 충돌 | 이탈 | 보상 |
|---|---|---|---|---|---|---|---|---|---|---|
| tree | 4.02 | 80.3 | 1.4 | 44 | 2 | 5 | 8.0 | 0 | 0 | 172.4 |
| idm_mobil | 3.94 | 78.9 | 0.8 | 40 | 14 | 3 | 8.7 | 0 | 0 | 167.8 |
| keep | 3.74 | 74.8 | 0.0 | 10 | 12 | 0 | 9.4 | 0 | 0 | 161.6 |
| bc | 3.87 | 77.3 | 0.8 | 18 | 0 | 6 | 7.6 | 0 | 0 | 167.4 |
| ppo_bc | 4.07 | 81.3 | 1.1 | 57 | 11 | 7 | 7.6 | 0 | 0 | 172.7 |

- 보상이 높은 ppo_bc를 `models/policy-lane.onnx`로 냈습니다(대조 통과). 왼쪽으로는 앞지르러 가지만 오른쪽으로는 거의 돌아오지 않습니다(왼쪽으로 간 8개 에피소드 중 1개). 깜빡이만 켠 채 한 번에 가장 오래 있은 시간은 14 s로, 기다림의 한계가 지난 실행의 138 s를 막았습니다. 자세한 것은 [models/README.md](models/README.md)입니다.

## 계약 C2로 바꾼 뒤의 짧은 실행 (2026-12-01, 게임이 켜진 PC, 작업 프로세스 4개, 우선순위 보통 미만)

이 실행의 보상·라벨·교통은 위 절들의 설명대로입니다. 4분짜리 학습이라 학습 결과로 읽기보다 방향을 보는 실행입니다. 산출물은 모두 `runs/c2/`에 있습니다.

**시범** ✔: 6만 결정 343 s(175/s), 에피소드 200개.

- 라벨: keep 54,875, change_left 1,684, change_right 3,441(차선 변경 라벨 8.5%. 지난번 2만 결정에 55개였음).
- 트리의 바람에서 온 라벨 2,256, 트리가 아무 쪽도 원하지 않을 때 IDM+MOBIL에서 온 라벨 2,869(그중 change_right 2,256). 마스크가 막아 keep으로 바꾼 것은 301개, 모두 트리의 첫 바람입니다.
- **관측 칸의 크기** ✔: ±3을 넘는 칸은 없습니다. 앞차 간격 최대 2.46(246 m), 차량 칸의 상대 호 길이 −1.6–2.0, 상대 속도 −1.4–2.3입니다. 늘 같은 값인 칸은 19–23(합성 도로에 경로·차로 끝·정지가 없음), 2(시간 간격: 트리는 바꾸지 않고 무작위화를 끈 실행), 47(따라가는 차로 바로 뒤 첫 차의 트레일러 여부: 바로 뒤에 오는 상자는 늘 견인차라 0)입니다. 16(차로 오프셋)은 차선 변경이 시작되면 따라가는 차로가 목표 차로로 바뀌어 ±1까지 갑니다.

**모방** ✔(20 epoch, 23 s): 검증 정확도 0.982(늘 keep이면 0.929). change_left 재현율 0.92·정밀도 0.75, change_right 재현율 0.96·정밀도 0.86. 지난번(재현율 0–0.75, 정밀도 0.025)과 달리 차선 변경을 배웁니다.

**PPO 4분씩** ✔(에피소드 120 s, 시나리오 0·1·2·4):

- 모방에서 시작(3.6만 결정): 결정당 보상 0.929 → 0.946. 중간 평가 4번의 보상 82.6 → 83.7(90 s × 3 시나리오 평균), 충돌 없음.
- 처음부터(3.5만 결정): 결정당 보상 0.921 → 0.978이지만 중간 평가는 82.8 → 81.5로 내려갔고, 평가 주행에서 깜빡이만 켠 시간이 90 s 중 35–40 s입니다.

**평가** ✔(`evaluate.py --actions lane`, 시나리오 0–4 × 시드 2, 3분, 같은 시드, 60 에피소드 52 s):

| 정책 | 거리 km | km/h | 차선 변경 | 오른쪽 차로 밖 % | 오른쪽 유지 벌점 s | 깜빡이만 켠 s | 최소 TTC s | 충돌 | 이탈 | 보상 |
|---|---|---|---|---|---|---|---|---|---|---|
| tree | 4.02 | 80.3 | 1.4 | 44 | 2 | 5 | 8.0 | 0 | 0 | 172.4 |
| idm_mobil | 3.94 | 78.9 | 0.8 | 40 | 14 | 3 | 8.7 | 0 | 0 | 167.8 |
| keep | 3.74 | 74.8 | 0.0 | 10 | 12 | 0 | 9.4 | 0 | 0 | 161.6 |
| bc | 3.87 | 77.3 | 0.8 | 18 | 0 | 6 | 7.6 | 0 | 0 | 167.4 |
| ppo_bc | 4.07 | 81.4 | 1.4 | 54 | 6 | 20 | 7.6 | 0 | 0 | 173.2 |
| ppo_scratch | 3.62 | 79.5 | 0.9 | 91 | 59 | 3 | 6.8 | 1 | 0 | 145.7 |

- 거리·보상은 시나리오·시드 평균, 최소 TTC는 전체의 최소, 충돌·이탈은 에피소드 수입니다. 시나리오별 표는 `runs/c2/eval.log`입니다.
- **ppo_bc**가 보상이 가장 높고 트리와 비슷합니다(173.2 대 172.4). 차선 변경은 에피소드당 1.4번으로 트리와 같습니다. 그러나 맨 오른쪽 차로 밖에 54% 있고(트리 44%), 10개 중 4개 에피소드는 끝날 때까지 90% 넘게 왼쪽에 있습니다. 오른쪽으로 돌아가는 일은 있지만(change_right를 원한 결정이 있는 에피소드 4개) 늘 하지는 않습니다. 한 에피소드(시나리오 0, 시드 1000)는 왼쪽을 143번 원하며 깜빡이를 138 s 켠 채 간격을 기다렸습니다. 마스크는 Signal·WaitGap 동안 같은 쪽을 계속 허락하므로 정책이 스스로 그만두지 않으면 끝없이 기다립니다.
- **bc**는 오른쪽을 잘 지킵니다(밖 18%, 벌점 0) 대신 앞차에 막혀 더 느립니다(77.3 km/h).
- **ppo_scratch**는 거의 늘 change_left를 원해 왼쪽 차로로 가서 머무릅니다(밖 91%). 시나리오 2의 한 에피소드에서 충돌했습니다. 4분으로는 오른쪽 유지 벌점(0.15/s)을 배우지 못했습니다.
- 내보낸 모델: `runs/c2/ppo_bc/policy.onnx`(대조 통과: 허용된 로짓 최대 차이 3.3e-6, argmax 464/464, 메타데이터 `action_set`=`lane`). 비교용으로 `runs/c2/bc_policy.onnx`도 냈습니다(대조 통과).

## 기록에서 본 교통 (2026-12-01)

`bag_traffic.py`로 첫 주행 기록 `bridge/recordings/20261201-010731-6e11b4e7`(게임 1.62.3.3, 밤의 도시와 외곽, 387 s)을 읽었습니다 ✔. 결과는 `data/traffic_20261201-010731.json`입니다. 교통은 0.2 s마다(1,840 표본) 보았고, 트럭 주변 200 m 안만 셉니다.

- 트럭이 받은 제한속도(대시보드): 50 km/h 53%, 60 km/h 10%, 80 km/h 25%, 모름 12%. 트럭 속도 중앙값 53 km/h, 설정 속도 66–81 km/h.
- 200 m 안의 차량(트레일러·기차 제외): 중앙값 4대, 95%가 10대 이하. 그중 트럭 비율 평균 20%, 상자 가운데 트레일러 비율 평균 14%. 기록 전체에서 본 트럭 견인차 19대, 트럭 트레일러 8개(트레일러 없는 견인차가 있음).
- 종류는 `TrafficState.kind`와 길이로 나눴습니다: car(kind "" 이고 5.3 m 미만), van(5.3–8 m), bus_or_long(8 m 이상), truck(kind에 truck), 트레일러는 끄는 차의 종류로 나눔. 기차(kind `train…`)는 셈에서 뺐습니다.

| 종류 | 상자 길이 m (5/50/95%) | 제한 80 km/h에서 속도/제한 (25/50/75/95%) | 가속 95% m/s² | 감속 5%/50% m/s² | 시간 간격 s (5/50/95%, 표본) |
|---|---|---|---|---|---|
| car | 3.8 / 4.7 / 5.0 | 1.08 / 1.40 / 1.61 / 1.72 | 2.0 | −1.8 / −1.4 | 0.9 / 1.9 / 4.4 (628) |
| van | 6.0 / 6.2 / 7.9 | 1.01 / 1.08 / 1.11 / 1.30 | 1.4 | −2.2 / −1.2 | 1.3 / 2.4 / 5.2 (175) |
| truck(견인차) | 6.0 / 6.2 / 6.5 | 0.88 / 0.92 / 0.92 / 1.02 | 0.7 | −2.1 / −1.2 | 2.0 / 3.8 / 4.8 (193) |
| 트럭 트레일러 | 11.2 / 13.7 / 13.9 | | | | |
| bus_or_long | 8.0 / 12.1 / 12.1 | 제한 50에서 1.00 | 0.6 | −1.1 / −1.0 | (2) |

- **속도/제한**은 트럭과 진행 방향이 20° 안인 움직이는 차만, 트럭이 받은 제한으로 나눴습니다(같은 방향이면 같은 도로일 가능성이 큼). 승용차의 제한은 트럭보다 높을 수 있어 승용차 값은 "트럭 제한 대비"입니다.
- **따라가기 판정:** 차로 기하 없이, 앞 상자의 중심이 따라오는 차의 좌표계에서 앞쪽이고 옆으로 1.2 m 안(차로 폭의 절반보다 작아 옆 차로 차를 잡지 않음)이고 두 차의 진행 방향이 10° 안이고 범퍼 사이가 100 m 미만이면 그중 가장 가까운 것을 앞차로 봅니다. 시간 간격 = 범퍼 사이 / 따라오는 차의 속도(5 m/s 넘는 차, 트레일러 제외). 급한 곡선에서는 60 m 앞의 앞차가 옆으로 벗어나 놓칩니다.
- 표본은 상관이 큽니다(같은 차를 0.2 s마다 다시 셈). 고유 차량은 승용차 33, 승합차 19, 트럭 19대입니다.

**시뮬레이터에 반영한 것**(`apps/sim/src/traffic.hpp`, `sim.hpp`):

| 항목 | 전 | 후 | 근거 |
|---|---|---|---|
| 세미트레일러 희망 속도(제한 80 기준) | 70–90 km/h | 70–82 km/h | 제한 80에서 트럭 속도/제한 중앙값 0.92, 95% 1.02(=82 km/h). 전 범위의 절반이 기록의 95%를 넘음 |
| 견인차 길이 | 6.0–6.9 m | 6.0–6.6 m | 기록 5–95%가 6.0–6.5 m |
| 세미트레일러 IDM 시간 간격 | 1.5–2.0 s | 1.8–2.4 s | 트럭이 따라갈 때 시간 간격 5%가 2.0 s, 중앙값 3.8 s. 전 범위가 기록의 거의 모든 값보다 짧음 |
| 승합차 | 없음 | 승용차의 20%가 5.9–7.2 m, 희망 속도 0.8배 | 고유 차량의 20%가 6–8 m 승합차이고 승용차보다 느림(제한 80에서 1.08 대 1.40) |
| 희망 속도와 제한 | km/h 고정 | 제한 80 기준, 시나리오 제한에 비례 | 속도를 제한 대비로 보았으므로 |
| 무작위화 | 트럭 폭 10–20 km/h | 6–14 km/h, 승합차 비율 0.05–0.3 | 위와 같음 |

- 바꾸지 않은 것: 승용차 희망 속도 100–135 km/h(제한 80의 1.25–1.69배. 기록 중앙값 1.40, 75% 1.61과 맞음), 승용차 길이 4.0–5.0 m(기록 3.8–5.0), 트레일러 길이 11.3–13.8 m(기록 11.2–13.9), IDM 가속·감속(승용차 a 1.5, b 2; 트럭 a 0.6, b 1.5: 기록의 가속 95% 2.0/0.7, 감속 중앙값 −1.4/−1.2와 어긋나지 않음), 승용차 IDM 시간 간격 1.0–1.6 s(기록 5% 0.9 s, 중앙값 1.9 s).
- **이 기록이 말해 주지 않는 것:** 밤의 도시 6.5분이라 고속도로 속도(제한 80 구간은 외곽 도로 25%뿐), 차선 변경 빈도(차로 기하가 없고 다차로 구간이 짧음), 고속도로 밀도와 차로별 밀도(200 m 원 안의 대수는 양방향·교차로·주차를 섞음), 트럭 비율(도시 밤 20%)은 알 수 없습니다. 이것들은 그대로 두었습니다: 밀도 4–18대/km/차로, 트럭 비율 0.35(무작위화 0.15–0.5), MOBIL 매개변수. 트레일러 없는 견인차도 넣지 않았습니다(고속도로에서의 비율을 모름).

## 지난 짧은 실행 (2026-11-30, 잠정 규격 111칸, 한 번 요청 행동)

아래는 계약 C2 이전의 기록입니다. 관측·행동·보상이 달라 위 표와 직접 비교할 수 없습니다.

파이프라인이 끝까지 도는지 보는 실행입니다. 학습 결과로 읽으면 안 됩니다.

**처리량** ✔(`bench.py`, 무작위 마스크 행동, 시나리오 0·1·2·4, 우선순위 보통 미만):

| 작업 프로세스 | 결정/s | 프로세스당 |
|---|---|---|
| 1 | 53 | 53 |
| 2 | 99 | 49 |
| 4 | 163 | 41 |

- PPO 갱신(512 결정, 4 epoch × 미니배치 4)은 0.11–0.15 s이고 롤아웃 3.4 s입니다 ✔. 학습 시간의 약 4%입니다.
- 게임을 끄고 작업 프로세스 8개로 결정 200만 번: 프로세스당 40–50/s로 잡으면 320–400/s, 약 1.4–1.8시간입니다 △(추정. 8코어에 학습 프로세스까지 9개라 프로세스당 속도가 더 떨어질 수 있음).

**모방** ✔: 시범 2만 결정(141 s), 라벨 keep 19,945, change_left 20, change_right 35. 트리가 원한 change_left 124개 중 104개는 결정 시점에 마스크가 막아 keep이 됐습니다.

- 가중치 상한 10: 검증 정확도 0.938(늘 keep이면 0.997). change_right 재현율 0.75·정밀도 0.025, change_left 재현율 0.
- 상한 30은 변경을 너무 많이 예측하고(검증 정확도 0.92), 상한 3은 늘 keep만 냅니다.
- 시뮬레이터에서 복제 정책(argmax)은 거의 keep입니다. 차선 변경이 드물고 원하는 시점이 정해져 있지 않아 2만 결정의 라벨로는 배우지 못했습니다.

**PPO 4분씩** ✔(작업 프로세스 4개, 에피소드 120 s, 시나리오 0·1·2·4):

- 모방에서 시작(3만 결정): 에피소드 결정당 보상 0.876 → 0.872로 그대로입니다. 차선 변경만 에피소드당 3.2 → 5.6으로 늘었습니다.
- 처음부터(3.4만 결정): 0.890 → 0.941로 올랐습니다. 설정 속도를 최대 90 km/h로, 시간 간격을 최대 근처(2.9 s)로 두고, 맨 오른쪽 차로 밖에 89–98% 있습니다.

**평가** ✔(`evaluate.py`, 시나리오 0–4 × 시드 2, 3분, 같은 시드):

| 정책 | 거리 km | km/h | 차선 변경 | 오른쪽 차로 밖 % | 최소 TTC s | 충돌 | 이탈 | 보상 |
|---|---|---|---|---|---|---|---|---|
| tree | 4.02 | 80.4 | 0.6 | 21 | 10.1 | 0 | 0 | 160.8 |
| idm_mobil | 3.98 | 79.7 | 0.3 | 15 | 13.4 | 0 | 0 | 159.4 |
| keep | 3.94 | 78.9 | 0.0 | 10 | 10.4 | 0 | 0 | 157.7 |
| bc | 3.94 | 78.8 | 0.1 | 6 | 10.1 | 0 | 0 | 157.6 |
| ppo_bc | 4.07 | 81.3 | 5.1 | 40 | 7.5 | 0 | 0 | 162.1 |
| ppo_scratch | 4.42 | 88.5 | 1.9 | 94 | 19.3 | 0 | 0 | 174.2 |

- ppo_scratch의 보상이 가장 높은 이유는 설정 속도 90 km/h입니다. 기준선들은 85 km/h에 머뭅니다. 빈 도로(시나리오 3)에서도 왼쪽으로 가서 머뭅니다. 보상이 오른쪽 차로 유지보다 속도를 훨씬 크게 쳐 주고, 진행을 맨 오른쪽 차로 기준선의 호 길이로 재기 때문입니다(왼쪽 곡선 안쪽 차로에서 더 크게 잡힘 △).
- ONNX: 두 PPO 체크포인트 모두 대조 통과, 허용된 로짓 최대 차이 3.3e-6, argmax 464/464 일치 ✔.

## 학습 플래너 B단계 (`traj/`, 2026-12-03)

[docs/40](../../docs/40_learned_planner_study.md)의 B단계 코드입니다. 규칙 스택이 실제로 달린 앞 궤적을 장면 표본(계약 C7, [docs/42](../../docs/42_trajectory_yard_sample_contracts.md))에서 모방합니다. A단계의 코드(`model.py`, `bc.py`, `sweep.py`)와 결과 파일은 바꾸지 않았고, `model._Block`(ONNX용으로 풀어 쓴 주의 층)과 `devices.py`만 가져다 씁니다. 본 데이터 수집과 학습은 교사(규칙 스택)가 자리 잡은 뒤에 합니다. 지금은 v1 표본으로 끝까지 도는 것만 확인했습니다.

**읽기와 캐시**(`traj/scene.py`)

- 줄에 `"v": 2`가 있으면 v2, 없으면 v1입니다. v1에 없는 칸(차로들, 물체 과거·가속·종류, 교차로·충돌 지점, 목적지, 자차의 yaw rate·조향·차선 변경 상태·트레일러, 교사 라벨)은 0으로 두고 마스크합니다. `v`가 2보다 크면 v2로 읽고 모르는 칸은 무시합니다(C7 규칙). 같은 폴더의 `samples.meta.json`이 간격을 정하고, 없으면(v1) 표본 1 s, 앞 궤적 0.5 s × 8 s, 물체 과거 없음입니다.
- 텐서(자차 좌표계, 원점 `base_link`): 폴리라인(경로를 먼저, 그다음 v2의 차로 중심선. 10점씩 끝점을 나누는 토막, 지금 차로 → 경로 위 차로 → 옆 차로 → 나머지 순서와 가까운 순서로 앞 48토막), 물체(가까운 32개, 지금 + 과거 격자 0.5 s × 1 s를 점 3개의 궤적으로), 신호 4, 교차로 4, 충돌 지점 12, 정지 이유·거리, 목적지, 자차 21칸과 칸마다 마스크입니다. 칸의 뜻은 `scene.py` 머리 주석에 있습니다.
- 앞 궤적은 지금 상태(0, 0, 0, v)에서 선형으로 출력 격자(`--step`, 기본 0.5 s × 16점 = 8 s, 0.1 s도 됨)에 다시 표본합니다. 방향은 풀어서(unwrap) 보간합니다. 마지막 점 뒤는 마스크합니다(밖으로 늘이지 않음). v1을 0.1 s로 읽으면 0.5 s 점 사이를 보간했다고 `cache.json`의 `future_upsampled_from`에 적습니다 ✔(시험).
- 캐시는 폴더 하나(`arrays/*.npy`, 메모리 매핑 가능)와 `cache.json`입니다. 바이트가 같은 `samples.jsonl`은 한 에피소드로 한 번만 읽고, 이미 읽은 줄과 같은 줄은 버립니다(같은 시드로 같은 출발을 한 에피소드). 다시 만들면 같은 폴더의 배열을 지우고 씁니다(한 벌만).
- 분할은 묶음 단위입니다. v2는 meta의 (map, seed), v1은 폴더 이름의 첫 토막과 `-s<시드>`(예: `rb-new-s3`, `rb-off-s3`은 같은 지도·시드의 다른 스택 판이라 한 묶음)입니다. 묶음의 20%가 시험, 나머지의 10%가 조기 종료용 검증입니다(시드 1, `split.json`). 한 묶음이 두 쪽에 걸치지 않습니다 ✔(시험).
- `python -m traj inspect --src <폴더>`는 캐시 없이 읽기만 해서 판별, 빠진 C7 v2 칸, 모르는 칸, meta, 토큰 사용과 잘림, 궤적 격자, 상황 수를 찍습니다(새 쓰는 쪽의 계약 점검).

**망**(`traj/nets.py`)

- 벡터 장면 인코더(VectorNet·Wayformer의 축소판): 폴리라인 토막과 물체 궤적은 소그래프(점 MLP → 유효한 점의 최대 풀링 → 풀링 값을 점마다 붙여 둘째 MLP → 최대 풀링, 2층), 신호·교차로·충돌·정지·목적지·자차는 작은 MLP입니다. 토큰 종류 임베딩을 더하고 전역 자기 주의(A단계 `attn`과 같은 `_Block`, 가산 마스크)를 지납니다. 자차 토큰은 가리지 않아 행 전체가 가려지는 일이 없습니다. 자차 토큰의 출력과 모든 유효 토큰의 최대 풀링이 머리로 갑니다. 가려진 점·토큰에 아무 값을 넣어도 출력이 같습니다 ✔(시험).
- 머리: `single`(궤적 하나, 점마다 x, y, yaw, v)와 `multi`(K개 궤적 + 모드 로짓, 승자 독식: 평균 변위가 가장 작은 모드만 회귀하고 그 번호가 모드 분류의 정답). 둘 다 `(traj [N, K, T, 4], mode_logits [N, K])`를 냅니다. C단계의 다봉 비교가 이 머리에 붙습니다.
- 손실: 위치 smooth L1(β 1 m), 방향(감싼 차이, β 0.1 rad, 가중 5), 속도(β 1 m/s, 가중 1), 유효한 점의 평균. 유효한 점이 없는 표본은 세지 않습니다 ✔(시험).
- 크기(`single`, 16점): `100k` 99,200(d 52, 2층), `300k` 296,208(d 80, 3층), `1m` 976,264(d 140, 4층). `multi`(K 6)는 머리만큼 더 큽니다(100k가 약 13만).
- 기준선: `cv_straight`(지금 속도로 곧게), `route_cv`(경로 선을 따라 지금 속도로).

**학습·평가·내보내기**(`traj/train.py`, `traj/metrics.py`, `traj/report.py`)

- 학습: AdamW(5e-4, 가중 감쇠 1e-4), 앞 3% 직선 증가 뒤 코사인(5%까지), 기울기 노름 1, 고정 시드(망과 배치 순서: CPU 난수의 `randperm`), epoch마다 검증, 검증 손실이 가장 낮은 epoch를 남김, `patience` 뒤 멈춤, 벽시계 상한(`minutes`). 학습률 일정은 epoch 수로 정해지므로, 그 epoch 수가 상한 안에 들지 않으면 두 번째 epoch 뒤에 epoch 수를 줄여 일정이 상한 안에서 끝나게 합니다(로그 `epochs 100 -> N`, `train.json`의 `epochs_planned`) ✔(픽스처로 200 → 9 확인). 장치는 `devices.py` 규칙(GPU 기본, CUDA 오류면 처음부터 CPU). 학습 데이터가 `--gpu-data-mib`(기본 1,536) 아래면 GPU로 한 번 올립니다. 데이터 읽기 작업 프로세스는 쓰지 않습니다. 같은 시드로 GPU와 CPU 세 step의 가중치가 반올림 차이 안에서 같습니다 ✔(시험). 체크포인트는 항목마다 가장 좋은 것 하나(`model.pt`)입니다.
- 지표(시험 분할, `multi`는 가장 그럴듯한 모드): ADE·FDE(1, 3, 5, 8 s), 목표 점의 방향 기준 옆·앞뒤 오차, 속도·방향 오차, `multi`의 minADE·minFDE, 시간별 평균 변위. 상황(겹칠 수 있음): `light_stop`(정지 이유 1 신호), `yield_wait`(4 양보 또는 5 정지 표지판, v2는 교사의 `yield_wait`도), `following`(경로 선 2 m 안, 방향 45° 안의 물체가 50 m 안), `free`(100 m 안에 그런 물체도 정지도 없음), `junction_turn`(판단 문구의 "for the junction", v2는 40 m 안 좌·우회전 교차로도), `lane_change`(판단 문구가 "lane change"로 시작, v2는 `ego.lane_change.state`도). 정지 지키기: 80 m 안에 정지가 걸린 표본에서 경로를 따라 가장 멀리 간 점이 정지선을 1 m 넘게 지나면 넘은 것으로 셉니다. 목표 궤적·예측 궤적이 넘은 비율, 예측만 넘은 비율(위반)과 그때 넘은 거리, 정지 이유별.
- ONNX: opset 17, TorchScript 내보내기(A단계와 같음), 입력 16개(`scene.INPUT_NAMES`), 출력 `traj`, `mode_logits`, 배치 축만 동적. 이름·모양은 계약이 아닙니다(C7: 플래너에 붙이는 묶음에서 정함). 메타데이터에 격자·모드·좌표계를 적습니다. 대조는 시험 분할 1·7·64개, 추론 시간은 onnxruntime CPU 스레드 1, 한 장면씩 50번 데운 뒤 1,000번의 중앙값과 p99입니다(A단계 `sweep.py`와 같은 방식).
- 보고서: `report/results.md`(오차 표, 상황별 ADE/FDE, 정지 지키기), `results.json`, 그림 `displacement_vs_time.png`, `situations_fde.png`, `examples.png`.

**명령**(`apps/learn`에서)

```powershell
.venv-cuda/Scripts/python -m unittest -v test_traj                       # 시험 13개
.venv-cuda/Scripts/python -m traj inspect --src ../sim/out/batch-s36       # 읽기만: C7 v2 점검
# 확인 실행의 v1 캐시(폴더 11개)
.venv-cuda/Scripts/python -m traj cache --src ../sim/out/batch ../sim/out/p112-after2 ../sim/out/p112-before ../sim/out/p112-final ../sim/out/p113 ../sim/out/p117-dbg ../sim/out/p117 ../sim/out/p117c ../sim/out/p117f ../sim/out/p117h ../sim/out/verify-s1 --out runs/traj/cache-v1
.venv-cuda/Scripts/python -m traj all --cache runs/traj/cache-v1 --run runs/traj/check --plan check
# 한 단계씩: train(--name, --size, --head, --modes로 하나만), eval, export, report. 끝난 것은 건너뜁니다.
```

**v1 확인 실행**(2026-12-04, `runs/traj/check`, RTX 3060 Ti, 우선순위 보통 미만, `all` 403 s)

- 캐시 `runs/traj/cache-v1`(550 MB, 53 s): `apps/sim/out`의 v1 폴더 11개(`batch`, `p112-*` 셋, `p113`, `p117*` 다섯, `verify-s1`)에 있는 `samples.jsonl` 333개에서 바이트가 같은 205개와 이미 읽은 줄 6,171개를 빼고 128 에피소드, 29,499 표본, 묶음 60개. 분할: 학습 21,508(87 에피소드), 검증 2,091(15), 시험 5,900(26).
- `100k` 두 개를 30 epoch씩(GPU에서 epoch당 약 5.4 s, 각 160 s 안팎, 둘 다 마지막 무렵이 가장 좋음). 체크포인트·ONNX·시험 예측을 합쳐 13 MB.

| 행 | 파라미터 | ADE | FDE@1 | FDE@3 | FDE@5 | FDE@8 | 옆 | 앞뒤 | 정지 위반(1,932개 중) | ONNX 중앙값 / p99 ms |
|---|---|---|---|---|---|---|---|---|---|---|
| `cv_straight` | - | 4.81 | 0.24 | 2.06 | 5.35 | 12.39 | 2.71 | 3.08 | 0.122 | - |
| `route_cv` | - | 2.87 | 0.14 | 1.20 | 3.16 | 7.50 | 0.13 | 2.86 | 0.138 | - |
| `single-100k` | 99,200 | 0.93 | 0.19 | 0.54 | 1.00 | 2.19 | 0.28 | 0.82 | 0.013 | 1.89 / 41.5 |
| `multi-100k`(K 6) | 130,870 | 1.04 | 0.18 | 0.51 | 1.12 | 2.49 | 0.25 | 0.94 | 0.021 | 1.95 / 40.0 |

- 단위는 m(ADE는 8 s 평균, 옆·앞뒤는 전 구간 평균). `multi`는 가장 그럴듯한 모드이고, minADE / minFDE(6개 중 가장 가까운 모드)는 0.53 / 0.98입니다.
- **숫자는 참고용입니다.** v1은 시뮬레이터가 자차를 차로에 붙여 두므로 목표 궤적의 옆 성분이 차로 중심선이고(`route_cv`의 옆 오차가 0.13 m인 까닭), 차선 변경 표본이 없습니다(`lane_change` 0개). 망이 앞뒤(속도 계획)를 기준선보다 3배 넘게 잘 맞힌다는 것과, 파이프라인이 읽기부터 ONNX까지 끝까지 돈다는 것만 봅니다.
- 상황별 FDE@8(`single-100k`, 표본 수): 따라가기 1.78(3,066), 교차로 회전 1.97(388), 빈 길 2.46(1,988), 신호 정지 2.73(489), 양보 대기 4.94(67). 양보 대기가 가장 나쁘고 표본도 가장 적습니다.
- 정지 지키기(80 m 안에 정지가 걸린 표본): 목표 궤적이 정지선을 넘는 비율 0.033(8 s 안에 정지가 풀려 지나가는 표본으로 봅니다), `single-100k` 예측 0.032. 예측만 넘은 25개(1.3%)는 신호 272개 중 6.2%, 양보 39개 중 17.9%, 정지 표지판 28개 중 3.6%이고 목적지 1,593개에서는 0입니다. 기준선은 12~14%입니다.
- ONNX: 두 망 모두 대조 PASS(최대 차이 2~4e-5), 426 KiB와 549 KiB. 중앙값은 2 ms로 100 ms 주기 안입니다. 표의 p99 40 ms는 우선순위 보통 미만으로, 같은 PC에서 다른 작업(다른 저장소의 파이썬 프로세스 여러 개)이 도는 동안 잰 값입니다. 같은 ONNX를 우선순위 보통으로 두 번씩 다시 재면 `single-100k` 중앙값 1.6~1.7 ms, p99 3.2~3.5 ms, `multi-100k` 중앙값 1.9~2.0 ms, p99 11~12 ms(가장 긴 한 번 82 ms)입니다.
- S36의 v2 출력(`apps/sim/out/batch-s36`, 2026-12-04 02:05 무렵의 `samples.jsonl` 11개, 6,285줄, 앞 궤적 0.1 s)을 `inspect`로 읽으면 모두 v2이고 빠진 칸·모르는 칸·meta 없음·오류가 없습니다. 같은 길(캐시 → 학습 1 step → 평가 → ONNX 대조 PASS)을 지납니다(임시 폴더, 지움). 캐시는 5,859 표본(같은 출발의 판 `paths-`·`snap-`·`auto-`에서 겹치는 426줄을 버림), meta의 (map, seed)로 묶음 8개라 판끼리 시험·학습에 갈리지 않습니다.
- 그 배치에서 줄마다 차로 토막은 중앙값 46, p99 72, 최대 77입니다. 48을 넘는 줄이 23%, 64를 넘는 줄이 2.5%라 v2 캐시는 `--lane-chunks 64`로 만듭니다(80이면 하나도 안 잘림, 표본당 3.9 KB 더). 잘리는 것은 지금 차로·경로 위 차로·옆 차로 다음의 먼 토막입니다.
- 같은 배치의 상황 수: 신호 정지 2,688, 교차로 회전 2,742, 빈 길 2,407, 따라가기 2,264, 양보 대기 355, 차선 변경 17(0.3%). v2에서도 `route_cv`의 옆 오차가 0.11 m로, 자차가 차로 중심을 거의 그대로 따라갑니다. 차선 변경을 배우려면 그런 장면이 더 있어야 합니다 △.
- 에피소드가 하나뿐이면 분할에 남길 것이 없어 시험을 학습 에피소드 그대로 하고 `split.json`과 보고서에 그렇게 적습니다(S36의 첫 출력 105줄에서 확인).

**닫힌 고리 평가**(S91, 2026-12-08): 학습한 망(`entries/<이름>/model.pt`)이 `sim_city`에서 직접 트럭을 몰고 규칙 교사와 같은 띠·시드에서 비교됩니다. 명령, 설계, 하네스 점검, 결과는 [apps/sim README "닫힌 고리 평가"](../sim/README.md#닫힌-고리-평가-s91-2026-12-08-docs46-2b)에 있습니다. 시뮬레이터가 보내는 장면을 `scene.tensorize`로 바꾸므로 학습 때와 같은 입력입니다.

**DAgger 자료와 되돌아오기 점검**(S93, 2026-12-08): 망이 몬 상태에서 교사가 넘겨받아 바로잡은 표본을 모으는 법과 결과는 [apps/sim README "입력 점검과 DAgger 자료"](../sim/README.md#입력-점검과-dagger-자료-s93-2026-12-08)에 있습니다. 여기에 더한 명령은 둘입니다.

```powershell
# 다른 실행의 시험·검증 그룹을 그대로 쓰는 실행(같은 지도·시드의 새 자료가 시험 쪽으로 새지 않음).
# --test-under <폴더>: 시험을 그 폴더 아래 에피소드로만(예전 교사 자료의 시험 그룹, 새 자료는 빼고)
.venv-cuda/Scripts/python -m traj split --run runs/traj/s93 --cache runs/traj/cache-s93 --like runs/traj/s91/split.json
# 되돌아오기 점검: 교사 장면에서 자차를 옆으로 옮기거나(--shifts) 돌리거나(--turns) 요 각속도를 바꿔(--rates)
# 망의 궤적이 2·4·8 s에 경로 선에서 얼마나 떨어지는지
.venv-cuda/Scripts/python -m traj.drift --model <model.pt> [--model <model.pt> ...] --src ../sim/out/s91-train --groups-of runs/traj/s91/split.json:test --n 1500
```

**본 학습 명령과 걸리는 시간**(교사가 자리 잡고 v2 배치가 나온 뒤)

```powershell
.venv-cuda/Scripts/python -m traj inspect --src <v2 배치 폴더>                       # 계약 점검, 읽기만
.venv-cuda/Scripts/python -m traj cache --src <v2 배치 폴더> --out runs/traj/cache-v2 --lane-chunks 64
.venv-cuda/Scripts/python -m traj bench --cache runs/traj/cache-v2                  # 크기별 처리량
.venv-cuda/Scripts/python -m traj all --cache runs/traj/cache-v2 --run runs/traj/full --plan full
```

학습 처리량(`bench`: v1 캐시 4,096 표본, 배치 256, RTX 3060 Ti, 학습 step만, 2026-12-04):

| 크기 | 머리 | 파라미터 | 표본/s | 1만 표본 epoch, s |
|---|---|---|---|---|
| `100k` | `single` | 99,200 | 6,549 | 1.5 |
| `100k` | `multi` | 130,870 | 6,555 | 1.5 |
| `300k` | `single` | 296,208 | 4,384 | 2.3 |
| `300k` | `multi` | 353,814 | 3,385 | 3.0 |
| `1m` | `single` | 976,264 | 2,601 | 3.8 |
| `1m` | `multi` | 1,060,190 | 2,618 | 3.8 |

- 확인 실행의 epoch(5.4 s)는 처리량으로 계산한 값(3.3 s)의 약 1.6배였습니다(검증·기록 포함). epoch 시간 ≈ 1.6 × 학습 표본 수 ÷ 표본/s로 잡습니다. v2 캐시는 차로 토막이 늘어 조금 더 느릴 것입니다 △.
- `full`은 항목 여섯 개, 항목마다 100 epoch·30분 상한입니다. 학습 표본이 5만 개면 `100k` 둘이 20분 안팎, 나머지 넷이 30분씩(일정을 줄여서)이라 모두 약 2.7시간, 가장 길게 3시간 10분(6 × 30분 + 평가·내보내기)입니다.
- 디스크: 캐시는 표본당 19.5 KB(`--lane-chunks 64`면 23.4 KB, 0.1 s 격자면 1.3 KB 더)라 10만 표본이 1.8~2.3 GiB입니다. 캐시는 폴더마다 한 벌이고 다시 만들면 덮어씁니다. 실행 폴더는 항목마다 수 MB입니다(시험 예측 `pred_test.npz`가 가장 큼: `multi` 5,900 표본에 8.3 MB).

## 의미 BEV 격자 (`bev/`, 2026-12-07)

세계 모델 1·2a단계([docs/44](../../docs/44_semantic_bev_world_model.md), 계약 C10 v1·C7 v3)입니다. 자차 기준 `[−40, 120] × [−40, 40] m`를 `0.5 m` 격자(`320 × 160`)로 래스터화해 입력 28채널(정적 지도 8 + 객체 3시점 × 6 + 자차 견인차·트레일러 2)과 미래 12장(`0.5..6.0 s`) 점유·속도 목표를 만듭니다.

```powershell
cd apps/learn
.venv/Scripts/python -m unittest discover -s bev -t . -v                              # 손으로 푼 시험 20 + 기록 사실 대조 7
.venv/Scripts/python -m bev.bag_scene <기록 폴더> --out runs/bev/game/<이름>           # bag -> C7 v3 samples.jsonl
.venv/Scripts/python -m bev.cache runs/bev/game/* --jobs 8                            # bitplane + sparse float16 zlib 캐시
.venv/Scripts/python -m bev.render runs/bev/game/<이름>/samples.jsonl --out runs/bev/figures
```

**게임 녹화 8편 변환·캐시 실측**(2026-12-07, `runs/bev/game/`, 총 **11,857 표본**):

| 녹화 | 표본 | `samples.jsonl` MB | `bev_cache` MB | B/표본 | 래스터화 ms/표본 | 캐시 빌드 s |
|---|---:|---:|---:|---:|---:|---:|
| `20261201-010731-6e11b4e7` | 749 | 4.0 | 0.6 | 840 | 17.2 | 22.3 |
| `20261201-023026-702b3e07` | 248 | 2.0 | 0.4 | 1,462 | 26.0 | 10.1 |
| `20261201-110804-0631f3b5` | 1,760 | 23.2 | 3.5 | 1,994 | 25.3 | 68.4 |
| `20261201-210613-c745c98a` | 2,844 | 63.1 | 7.9 | 2,778 | 30.5 | 122.8 |
| `20261201-234054-3723b586` | 864 | 23.6 | 2.2 | 2,495 | 39.9 | 47.1 |
| `20261207-021022-6a40681f` | 1,526 | 47.4 | 4.8 | 3,173 | 42.7 | 87.8 |
| `20261207-025741-3ede7dc0` | 312 | 10.5 | 0.7 | 2,267 | 47.0 | 19.6 |
| `20261207-030828-b303b1c8` | 3,554 | 118.3 | 10.8 | 3,049 | 36.9 | 178.7 |
| **합계** | **11,857** | **292.1** | **30.9** | **2,610** | **17.2–47.0** | — |
| `20261207-145353-a583db94`(2026-12-08 추가) | 2,162 | 59.5 | 5.4 | 2,494 | 74.6 | 216.0 |
| `20261207-161436-4174c783`(86.6 t, 추가) | 1,682 | 51.1 | 6.4 | 3,792 | 76.7 | 173.2 |
| `20261207-213520-df755633`(LiDAR 거리 영상 포함, 추가) | 2,745 | 106.9 | 9.6 | 3,503 | 64.9 | 233.4 |
| **11편 합계** | **18,446** | **509.6** | **52.3** | — | — | — |

- 추가 3편의 래스터화 ms는 학습과 동시에 "보통 미만" 우선순위로 돌린 값이라 앞 8편과 견줄 수 없습니다.
- 이 3편에는 provider가 차로를 못 찾은 구간(야드, `end_reason: no_lane`, `path_id: null`)의 차로 파일이 있어 변환기가 멈췄습니다. `bag_scene.py`는 이제 그런 파일을 "따라가는 차로 없음"으로 읽습니다(앞 8편의 출력은 그대로).

- **저장 방식**: 0/1 평면은 `np.packbits`, 점유 셀의 `(vx, vy)`만 `float16`으로 묶어 `zlib` 압축합니다. 전체 11,857표본이 30.9 MB(`samples.jsonl` 대비 9.4배 절감)이고, 단일 프로세스 `cache.Reader` 읽기 속도는 **8.46 ms/표본(118 표본/s)**으로 매번 래스터화(평균 ~34 ms/표본)보다 약 4배 빠릅니다.
- **검증**: `bev.test_grid` 20개(손으로 푼 기하·정지선·목표·정적 윤곽 회귀) + `bev.test_bag_facts` 7개(02:18 차단기 충돌·열림 위치·정지선, 신호·양보 로그 대조) + `bev.test_lidar_range` 6개(손 계산·`delta_zigzag_shuffle` 무손실 왕복·14:51 실기록 3대 라이다 167프레임 복원 오차 ≤ 5.0 mm) + `bev.test_world_model` 1개(실캐시 BEV 격자에서 `HybridBevWorldPlanner` 정방향·손실·증류 검증) 총 **34개 통과** ✔.
- **Hybrid BEV 세계 모델 골격(`bev/world_model.py`)**: `BevStemA`(28채널 GT BEV)와 `PillarStemB`(12채널 LiDAR 높이 띠 증류 학생)가 `[B, D, 40, 20]` 공유 BEV 잠재 공간을 만들고, `SceneTokenEncoder`가 자차/경로·차량 토큰을 인코딩합니다. 그 위에서 `OccupancyWorldHead`(12스텝 0.5–6.0 s 점유·속도장, `known` 마스크 손실)와 `QueryTrajectoryHead`(METEOR2/VAD/UniAD 방식 K-모드 의도 쿼리, ONNX 호환 `CrossAttnLayer`, 승자독식 `minADE` + 모드 CE 손실)를 함께 학습하도록 설계했습니다.

## 미래 점유 학습과 평가 (`bev/train_world.py`, `bev/eval_world.py`, 2026-12-08)

세계 모델 3단계([docs/44](../../docs/44_semantic_bev_world_model.md))입니다. 인코더 A(C10 GT 격자)만 쓰고 LiDAR는 쓰지 않습니다.

```powershell
cd apps/learn
.venv-cuda/Scripts/python -m unittest bev.test_occupancy -v                     # 손으로 푼 지표·기준선·반전·사전 분포 시험
.venv-cuda/Scripts/python -m bev.train_world --run runs/bev/wm/<이름> --prior cv [--mirror 0.5] [--epochs 8] [--resume] [--amp-dtype bf16|fp16] [--no-tf32]
.venv-cuda/Scripts/python -m bev.eval_world baselines --run runs/bev/wm/<이름> --jobs 4   # CPU, 게임과 같이 돌려도 됨
.venv-cuda/Scripts/python -m bev.eval_world model --run runs/bev/wm/<이름>                # 게임이 켜져 있으면 CPU
.venv-cuda/Scripts/python -m bev.eval_world report --run runs/bev/wm/<이름>               # eval/report.md, report.json
```

**자료와 나눔**
- 11편 18,446표본입니다. 검증은 기록 통째로 뺀 2편입니다: `20261207-021022-6a40681f`(1,526, 야드 34%·교차로 81%)와 `20261207-213520-df755633`(2,745, 차로 변경 10.6%·교차로 70%, LiDAR 거리 영상이 있는 유일한 기록). 학습은 나머지 9편 14,175표본입니다.
- 학습 스크립트는 `eurotrucks2.exe`를 20 s마다 찾습니다. 보이면 `last.pt`를 저장하고 코드 3으로 끝납니다. `--resume`은 멈춘 배치부터 이어갑니다(epoch 순서는 시드와 epoch로 정해짐).

**모델**(`world_model.OccupancyForecaster`, 0.95 M 매개변수)
- `BevStemA` → `LatentMixer`(40×20 잠재 칸 위 자기 주의 2층) → `OccupancyWorldHead`.
  - 자기 주의를 넣은 이유: 6 s에 30 m/s 차는 180 m를 가는데, 합성곱 줄기의 수용 영역은 그보다 훨씬 좁습니다.
- 머리에 0.5 m 해상도 가지(`full_a`, 32채널)를 더했습니다. 앞선 예비 학습에서 이 가지가 없으면 상자 가장자리가 2 m 해상도로 흐려져 0.5 s IoU가 0.55에 머물렀습니다(1 epoch).
- `--prior cv`: 격자의 t 점유 칸을 그 칸의 속도 채널대로 옮긴 등속 그림(`cv_prior`, 격자만으로 계산)을 머리에 넣고, 로짓에 `gain × (2 prior − 1)`을 더합니다. 신경망은 등속에서 고칠 것을 배웁니다.
- 손실은 `world_model_loss`(점유 BCE `pos_weight` 6 + 점유 칸 속도 Smooth-L1, `known` 마스크)입니다. AdamW 4e-4, 배치 12, 코사인 학습률입니다. A·B는 fp16 autocast + GradScaler로 학습했고, 2026-12-08 S83부터 기본은 bf16 autocast(GradScaler 없음) + TF32입니다(아래 "학습 속도").
- 판정 문턱값은 학습 기록 600표본에서 6개 지평의 평균 IoU가 가장 높은 값입니다(A: 0.7). 검증 기록으로 고르지 않습니다.

**지표**(`bev/occupancy.py`, 검증 4,271표본 전체에서 칸 수를 더한 뒤 나눔)
- IoU: 목표의 "모든 차" 평면, `known` 칸.
- 새 IoU: t에 아무 물체도 없던 칸만의 IoU입니다. 움직임을 맞힌 몫이고, "모두 제자리"는 0점입니다.
- 길목 놓침: 자차가 실제로 간 6 s 경로의 띠(트랙터 폭, 끝에서 앞 범퍼까지) 안 점유 칸 가운데 예측이 놓친 비율입니다. 길목 헛점유는 띠 안에서 잘못 채운 칸 수(표본당)입니다.
- 기준선
  - `constant_velocity`: `objects`의 각 차가 제 방향·속도로 갑니다.
  - `line`: L3 `prediction/predict.hpp` predictor `line`(`gt_drive_node`의 `turn_predictor`)을 Python으로 옮긴 것입니다. 장면의 교차로 곡선을 따라가는 가지, 정지 차의 출발(1.5 m/s²), 감속 정지 가지, 줄 선 차, 주차 차를 다룹니다. 가설의 합집합을 점유로 봅니다.
    - C7에 없는 것은 뺐습니다: 판단 구역(`zone`), 높이(다른 층), 양보 확인, 트레일러의 앞차 속도(트레일러는 제 속도).
    - `intent`(E4 AI 계획)는 C7로 뽑지 않았으므로 돌리지 않았습니다.
  - `current`: 모두 제자리(바닥값).

**결과 A**(`runs/bev/wm/a_cv`, `--prior cv`, 16 epoch 계획 중 9 epoch에서 멈춤, 검증 손실 최저인 epoch 5의 `best.pt`, 문턱 0.7) ✔:

| 방법 | 지표 | 0.5 s | 1 s | 2 s | 3 s | 4 s | 6 s |
|---|---|---:|---:|---:|---:|---:|---:|
| 모델 A | IoU | 0.884 | 0.796 | **0.653** | **0.577** | **0.526** | **0.463** |
| 등속 | IoU | **0.933** | **0.832** | 0.650 | 0.548 | 0.479 | 0.403 |
| L3 `line` | IoU | 0.915 | 0.824 | 0.644 | 0.532 | 0.459 | 0.378 |
| 제자리 | IoU | 0.562 | 0.477 | 0.456 | 0.439 | 0.420 | 0.393 |
| 모델 A | 새 IoU | 0.684 | 0.533 | 0.293 | 0.175 | 0.115 | 0.057 |
| 등속 | 새 IoU | **0.807** | **0.619** | 0.337 | 0.204 | 0.132 | 0.067 |
| L3 `line` | 새 IoU | 0.759 | 0.610 | **0.353** | **0.221** | **0.150** | **0.083** |
| 모델 A | 길목 놓침 | 16.3% | 30.3% | 69.3% | 85.7% | 93.4% | 97.0% |
| 등속 | 길목 놓침 | 9.0% | 26.5% | 65.5% | 78.2% | 88.6% | 94.5% |
| L3 `line` | 길목 놓침 | **8.2%** | **23.6%** | **57.4%** | **68.7%** | **82.0%** | **91.7%** |
| 모델 A | 길목 헛점유 칸/표본 | 0.2 | 0.4 | 1.1 | 2.3 | 3.1 | 4.4 |
| 등속 | 길목 헛점유 칸/표본 | 0.2 | 0.5 | 1.3 | 3.2 | 4.7 | 6.5 |
| L3 `line` | 길목 헛점유 칸/표본 | 0.2 | 0.5 | 1.8 | 5.1 | 7.4 | 10.5 |

- 상황별 표(교차로 2,480, 앞차 따라감 285, 차로 변경 378, 야드 783, 자차 정지 975, 그 밖 1,161)는 `runs/bev/wm/a_cv/eval/report.md`에 있습니다. 모든 상황에서 같은 모양입니다: 모델은 2 s 뒤 IoU에서 앞서고, 0.5–1 s IoU, 새 IoU, 길목 놓침에서 뒤집니다.
- 모델의 2–6 s IoU 우위는 움직임을 맞힌 것이 아닙니다(새 IoU는 모든 지평에서 기준선보다 낮음). 서 있는 차와 주차 차를 지키고, 불확실한 앞쪽을 덜 채워 헛점유가 적은 몫입니다.
- 과적합: 학습 손실은 0.20 → 0.060(9 epoch)으로 계속 내려가는데, 검증 손실은 epoch 5의 0.1195가 최저이고 그 뒤 0.1305–0.1325로 올랐습니다.
- 문턱값을 0.2–0.8로 바꿔도(검증 기록에서 본 값, 고르는 데 쓰지 않음, `report.md` 끝 표) 0.5 s IoU는 0.884를 넘지 못합니다. 헛점유를 등속만큼 허용해도 길목 놓침이 등속보다 적어지는 문턱은 없습니다(예: 0.5에서 2 s 놓침 67.7%, 헛점유 1.5칸/표본; 등속은 65.5%, 1.3칸).
- **B**(`runs/bev/wm/b_cv_mirror`, A + 좌우 반전 50%, 8 epoch, 최저 검증 손실 0.1265 epoch 6, 문턱 0.7): IoU 0.883 / 0.793 / 0.650 / 0.573 / 0.523 / 0.460, 길목 놓침 13.1% / 28.9% / 69.4% / 85.6% / 93.6% / 97.4%. A와 같은 수준이고 과적합도 줄지 않았습니다(학습 0.082, 검증 0.127).
- **신경망 없이 `cv_prior`만**(`runs/bev/wm/cv_prior_alone.log`): IoU 0.884 / 0.790 / 0.632 / 0.553 / 0.500 / 0.439.
  - 모델의 0.5 s IoU(0.884)는 이 사전 분포 그대로입니다. 신경망이 더한 것은 2–6 s IoU의 +0.02–0.03뿐입니다.
  - 사전 분포가 물체 단위 등속(0.933)보다 낮은 이유: 칸을 옮기는 방식이라, 기울어진 상자를 옮긴 자리에서 다시 그린 칸과 가장자리가 어긋납니다(추정, 칸 단위 대조는 하지 않음).
- **판정: 기준선을 넘지 못함(4단계 진행 안 함).** 길목 놓침이 모든 지평에서 L3 `line`보다 나쁘고, 0.5–1 s IoU가 등속보다 낮습니다.

**비용**: RTX 3060 Ti 8 GB, 학습 처리량 80–90 표본/s(작업 프로세스 6개가 캐시를 푸는 데 묶임, GPU 사용률 25–75%)입니다. epoch당 학습 2.6–2.9 min + 검증 0.6 min이고, A의 epoch 5까지 학습 시간은 18.1 min입니다. GPU 최대 할당은 2,629 MiB(배치 12, fp16)입니다. 검증 추론은 25 ms/표본(GPU), 233 ms/표본(CPU)입니다. 기준선 계산은 CPU 4개로 4,271표본에 244 s입니다. 학습 프로세스는 Windows commit 메모리를 많이 씁니다(본체 약 6.7 GB + 작업 프로세스마다 약 1.4 GB). 그래서 학습 두 개를 동시에 돌리지 않았습니다(위 수치는 아래 S83 전).

**학습 속도**(2026-12-08 S83)

- 바꾼 것
  - 작업 프로세스는 `grids.bin`을 스스로 memory-map하고(경로와 offset만 받음), 압축을 푼 비트 평면과 속도의 위치·값만 보냅니다(`train_world.sparse_record`, 배치 100 MB → 5.2 MB, 표본당 11.2 → 4.1 ms). 비트 평면 풀기와 속도 채우기는 GPU에서 합니다(`to_device`, 결과는 `cache.unpack`과 비트 단위로 같음 ✔ 시험).
  - 단계마다의 GPU→CPU 동기화를 없앴습니다: `cv_prior`는 고정 크기 scatter(`nonzero` 없음), 반전은 `torch.where`, 손실 합은 GPU에서 더해 기록할 때만 읽음, GradScaler는 fp16일 때만.
  - `LatentMixer`·`CrossAttnLayer`는 `F.scaled_dot_product_attention`(ONNX 내보내기 중에는 예전의 명시적 MatMul/Softmax), 위치 부호화와 `pos_weight` 텐서는 한 번 만들어 둠, fused AdamW, `cudnn.benchmark`.
  - `GroupNorm`은 autocast 안에서 autocast 형식으로 돕니다(통계는 fp32로 더함). autocast 기본 규칙은 GroupNorm을 fp32로 돌려 conv–norm–GELU마다 fp32 왕복 복사가 생겼습니다.
  - 기본 정밀도: `--amp-dtype bf16`(GradScaler 없음), TF32 켬(`--no-tf32`로 끔). `devices.py`의 BC/PPO 기본(TF32 끔)은 그대로입니다. `eval_world model`도 bf16 autocast입니다.
  - channels_last는 재 봤지만 느려서(64.6 → 68.9 ms/단계) 넣지 않았습니다.
- 고정 짧은 실행(같은 데이터, 시드 0, 배치 12, `--prior cv --mirror 0.5 --workers 4`, 300단계 + 검증 4,271표본 한 번, RTX 3060 Ti). 결과는 작업 트리의 `runs/bench/*.json`.

| | 학습 표본/s (51–300단계) | 첫 배치 | 검증 | GPU 최대 할당 | 프로세스 묶음 RAM(working set 최대 / commit 최대) |
|---|---:|---:|---:|---:|---:|
| 전(fp16, 2회) | 97.8–98.6 | 12.5–14.3 s | 45.5–46.5 s | 2,629 MiB | 7.4 GB / 16.7 GB |
| 후(bf16 + TF32, 2회) | 166.1–166.3 | 10.2–10.7 s | 15.2–15.3 s | 1,785 MiB | 5.5 GB / 14.7 GB |
| 후, fp16·TF32 끔(절제) | 165.5 | 10.9 s | 15.5 s | 1,785 MiB | 5.7 GB / 14.9 GB |

- 학습 1.7배, 검증 3.0배입니다. 전체 epoch(1,181배치 + 검증)는 약 191 s → 100 s(1.9배)로 계산됩니다.
- GPU 한 단계(상주 배치, 정방향·역방향·AdamW): 87.5 ms(전) → 77.5 ms(SDPA·동기화 없는 `cv_prior`·fused AdamW 등) → 64.6 ms(GroupNorm 형식, `cv_prior` 정수 폭). 지금은 GPU 단계(64.6 ms)와 실제 단계(72 ms)가 가깝습니다.
- bf16·TF32는 속도에 보탬이 없었습니다(절제 165.5 대 166 표본/s). 기본으로 둔 이유는 GradScaler 없이 넘침 걱정이 없어서입니다.
- 손실 곡선(50단계마다 평균): 전 fp16 0.7507 0.6063 0.5171 0.4582 0.4157 0.3863, 검증 0.2103–0.2106 / 후 bf16 0.7453 0.6031 0.5144 0.4550 0.4128 0.3839, 검증 0.2125–0.2127 / 후 fp16 0.7508 0.6063 0.5172 0.4585 0.4159 0.3864, 검증 0.2132 / 전 fp32(`--no-amp`, 정밀도만의 차이 기준) 0.7451 0.6031 0.5142 0.4548 0.4126 0.3836, 검증 0.2143. 검증 IoU(0.5 s, 2 s, 6 s)는 다섯 실행 모두 0.8841 0.6325 0.4395입니다. 같은 fp16이면 곡선이 소수 넷째 자리까지 같고, bf16 곡선은 fp32 곡선 쪽에 붙습니다.
- 동등성(fp32, 같은 가중치): `cv_prior` 실배치 20개·무작위 10개 동일, 위치 부호화 동일, `LatentMixer` 최대 차 1.2e-6(출력 크기 ~5.6), 마스크 있는 `CrossAttnLayer` 2.4e-7, `OccupancyForecaster` 전체 2.6e-6, 반전 동일, GPU 해제 = `cache.unpack` 240표본 동일.
- `--resume`: fp16 GradScaler 상태가 든 예전 `last.pt`도 읽습니다(bf16이면 그 상태를 쓰지 않음).

**`torch.compile`**(2026-12-08)

- **설치와 켜는 조건**
  - `.venv-cuda`에 `triton-windows==3.9.0.post30`을 넣었습니다. torch 2.15는 Linux에서 `triton~=3.9.0`을 요구하므로 짝이 맞습니다.
  - 학습 단계(정방향 + 손실)를 `torch.compile`로 묶습니다. 그래프 하나, 끊김 0입니다.
  - 기본은 CUDA이고 triton이 설치돼 있으면 켭니다. `--no-compile`로 끕니다. 쓴 값은 `config.json`의 `compile`에 남습니다.
- **컴파일 시간**: 처음 한 번은 약 2.5 min입니다. 그 뒤로는 inductor 디스크 캐시 덕분에 약 15 s입니다.
- **같은 그래프가 되도록 고친 것**: 위치 부호화와 `pos_weight` 텐서의 `lru_cache`는 컴파일 중에는 거치지 않습니다(`torch.compiler.is_compiling()`). 거치면 그래프가 끊깁니다.
- **검증은 eager 그대로입니다.** 컴파일해도 17.4 → 17.9 s로 빨라지지 않았습니다. 캐시가 빈 첫 실행에서는 컴파일 때문에 95 s가 걸렸습니다.
- **GPU 한 단계**(상주 배치 12, bf16 + TF32, 정방향·역방향·AdamW): 66.6–71.4 ms → 46.8–49.2 ms. 최대 할당은 1.7–2.9 GB → 1.05 GB입니다.
- **고정 짧은 실행**: 위와 같은 조건이지만 작업 프로세스 6개(기본)입니다. 같은 세션에서 연달아 쟀습니다.

| | 학습 표본/s (51–300단계) | 검증 손실 | 50단계마다 손실 |
|---|---:|---:|---|
| fp32(`--no-amp --no-tf32`) | 103.8 | 0.21431 | 0.7451 0.6031 0.5142 0.4548 0.4126 0.3836 |
| eager bf16(2회) | 128.8 / 151.1 | 0.21947 / 0.21356 | 0.7453 0.6031 0.5145 0.4552 0.4131 0.3843 / 0.7453 0.6031 0.5143 0.4549 0.4127 0.3837 |
| compile bf16(2회) | 228.2 / 224.0 | 0.21437 / 0.21517 | 0.7450 0.6030 0.5141 0.4546 0.4125 0.3838 / 0.7450 0.6030 0.5141 0.4547 0.4126 0.3837 |

- **속도**: eager 대비 1.5–1.75배입니다. eager의 두 값이 다른 것은 데이터 로딩(CPU) 상태 차이입니다.
  - 한 epoch(1,181배치) 학습은 약 63 s, 검증을 더해 약 80 s로 계산됩니다.
- **같은 학습인지**
  - 검증 IoU(0.5 s, 2 s, 6 s)는 다섯 실행 모두 0.8841 0.6325 0.4395입니다.
  - 컴파일과 fp32의 검증 손실 차이는 eager 두 번 사이의 차이(0.0059)보다 작습니다.
  - 상주 배치 기울기(전체 상대 차이)
    - fp32: eager끼리 4.4e-7, eager 대 compile 8.6e-7.
    - bf16은 fp32 기울기와 비교해 eager 1.02e-2, compile 9.2e-3입니다. compile이 오히려 fp32에 가깝습니다.
    - 상대 차이가 커 보이는 `mixer.*.wk.bias`는 기울기가 원래 0입니다(key 편향은 softmax에서 상쇄되어 |g| ~3e-9).

## 차량별 궤적 예측 (`bev/agents.py`, `bev/agent_net.py`, `bev/train_agents.py`, 2026-12-08)

세계 모델 2a단계([docs/46](../../docs/46_learning_direction_v2.md))입니다. 접힌 픽셀 미래 점유 머리(S65, 기준선을 넘지 못함)를 대신해, 주변 차마다 K개 미래 궤적과 그 확률을 냅니다. C10 격자·`occupancy` 지표·`eval_world`의 기준선 파일을 그대로 쓰려고 `bev/`에 두었습니다.

    .venv-cuda/Scripts/python -m unittest bev.test_agents -v                       # 손으로 푼 시험 12
    .venv-cuda/Scripts/python -m bev.train_agents tensorize --jobs 12              # C7 v3 -> runs/bev/agents/tensors/<기록>.npz (CPU)
    .venv-cuda/Scripts/python -m bev.train_agents train --run runs/bev/agents/<이름> [--epochs 40] [--resume] [--device cpu]
    .venv-cuda/Scripts/python -m bev.train_agents eval --run runs/bev/agents/<이름> --baselines runs/bev/wm/a_cv/eval --jobs 8
    .venv-cuda/Scripts/python -m bev.train_agents report --run runs/bev/agents/<이름> --baselines runs/bev/wm/a_cv/eval

**입력**
- 차량 토큰은 최대 64개입니다. 슬롯 0은 자차로, 문맥으로만 씁니다.
  - kind 0–4 물체를 격자에 가까운 순서로 넣습니다.
  - 각 차의 자기 좌표계로 넣는 것: 과거 2시점(t−1.0 s, t−0.5 s) 자세, 속도, 가속도, yaw rate, 크기, kind(23차원).
- 지도 토큰은 최대 256개입니다.
  - lanes와 scene_lines는 10점 조각, semaphores는 상태가 붙은 한 점 토큰입니다.
  - 각 토큰은 자기 자세와 그 좌표계의 점을 갖습니다.
- blinker와 AI intent(E4)는 C7 v3에 뽑혀 있지 않아 쓰지 않습니다(`bag_scene.py`가 아직 꺼내지 않은 것).
- 11편 18,446표본에서 잘린 차량은 0입니다. 지도 토큰은 표본 약 5 %에서 먼 edge부터 잘립니다.

**모델**(`AgentForecaster`, 1.21 M)
- 상대 자세 주의 3층입니다. 층마다 "차량 ← 가까운 지도 토큰 32개"와 "차량 ← 모든 차량"을 한 번씩 합니다.
- K=6 모드 쿼리가 지도 이웃에 주의하고, 모드끼리 주의합니다.
- 출력은 자기 좌표계에서 등속 궤적에 더하는 잔차 12 step(0.5–6.0 s)과 모드 logit입니다.
- 손실은 winner-takes-all Smooth-L1(beta 1 m)과 모드 CE입니다. AdamW 5e-4, 배치 64, 코사인 학습률, CUDA에서는 bf16 autocast와 TF32입니다. `torch.compile`은 넣지 않았습니다.
- 게임이 켜져 있으면 GPU 학습을 시작하지 않습니다. 학습 중에 게임이 뜨면 `last.pt`를 저장하고 코드 3으로 끝나며 `--resume`으로 잇습니다.

**평가**
- 검증 기록(021022, 213520), 칸, 기준선은 S65와 같습니다(`eval_world`의 `baselines.npz`를 읽음, 검증 4,271표본).
- 차량별: 모델(K개 중 최소, 가장 확률 높은 모드), 등속, `line`(가설 중 최소)의 minADE, minFDE 6 s, 놓침(FDE > 2 m)입니다. `line`은 확률이 없어 가설 집합의 최솟값이라 `line`에 유리합니다.
- 격자: K개 상자를 그 모드 확률로 그립니다. 한 차 안에서는 더하고(최대 1), 차 사이에서는 큰 값을 씁니다.
  - 문턱값은 학습 기록 600표본의 평균 IoU로 고릅니다(S65 규칙).
  - IoU, 새 IoU, 길목 놓침, 길목 헛점유를 셉니다. report 끝의 "every threshold" 표는 검증 기록에서 본 것이라 문턱을 고르는 데 쓰지 않습니다.
- 판정: 모든 지평에서 길목 놓침이 `line`보다 낮고 새 IoU가 `line`보다 높아야 합니다.

**CPU 짧은 실행**(학습 410표본, 4 epoch, 배치 16, 4 thread, 게임이 켜진 PC)
- 학습 손실은 6.26 → 4.51, 검증 손실은 4.69 → 3.59입니다.
- 검증 minADE는 2.98 → 2.08 m, minFDE는 7.12 → 4.95 m입니다.
- 학습 7–9 표본/s, 추론 35 ms/표본(CPU)이고, tensorize는 11편에 160 s(작업 프로세스 4개)입니다.
- 이 실행은 배선을 확인한 것이고, 판정은 GPU 전체 학습 뒤에 합니다. GPU에서 epoch 30–60 s, 40 epoch 20–40분, 메모리 2–3 GB로 어림했습니다 △(첫 epoch의 `epoch_s`, `peak_mib`가 `metrics.jsonl`에 남음).

## 빠진 것

- 긴 학습(결정 200만 번)은 하지 않았습니다. 게임을 끈 뒤 돌립니다(명령은 위).
- 신경망 비교 A단계 뒤의 PPO는 하지 않았습니다. A단계 결과에서 가장 나은 몇 개에만 붙입니다(docs/40).
- `ppo.py`의 롤아웃은 결정마다 GPU로 관측을 보내 기본 망에서는 CPU보다 느립니다([장치](#장치devicespy-2026-12-01)). 롤아웃만 CPU 사본으로 하는 방법은 바꾸지 않았습니다.
- 교통을 고속도로 기록에 맞추는 일. 첫 기록(밤 도시)으로 맞춘 것은 위 표뿐입니다.
- 경로 출구, 제한속도 변화, 차로 끝, 합류 차로가 시뮬레이터에 없습니다. 그래서 보상에도 경로 출구 성공이 없습니다.
- 앞지른 뒤 오른쪽으로 돌아오는 것. 4분 학습의 PPO 정책은 거의 돌아오지 않습니다(오른쪽 유지 벌점 0.15/s로는 부족하거나 학습이 짧음).
- 정책 여러 개가 갈리면 규칙으로 물러나는 앙상블([docs/33](../../docs/33_learned_planner_research.md#추천-구성)의 설계 규칙)은 아직 없습니다.
- B단계 단독 벡터 본 학습(`traj --plan full`)은 C단계(Hybrid BEV 세계 모델, `bev/world_model.py`)로 통합해 별도로 돌리지 않습니다(`traj/`는 벡터 기준선으로 유지, [docs/40](../../docs/40_learned_planner_study.md)·[docs/44](../../docs/44_semantic_bev_world_model.md)).
- BEV 세계 모델(`bev/world_model.py`) 본 학습과 LiDAR 인코더 B 증류는 센서 포함 주행 녹화 확보 뒤 진행합니다.
- B단계 망의 출력은 점마다 x, y, yaw, v뿐입니다. C5 학습 경로 점의 나머지 칸(호 길이, 곡률, 조향 등)은 플래너에 붙이는 묶음에서 이 넷으로부터 만듭니다. ONNX 입출력 이름과 모양도 그때 계약으로 정합니다(지금은 메타데이터 `contract: ets2-traj-draft`).
- B단계 평가는 열린 고리(기록된 장면에서 궤적 오차)뿐입니다. 망이 시뮬레이터에서 직접 모는 닫힌 고리 평가는 없습니다.
- v1 표본의 분할 묶음은 폴더 이름에서 짐작합니다(meta가 없어 지도·시드를 모름). v1을 0.1 s 격자로 읽으면 0.5 s 점 사이를 보간한 목표입니다.

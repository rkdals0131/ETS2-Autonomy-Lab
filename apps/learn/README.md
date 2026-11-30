# 판단 정책 학습 파이프라인 (P3-4)

[게임 없는 시뮬레이터](../sim/README.md)에서 이산 전술 정책을 학습하고 평가하는 도구입니다. 구성은 [docs/33](../../docs/33_learned_planner_research.md#추천-구성)의 추천안입니다: 행동 트리 모방으로 초기화, 행동 마스크를 쓰는 PPO, 행동 트리와 IDM+MOBIL 기준선 대비 평가, ONNX 내보내기. RL 프레임워크는 쓰지 않습니다.

표시: ✔는 이 폴더의 명령을 직접 돌려 확인한 것, △는 확인하지 않은 것입니다.

## 환경

pixi 환경과 따로 `apps/learn/.venv`를 씁니다. CPU용 PyTorch입니다. 저장소 루트에서:

```powershell
py -3 -m venv apps/learn/.venv
apps/learn/.venv/Scripts/python -m pip install -r apps/learn/requirements.txt --extra-index-url https://download.pytorch.org/whl/cpu
```

- 시뮬레이터 DLL을 먼저 빌드합니다([apps/sim](../sim/README.md#빌드와-시험)). `vecenv.py`가 `apps/sim/python/ets2sim.py`를 가져오고, 그것이 `apps/sim/build/ets2sim.dll`과 pixi 환경의 BehaviorTree.CPP DLL을 찾습니다. pixi를 켤 필요는 없습니다 ✔.
- Python 3.13.2, torch 2.15.0+cpu, onnxruntime 1.32.0에서 확인했습니다 ✔.
- 아래 명령은 모두 `apps/learn`에서 실행합니다. 결과는 `runs/`(git 제외)에 쌓입니다.

## 파일

| 파일 | 내용 |
|---|---|
| `contract.py` | 관측 칸, 행동 번호, ONNX 입출력 이름·모양·마스크 값. 잠정이고 계약 C2가 확정합니다 |
| `vecenv.py` | 작업 프로세스마다 시뮬레이터 하나. 행동 마스크, 교사 행동, 끝난 에피소드의 자동 reset |
| `model.py` | 정책·가치 망 |
| `bench.py` | 작업 프로세스 수별 결정 처리량 |
| `bc.py` | 행동 트리 시범 수집(`collect`)과 모방 학습(`train`) |
| `ppo.py` | 마스크 PPO, 기록과 체크포인트 |
| `evaluate.py` | 기준선과 체크포인트를 같은 시드로 비교하는 표 |
| `export_onnx.py` | ONNX 내보내기와 onnxruntime 대조 |
| `test_learn.py` | 빠른 시험 6개 |

## 명령

```powershell
cd apps/learn
.venv/Scripts/python -m unittest -v test_learn                        # 시험(약 5 s)
.venv/Scripts/python bench.py --workers 1,2,4 --seconds 40            # 처리량
.venv/Scripts/python bc.py collect --decisions 20000 --workers 4      # 행동 트리 시범 → runs/bc/demos.npz
.venv/Scripts/python bc.py train --epochs 30                          # 모방 → runs/bc/bc.pt
.venv/Scripts/python ppo.py --init runs/bc/bc.pt --minutes 4 --episode-s 120 --run ppo_bc
.venv/Scripts/python ppo.py --init scratch --minutes 4 --episode-s 120 --run ppo_scratch
.venv/Scripts/python export_onnx.py --checkpoint runs/ppo_bc/final.pt  # → runs/ppo_bc/policy.onnx, 대조
.venv/Scripts/python evaluate.py --seeds 2 --scenarios 0,1,2,3,4 --minutes 3 --checkpoint bc=runs/bc/bc.pt --checkpoint ppo_bc=runs/ppo_bc/final.pt
```

긴 학습(게임을 끈 뒤):

```powershell
.venv/Scripts/python ppo.py --init runs/bc/bc.pt --workers 8 --decisions 2000000 --priority normal --save-every 50 --run long
```

- 모든 작업 프로세스는 기본으로 우선순위를 "보통 미만"으로 낮춥니다. 게임이 켜져 있을 때 게임 프레임을 덜 빼앗습니다. 게임을 끄고 돌릴 때는 `--priority normal`입니다.
- 학습 쪽 torch 스레드는 `--threads`(기본 2)입니다.
- `--randomize`는 시뮬레이터의 도메인 무작위화를 켭니다(`ppo.py`, `evaluate.py`).

## 환경(`vecenv.py`)

- `VecEnv(workers, policy, scenarios, seed, **시나리오 필드)`. 작업 프로세스는 `spawn`으로 띄우고 파이프로 한 번에 한 결정씩 주고받습니다.
- 작업 프로세스 w의 k번째 에피소드는 시드 `seed + 1,000,003 × w + k`이고 시나리오는 `(seed, w)`로 정한 난수로 `scenarios`에서 고릅니다. 같은 인자면 같은 에피소드 순서입니다.
- 에피소드가 끝나면 작업 프로세스가 바로 reset하고 새 관측을 돌려줍니다. 그 결정의 info에 `episode`(보상 합, 길이, 시나리오, 시드, 지표)와 `final_obs`(시간 제한 끝의 가치 추정용)가 붙습니다.

## 망(`model.py`)

관측 구조(`apps/sim/src/observation.hpp`)를 따릅니다.

- 차량 칸 18개(차로 3 × 앞 3·뒤 3, 칸마다 5값)에 같은 가중치의 인코더(5 → 64 → 64, ReLU)를 씁니다.
- 차로마다(따라가는 차로, 왼쪽, 오른쪽) 차량이 있는 칸만 max-pool합니다. 빈 차로는 0입니다. 칸 순서와 빈 칸의 값은 결과에 영향이 없습니다 ✔(시험).
- 자차와 앞차 값 21개는 21 → 64입니다. 합친 256값 위에 정책 머리와 가치 머리(각 256 → 128 → 128 → 7 또는 1, tanh)를 따로 둡니다.
- 매개변수 105,800개입니다 ✔.
- 마스크된 행동의 로짓은 −1e9입니다. softmax 확률이 정확히 0이라 뽑히지 않습니다 ✔(시험: 4,000개 × 5번 표본).

## 모방(`bc.py`)

- `collect`는 행동 트리가 운전하는 시뮬레이터에서 결정마다 결정 전의 관측·마스크와 그 결정의 교사 행동(`teacher_action`)을 저장합니다.
- 결정 시점의 마스크가 막은 교사 행동은 keep으로 바꿉니다. 트리는 10 Hz로 판단하므로 1초 안에서 간격이 열린 뒤에 원한 경우입니다.
- 행동 트리는 속도와 시간 간격을 바꾸지 않아서 라벨은 keep, change_left, change_right뿐입니다.
- `train`은 마스크된 로짓의 교차 엔트로피입니다. 차선 변경이 드물어서 클래스 가중치(빈도의 역수, 상한 `--max-weight` 기본 10)를 씁니다. 검증은 에피소드 단위로 나눕니다(20%).

## PPO(`ppo.py`)

- CleanRL의 `ppo.py` 형식입니다: GAE(γ 0.99, λ 0.95), 클립 0.2, 가치 클립, 엔트로피 0.01, 롤아웃 4 × 128 결정, 4 epoch × 미니배치 4, Adam 3e-4. 보상은 학습에서만 0.1배입니다.
- 마스크는 표본을 뽑을 때와 갱신할 때 모두 씁니다. 엔트로피는 허용된 행동만으로 계산합니다(마스크된 행동의 0 × log 0은 기울기가 NaN).
- 시간 제한이나 도로 끝으로 끝난 에피소드는 마지막 관측의 가치로 이어 받고, 충돌·이탈로 끝난 것은 받지 않습니다.
- `runs/<run>/`에 `progress.csv`(갱신마다: 결정 수, 벽시계, 처리량, 롤아웃·갱신 시간, 결정당 보상, 최근 20개 에피소드 보상, 손실, 엔트로피, KL, 행동 비율), `episodes.csv`(끝난 에피소드마다 지표), `args.json`, `update_NNNNN.pt`, `final.pt`를 씁니다.

## ONNX(`export_onnx.py`)

- 입력 `obs` float32 [N, 111], `mask` float32 [N, 7](1 허용), 출력 `logits` float32 [N, 7](마스크된 행동은 −1e9). 행동은 `argmax(logits)`입니다. 이름과 값은 `contract.py` 한 곳에 있습니다.
- opset 17, TorchScript 내보내기(`dynamo=False`)입니다. torch 2.9부터 폐기 예정이지만 2.15에 있습니다. dynamo 내보내기는 cp949 콘솔에서 진행 출력의 이모지 때문에 멈췄고 더 보지 않았습니다.
- 대조: 무작위 입력(배치 1·7·256)과 시뮬레이터 관측 200개에서 허용된 로짓의 최대 차이, argmax 일치, 마스크 값이 정확히 −1e9인지 봅니다.

## 평가(`evaluate.py`)

- 정책: `tree`(행동 트리), `idm_mobil`, `keep`(늘 유지), 그리고 `--checkpoint 이름=경로`마다 체크포인트(마스크된 로짓의 argmax, `--sample`이면 표본).
- 시드는 모든 정책에 `1000 + k`라 같은 도로와 같은 교통 시작에서 비교합니다.
- 표: 정책·시나리오별 거리, 평균 속도, 차선 변경 수, 맨 오른쪽 차로 밖 시간 비율, 최소 TTC(시드 중 최소), 충돌·이탈한 에피소드 수, 보상 합. 에피소드별 값은 `runs/eval/episodes.csv`입니다.

## 짧은 실행 결과 (2026-11-30, 게임이 켜진 PC, 작업 프로세스 4개 이하)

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

## 빠진 것

- 긴 학습(결정 200만 번)은 하지 않았습니다. 게임을 끈 뒤 돌립니다.
- 교통 모델과 무작위화 범위를 게임 기록(G1)에 맞추는 일.
- 경로 출구, 제한속도 변화, 차로 끝, 합류 차로가 시뮬레이터에 없습니다. 그래서 보상에도 경로 출구 성공이 없습니다.
- 정책 여러 개가 갈리면 규칙으로 물러나는 앙상블([docs/33](../../docs/33_learned_planner_research.md#추천-구성)의 설계 규칙)은 아직 없습니다.
- 관측·행동·ONNX 형식은 계약 C2 전까지 잠정입니다.

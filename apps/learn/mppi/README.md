# MPPI (PyTorch): 저속 구역 우회 시험판과 도로 일반 MPPI

이 폴더에는 두 가지가 있습니다. 앞부분은 저속 구역 우회 시험판, 뒷부분 "도로 일반 MPPI"는 sim_city 닫힌 고리에서 도는 통합 MPPI v1입니다.

톨게이트·검문소·길 위 장애물을 피해 가는 `zone_detour`를 MPPI로 풀어 보는 오프라인 시험판입니다. GPU MPPI를 C++·런타임으로 옮길지 정하는 측정([docs/47](../../../docs/learning/47_gpu_resident_pipeline.md) 축 3의 게이트 1–6)을 위해 만들었습니다. 야드 주차·연결은 Hybrid A*에 그대로 둡니다.

표시: ✔는 이 폴더의 명령을 직접 돌려 확인한 것, △는 확인하지 않은 것입니다.

## 파일

| 파일 | 내용 |
|---|---|
| `rig.py` | `control/rig_model.hpp`의 `RigModel`(태그축 올림·내림)과 `rig_step`(중점법)을 배치 텐서로 옮긴 것, base_link·킹핀·트레일러 축 자세 |
| `sdf.py` | 0.25 m 점유 격자 → 거리장(행 방향 누적 최소·최대 + 열 방향 이동 최소, 6 m에서 자름), `grid_sample` 조회, 차체를 덮는 원(트랙터 10개, 트레일러 20개) |
| `scene.py` | 합성 톨 검문소(`zone_planner_test.cpp`의 섬 4개, 가운데 부스 막힘, 오른쪽 부스에 트럭, 4.0 m 왼쪽 부스, 차로 방향 119°)와 바깥 연석, 세계 축 0.25 m 격자, 격자를 쓰지 않는 사각형 거리 검사 |
| `mppi.py` | 롤아웃(조향각·요는 누적합, 히치만 단계 반복), 비용(침범, 여유, 기준선 횡·방향 오차, 조향 변화, 속도·가속, 진행, 히치 한도), MPPI 한 번, 닫힌 고리 주행 |
| `__main__.py` | `python -m mppi toll`: 닫힌 고리로 검문소를 지나고 통과 여부·최소 여유·반복당 ms를 출력. `python -m mppi warm`: 도로 MPPI 컴파일 캐시 채우기 |
| `time_gpu.py` | 게임이 꺼진 뒤의 GPU 시간 측정(eager, CUDA Graph, `torch.compile(mode="reduce-overhead")`, 후보 2,048·4,096개)과 SDF 시간 |
| `gpu_guard.py` | `eurotrucks2.exe`가 돌면 GPU 일을 거부. 예외는 `budget --next-to-game` 하나 |
| `budget.py` | 게임 GPU 예산 측정(`python -m mppi budget`, `budget-report`), 아래 "게임 GPU 예산 측정" |
| `shadow_budget.py` | 게임 스택 planner의 MPPI 자식으로 재는 예산(`python -m mppi shadow-budget`), 아래 "실제 planner의 MPPI로 재기(섀도)" |
| `tools/rig_ref.cpp` | C++ `rig_step` 기준값을 내는 작은 프로그램, 결과는 `fixtures/rig_ref.json` |
| `test_mppi.py`, `test_budget.py` | 단위 시험 |
| `road.py` | 도로 일반 MPPI의 세계: 경로 좌표계, 정거장별 차로·회랑·기준 속도, 물체 가설과 시간 격자, 정지선 |
| `planner.py` | 도로 일반 MPPI: 롤아웃, 분기, 씨앗 공급자, 비용, 분기 선택, 답 |
| `test_road.py` | 도로 일반 MPPI 단위 시험(기대값은 손으로 푼 값) |
| `fused.py` | 도로 일반 MPPI 비용을 고정 모양으로 맞춘 `torch.compile` 함수(CUDA에서 기본) |
| `speed.py` | 녹화 장면으로 답과 풀이 시간 재기, 두 결과 비교(`python -m mppi.speed`) |
| `near.py` | 도로 장면의 근거리 격자(`near`): 해독, GPU 거리장, 정적 장애물 비용, 막힌 횡 목표의 우회선 |
| `road_toll.py`, `test_near.py` | 근거리 격자로 합성 톨 검문소를 지나는 도로 MPPI 닫힌 고리(`python -m mppi road-toll`), 단위 시험 |
| `native.py` | 장면 준비(차로 점, 물체 가설, 정거장, 추종 씨앗)를 C++ `mppi_world.dll`로 부르는 ctypes 감싸개. 계산은 `ros2/src/ets2_autonomy/src/planning/mppi_world.hpp`(ROS 없음), C ABI는 `apps/sim/src/mppi_world_capi.cpp` |

## 명령 (apps/learn에서)

```powershell
.venv-cuda\Scripts\python -m unittest -v mppi.test_mppi                 # 약 5초
.venv-cuda\Scripts\python -m unittest -v mppi.test_budget               # GPU 없이 1초 안
$env:ETS2_SLOW_TESTS=1; .venv-cuda\Scripts\python -m unittest mppi.test_mppi   # 닫힌 고리 1회 추가(CPU, 256개, 약 10초)
.venv-cuda\Scripts\python -m mppi toll --samples 2048 --threads 4      # CPU, 약 45초
.venv-cuda\Scripts\python -m mppi toll --samples 256                   # CPU 기준(게이트 6)
.venv-cuda\Scripts\python -m mppi.time_gpu --json runs\mppi_time.json  # 게임이 꺼졌을 때만(게이트 3)
```

- C++ 기준값 다시 만들기(저장소 루트, `pixi run --manifest-path <본 트리>/pixi.toml` 안의 MSVC):
  `cl /nologo /std:c++20 /O2 /EHsc /utf-8 apps/learn/mppi/tools/rig_ref.cpp /Fe:rig_ref.exe`, `rig_ref.exe > apps/learn/mppi/fixtures/rig_ref.json`.
- `time_gpu.py`는 게임이 돌면 시작하지 않습니다. `--device cpu --samples 256 --iters 3 --modes eager`는 GPU를 쓰지 않으므로 게임 중에도 돕니다.

## 게임 GPU 예산 측정

[docs/47](../../../docs/learning/47_gpu_resident_pipeline.md)의 꾸러미 0입니다. 상시 GPU MPPI를 게임 옆에서 10 Hz로 돌릴 때의 VRAM, 풀이 시간, PresentMon fps를 MPPI를 켰을 때(ON)와 껐을 때(OFF)로 비교합니다.

**도구가 돌리는 것**
- MPPI는 표본 2,048개 × 80단계(0.1 s)입니다.
  - 표본을 갈래 9개(현재 차로·왼쪽·오른쪽 × 진행 10 m/s·양보 4 m/s·정지)가 나눠 씁니다. 갈래마다 따로 가중 평균하고, 가장 싼 갈래는 비용 차가 10 % 넘게 날 때만 바꿉니다.
  - 비용: 0.25 m 격자 SDF(합성 톨 검문소 340 × 509칸, 주기마다 다시 만듦), 차량 32대(앞으로 80단계 등속 예측, 차량마다 원 2개)와의 시각별 거리, 차로·방향·속도·조향 변화·히치.
  - 차량 항은 `torch.compile`로 합치고, SDF와 풀이는 각각 CUDA Graph로 잡습니다.
- 순서는 `idle`(20 s) → `setup` → `off-1`, `on-1`, … `off-3`, `on-3`(각 60 s)입니다.
  - `idle`은 CUDA를 열기 전이라 이 프로세스 없는 장치 VRAM을 봅니다.
  - OFF에도 CUDA 맥락과 메모리는 그대로 두고 풀이만 쉽니다. 그래서 ON−OFF 차이는 계산 부하만의 몫입니다.
- PresentMon(`research/tools/PresentMon-*.exe`, `--qpc_time`)을 게임에 붙여 같이 기록합니다. 이 도구의 단계 경계도 같은 QueryPerformanceCounter 값으로 적으므로, 프레임을 단계별로 정확히 나눕니다.
- nvidia-smi는 자기 1 s 반복(`-lms 1000`)으로 기록합니다.

**게임 세션 순서** (apps/learn에서, PowerShell)
1. 게임이 꺼져 있을 때 한 번(선택): `.venv-cuda\Scripts\python -m mppi budget --phase-s 5 --cycles 1 --idle-s 1 --no-presentmon`
   - `torch.compile` 캐시를 만들어 게임 중 setup을 줄입니다. 첫 컴파일은 약 50 s, 캐시가 있으면 약 6–12 s입니다 ✔.
2. 게임을 켜고 런처 스택(센서 켬)으로 평소처럼 달립니다. 고속도로나 시내 어느 쪽이든, 7–8분 동안 비슷한 곳을 달릴 수 있는 길이면 됩니다.
3. 다른 PowerShell 창에서 `.venv-cuda\Scripts\python -m mppi budget --next-to-game`을 실행합니다.
4. 바로 게임 창으로 돌아가 그대로 주행합니다. 게임 창이 앞에 있어야 PresentMon fps를 비교할 수 있습니다. 끝날 때까지 약 7분(20 s + setup + 60 s × 6)이 걸리고, 요약이 출력됩니다.
5. 다시 보려면 `.venv-cuda\Scripts\python -m mppi budget-report runs\mppi_budget\<폴더>`를 실행합니다. `--settle-s`는 단계 시작 뒤 버릴 초이고, 기본값은 5입니다.

- `--next-to-game` 없이 게임이 돌면 `gpu_guard`가 거부합니다. 다른 GPU 도구(`toll --device cuda`, `time_gpu`)는 그대로 거부합니다.
- 결과 폴더 `runs\mppi_budget\<날짜-시각>\`에 생기는 파일:
  - `budget.csv`: 행 종류 `phase`(단계 시작), `cycle`(풀이마다), `smi`(1 s마다). 시각은 `qpc`(QueryPerformanceCounter 값)와 `wall`로 적습니다.
  - `presentmon.csv`, `run.json`(설정, QPC 주파수), `report.json`.
- PresentMon이 없거나 따로 돌렸으면 `--no-presentmon`으로 돌립니다. 그 뒤 `budget-report <폴더> --presentmon-csv <파일>`로 나눕니다. 그 파일도 `--qpc_time`으로 기록한 것이어야 합니다.
- 실행 중에 크기를 바꾸는 옵션: `--samples`, `--branches`, `--vehicles`, `--sdf-every N`(0이면 SDF를 다시 만들지 않음), `--no-compile`, `--mode eager`, `--phase-s`, `--cycles`.

**숫자의 뜻**
- `gpu_ms`: 풀이 한 번의 GPU 시간(CUDA event).
- `sdf_gpu_ms`: SDF 다시 만들기의 GPU 시간.
- `wall_ms`: 입력 올리기부터 결과를 CPU로 받을 때까지의 벽시계 시간.
- `late_ms`: 10 Hz 예정 시각보다 늦게 시작한 시간.
- `deadline misses`: `wall + late`가 100 ms를 넘은 주기 수.
- VRAM `process`: ON 단계의 nvidia-smi 사용량 중앙값에서 `idle` 중앙값을 뺀 값입니다. CUDA 맥락까지 포함한 이 프로세스의 몫입니다.
  - 같은 시간에 다른 GPU 프로세스의 메모리가 바뀌면 그만큼 틀어집니다.
  - `torch reserved`는 PyTorch 캐시만 셉니다.
  - `cuda_used_mib`(cudaMemGetInfo)는 WDDM에서 장치 전체 사용량이 아닙니다. 같은 순간 nvidia-smi 6,304 MiB, cudaMemGetInfo 2,359 MiB였습니다 ✔.
- fps 표: 단계마다 PresentMon 프레임으로 계산합니다(단계 시작 뒤 5 s는 뺌).
  - `fps` = 프레임 수 ÷ 프레임 시간 합.
  - `1% low` = 1000 ÷ 가장 느린 1 % 프레임 시간의 평균.
  - `p99 ms` = 프레임 시간 99번째 백분위.
  - `GPU busy` = PresentMon `MsGPUBusy` 중앙값.
  - `OFF all`·`ON all`은 같은 종류의 단계를 모두 합친 값입니다.

**통과 기준(제안, docs/47에는 아직 없음)**: 아래를 모두 만족하면 상시 GPU MPPI가 게임 옆에서 됩니다. 도구가 `verdict`로 판정합니다.

| 항목 | 기준 | 이유 |
|---|---|---|
| 이 프로세스 VRAM | ≤ 1,024 MiB | 게임 옆에 남는 약 1.9 GB의 절반 |
| ON 동안 장치 VRAM 최대 | ≤ 7,782 MiB(8 GB의 95 %) | 넘으면 WDDM이 메모리를 내보내 게임이 끊김 |
| `wall_ms` p99 | ≤ 50 ms | 0.1 s 주기의 절반. 나머지는 예측·위 층 몫 |
| deadline misses | 0 | 주기를 놓치면 제어가 낡은 궤적을 씀 |
| fps 손실(OFF all → ON all) | ≤ 5 % | 같은 주행 안의 장면 차이보다 작게 볼 수 있는 크기 |
| 프레임 시간 p99 상승 | ≤ 10 % | 끊김 체감 |

- 장면이 단계마다 달라 OFF 단계끼리도 fps가 흔들립니다. 그래서 OFF끼리의 차이(예: `off-1` 대 `off-3`)가 ON−OFF 차이만큼 크면 판정을 미루고 `--cycles`를 늘려 다시 잽니다.

**게임 없이 돌려 본 결과(2026-12-09)** ✔
- 이때 다른 GPU 작업이 함께 돌았습니다(nvidia-smi 6.3 GB, 사용률 약 86 %). 그래서 아래 풀이 시간은 경합이 있는 값입니다.
- 2분 드라이런(`--phase-s 25 --cycles 2`, fps는 파이프라인 확인용으로 chrome.exe에 붙임): 480주기, 풀이 GPU 중앙값 16.1 ms·p99 84.3 ms, SDF GPU 중앙값 2.6 ms, wall 중앙값 21.1 ms·p99 108.8 ms, 주기 놓침 18.
- VRAM: 이 프로세스 약 470–490 MiB(nvidia-smi 차이), torch reserved 314 MiB, allocated 최대 212 MiB.
- 단계별 시간(같은 날, CUDA Graph, 경합 없는 첫 측정):
  - SDF 약 1.0 ms(eager 14 ms).
  - 차량 없는 풀이 6.1 ms.
  - 차량 32대를 합치지 않은 풀이 28 ms.
  - 갈래 1개와 9개는 차이가 없었습니다(27.7 대 28.1 ms).
- 같은 경합 아래 차량 항을 `torch.compile`로 합치면 72 ms가 16 ms가 됐습니다. 경합 없는 합친 풀이 시간은 재지 않았습니다 △.

### 실제 planner의 MPPI로 재기(섀도)

위 `budget`은 합성 장면의 MPPI입니다. `shadow-budget`(`shadow_budget.py`)은 게임 스택의 planner가 띄운 진짜 MPPI 자식(`apps/sim/python/traj_policy.py mppi`, 도로 장면 10 Hz)을 그대로 잽니다.
- ON 단계: planner가 장면을 보내고 자식이 풉니다.
- OFF 단계: planner의 `mppi_pause`를 켜서 장면을 보내지 않습니다. 자식은 CUDA 맥락과 메모리를 그대로 들고 쉬므로, `budget`의 OFF와 뜻이 같습니다.
- 풀이 시간은 `/ets2/planning/mppi` 답의 `solve_ms`(planner가 장면을 보낸 때부터 답을 받을 때까지)로 `budget.csv`의 `cycle` 행을 채웁니다. `late_ms`는 장면이 만들어진 뒤 보내기까지 기다린 시간입니다.
- `idle` 단계는 없습니다. 자식이 이미 CUDA를 열었으므로 VRAM `process`는 n/a로 나옵니다. WDDM에서는 `nvidia-smi --query-compute-apps`도 프로세스 메모리를 `[N/A]`로 냅니다 ✔. planner가 끝날 때 자식을 바로 끝내므로(TerminateProcess) 자식의 종료 요약(CUDA 메모리 최대치)도 남지 않습니다. 이 프로세스 몫은 `budget`(합성) 결과로 봅니다.
- 결과 폴더는 `runs\mppi_budget\<날짜-시각>-shadow\`이고, `budget-report`가 그대로 읽습니다.

**게임 세션 순서**
1. `bridge/config/launcher.local.json`에 `"mppi": "shadow"`를 넣고 런처를 띄웁니다. 런처 로그의 스위치 줄에 "MPPI 기록만"이 보이고, planner 로그에 `MPPI child started (shadow)`가 찍힙니다.
2. 평소처럼 달립니다. planner 로그에 `MPPI waits: ...`가 남아 있으면 장면이 아직 안 나가는 것입니다(축 설정·바퀴 상태를 기다림).
3. 다른 PowerShell 창의 apps/learn에서 `.venv-cuda\Scripts\python -m mppi shadow-budget`을 실행하고 게임 창으로 돌아가 7–8분 달립니다(`off-1`, `on-1`, … `on-3`, 각 60 s). 끝나면 요약이 나오고, 도구가 `mppi_pause`를 다시 끕니다.
4. 다시 보려면 `.venv-cuda\Scripts\python -m mppi budget-report runs\mppi_budget\<폴더>`.

- 런처의 녹화를 켜 두면 `/ets2/planning/mppi`(답, `solve_ms`, `latency_ms`, 가지)도 bag에 남습니다.
- 자식의 표준 오류와 풀이마다의 기록(`mppi-<시각>.jsonl.gz`)은 `bridge/recordings/logs/mppi/`에 쌓입니다.

**답의 나이**(✔, 2026-12-09, `apps/replay/replay.py --mppi shadow`로 12-08 13:28 녹화의 +600–900 s를 재생, 같은 GPU에서 sim_city 4개가 돌던 때):
- 답 2,818개(약 9.4 Hz). 자식의 풀이 p50 44 / p99 64 ms.
- 받는 쪽에서 도착 때 나이(장면 시각부터): p50 47 / p90 59 / p99 75 ms.
- 다음 답이 오기 직전의 나이(drive_speed가 `mppi_max_age_s`와 비교하는 값의 최대): p50 147 / p90 159 / p99 175 ms.
- 300 ms를 넘은 것은 한 번의 멈춤(6개 답, 최대 774 ms)뿐입니다. 그 답들의 풀이는 44–85 ms로 정상이었고, 재생 프로세스가 입력을 늦게 낸 때(`late.jsonl`)였습니다.
- 첫 답은 자식 시작부터 14.5 s(가져오기, CUDA, warm-up 포함, 경합 있음)였습니다.

## 결과 (2026-12-08, 게임 켜짐, CPU 4스레드 낮은 우선순위)

| 게이트 | 결과 |
|---|---|
| 1. C++ `rig_step`과 30 m | 16 실행(올림·내림 × 트레일러 있음·없음 × 조향 4종, 후진·전후진 섞임 포함): float64는 같음(차 ≤ 4e-15), float32는 0.09 mm·0.0008° 이하 ✔ |
| 2. 기록 히치 재생 | 12-08 14:00:24.5–33.3 후진, 내림 모형: 끝 히치 53.0° 대 기록 50.1°(차 2.97°, C++ 시험과 같은 값). 14:00 창 넷의 최대 오차 1.5–3.1°(올림 모형은 6.4–26.8°) ✔ |
| 3. GPU 2,048개 ≤ 5 ms | 아직 안 잼(게임 켜짐). `time_gpu.py` 준비 △ |
| 4. 합성 검문소 4.0 m 부스, 최소 여유 ≥ 0.52 m | 2,048개: 올림 5/5, 내림 2/2 통과, 최소 여유 0.654–0.693 m, 부스 안 횡오차 ≤ 0.031 m, 약 27.5 s ✔ |
| 5. 녹화 격자 | 녹화 없음(아래) |
| 6. CPU 256개 | 올림 10/10 통과(여유 0.415–0.664 m, 0.52 이상 8/10), 내림 4/5 통과(1회는 부스 앞에서 멈춤, 0.52 이상 3/5). 반복당 약 27 ms(2,048개는 약 176 ms) ✔ |

- 격자가 보는 왼쪽 부스 폭은 3.35 m(3.80–7.15 m)입니다. 세계 축 0.25 m 칸이 119° 차로에서 섬을 넓히기 때문이고, `zone_planner_test`의 근거리 격자 하한 3.32 m와 맞습니다 ✔.
- SDF(340 × 509 칸, 6 m에서 자름)는 CPU에서 약 12–15 ms입니다(같은 장면의 C++ 세계 만들기 43–51 ms) ✔.
- 시간은 게임이 켜진 상태의 CPU 4스레드, 낮은 우선순위에서 잰 값입니다. 제어 주기 0.1 s 안에 드는 것은 256개뿐입니다.

## 녹화 격자(게이트 5)는 아직 없음

- 13:28 녹화는 톨게이트를 지나지 않고, 근거리 격자도 녹화되지 않았습니다(`zone_detour` 꺼짐). 그래서 이 시험판에는 녹화 장면이 없습니다.
- 만들려면 C++ 쪽 일이 듭니다.
  - MCAP에서 라이다 거리 영상, 자차 자세, GT 차량을 읽는 프로그램(ROS 없이 `occupancy_node`의 거리 영상 → 점 변환을 그대로 써야 함).
  - 프레임마다 `perception::analyze`(`near_cell` 0.25)로 근거리 격자를 만들고 `LocalObstacleMap`에 쌓아 0.25 m 격자를 파일(예: npz)로 내기.
  - 그 격자를 `scene.Scene`의 `occupancy`로 읽고, 기준선(차로 중심 또는 부스 중심)과 시작 자세를 녹화에서 가져오기.
- 장면은 야드(14:00)와 도로 몇 곳입니다. 접촉 판정에는 장애물 다각형이 없으므로 격자 칸 자체(0.25 m 정사각형)와의 거리로 바꿔야 합니다.

## 모형과 비용의 정의

- 입력: 앞바퀴 각 변화율(±0.58 rad/s, 실측 0.83 unit/s × 0.698)과 속도(0–3 m/s, 기준 2 m/s). 후보마다 변화율 잡음은 단계마다 독립, 속도 잡음은 가속도 1 m/s² 랜덤워크입니다. 속도 잡음을 단계마다 독립으로 두면 가속 비용이 잡음만 반영하고, 0에서 잘린 후보(정지)가 더 매끄러워 싸 보이는 쪽으로 쏠려 멈춰 버렸습니다 ✔.
- 롤아웃은 `rig_step`(d = +1)과 수학적으로 같고, 시험이 float64에서 1e-9 안으로 같음을 봅니다 ✔. 후진은 다루지 않습니다.
- 기준선: 차로(0 m)에서 부스 중심(+5.5 m)으로 s 520–540에서 smoothstep으로 옮겨 갑니다. P와 트레일러 축의 횡오차를 각각 씁니다. 부스 선택은 이 시험판 밖(장면이 줌)입니다.
- 침범: 원 반지름보다 SDF가 작으면 단계마다 큰 값. 여유: (SDF − 차체 반폭)이 0.5 m보다 작으면 거리당 제곱 비용. 진행: 차로 방향 이동 거리당 보상.
- 판정은 SDF·원과 따로 계산합니다: 트랙터·트레일러 사각형과 장애물 사각형 사이의 다각형 거리(`scene.clearance`), 부스 구간(s 561–574)의 base_link 횡위치 5.5 ± 0.725 m.

## 도로 일반 MPPI (`road.py`, `planner.py`)

sim_city의 장면(C7 v2) 하나마다 8 s 궤적 하나와 레버를 답합니다. 상위 층(planner)은 경로, 신호·정지선, 우선·양보, 정지 표지·차단기만 장면의 `stop`과 `lights`로 넘기고, 옆 위치·속도·차로 선택은 MPPI가 정합니다. 깜빡이(레버)는 고른 분기를 따릅니다.

- **롤아웃**: 입력은 앞바퀴 각 변화율과 가속 요청(0.1 s × 80). 조향은 0.1 s 지연 뒤 실측 한계(0.83 unit/s × 0.707 rad)로 적분, 가속은 0.4 s 1차 지연, 속도는 0 아래로 가지 않습니다(닫힌 식). 트레일러 히치는 단계마다 적분합니다. CUDA에서는 CUDA Graph로 잡습니다.
- **세계**(`road.py`): 경로 선을 1 m마다 다시 뽑아 (s, d) 격자(1 m, 양선형 조회)를 만들고, 정거장마다 차로 폭, 같은 방향 옆 차로 중심, 회랑 가장자리(교차로 안 3 m 더), 기준 속도(설정·제한·곡선 1.5 m/s²·1.0 m/s² 앞 감속)를 둡니다. 물체는 차로 중심선 가설(`traj/scorer.py`)로 8 s를 예측해, 정확 시각 격자와 교차 가설의 여유 격자(1 s + 0.2 s·t, 최대 3 s)에 그립니다. 같은 방향 가설은 경로 좌표의 차간(3 m + 1.2 s)·뒤 간격(2 m + 0.6 s) 비용에 씁니다. 정지선은 계획기의 정지, 신호 창(적·황), 경로 끝입니다(앞 범퍼 기준).
- **비용**: 목표 횡오차·방향, 트레일러 축 횡오차, 회랑 밖(트랙터 원 6개·트레일러 원 10개), 속도, 횡가속(1.8 m/s² 넘는 부분), 가속·저크·조향 변화율, 히치 한도, 물체(정확 3000, 여유 150), 차간·뒤 간격, 정지선 넘음(5000 + 넘은 거리), 황색, 끝 조건(8 s 끝에서 남은 거리로 서는 데 2.0 m/s²보다 센 감속이 들면 비용), 차로 변경·경로 필요 쪽.
  - 속도 기준(단계 t): min(정거장 기준 속도, 분기 목표까지 sqrt(2 × 1.5 × 남은 거리), 지금 속도 + 1.0 m/s² × t). 마지막 항이 없으면 느린 구간(교차로 회전) 바로 뒤에 빠른 구간이 올 때 "느린 구간에 서 있기"가 "빠른 구간에 덜 빠르게 들어가기"보다 싸서, 트럭이 회전 끝에서 서 버렸습니다 ✔(sd-dijon 485 m).
  - 서기·양보 분기는 목표(앞 범퍼)를 넘으면 단계마다 50 × 넘은 거리²입니다.
  - 뒤차 가설은 정확·여유 격자와 차간 비용, 양보 분기의 교차 가설에서 뺍니다. 뒤차는 트럭을 보고 섭니다. 뒤차: 지금 같은 방향이고 트럭 축보다 뒤인 가설, 또는 트럭 차로(경로 선 ± 차로 폭 절반)에 처음 들어오는 때에 축보다 뒤이고 같은 방향인 가설(뒤에서 합류하는 차). 빼지 않으면 목적지·적색에서 서는 표본이 뒤차에 받히는 것으로 계산돼 서기 분기가 지고 목적지·정지선을 지나쳤습니다 ✔(drive5-city, drive4-rb, de-city, de-start). 뒤 간격 비용은 옆 분기(차로 변경) 표본에만 붙습니다.
  - 정지선은 앞 범퍼가 선을 넘는 때로 셉니다(허용 0, sim_city의 적색 통과 판정과 같음). 0.5 m 허용이 있을 때는 가기 분기가 적색 선 0.5 m 너머까지 기어 나가 sim의 적색 통과가 났습니다 ✔(de-start 65.7 s).
  - 적색 창은 끝난 뒤 1 s(`red_after_s`)까지 적색으로 셉니다. 적색이 끝나는 순간에 맞춰 출발한 표본이 적색 끝 직전에 앞 범퍼를 선 너머로 내밀었습니다 ✔(drive5-city 120 s).
- **분기**: 옆 {차로, 왼쪽, 오른쪽} × 앞뒤 {가기, 양보, 서기}. 옆 차로가 없으면 그 분기는 없습니다.
  - 서기: 앞 8 s 안에 적·황 창이 시작되는 신호, 계획기가 서는 선, 경로 끝 중 가장 가까운 것의 2 m(`stop_margin_m`, 스택의 서는 여유와 같음) 앞에 앞 범퍼를 세웁니다. 녹색이 곧 황색이 되는 신호에도 서기 분기가 생깁니다.
  - 양보: 교차로 충돌점 3 m 앞. 교차 가설 중 하나가 8 s 안에 그 점의 6 m 안에 들어올 때만 생깁니다.
  - 서기·양보 목표가 이미 앞 범퍼보다 뒤면 목표는 앞 범퍼(지금 서기)입니다. 그러지 않으면 목표를 조금 지나친 트럭에서 서기 분기의 모든 표본이 넘은 비용을 내, 비용이 없는 가기 분기가 이겨 적색 선으로 기어 나갔습니다 ✔(de-start 61 s).
- **씨앗 공급자**(Biased-MPPI의 제안 분포 섞기): `SeedProvider` 목록이 분기별 입력열 후보와 이름표를 냅니다. `NominalProvider`(분기마다 지난 가중 평균을 지금으로 민 것, 1 s 안), `GeometricProvider`(분기마다 pure pursuit + 속도 씨앗)가 기본이고, 각각 최소 몫 0.25입니다. 속도 씨앗은 IDM의 자유 도로 항(정지에서도 1.0 m/s²로 출발)이고, 목표가 있는 분기는 sqrt(2 × 1.5 × 남은 거리)보다 빠르지 않게(넘는 만큼 × 1.5 /s로 감속), 목표 0.3 m 안에서는 1.5 m/s²로 섭니다. `allocate`가 무게로 나누고 최소 몫을 지키며 정수는 큰 나머지 순으로 나눕니다. 학습 공급자는 `providers=[...]`에 더하기만 하면 됩니다.
- **분기 선택**: 가장 싼 표본의 분기. 지난 분기가 max(30, 0.1 × 그 비용)보다 덜 비싸면 유지하고, 옆 바꿈 뒤 2 s 안의 또 다른 옆 바꿈은 지난 분기가 선을 넘지 않는 한(비용 < 5000) 막습니다. 지난 분기는 30 m 앞 세계 좌표 점(1.5 m 안)과 앞뒤 종류로 다시 찾습니다(차선 변경이 시작되면 경로 선이 목표 차로로 옮겨 가므로).
- **답**: 이긴 분기의 softmax 가중 평균 궤적(0.2 s마다)과 레버. 맨 앞에 트럭 뒤 한 점과 시작점을 붙입니다. 하네스 추종기는 구동축의 방향 기준을 이 점들에서 잡습니다.
  - `controls`: 같은 가중 평균의 제어. `steer`는 0, 0.1, …, 8 s의 앞바퀴 각 ÷ 0.707(applied 단위, 81개), `accel`은 단계별 가속 요청(80개). `sim_city --direct-control`이 이것을 조향 루프와 플랜트에 그대로 넣습니다(apps/sim/README.md "통합 MPPI 2회차").
- 기록(`mppi.jsonl.gz`)에는 고른 분기, 분기별 최저 비용과 그 표본의 항(`branch_terms`), 분기 목표(앞 범퍼에서), 정지선(종류, 거리, 서는 중인지, 창 2개), 교차 가설 수, 속도, 경로 선에서의 옆 위치가 들어갑니다. `closed_loop_failures.py events`가 이것으로 원인을 나눕니다.
- `Config.stitch_m`(> 0)이면 지난 답이 1 s 안이고 트럭이 그만큼 가까울 때 지난 답의 지금 상태에서 시작합니다. 기본 0(끔): 켜면 두 시험 실행 모두 더 일찍 띠를 벗어났습니다 ✔(아래).

### 근거리 격자(`near`): 정적 장애물

톨 부스·검문소·저속 구역의 정적 장애물(섬, 차단된 부스, 연석)을 MPPI가 직접 피하게 합니다. 장면에 `near`가 없으면 아무것도 바뀌지 않습니다.

**장면 계약**(`near.py`, 장면의 자차 좌표계: 구동축 원점, x 앞, y 왼쪽)

```json
"near": {"cell": 0.25, "x": <x0>, "y": <y0>, "yaw": <rad>, "nx": <W>, "ny": <H>, "bits": "<base64>"}
```

- 칸 (i, j)는 (x, y) + R(yaw)((i + 0.5)·cell, (j + 0.5)·cell)을 중심으로 하는 cell 크기 정사각형입니다. `perception/local_map.hpp`의 `GridFrame`과 같은 정의입니다.
- `bits`: 칸 j·nx + i의 비트, 바이트마다 최상위 비트부터(`np.packbits`), 1 = 장애물(`LocalObstacleMap::obstacle`, 증거 ≥ `obstacle_at`), 0 = 비었거나 모름. 길이는 ceil(nx·ny / 8)바이트 이상. 모자라거나 필드가 빠지면 격자가 없는 것으로 봅니다.
- 격자 밖은 모르는 곳으로 보고 비용을 매기지 않습니다.
- **C++가 낼 모양**(`near.from_world`가 같은 일을 합니다): `LocalObstacleMap`의 세계 축 칸(키 floor(x/0.25), floor(y/0.25)) 중 자차 좌표 사각형 x −15…50 m, y −20…20 m에 걸치는 칸을 둘러싸는 세계 축 블록 그대로 냅니다. yaw = −(자차 yaw), (x, y) = 블록 모서리 (i0·0.25, j0·0.25)의 자차 좌표입니다. 칸을 다시 뽑지 않으므로 칸이 두 번 양자화되지 않습니다. 블록은 어느 방향에서도 한 변 320칸(80 m) 안입니다(최대 약 298칸).
- **인코딩 선택**(합성 톨 검문소의 창 5곳, 267 × 306칸, 장애물 2,540–6,354칸) ✔:

| 인코딩 | JSON 크기 | gzip | Python 해독(json 읽기 포함) |
|---|---|---|---|
| base64 비트맵 | 13.7 KB(크기만으로 정해짐) | 0.43–0.79 KB | 0.14–0.15 ms |
| 행별 구간 `[j, i0, i1]` | 5.2–10.8 KB(장애물 모양 따라 늘어남) | 1.7–3.3 KB | 0.53–1.08 ms |

  비트맵을 씁니다. 크기가 장애물 모양에 상관없이 정해지고, 해독이 4–7배 빠르며, 기록(`*.jsonl.gz`)에서는 더 작습니다. 라이다 격자는 합성 장면보다 조각이 많아 구간 수가 더 늘어납니다.

**비용**
- 비트를 GPU에 올려(바이트 그대로) 풀고 거리장을 만듭니다(`sdf.py`의 행·열 방식, 6 m에서 자름, 장애물 칸 안은 음수). 컴파일 경로에서는 320 × 320 고정 버퍼에 넣고 `torch.compile`한 함수 하나로 만들며, 실제 nx·ny는 조회 쪽에 넘깁니다. 그래서 장면마다 다시 컴파일하지 않습니다.
- 롤아웃 자세는 이미 장면 시각의 자차 좌표계에 있습니다. 조회는 원 중심을 격자 좌표((x, y)에서 −yaw 회전)로 옮겨 칸 중심 사이를 양선형으로 읽고, 격자 밖은 6 m(비용 없음)로 봅니다. eager와 컴파일 경로가 같은 조회 함수(`near.lookup`)를 씁니다.
- 원은 기존 회랑 원(트랙터 6개, 트레일러 10개)입니다. 단계마다: 어느 원이든 장애물에 닿으면 3000(`w_near_hit`, 물체 정확 칸과 같은 크기), 원들이 들어간 깊이 합 1 m당 30000, 원마다 여유(거리장 − 반지름)가 0.3 m보다 작은 만큼의 제곱 × 100. 분기 기록(`branch_terms`)과 `terms`에 `near` 항으로 나옵니다.
- `near`가 없으면 항도 계산도 없고, 컴파일 경로는 그 전과 같은 그래프를 씁니다.

**막힌 횡 목표의 우회선**(`near.detour_target`, `RoadMppi.near_grid`)
- 규칙: 격자가 분기의 횡 목표선을 막으면(목표선 위 거리장 < 가장 넓은 차체 반폭 + 0.25 m), 경로 선에서 −12…12 m를 0.25 m 간격으로 본 평행선 중 막힌 구간(첫 막힌 곳 10 m 앞부터 마지막 막힌 곳 뒤 차체 뒤끝 + 2 m까지) 내내 비어 있는 선들의 묶음 중 목표에 가장 가까운 묶음, 그 안에서 거리장 최솟값이 가장 큰 선으로 목표를 옮깁니다. 첫 막힌 곳 10 m 앞까지 30 m에 걸쳐 옮겨 가고, 지난 뒤 30 m에 걸쳐 돌아옵니다. 회랑 가장자리는 옮긴 목표 ± 차로 폭 절반을 품도록 넓힙니다. 기록의 `detour`에 분기별 옮긴 선이 남습니다.
- 이유(✔, 아래 닫힌 고리에서 규칙을 끄고 확인): 경로 선이 막힌 부스를 지나면 비용만으로는 열린 부스로 가지 않습니다.
  - 회랑 가장자리(차로 하나면 ±1.75–2 m) 밖 5.5 m는 원마다 단계마다 300 × 넘은 거리²라 수십만이 되고, 횡 목표 비용(2 × 5.5² × 단계)도 붙습니다. 반면 막힌 부스 앞에서 서는 표본은 속도 비용 수백뿐이라, 서는 쪽이 이깁니다.
  - 조향 잡음(0.02 rad/s)으로는 8 s 안에 옆으로 1 m도 거의 못 가서, 열린 부스를 지나는 표본이 생기지도 않습니다.
  - 그래서 격자가 보이는 곳에서는 목표선과 회랑을 격자에 맞춰 옮기고, 그 선을 따라가는 씨앗(기하 공급자)과 비용이 부스 안 위치를 정합니다. 접촉과 여유는 거리장 비용이 판정합니다.
- 한계: 빈 선이 여럿이면 가장 가까운 묶음을 고릅니다(비용으로 견주지 않음). 차선 데이터에 부스마다 차로가 있으면 옆 분기가 그 차로를 목표로 하므로 비용이 고릅니다.

**합성 톨 검문소 닫힌 고리**(`road_toll.py`, `python -m mppi road-toll`)
- 장면: `scene.py`의 검문소(119°, 4.0 m 왼쪽 부스, 가운데 부스 막힘, 오른쪽 부스에 트럭). 매 주기 그 시각 자차 좌표계로 경로(뒤 20 m–앞 120 m), 부스 폭(4.0 m)의 차로 하나, `near`(세계 축 0.25 m 격자에서 `from_world`로 자름)를 만듭니다. 설정 속도 5 m/s, s 480에서 5 m/s로 출발.
  - `open`: 경로 선이 s 505–545에서 왼쪽 부스 중심(+5.5 m)으로 옮겨 갑니다. `blocked`: 경로 선이 막힌 가운데 부스를 곧게 지납니다.
- 플랜트: 롤아웃 모형(0.02 s 부분 단계). 조향 변화율은 지난 답의 둘째 단계 값(한 단계 지연), 가속 요청은 이번 답의 첫 단계 값.
- 판정은 격자를 쓰지 않습니다: 트랙터·트레일러 사각형(각 변을 planner 차체와 `rig.py` 차체 중 큰 쪽으로)과 상자 사이의 다각형 거리(`scene.clearance`), 부스 안(s 561–574) 구동축 횡오차 ≤ 0.725 m, 트레일러 뒤끝이 s 577을 지남, 최소 여유 ≥ 0.52 m(게이트 4와 같음).
- 결과(✔, 2026-12-09, CUDA 2,048개, 시드 0–4, 20/20 통과):

| 경로 | 트레일러 | 최소 여유(m) | 부스 안 횡오차 최대(m) | 우회선 |
|---|---|---|---|---|
| open | 있음 | 0.656–0.660 | 0.021–0.027 | 없음 |
| open | 없음 | 0.726–0.733 | 0.007–0.018 | 없음 |
| blocked | 있음 | 0.543–0.556 | 0.068–0.077 | +5.5 m |
| blocked | 없음 | 0.585–0.604 | 0.047–0.061 | +5.5 m(시드 0·3은 지난 뒤 잠깐 −0.25 m도) |

  - 우회 규칙을 끄면(`blocked`, 시드 0) 트럭은 가장 가까운 상자에서 3.9–4.1 m 떨어진 채 부스 앞에 서서 30 s 동안 지나지 못했습니다(트레일러 있음·없음 둘 다, 접촉 없음).
  - 처음 장면(차로 3.5 m, 경로가 s 520–540의 20 m에 5.5 m 옮겨 감)에서는 트레일러 있는 두 경우가 곡선 앞에서 섰습니다. 격자 없이도 같았습니다: 트레일러가 안쪽으로 파고들어 3.5 m 회랑을 벗어나는 비용 때문입니다. 장면을 부스 폭 차로와 40 m 이동으로 바꾸고, 우회선의 옮겨 가는 길이를 30 m로 늘린 뒤 위 결과가 나왔습니다.

**`near`가 없을 때**(✔, 녹화 장면 480개, `speed replay` 고치기 전 커밋 09d494b와 비교): 컴파일 경로와 `compiled=0` 모두 답·해시·갈래·레버 480/480이 비트까지 같습니다(조향·가속 차 0). 격자가 없으면 near 계산을 부르지 않고, 컴파일 경로는 같은 그래프를 캐시에서 씁니다.

**시간과 메모리**(2026-12-09, 2,048 표본, 톨 장면 s 545 한 장면을 60번 풀고 앞 5번을 뺀 p50, warm-up 뒤). 시드 12–15 배치(sim_city와 MPPI 자식)가 같은 GPU에서 돌던 때라 **경합 있는 값**입니다. 경합 없는 값은 재지 않았습니다 △.

| | 격자 없음 total | 격자 있음 total | 그중 `near` 구간 | rollout_cost 차 |
|---|---|---|---|---|
| 트레일러 있음 | 25.5 ms | 29.1 ms | 2.6 ms | +1.4 ms |
| 트레일러 없음 | 22.7 ms | 26.4 ms | 2.5 ms | +0.9 ms |

- `near` 구간(분기 뒤, 씨앗 전): 비트 올리기·풀기 0.37–0.45 ms, 거리장(컴파일, 320 × 320 고정 버퍼) 0.07–0.24 ms, 우회선 조회(정거장 512 × 선 100개를 컴파일한 한 번의 호출)와 CPU 전송 한 번. 처음에는 조회를 eager로 해서 이 구간이 6–7 ms였습니다.
- 컴파일 경로는 버퍼가 고정이라 격자 크기와 시간이 상관없습니다. eager 거리장(CPU·큰 격자용)은 128²–320²에서 모두 14–16 ms(커널 실행 수로 정해짐)이고, eager 비용 조회(2,048 × 80 × 16원)는 6.5–14 ms입니다.
- torch 메모리: 풀이 중 최대 할당 증가가 격자 없을 때보다 0.4 MiB 큽니다(거리장 버퍼 320² float가 0.4 MiB).

**게임 스택 C++ 연결에 남은 것**
- drive_speed(또는 planner)가 `LocalObstacleMap`에서 위 창의 세계 축 블록을 비트맵으로 만들어 `mppi_scene.hpp`의 장면에 `near`로 넣기. `LocalObstacleMap`은 칸을 해시로만 들고 있으므로 블록의 칸마다 `obstacle(x, y, t)`를 묻거나 `obstacles()`를 블록에 찍는 함수가 필요합니다.
- 언제 넣을지: 저속 구역(`zone_detour`의 `LowSpeedZone::inside`)이나 근거리 격자를 구독할 때만. 일반 도로에서 넣으면 칠한 차선 가장자리처럼 라이다에 안 보이는 경계 대신 격자가 우회선을 정할 수 있습니다.
- 녹화 근거리 격자(게이트 5)로 같은 닫힌 고리를 다시 보기: 지금 결과는 합성 상자뿐입니다.

### 명령

```powershell
# apps/learn에서
.venv-cuda\Scripts\python -m unittest -v mppi.test_road          # 약 2초
$env:ETS2_SLOW_TESTS=1; .venv-cuda\Scripts\python -m unittest mppi.test_road   # 같은 비용 시험을 컴파일 경로로도(CUDA, 첫 컴파일 약 40 s)
.venv-cuda\Scripts\python -m unittest -v mppi.test_near          # 근거리 격자, 1초 안
$env:ETS2_SLOW_TESTS=1; .venv-cuda\Scripts\python -m unittest mppi.test_near   # 컴파일 경로의 near 항과 톨 닫힌 고리 4개(CUDA)
.venv-cuda\Scripts\python -m mppi road-toll --seeds 0 1 2 3 4         # 경로 open·blocked × 트레일러 있음·없음, 한 번에 약 20–25 s
# 닫힌 고리(저장소 루트): apps/sim/README.md "통합 MPPI v1"
```

### 풀이 속도 (`fused.py`, `speed.py`)

- **컴파일 경로**(`Config.compiled=1`, CUDA일 때 기본): 선 비용까지 포함한 단계 비용 전체가 `fused.step_costs` 하나의 `torch.compile` 함수입니다. 장면마다 크기가 달라 다시 컴파일하지 않도록 모양을 고정합니다.
  - (s, d) 격자는 512 × 512 버퍼에 넣고 실제 크기를 함께 넘깁니다. 조회는 실제 경계에서 자릅니다(`grid_sample`의 border와 같음).
  - 정거장 512개, 분기 9개, 같은 방향 가설 64개, 정지선 8개 × 창 4개까지 채웁니다. 빈 시간 격자는 81장의 0으로 바꿉니다.
  - 이를 넘는 장면, CPU, `--set compiled=0`은 그 전의 eager 경로로 풉니다. eager 경로의 세계와 비용은 이 작업 시작 커밋과 비트까지 같습니다 ✔(녹화 장면 480개, 후처리를 바꾸기 전 커밋 ed97329에서 답·해시 480/480). 아래 후처리는 두 경로 모두 덧셈 순서가 달라졌습니다.
  - 경로 (s, d) 격자의 가장 가까운 선분 찾기도 16,384칸씩 컴파일한 커널 하나입니다(선분 512개까지).
- **컴파일 캐시**: `fused.py`가 가져올 때 `TORCHINDUCTOR_CACHE_DIR`을 `apps/learn/runs/torch_cache`(Git 제외)로 둡니다. Triton 캐시는 그 아래 `triton/`에 생깁니다. 환경 변수가 이미 있으면 그 폴더를 씁니다. 게임 스택의 자식과 sim_city의 자식, `python -m mppi warm`은 같은 트리의 `apps/learn`을 가져오므로 같은 캐시를 씁니다.
- **warm-up**: 자식(`traj_policy.py mppi`)은 첫 실제 장면 전에 `RoadMppi.warm()`으로 합성 장면 6개(트레일러 있음·없음 × 빈 길·앞차와 교차 차와 신호가 있는 길·근거리 격자에 막힌 길)를 풉니다. 컴파일과 CUDA Graph 캡처가 그때 끝납니다. 난수 상태, 트럭 모형, 기억은 되돌리므로 그 뒤의 답은 warm-up이 없을 때와 비트까지 같습니다 ✔(녹화 장면 480개). 롤아웃 CUDA Graph는 (모형, 트레일러, 모양)마다 따로 두어(최근 4개), 트레일러를 달거나 떼도 다시 잡지 않습니다.
- **첫 답**(✔, 2026-12-09):
  - 빈 캐시: `python -m mppi warm` 180 s(다른 sim 작업과 GPU를 나눔).
  - 채운 캐시: 새 프로세스에서 시작(가져오기·CUDA) 2.9–3.0 s, warm-up 5.7–6.1 s.
  - warm-up 뒤 첫 실제 장면: 프로세스의 첫 planner 73–126 ms, 그 뒤 planner들 26–39 ms(경합 없음).
  - 게임 세션 전에 한 번 `.venv-cuda\Scripts\python -m mppi warm`(apps/learn에서, 게임이 꺼졌을 때)을 돌려 캐시를 채웁니다. torch나 `fused.py`가 바뀌면 다시 돌립니다.
- **C++ 준비**(`native.py`, `Config.native=1`이 기본): 장면 준비의 numpy 계산을 C++ `mppi_world.dll`이 합니다.
  - 옮긴 것: 경로 좌표계의 정거장(경로 선 정리, 구동축 투영, 1 m마다 다시 뽑기), 차로 조각과 뒤 차로, 차로 점(1 m마다), 물체 가설(`traj/scorer.py`의 차로 맞추기·갈림·등가속 이동), 정거장별 차로·회랑·기준 속도(`Stations.build`), 분기별 추종 씨앗(`tracker_seed`).
  - torch에 남긴 것: (s, d) 격자 만들기와 조회, 시간 격자, 비용, 후처리.
  - 계산 코드는 ROS 없는 헤더 `ros2/src/ets2_autonomy/src/planning/mppi_world.hpp`이고, C ABI는 `apps/sim/src/mppi_world_capi.cpp`입니다. numpy와 같은 연산 순서로 계산하고, 동적 C 런타임(numpy와 같은 `pow`)을 씁니다. 그래서 녹화 장면 480개에서 조각마다 numpy와 비트까지 같고, 답·해시도 480/480 같습니다 ✔(아래).
  - 장면 JSON은 다시 파싱하지 않고 배열로 넘깁니다. `json.dumps`만 0.74 ms(19 KB)였고, 차로 점을 한 배열로 펴는 것은 0.19 ms였습니다 ✔.
  - DLL 위치: 그 트리의 `apps/sim/build/mppi_world.dll`(sim_city.exe 옆). 다른 파일은 `MPPI_WORLD_DLL`로 줍니다. 찾지 못하면 자식 표준 오류에 `mppi: no ...; the scene preparation runs in numpy` 한 줄을 남기고 numpy로 풉니다. `--set native=0`이면 numpy로 풉니다(비교 기준).
  - 빌드(저장소 루트, 처음 한 번 configure한 뒤): `pixi run cmake --build apps/sim/build --target mppi_world`. 헤더를 고치면 다시 빌드합니다.
- **올리기**: CPU→GPU 올리기(`road.to_device`)는 고정(pinned) 메모리를 거쳐 기다리지 않고 보냅니다. 페이지 메모리에서 `torch.as_tensor(..., device=cuda)`로 올리면 CPU가 앞서 큐에 넣은 GPU 일이 끝날 때까지 기다렸습니다. 잡음에서 씨앗 표본을 지우는 것도 불 색인(`nonzero`로 동기화) 대신 `masked_fill_`입니다. 값은 같습니다.
- **후처리**: 갈래마다 표본을 한 줄로 채운 표(빈칸은 색인 −1)에서 정렬, 10번째로 싼 값까지의 퍼짐, softmax, 그리고 bmm 한 번으로 모든 갈래의 평균 입력·자세·속도·앞바퀴 각·비용 항을 냅니다. GPU→CPU 전송은 풀이마다 두 번입니다(세계의 경로 조회 한 번, 후처리 한 번). 세계의 조회 전송이 CPU가 GPU를 기다리는 유일한 곳입니다.
- **구간 시간**(`planner.SectionClock`): 구간(`world`, `seed`, `rollout_cost`, `post`)은 CPU가 일을 다 내보내고 GPU가 그 일을 마친 때 끝납니다. 구간 끝마다 CUDA event를 남기고, 답을 CPU로 옮긴 뒤(원래 있던 동기화) 읽으므로 동기화를 더하지 않습니다. `<구간>_cpu`는 CPU가 그 구간에 쓴 시간입니다. `speed replay --sync`는 구간 끝마다 동기화해 같은 값을 따로 잽니다. 두 방법의 p50 차는 구간마다 0.3–1 ms였습니다 ✔.
- **시간과 메모리**(✔, 2026-12-09, 녹화 장면 480개 중 출처마다 첫 장면을 뺀 472개, 2,048 표본, warm-up 뒤):

| 구간(ms), 경합 없음 | C++ 준비 p50 / p95 / p99 | 그중 CPU p50 / p95 / p99 | numpy 준비(`native=0`) p50 / p95 / p99 | 그중 CPU p50 |
|---|---|---|---|---|
| world | 6.0 / 9.0 / 9.9 | 5.3 / 8.4 / 9.2 | 12.5 / 19.0 / 21.1 | 11.4 |
| seed | 0.0 / 0.2 / 0.3 | 0.2 / 0.3 / 0.4 | 5.2 / 7.7 / 8.5 | 5.5 |
| rollout_cost | 6.5 / 8.5 / 9.0 | 5.3 / 7.5 / 8.0 | 8.6 / 10.0 / 11.2 | 4.2 |
| post | 0.9 / 1.2 / 1.6 | — | 1.1 / 1.3 / 1.5 | — |
| total | 13.4 / 18.4 / 20.1 | — | 27.0 / 36.3 / 38.9 | — |

  - 2026-12-09 ✔, 다른 GPU 프로세스 없이 이 프로세스 하나(시작과 끝에 sim_city 0개). 이 작업 전 커밋(09d494b)은 같은 때 total 27.5 / 34.2 / 37.6, world_cpu 11.8, seed_cpu 5.5, rollout_cost_cpu 4.5였습니다.
  - torch reserved 526 MiB, nvidia-smi 장치 사용량은 시작 전보다 645 MiB 늘었습니다(CUDA 맥락 포함). C++ 준비로 바뀌지 않았습니다.
  - world_cpu 5.3 ms(p50)의 나눔(경합 없음, 함수마다 잰 값): 시간 격자 만들기 2.4(torch 연산 내보내기), (s, d) 격자 1.3(컴파일 커널 부르기와 그 준비), C++ 준비 0.5, 조회 0.4, 정거장 0.07, 조회 결과를 기다리는 전송 0.05(p95 0.1), 나머지 약 0.5. numpy였을 때 같은 일(차로 조각·점, 물체 가설, 정거장, 씨앗)은 경합 아래에서 약 17 ms였습니다.
  - 이제 CPU 몫의 대부분은 torch 연산을 GPU에 내보내는 시간입니다(시간 격자, (s, d) 격자, 롤아웃 CUDA Graph 다시 돌리기, 비용 컴파일 함수).
  - 경합 있음(sim_city 6–8개와 그 MPPI 자식이 같은 GPU, 사용률 약 40–90 %, C++ 준비): total p50 17.6–22.8 ms, world_cpu 7.5–9.2, rollout_cost_cpu 7.2–7.5, seed_cpu 0.4. 같은 배치 중 numpy 준비는 total p50 60.2 ms였습니다(world_cpu 22.6, seed_cpu 8.1). 경합의 세기가 때마다 달라 두 값은 대략으로만 견줍니다.
  - 이전 결과 파일: `apps/sim/out/s116-mppi-final/timing/`(`final-events`, `final-sync`, `contended4`).
- **확인 방법**: `speed replay`는 실행마다 새 planner로 장면을 순서대로 풉니다(자식과 같음). `compare`는 같은 답, 같은 해시(모든 갈래 평균 입력과 plan의 float32 값), 같은 갈래·레버의 수와 제어 차의 최대를 냅니다. 컴파일 경로는 덧셈 순서가 달라 비트까지 같지는 않습니다. 2026-12-09에 main ebc42e4(compiled=0, 속도 작업 전)를 기준으로 다시 잰 값 ✔:
  - 비트까지 같아야 하는 커밋(ed97329까지)의 compiled=0: 480/480 같음.
  - 지금의 compiled=0과 compiled=1: 갈래·레버 466/466 같음. 조향 차 최대 1.4e-4·3.6e-4(applied), 가속 차 최대 0.0054·0.012 m/s²(가장 큰 곳은 de-start 356–359의 서기 장면).
  - 나머지 14개는 drive3-city 446 이후입니다. 기준은 446–447에서 `road._densify` 오류로 빈 답을 냈고, 고친 뒤에는 답을 내므로 그 뒤 기억이 달라집니다.
  - 컴파일 경로의 차는 컴파일마다 다릅니다. 캐시를 새로 채운 컴파일과 이전 컴파일(s115 `s2-g`)은 66/466만 비트가 같았습니다. 같은 캐시로 두 번 풀면 466/466 같습니다.
  - C++ 준비(2026-12-09 ✔, 같은 컴파일 캐시): 녹화 장면 480개에서 `native=1`과 `native=0`은 compiled=1과 compiled=0 모두 답·해시·갈래·레버·분기 비용 480/480 같고 조향·가속 차는 0입니다. 이 작업 전 커밋(09d494b, numpy 준비)과 지금의 C++ 준비도 compiled=1에서 480/480 같습니다.

```powershell
# apps/learn에서. 장면 자르기(실행의 policy_scenes.jsonl.gz:<처음>:<개수>), 풀기, 비교
.venv-cuda\Scripts\python -m mppi.speed slice --out scenes.jsonl.gz --src <run>\policy_scenes.jsonl.gz:800:60 ...
.venv-cuda\Scripts\python -m mppi.speed replay --scenes scenes.jsonl.gz --out a.jsonl.gz --summary a.json [--set compiled=0] [--warm] [--sync]
.venv-cuda\Scripts\python -m mppi warm                                    # 게임 세션 전 컴파일 캐시 채우기
.venv-cuda\Scripts\python -m mppi.speed compare a.jsonl.gz b.jsonl.gz
```

시험(`test_road.py`): 여유 1/2/3/3 s, 직선·반지름 20 m 호의 (s, d), 옆 차로와 가장자리, 지연·변화율 한도·가속 지연·정지 고정, 시간 격자의 정확·여유 칸, 신호·경로 끝 정지선, 분기 유지, `allocate`(34/33/33, 25/25/50, 0/25/75), 더미 공급자의 표본 몫(200개에서 0/50/150, 다음 호출 50/50/100), 이어 붙이기, 양보 분기는 교차 가설이 있을 때만(목표 37.0), 황색·곧 황색인 신호의 서기 목표 43.2(녹색 20 s는 없음), 속도 씨앗(정지 출발 1.0, 서기 −3.38105, 목표 앞 −1.5), 답의 제어 길이(81/80)와 첫 조향 0.1, 속도 기준 경사(서 있기 521.64, 1 m/s² 가속 0), 뒤차·뒤에서 합류하는 차는 물체 비용 0·교차 차는 3000 이상, 적색 끝 뒤 1 s(22920과 0), 앞 범퍼 뒤 목표는 앞 범퍼(5.2), 직선 자유 주행·정지선 앞 서기.
C++ 준비(`Native`, DLL이 없으면 건너뜀): DLL 기본값이 Python 상수와 같음, 경로 정거장(−20–120 m 경로에서 181개, x −30–150, 경로 끝 120 m), 차로 점(3-4-5 차로의 0.6·0.8 m 간격, 2.5 m 차로의 끝점, 첫 점이 반복된 차로, 같은 두 점뿐인 차로는 없음), 차로 없는 등속 물체(0.5 s에 x 10, 8 s에 85, 기본 길이 4.6 m), 차로 위 2 m/s² 감속 물체(2 s에 x 21, 8 s에 30, 옆 0.5 m 유지), 옆 차로와 가장자리(3.5, 5.25, −1.75), 추종 씨앗 첫 단계(1.0, −3.38105, −1.5, 지연 단계의 조향 0). 기존 시험은 DLL이 있으면 C++ 경로로, `MPPI_WORLD_DLL`을 없는 파일로 두면 numpy 경로로 돕니다.

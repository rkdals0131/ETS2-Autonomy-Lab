# 저속 구역 우회 MPPI 시험판 (오프라인, PyTorch)

톨게이트·검문소·길 위 장애물을 피해 가는 `zone_detour`를 MPPI로 풀어 보는 오프라인 시험판입니다. GPU MPPI를 C++·런타임으로 옮길지 정하는 측정([docs/47](../../../docs/learning/47_gpu_resident_pipeline.md) 축 3의 게이트 1–6)을 위해 만들었습니다. 야드 주차·연결은 Hybrid A*에 그대로 둡니다.

표시: ✔는 이 폴더의 명령을 직접 돌려 확인한 것, △는 확인하지 않은 것입니다.

## 파일

| 파일 | 내용 |
|---|---|
| `rig.py` | `control/rig_model.hpp`의 `RigModel`(태그축 올림·내림)과 `rig_step`(중점법)을 배치 텐서로 옮긴 것, base_link·킹핀·트레일러 축 자세 |
| `sdf.py` | 0.25 m 점유 격자 → 거리장(행 방향 누적 최소·최대 + 열 방향 이동 최소, 6 m에서 자름), `grid_sample` 조회, 차체를 덮는 원(트랙터 10개, 트레일러 20개) |
| `scene.py` | 합성 톨 검문소(`zone_planner_test.cpp`의 섬 4개, 가운데 부스 막힘, 오른쪽 부스에 트럭, 4.0 m 왼쪽 부스, 차로 방향 119°)와 바깥 연석, 세계 축 0.25 m 격자, 격자를 쓰지 않는 사각형 거리 검사 |
| `mppi.py` | 롤아웃(조향각·요는 누적합, 히치만 단계 반복), 비용(침범, 여유, 기준선 횡·방향 오차, 조향 변화, 속도·가속, 진행, 히치 한도), MPPI 한 번, 닫힌 고리 주행 |
| `__main__.py` | `python -m mppi toll`: 닫힌 고리로 검문소를 지나고 통과 여부·최소 여유·반복당 ms를 출력 |
| `time_gpu.py` | 게임이 꺼진 뒤의 GPU 시간 측정(eager, CUDA Graph, `torch.compile(mode="reduce-overhead")`, 후보 2,048·4,096개)과 SDF 시간 |
| `gpu_guard.py` | `eurotrucks2.exe`가 돌면 GPU 일을 거부 |
| `tools/rig_ref.cpp` | C++ `rig_step` 기준값을 내는 작은 프로그램, 결과는 `fixtures/rig_ref.json` |
| `test_mppi.py` | 단위 시험 |

## 명령 (apps/learn에서)

```powershell
.venv-cuda\Scripts\python -m unittest -v mppi.test_mppi                 # 약 5초
$env:ETS2_SLOW_TESTS=1; .venv-cuda\Scripts\python -m unittest mppi.test_mppi   # 닫힌 고리 1회 추가(CPU, 256개, 약 10초)
.venv-cuda\Scripts\python -m mppi toll --samples 2048 --threads 4      # CPU, 약 45초
.venv-cuda\Scripts\python -m mppi toll --samples 256                   # CPU 기준(게이트 6)
.venv-cuda\Scripts\python -m mppi.time_gpu --json runs\mppi_time.json  # 게임이 꺼졌을 때만(게이트 3)
```

- C++ 기준값 다시 만들기(저장소 루트, `pixi run --manifest-path <본 트리>/pixi.toml` 안의 MSVC):
  `cl /nologo /std:c++20 /O2 /EHsc /utf-8 apps/learn/mppi/tools/rig_ref.cpp /Fe:rig_ref.exe`, `rig_ref.exe > apps/learn/mppi/fixtures/rig_ref.json`.
- `time_gpu.py`는 게임이 돌면 시작하지 않습니다. `--device cpu --samples 256 --iters 3 --modes eager`는 GPU를 쓰지 않으므로 게임 중에도 돕니다.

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

[문서](../README.md) › [학습과 시뮬레이터](README.md)

# 44. 의미 BEV 세계 모델 (계약 C10, 장면 표본 C7 v3)

> **2026-12-08 v2로 바뀜**: 픽셀 미래 점유 학습(3단계)을 접었습니다. 의미 BEV는 지금 시점의 정적 공간을, 동역학은 벡터·토큰을 맡습니다([46](46_learning_direction_v2.md)). C10 격자는 검증·시각화·라벨 대조 도구(`apps/learn/bev/grid.py`)로, C7 v3은 표본 형식으로 계속 씁니다.

## 결정과 구조 (2026-12-07 사용자)

- 사용자: "semantic occupancy map 자체를 판단 신경망 내부의 의사-세계모델처럼 쓰고자 한다". 학습 플래너([40](40_learned_planner_study.md) C단계)의 중간 표현을 의미 BEV 점유 격자로 두고, 계획 머리가 그 특징 위에서 궤적을 고릅니다. 인지로 옮기는 일은 뒤로 미루고([01](../base/01_requirements_and_decisions.md) G4) 처음 인코더는 GT에서 격자를 만듭니다. 마지막 규칙 확인(C5, C9)은 남깁니다.
- 인코더 A(GT 장면 → C10 래스터, 시뮬레이터·게임)와 인코더 B(LiDAR 점 → BEV, 게임만, A를 따라 하도록 증류)가 같은 BEV 특징을 냅니다. 강화학습은 센서 없는 시뮬레이터에서 하므로 계획은 A로 배우고, 게임에서 B로 바꿔 끼웁니다(Learning by Cheating).
- 차량 토큰(정체, 깜빡이, 앞길, 우선권)을 격자와 같이 넣습니다. 격자 칸은 "어느 차인지", 누가 누구를 기다리는지를 담지 못하기 때문입니다.
- 하지 않는 것: 학습한 세계 모델 안의 강화학습(시뮬레이터가 있음), 카메라 → 3D 복셀(게임 깊이 버퍼가 거리 정답을 줌). 자차 행동에 따른 상대 반응은 게임 기록(장면마다 행동 하나)으로 배울 수 없어 시뮬레이터 충실도가 전제입니다.
- 참조 골격 `apps/learn/bev/world_model.py`: `BevStemA`(28채널) / `PillarStemB`(12채널 높이 띠, 잠재 `[B, D, 40, 20]`에서 증류), `SceneTokenEncoder`, `OccupancyWorldHead`(0.5–6.0 s 12스텝 점유 로짓과 `(vx, vy)`, `known` 마스크), `QueryTrajectoryHead`(K 의도 쿼리, ONNX 호환 cross-attention).

## 계약 C10: 의미 BEV 격자 v1

- **좌표**: C7 자차 좌표계(원점 `base_link`, x 앞, y 왼쪽), 시각 t의 자세로 고정(미래 정답도 t의 좌표계). 칸 0.5 m. x ∈ [−40, 120) → 320행 `i = floor((x + 40) / 0.5)`, y ∈ [−40, 40) → 160열 `j = floor((y + 40) / 0.5)`(j = 0이 오른쪽 끝). 칸 중심 `(−40 + 0.5 (i + 0.5), −40 + 0.5 (j + 0.5))`, 배열 `[C, 320, 160]`.
- **그리기**: 다각형(차 상자, 차로 띠, 정적 장애물)은 칸 중심이 안(경계 포함)이면 1. 선(중심선, 가장자리, 정지선)은 칸 중심–선분 거리 ≤ 0.25 m면 1. 차로 띠는 이웃한 중심선 점 둘마다 중심 ± width/2 사각형의 합. 속도 칸은 그 칸 물체의 자차 좌표계 (vx, vy) / 20 m/s, 겹치면 자차에 가까운 물체, 빈 칸 0.
- **정지선**: 신호·차단기(v3 `semaphores`)를 가장 가까운 차로 중심선에 투영해 차로 방향에 수직인 차로 폭 선분으로, 5 m 안에 차로가 없으면 반지름 1 m 원으로. 경로 위 신호만 C7 `lights`의 경로 거리로 정지선 자리에, 나머지는 등 머리 자리에 그립니다.

| 칸 | 이름 | 그리는 것 |
|---|---|---|
| 0–3 | drivable, route, junction, lane_centre | 모든 차로 띠, `on_route` 띠, `kind` junction 띠, 모든 중심선 |
| 4 | road_edge | v3 `scene_lines`의 `edge`·`centre`(없으면 0, meta 표시) |
| 5, 6 | stop_must, stop_go | 서야 하는 정지선(적색, 적색으로 가는 황색, 열림 아닌 차단기, 정지 표지) / 지나가도 되는 것(녹색, 열린 차단기) |
| 7 | static_obstacle | v3 `static` 다각형 |
| 8–13 | 물체 t | car(kind 0), heavy(1), trailer(2), parked(3·4) 점유, vx, vy |
| 14–19, 20–25 | 물체 t − 0.5 s, t − 1.0 s | 같음(C7 `objects_past`) |
| 26, 27 | ego_tractor, ego_trailer | v3 `ego.size` 상자, 트레일러 상자(hitch, `c_m`·`l2_m`·`length_m`·`width_m`, 없으면 0) |

- **정답**(0.5 s마다 6.0 s까지 12장): 장마다 모든 차 점유(주차 포함), heavy·trailer 점유, vx, vy + `known` 마스크(격자 안 물체의 기록이 그 시각 전에 끊겼으면 그 물체 마지막 상자 칸 0). 자차 미래는 C7 `future`.
- 표본(C7 v3)을 저장하고 격자는 읽을 때 그립니다. 칸을 바꾸면 이 문서를 먼저 고치고 `bev_version`(1)을 올립니다.
- 한계: 앞 120 m(먼 차는 토큰이 맡음), 가림 없음(인코더 B에서 `observed` 칸을 더할 것), prefab 안 도로 경계 없음.

## C7 장면 표본 v3 (v2에 더하는 칸)

v2 칸은 그대로([42](42_trajectory_yard_sample_contracts.md) C7), `"v": 3`, 모르는 칸 무시·없는 칸 마스크.

| 칸 | 모양 · 뜻 |
|---|---|
| `ego.size` | `{length_m, width_m, front_m, rear_m}` 트랙터 상자(base_link에서 앞 범퍼·뒤 끝, 양수) |
| `ego.trailer.width_m` | 트레일러 폭 |
| `objects_future` | `{id: [[dt, x, y, yaw, v]]}` 실제 미래, t의 자차 좌표계, `future_obj_step_s`마다 `future_obj_s`까지, 원천에서 사라지면 끝. `objects_future_info` `{id: [length, width, kind]}`(나중에 들어온 물체 포함) |
| `semaphores` | `[[x, y, yaw, kind, state, remaining_s]]` 150 m 안 신호(kind 1)·차단기(kind 2). state는 `SemaphoreState.msg` 값(신호 0 꺼짐·1 적색으로 가는 황색·2 적색·4 녹색으로 가는 황색·8 녹색·32 잠, 차단기 0 닫히는 중·1 닫힘·2 열리는 중·3 열림·4 모름), remaining 모르면 −1 |
| `scene_lines` | `[{kind, pts}]` 120 m 안 지도 선(`edge`·`centre`·`lane`·`junction`, provider scene). 없으면 칸 없음 |
| `static` | `[{kind: yard_obstacle/yard_outline/wall, pts}]` 정적 장애물(야드는 C6·C8). 없으면 빈 배열 |

meta에 `source` game/sim, `future_obj_step_s` 0.5, `future_obj_s` 6.0, `bev_version` 1을 더하고, 게임 표본은 기록 폴더 이름과 bag 시작 시각을 적습니다.

## 단계와 결론

| 단계 | 할 일 | 상태 |
|---|---|---|
| 1 | C10 래스터라이저(Python, 손으로 푼 장면 시험) | 끝 |
| 2a | 게임 bag → C7 v3 변환기(`bev/bag_scene.py`), 12월 게임 기록 데이터셋 | 끝 |
| 2b | `sim_city`가 C7 v3를 냄 | 대기 |
| 3 | 미래 점유 예측 머리 학습, 기준선(물체 단위 등속, L3 `line`)과 대조 | **no-go**, 접음 |
| 4 | 그 격자 위 계획 머리 | 접음 → [46](46_learning_direction_v2.md) Stage 3 |
| 5 | 센서 녹화: 압축 LiDAR 거리 영상(`/range/compressed`, 무손실 `delta_zigzag_shuffle`, 이동 2 Hz·정차 0.5 Hz) + `/beams`(latched). 원시 `PointCloud2` 대비 약 250배 줄어 녹화가 가능해짐 | 끝 |

- 래스터라이저를 Python으로 먼저 쓴 이유: 칸 정의가 실험에 따라 바뀌고 지도 학습은 읽을 때 그리면 됩니다. 실행용이 필요해지면 L3 C++ 헤더 하나로 옮겨 같은 fixture로 대조합니다.
- **3단계 no-go 이유**: 짧은 지평 성능은 격자 칸을 옮기는 등속 사전 분포 그대로였고(0.5 s에서 물체 단위 등속에도 짐), 신경망이 더한 것은 긴 지평에서 서 있는 차를 지킨 몫뿐이었습니다. 움직임 몫(새로 찬 칸)과 자차가 갈 길목의 놓침은 모든 지평에서 기준선보다 나빴고, 작은 자료에서 곧 과적합했습니다. 갈래가 여럿인 미래를 칸별 BCE로 배우면 흐려진다는 구조적 한계로 보고 표현을 나눴습니다([46](46_learning_direction_v2.md)).
- 학습 속도 개선(GPU 풀기, 동기화 제거, SDPA, bf16·TF32, `torch.compile` + triton)은 남아 있어 다른 학습에도 씁니다(`apps/learn/README.md` "학습 속도").

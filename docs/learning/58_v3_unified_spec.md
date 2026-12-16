# 58 · ETS2 통합 신경망 주행 모델(v3) 최종 설계서 및 검증 프로토콜

> **문서 성격**: 코드 작성 전 동결(Freeze)하는 공식 설계 계약서.
> **적용 경로**: 저장소 `docs/learning/58_v3_unified_spec.md`로 반영하고, `docs/learning/README.md`의 주력 설계 진입점으로 연결한다(`57_integrated_policy_v2.md`는 v2 실험 기록으로 보존).
> **핵심 목표**: 실시간 MPPI 탐색 없이 **단일 통합 Transformer 주행 모델(B안: 신경망 판단 + 하위 추종기)**이 1단계(빈 도로)부터 5단계(상호작용·장기 배송)까지 아키텍처·채점기·데이터 계약을 갈아엎지 않고 발전하도록 고정한다.

---

## 0. 확정된 설계 결정 및 폐기 항목 (동결)

### 확정 결정 (사용자 승인 완료)
1. **주력 배포 구조**: **B안(신경망 궤적/제어 판단 + 추종 제어기)**. 단, 시뮬레이터(`apps/sim/src/city/traj_follow.cpp`, `--traj-yaw`)와 실게임(`ros2/src/ets2_autonomy/src/control/mppi_drive.hpp`) 모두 호환되도록 물리 전개된 **`traj`와 `controls`를 동시에 출력**한다.
2. **주행 성향 가중치 동결**: 2026-12-14 Step 0 교사 폐루프 재검증 후 3.1절의 `w_prog=3.0, w_comf=2.5, w_court=1.5, w_cont=0.5`를 확정했다. 곡선 횡가속 `1.5 m/s²`, 상대 감속 허용 `≤ 1.0 m/s²`, 급제동 페널티 `> 3.0 m/s²`를 유지한다.
3. **실게임 GPU 예산 선검증**: 본격 학습 전 **Step 0에서 더미 v3 모델(약 2.2M, FP16 GPU)**을 실제 ETS2 도심 실행과 동시에 띄워 `추가 VRAM ≤ 1.0 GiB`, `종단 p99 ≤ 80 ms`를 먼저 확인한다.
4. **1차 KPI**: 모든 단계의 진급 판정은 **필터 OFF(RAW 신경망 원점수 선택)** 성능을 기준으로 한다. 하드 필터는 배포 최후 안전망일 뿐, 연구 단계에서 안전 학습 실패를 가리는 용도로 쓰지 않는다.

### v2(`626f768`)에서 영구 폐기하는 6개 구조
1. `--empty-road` / `--rank-feasible` 전용 코드 분기 및 부적합 후보 `-inf` 마스킹(위반 후보 그래디언트 0 → 필터 OFF 안전율 8.6% 유발).
2. `scene["curves"]`, `junction["cap_mps"]` 누락 채점기 및 과소 페널티(`w_lat=0.05, w_jerk=0.01`, `progress/8` 과속 보상).
3. 1D 스칼라 `offset` GRU + `delay.detach()` + `base - lost/8.0` 단위 불일치 차감.
4. MPPI 답 주변 2점 선형 잡음 24개 탐색(`experience.search`)과 무교통 승자 k-means 6개 고정 앵커.
5. 학습 후보(24개)와 추론 후보(생성기 6개)의 분포 불일치(on-policy 생성 후보 스코어러 미학습).
6. 1,055장면 / 150스텝 소규모 학습과 디종·칼레 2개 경로(1시드) 반복 검증.

### 기존 저장소에서 반드시 재사용할 자산
- **상대좌표 Factorized Attention**: `apps/learn/bev/agent_net.py` (`RelAttn`, `rel_edges`, ONNX 호환 `nearest`, `CrossAttnLayer`).
- **관절 트럭 물리 및 도로/곡선 규칙**: `apps/learn/mppi/planner.py` (`rollout`, `tracker_seed`), `apps/learn/mppi/road.py` (`LAT_ACCEL_MAX=1.5`, `curves_past`, `Stations`), `apps/learn/traj/scorer.py` (`signal_reached`, `light_breaks`, `ego_boxes`).
- **시뮬레이터 및 지도 자산**: `apps/sim/out/`의 35개+ 실제 ETS2 스트립 지도, `apps/learn/runs/` 실게임 녹화.

---

## 1. 입출력 및 관측 경계 계약 (Observation & Action Contract)

### 1.1 시공간 지평 일치 불변식
- **계획 지평**: $H = 8.0\text{ s}$ (물리 전개 80스텝 @ 0.1 s, 월드모델·채점 그리드 $T = 16$스텝 @ 0.5 s).
- **필수 관측 반경** (`ros2/src/ets2_autonomy/src/planning/mppi_scene.hpp` 및 시뮬레이터 공통):
  - `route_ahead_m >= 260 m` (90 km/h × 8 s = 200 m + 여유 60 m)
  - `lane_radius_m >= 220 m`
  - `object_radius_m >= 200 m`
  - `curve_ahead_m >= 350 m`
- **미관측 꼬리 규칙**: 관측된 경로/차로 끝을 넘는 시점은 `valid_obs_mask = 0`으로 표시하며, 미관측 구간을 안전/자유 공간으로 처리하지 않고 관측 끝 지점에서의 정지 여유를 검사한다.

### 1.2 입력 텐서 계약 (트랙터 `base_link` 기준: 전방 $+x$, 좌측 $+y$, 반시계 yaw)

| 토큰 그룹 | 텐서 형태 | 포함 특성 | 누출 차단 및 결측 규칙 |
|---|---|---|---|
| **Ego History** | `[1, 5, 10]` (과거 2s @ 0.5s) | `dx, dy, dyaw, v, a, yaw_rate, steer, accel_cmd, lever, valid` | 규칙 스택 `lane_change_state`, `stop_in_force`, `want_side` **완전 제거** |
| **Prev Plan** | `[1, 16, 5]` + `valid` | 직전 선택 궤적을 현재 자차 좌표계로 변환한 `(x, y, cos, sin, v)` | **학습 시 25% 확률로 드롭아웃**해 초기 출발·수동 개입 직후 복구 내성 확보 |
| **Rig Bodies** | `[4, 10]` | 트랙터·트레일러1·노출섀시·트레일러2의 `(cx, cy, cos, sin, half_l, half_w, hitch_c, l2, hitch_ang, valid)` | 전 차체 가중치 공유 + 개별 상대좌표 어텐션(B더블 후미 스윕 직접 인식) |
| **Map Lanes & Nav** | `[96, 10, 11]` + `attr[10]` | 점별 `(x, y, tx, ty, width, posted_cap, curve_cap, junction_cap, set_cap, on_nav_corridor, dist_to_goal_norm)` + 차로 속성(`rel -2..+2, is_junction, is_exit, is_blocked`) | `mppi_scene.hpp`의 `curves`·`junction.cap_mps`·`speed_limits`를 점별 상한으로 투영. **규칙 스택 차로 선택이 박힌 단일 `route` 대신 모든 합법 인접 차로 + 네비 허용 경로 제공** |
| **Signals & Conflicts** | `[24, 12]` | 정지선 `(x, y, d_bumper, state_onehot[7], is_stop_sign, is_give_way)`, 교차로 충돌점 `(x, y, own_prio, their_prio)`, **목적지 정지선 `(x, y, d_goal)`** | 신호 잔여시간은 배포 기준 마스킹. 목적지 정지선을 명시 토큰으로 제공 |
| **Neighbor Agents** | `[32, 5, 11]` + `attr[12]` | 과거 2s `(x, y, cos, sin, v, a, valid)` + `(len, wid, kind_onehot[6], blinker_onehot[4])` | 실게임 `TrafficState.blinker_state` 채널 예약(시뮬레이터 미제공 시 `unknown`). **빈 도로는 `a_mask=False`로 동일 처리** |

> **차로 변경 독립성 규칙**: 2단계 이후 `reference_line`은 규칙 스택이 옮겨 놓은 `followed_lane`이 아니라 현재 자차 차로 사슬(또는 도로 중심축)로 고정하고, 목적지 연결 여부는 각 차로 토큰의 `on_nav_corridor` 및 `dist_to_mandatory_exit`로만 제공한다.

---

## 2. 통합 신경망 아키텍처 (v3: 1~5단계 단일 모델, 약 2.2M 파라미터)

```text
[입력: 자차·직전계획·전차체(4) + 주변차(32) + 차로·곡률·신호·목적지(120)]
                                    │
                                    ▼
  Stage A · 상대좌표 Factorized Scene Transformer (RelAttn × 4, D=128, 4H)
            (Actor/Rig ←kNN Map, Map ←kNN Map, Actor/Rig ←kNN Actor/Rig)
                                    │
                  ┌─────────────────┼─────────────────┐
                  ▼                 │                 │
  Stage B · 다중 궤적 생성기        │                 │
            K=16 고정 기동 앵커      │                 │
            + CrossAttn + ModeSelf  │                 │
            → 8노트 연속 잔차        │                 │
                  │                 │                 │
                  ▼                 │                 │
     관절 트럭 GPU 배치 물리 전개     │                 │
     ego_traj [B, 16, 80, 6]       │                 │
     controls [B, 16, 80, 2]       │                 │
                  │                 │                 │
        ┌─────────┼─────────┐       │                 │
        │         ▼         │       ▼                 │
        │   Stage C · 자차 후보 조건부 다봉 교통 월드모델  │
        │             (상위 N_rel=12대 × M=3 미래 2D 궤적·확률·σ)
        │                   │                         │
        │         ┌─────────┴─────────┐               │
        ▼         ▼                   ▼               ▼
   GPU 배치 명시적 물리·점유 계산     Stage D · Hydra-MDP 다목적 스코어러
   (예측분포 vs 전차체 충돌·간격·이탈·신호·곡선·유발감속) + 장기 종단가치 V(s_H)
                  │                                   │
                  └─────────────────┬─────────────────┘
                                    ▼
                  PDM 곱셈-덧셈 통합 점수 선택 (RAW / HYBRID)
                                    │
                                    ▼
                 선택 궤적 (traj + controls) → 추종 제어기(50Hz)
```

### 2.1 Stage A — Scene Encoder (`D=128`, 4층, 4헤드)
- `bev/agent_net.py`의 `RelAttn`과 `rel_edges(dx, dy, cos_dyaw, sin_dyaw, dist)`를 확장한다.
- 층마다 `Actors(Ego + 4 Rig Bodies + 32 Neighbors) <- kNN(16) Map/Signal`, `Map <- kNN(8) Map`, `Actors <- kNN(12) Actors` 순으로 어텐션한다.
- 주변차가 0대일 때 `Actors <- Actors` 마스크 합이 0이면 잔차 업데이트를 0으로 통과시켜 빈 도로/교통 간 수치 불연속을 없앤다.

### 2.2 Stage B — Multi-Modal Continuous Proposal Generator (`K=16`)
- **고정 기동 앵커 뱅크 (`K=16`)**: 1~5단계 전체를 포괄하도록 사전 정의(`종방향 5종[강감속·약감속·유지·약가속·적극가속] × 횡방향 3종[현재·좌측·우측 차로] + 정밀 정지/홀드 1개`).
- 각 앵커 쿼리가 `Map/Agents/Rig`에 Cross-Attention하고 **후보 간 Mode Self-Attention**을 거쳐 8개 시점(1~8초)의 연속 잔차 $(\Delta d_{k,1..8}, \Delta a_{k,1..8})$를 생성한다.
- `CoupledDecoder` + `mppi.planner.rollout`을 GPU 배치로 실행해 16개 후보의 80스텝 전차체 자세(`ego_traj`)와 물리 실현 가능 제어열(`controls`)을 얻는다.

### 2.3 Stage C — Ego-Conditioned Multimodal World Model (`N_rel=12`, `M=3`)
- **관련 차량 선별 (`N_rel=12`)**: 최근접 + 최소 TTC(고속 접근차) + 교차로 충돌구역 진입차 우선순위로 최대 12대 선택.
- **2층 조건부 `RelAttn` 디코더**: 각 자차 후보 $k \in \{1..16\}$의 16스텝(0.5s) 궤적 임베딩 $E_k$를 조건으로, 관련 차량 $i$가 자차 후보 $E_k$·타 차량 $j$·주변 차로를 참조한다.
- **출력**: 차량 $i$ · 후보 $k$마다 $M=3$개 미래 2D 모드와 확률 $p_{k,i,m}$:
  $$\hat{Y}_{k,i,m,t} = (\hat{x}, \hat{y}, \hat{v}_x, \hat{v}_y, \log\hat{\sigma}_x, \log\hat{\sigma}_y), \quad t=1..16$$
- `N_rel == 0`(무교통)이면 빈 텐서로 우회한다.

### 2.4 Stage D — Hybrid Physics + Hydra-MDP Multi-Criteria Scorer + $V(s_H)$
- **GPU에서 계산하는 충돌 위험과 주행 제약**. 자차 전체를 감싸는 상자와 Stage C가 예측한 상대 차량의 미래 위치 분포($M=3$)를 이용해 충돌 위험의 기댓값과 최댓값을 구한다. 상대 차량이 양보하지 않는 경우도 포함한다. 최소 충돌 예상 시간(TTC)과 최소 간격, 자차의 행동으로 상대 차량이 더 감속한 양 $\Delta a_{\text{ind}}$(자차 행동을 조건으로 주지 않은 예측과의 차이), 도로 이탈, 적색 신호 위반, 정지선 침범, 표지판과 곡선 및 교차로의 제한속도 초과, 저크, 횡가속도, 조향 변화량, 직전 계획과의 연속성 오차를 각각 원래 단위로 계산한다.
- **Hydra-MDP 예측 헤드** (입력: 후보 $k$ Scene Cross-Attn + Stage C 요약 + 명시적 물리 특징):
  - 안전/제약 준수 확률 4개($\in[0,1]$): $\hat{P}_{\text{no\_col}},\ \hat{P}_{\text{drivable}},\ \hat{P}_{\text{signal}},\ \hat{P}_{\text{speed\_curve}}$
  - 품질/효율 점수 4개($\in[0,1]$): $\hat{S}_{\text{prog}},\ \hat{S}_{\text{comf}},\ \hat{S}_{\text{court}},\ \hat{S}_{\text{cont}}$
  - 장기 종단 가치 1개: $\hat{V}_{\text{term}}(k)$ (1~3단계 $w_V=0$, 4~5단계 활성화)

---

## 3. 통합 채점기 및 학습 손실 (빈 도로·교통 단일 공식)

### 3.1 PDM 곱셈-덧셈 통합 점수 (교사·추론 100% 일치)

$$
\text{Safety}(k) = P_{\text{no\_col}}(k)\cdot P_{\text{drivable}}(k)\cdot P_{\text{signal}}(k)\cdot P_{\text{speed\_curve}}(k)
$$

$$
\text{Quality}(k) = \frac{w_{\text{prog}}S_{\text{prog}} + w_{\text{comf}}S_{\text{comf}} + w_{\text{court}}S_{\text{court}} + w_{\text{cont}}S_{\text{cont}} + w_V V_{\text{term}}}{w_{\text{prog}} + w_{\text{comf}} + w_{\text{court}} + w_{\text{cont}} + w_V}
$$

$$
\text{TotalScore}(k) = \text{Safety}(k)\cdot\big(0.1 + 0.9\cdot\text{Quality}(k)\big)
$$

- **주행 성향 가중치 (2026-12-14 동결)**:
  `w_prog = 3.0`, `w_comf = 2.5`, `w_court = 1.5`, `w_cont = 0.5`, `w_V = 2.0 (4~5단계)`.
  [Dev-Val 5도시 교사 재검증](README.md#수정-후-재검증)에서 충돌 0건, 적색 신호 위반 0건, ACC 비상 원집계 1건, 주행별 저크 p95 평균 0.40 m/s³(MPPI 0.55)를 기록했다. 이번 동결 판정에서만 에르푸르트 68.3초 GPS 점프 직후의 ACC 비상 1건을 제외했다. 다른 지표에는 해당 주행을 포함했다. 종단 가치는 이번에 비활성 상태였다. 교사 동결에는 Locked Test와 실게임 GPU 측정을 사용하지 않았다.
- **항목별 교사 정답 정의 (전부 `[0, 1]` 정규화)**:
  - $P_{\text{no\_col}}$: 전차체-상대차 중첩 시 `0`, 안전간격 미달 시 `1 -> 0.2` 연속 감쇠, 무교통 시 `1.0`.
  - $P_{\text{drivable}}$: 전차체 경계 이탈 $>0.05\text{ m}$ 시 $\exp(-3\cdot\text{edge\_m})$ (이미 이탈한 상태에서는 이탈이 감소하는 회복 후보에 부분 점수 부여).
  - $P_{\text{signal}}$은 앞범퍼가 정지해야 하는 신호의 정지선에 도달하면 0이다. 적색 신호와 적황색 신호, 정지할 수 있는 황색 신호가 여기에 해당한다. 일시정지 표지판 앞에서 아직 멈추지 않은 채 정지선에 도달하거나 목적지 정지선을 1 m 넘게 지나도 0이다. 계획 안에 선을 넘지 않더라도 **8초 뒤 정지할 수 없으면 0**이다. 규칙 스택의 양보 요청(`stop.reason == 4`)은 정지선에서 제외한다. 황색은 관측 시점에 기존 신호 채점기의 정지 가능 조건을 적용한다.
  - **정지 가능 속도**는 가장 가까운 활성 정지선까지 남은 거리 $d(s)=L-s$로 계산한다. $L$은 현재 앞범퍼 기준 거리이고 $s$는 계획의 경로 진행량이다. 제동 감속도 $a$는 `stop_decel` 1.5 m/s², 응답 지연 $\tau$는 `accel_lag_s` 0.4초, 정지 목표 여유 $m$은 `stop_margin_m` 2 m다. 지연 동안의 이동과 이후 제동거리를 합쳐 $v\tau+v^2/(2a)\le\max(d-m,0)$을 만족하는 상한 $v_{\text{stop}}(d)=\sqrt{(a\tau)^2+2a\max(d-m,0)}-a\tau$를 쓴다. 선이 없으면 상한은 무한대다. 종단에서 $v_H>v_{\text{stop}}(L-s_H)$이면 위의 정지 가능 조건을 위반한다.
  - $P_{\text{speed\_curve}}$의 유효 상한은 $v_{\text{cap}}(s)=\min\big(v_{\text{posted}}(s),\,v_{\text{set}},\,v_{\text{junction}}(s),\,\sqrt{1.5/\kappa(s)},\,v_{\text{stop}}(L-s)\big)$이다. 원거리 커브 사전감속(`curves_past`, $a_{\text{lat,max}}=1.5\text{ m/s}^2$)도 반영한다. 이미 초과했다면 허용 감속 곡선 대비 추가 악화만 $\exp(-0.2\cdot\text{excess\_m})$로 감점한다.
  - $S_{\text{prog}}$는 $\text{clip}\big(\Delta s_{\text{nav}} / \max(\int_0^H v_{\text{cap}}\,dt,\,10),\,0,\,1\big)$이다. Step 0 교사는 기준 차로가 목적지로 이어지면 그 차로 안에서 진행한 거리를 센다. 차로 변경 시작 시 기준선은 이미 목표 차로로 이동한다. 기준 차로의 연결이 끊기고 좌우에 연결 차로가 있으면 그 차로 안의 진행만 센다. 연결 정보가 없으면 기존 진행량을 사용한다.
  - $S_{\text{comf}}$는 $\exp\!\big(-(0.15\,\overline{a_{\text{lon}}^2} + 0.60\,\overline{[|a_{\text{lat}}|-1.2]_+^2} + 0.45\,\overline{j^2} + 0.80\,\overline{\dot{\delta}^2})\big)$이다. 윗줄은 각 항의 시간 평균을 뜻한다. 실행 기록에서 ACC 비상이 발생하면 0.2를 빼고 하한 0을 적용한다.
  - $S_{\text{court}}$: 유발 상대 감속 $\Delta a_{\text{ind}}\le 1.0\text{ m/s}^2$이면 `1.0`, $1.0\sim 3.0\text{ m/s}^2$ 선형 감쇠, $>3.0\text{ m/s}^2$이면 `0.0`.
  - $S_{\text{cont}}$: 직전 계획과 0~2초 중첩 오차 $e_{\text{plan}}$에 대해 $\exp(-0.5\,e_{\text{plan}})$.
- **추론 모드 구분**:
  - `RAW`(연구·진급 판정 필수): 신경망이 예측한 $\hat{P},\ \hat{S},\ \hat{V}$만으로 $\text{TotalScore}$ 계산.
  - `HYBRID`(실게임 배포 안전망): 확정 물리 항목(적색 신호의 정지선, 도로 경계, 속도 상한)에 한해 $\min(\hat{P}_{\text{neural}}, P_{\text{phys}})$ 적용.

### 3.2 통합 학습 손실 (결측 표적만 자동 마스킹, 탈락 후보 절대 마스킹 금지)

$$
\mathcal{L} = \lambda_{\text{prop}}\mathcal{L}_{\text{prop}} + \lambda_{\text{wm}}\mathcal{L}_{\text{wm}} + \lambda_{\text{cf}}\mathcal{L}_{\text{cf}} + \lambda_{\text{hydra}}\mathcal{L}_{\text{hydra}} + \lambda_{\text{rank}}\mathcal{L}_{\text{rank}} + \lambda_V\mathcal{L}_V
$$

- $\mathcal{L}_{\text{prop}}$: 오프라인 다중 격자 교사가 찾은 실행 가능 해(앵커별 최선 + 전체 최선)에 대한 Smooth-L1 (위치·방향·속도 + 제어노트).
- $\mathcal{L}_{\text{wm}}$: 실제 관측 미래에 대한 $M=3$ WTA Gaussian NLL + 모드 분류 CE (무교통 시 분모 0 → 자동 스킵).
- $\mathcal{L}_{\text{cf}}$: 동일 스냅샷 다중 분기 쌍 $(k_1, k_2)$의 상대 미래 변화 차이 오차 (분기 쌍 없는 장면 자동 스킵).
- $\mathcal{L}_{\text{hydra}}$: **오프라인 교사 후보 + 학생 생성 후보(on-policy) 전체**에 대해 4개 안전 확률(BCE) + 4개 품질 점수(Smooth-L1). **위반 후보를 전부 포함해 학습한다.**
- $\mathcal{L}_{\text{rank}}$: 온도 $\tau = 0.05$의 soft-target CE + 안전/위반 마진 손실(안전 후보 총점이 위반 후보 총점보다 항상 높도록 강제).
- $\mathcal{L}_V$: 폐루프 롤아웃 8초 이후 잔여 가치 회귀(4~5단계 활성화).

---

## 4. 오프라인 교사 및 데이터 파이프라인

1. **다중 차로 격자 오프라인 탐색 교사 (MPPI 2점 잡음 대체)**:
   - 후보 풀(장면당 64~128개): (a) 다중 차로 Frenet 격자(현재·좌·우 차로 × 속도/감속/정지/가속 프로파일) + (b) MPPI 최적해 + (c) 무작위 변형 + (d) **DAgger 라운드에서는 현재 학생 생성기 16개 후보 포함**.
   - 통합 채점기(3.1절)로 전부 채점해, 생성기용 앵커별 최선 해와 스코어러용 다양성 샘플(안전 + 경계선 + 명백한 위반 후보 균형 포함)을 저장한다.
2. **시뮬레이터 C++ 인메모리 스냅샷 분기 (4단계 필수 인프라)**:
   - `branches.py`의 `t=0` 프리픽스 재실행 대신, `sim_city`에서 특정 시각 $t$의 세계 상태(자차·전 AI·신호·RNG)를 스냅샷으로 복제해 4~6개 자차 기동을 6~8초간 병렬 실행한다. 합류·회전교차로·차로변경 핫스팟에서 진짜 다중 차량 반응(양보·거절·차로변경)을 수집한다.
3. **고정 35개 도시 벤치마크 분할 (지도 단위 완전 분리, 변경 금지)**:
   - **Train (22+ 스트립)**: `s42-de-city-2500`, `s42-de-start`, `s42-drive2-exit`, `s42-drive3-city`, `s42-drive4-rb`, `s42-drive4-road1/2/3`, `s42-drive4-town`, `s42-drive5-city`, `s42-sd-koln`, `s47-sd-origin`, `s51-han-10R/12S`, `s51-mon-01L/02R`, `s56-berlin`, `s56-bordeaux`, `s56-bremen`, `s56-lille`, `s57-hannover`, `s57-montpellier`, `s68-dresden`, `s68-frankfurt`
   - **Dev-Val (5 스트립, 튜닝·오류분석 전용)**: `s42-sd-dijon`, `s47-sd-calais`, `s56-erfurt`, `s57-munchen`, `s63-kassel`
   - **최종 평가 전용 경로 (6개 경로에서 시드 3개씩 총 18회 주행, 학습과 조정에 사용하지 않음)**: `s56-lyon`, `s57-reims`, `s63-stuttgart`, `s68-hamburg`, `s68-leipzig`, `maps-dec13/game-13`
   - **Real ETS2 Recordings**: 학습(12/7~12/11 녹화), 봉인 회귀(**12/13 B더블 녹화** + 향후 새 실주행).

---

## 5. RTX 3060 Ti 8GB 예산 및 단계별 진급 게이트

- **오프라인 학습 (게임 OFF)**: `D=128, L=4, K=16, N_rel=12, M=3` (~2.2M params), 배치 32 × 누적 2 (유효 64), AMP(FP16/BF16) → 예상 피크 **1.8~3.0 GiB** (예산 ≤ 6 GiB).
- **실시간 추론 (게임 ON, ETS2 ~6.2 GB)**: 배치 1, GPU FP16 / ONNX Runtime / CUDA Graph → 목표 **추가 VRAM ≤ 1.0 GiB**, **종단 p99 ≤ 80 ms (상한 100 ms)**.

| 단계 | 실행 내용 (한 세션 = 1단계 원칙) | 진급 필수 게이트 (Locked Held-Out 18주행 기준) |
|---|---|---|
| **Step 0 · 인프라·교사·GPU 선검증** | ① `mppi_scene` 반경 확장 + `curves`/`junction_cap`/`blinker` 반영<br>② v3 통합 채점기 + 다중 차로 격자 교사 구현 및 **가중치 확정·동결**<br>③ 더미 v3(2.2M, FP16 GPU) **ETS2 실게임 동시 실행 벤치마크**<br>④ `sim_city` 스냅샷 분기 구현(또는 Step 0/Stage 4 경계 전 완료) | - 오프라인 교사 폐루프: **충돌 0건, 적색 신호 위반 0건, ACC 비상 모드 진입 0회, 저크 p95 ≤ MPPI**<br>- 실게임 동시 실행: **추가 VRAM ≤ 1.0 GiB, p99 ≤ 80 ms** (미달 시 여기서 `D/K/N_rel` 축소 확정) |
| **Step P0 · 실게임 월드모델 사전학습** | 실게임 녹화(7~11일)로 Stage A + Stage C 사전학습 (자차 미래 조건 + 30% 조건 드롭아웃) | 12/13 B더블 녹화 4초 `minADE`가 등속 및 기존 `TrafficNet`(4.79 m) 대비 개선 |
| **빈 도로 주행과 경로 추종** | Train 22 스트립(단차/싱글/B더블 + 초기 교란) **≥ 25,000장면**, 5,000~10,000 스텝 + on-policy DAgger 2회(학생 16후보 스코어러 학습 포함) | **RAW(필터 OFF)**: GPS 완료 **≥ 95%**, 충돌, 신호 위반, 도로 이탈 각각 **0건**, ACC 비상 ≤ MPPI(목표 0), 저크 p95 ≤ 1.0 m/s³, B더블 회전반경 확장 확인 |
| **선행차 추종과 추월** | 빈 도로 주행 데이터 30% 재사용 + 선행/정지/추월 시뮬 + 실게임 월드모델 공동학습 (**≥ 50,000장면**) | **RAW**: 충돌과 신호 위반 각각 **0건**, 완료 ≥ 90%, 빈 도로 시험에서 새로 발생한 실패 0건, 예측 궤적 변경 시 충돌/차간 선택 변화 확인 |
| **합류와 회전교차로 통과** | 시뮬레이터에서 주변 차량의 행동을 보정한 뒤 양보하는 차량, 보통 성향의 차량, 양보하지 않는 차량을 무작위로 배정한다. 같은 초기 상태에서 행동을 달리한 주행 기록을 5,000쌍 이상 확보해 $\mathcal{L}_{\text{cf}}$를 적용한다. | 상대 차량이 감속하는 경우와 감속하지 않는 경우를 비교했을 때 자차의 결정이 바뀌는 비율이 80% 이상이어야 한다. 세 유형 모두 충돌은 0건이어야 하며, 상대 차량의 급제동($>3\text{ m/s}^2$) 횟수는 MPPI를 사용할 때보다 많지 않아야 한다. |
| **전체 배송과 게임 주행 검증 ($V(s_H)$)** | 폐루프 롤아웃 $V(s_H)$ 학습 + 선택적 KL-앵커 선호/RL 정제 → A vs B 최종 대결 + 실게임 주행 | Locked 18주행에서 **B가 A 대비 완주·안전 동등 이상 + 제어 부드러움/합류 우위** + ETS2 실주행 검증 |

---

### 학습한 모델의 도로 이탈 검사

#### REQ-ETS-EDGE

트랙터와 트레일러가 도로 안에서 주행

[학습 정책](../../apps/learn/traj/v3_driver.py) · [공식 평가 전용](README.md)

신경망만으로 경로를 선택하는 18회 주행에서 도로 이탈이 한 번도 없어야 한다. 0.1초마다 트랙터와 트레일러의 모서리를 확인한다. 어느 한 모서리라도 도로 밖으로 5 cm 넘게 벗어난 상태가 이어지면 한 건으로 센다.

## 6. 8대 적대적 반례 게이트 (하나라도 실패 시 확장 즉시 중단)

1. **필터 착시**: 필터 OFF(RAW) 상태에서 합법 후보 선택률 ≥ 95%인가?
2. **교사 결함**: 곡선·목적지·적색 신호에서 오프라인 교사 1위가 MPPI보다 부드럽게 감속하는가?
3. **차로 누출**: 규칙 스택 차로변경 상태기를 끄고 `route`를 현재 차로에 고정해도 스스로 출구 차로로 이동하는가?
4. **상대 차량의 양보 여부를 구분해 예측하는가?** 같은 합류 상황에서 Stage C의 세 가지 예측($M=3$)에 상대 차량이 양보하는 경우와 양보하지 않는 경우가 각각 나타나는지 확인한다.
5. **상대 차량의 행동 예측이 자차의 주행 결정에 반영되는가?** Stage C의 예측을 상대 차량이 양보하지 않고 급가속하는 상황으로 바꾸면 Stage D가 즉시 양보하거나 감속하는 쪽으로 결정을 바꾸는지 확인한다.
6. **시뮬레이터 AI 해킹**: "절대 양보 안 하는 AI"로 바꿨을 때 충돌 없이 정지·후방 합류로 전환하는가?
7. **트레일러 맹목**: 동일 급커브/회전교차로에서 단차 → 싱글 → B더블로 바꿀 때 선택 궤적이 바깥으로 넓어지는가?
8. **실게임 지연·제어 괴리**: ETS2 도심 실행 중 GPU 추론 p99 ≤ 80ms이고 `TrajFollow`/`mppi_drive` 추종 오차가 10cm 이내인가?

---

## 7. 새 세션(Astra) 작업 규약

- **1세션 = 1단계(Step 0부터 단독 수행 후 멈춤)**: Step 0을 완료·커밋하고 게이트 결과를 보고한 뒤 멈춘다. 한 세션에서 컴팩션 5회를 넘기지 않는다.
- **레시피 임의 변경 금지**: 6절의 8대 반례 중 하나를 최소 재현 테스트로 반증하기 전에는 아키텍처·손실·채점식을 수정하지 않는다.
- **단일 변수 실험 원칙**: 입력·데이터·손실·배치·디바이스를 한 실험에서 동시에 바꾸지 않는다.
- **필수 보고 5항목**: 모든 실험 보고에는 반드시 ① **필터 OFF(RAW) 성적**, ② **필터 ON 성적**, ③ **교사 자체 성적**, ④ **Dev-Val vs Locked Test 구분**, ⑤ **GPU VRAM 및 추론 p99/max 지연**을 빠짐없이 기재한다.

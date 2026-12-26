# 궤적 모델의 관측과 평가 계약

[신경망 구조](59_policy_architecture.md) · [전환 설계](60_rules_to_network.md) · [검증 범위](README.md)

이 문서의 입력 배열과 차량 좌표계는 기존 체크포인트를 읽는 기준이다. 아래 채점과 학습 손실은 이전 설계의 기록이다. 신규 주행 점수와 전환 조건은 전환 설계를 따른다. 도로 이탈 요구사항은 유지한다.

## 1. 입출력 및 관측 경계 계약 (Observation & Action Contract)

### 1.1 시공간 지평 일치 불변식
- **계획 지평**: $H = 8.0\text{ s}$ (물리 전개 80스텝 @ 0.1 s, 월드모델·채점 그리드 $T = 16$스텝 @ 0.5 s).
- **필수 관측 반경** (`ros2/src/ets2_autonomy/src/planning/neural_scene.hpp` 및 시뮬레이터 공통):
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
| **Map Lanes & Nav** | `[96, 10, 11]` + `attr[10]` | 점별 `(x, y, tx, ty, width, posted_cap, curve_cap, junction_cap, set_cap, on_nav_corridor, dist_to_goal_norm)` + 차로 속성(`rel -2..+2, is_junction, is_exit, is_blocked`) | `neural_scene.hpp`의 `curves`·`junction.cap_mps`·`speed_limits`를 점별 상한으로 투영. **규칙 스택 차로 선택이 박힌 단일 `route` 대신 모든 합법 인접 차로 + 네비 허용 경로 제공** |
| **Signals & Conflicts** | `[24, 12]` | 정지선 `(x, y, d_bumper, state_onehot[7], is_stop_sign, is_give_way)`, 교차로 충돌점 `(x, y, own_prio, their_prio)`, **목적지 정지선 `(x, y, d_goal)`** | 신호 잔여시간은 배포 기준 마스킹. 목적지 정지선을 명시 토큰으로 제공 |
| **Neighbor Agents** | `[32, 5, 11]` + `attr[12]` | 과거 2s `(x, y, cos, sin, v, a, valid)` + `(len, wid, kind_onehot[6], blinker_onehot[4])` | 실게임 `TrafficState.blinker_state` 채널 예약(시뮬레이터 미제공 시 `unknown`). **빈 도로는 `a_mask=False`로 동일 처리** |

> **차로 변경 독립성 규칙**: 2단계 이후 `reference_line`은 규칙 스택이 옮겨 놓은 `followed_lane`이 아니라 현재 자차 차로 사슬(또는 도로 중심축)로 고정하고, 목적지 연결 여부는 각 차로 토큰의 `on_nav_corridor` 및 `dist_to_mandatory_exit`로만 제공한다.

## 궤적 모델 설계 기록

상대좌표 인코더 → 16개 후보의 관절 차량 전개(`ego_traj [B,16,80,6]`, `controls [B,16,80,2]`) → 조건부 교통 예측과 물리 평가 → 후보 선택 → 50 Hz 제어기.

### 2.1 Stage A — Scene Encoder (`D=128`, 4층, 4헤드)
- `bev/agent_net.py`의 `RelAttn`과 `rel_edges(dx, dy, cos_dyaw, sin_dyaw, dist)`를 확장한다.
- 층마다 `Actors(Ego + 4 Rig Bodies + 32 Neighbors) <- kNN(16) Map/Signal`, `Map <- kNN(8) Map`, `Actors <- kNN(12) Actors` 순으로 어텐션한다.
- 주변차가 0대일 때 `Actors <- Actors` 마스크 합이 0이면 잔차 업데이트를 0으로 통과시켜 빈 도로/교통 간 수치 불연속을 없앤다.

### 2.2 Stage B — Multi-Modal Continuous Proposal Generator (`K=16`)
- **고정 기동 앵커 뱅크 (`K=16`)**: 1~5단계 전체를 포괄하도록 사전 정의(`종방향 5종[강감속·약감속·유지·약가속·적극가속] × 횡방향 3종[현재·좌측·우측 차로] + 정밀 정지/홀드 1개`).
- 각 앵커 쿼리가 `Map/Agents/Rig`에 Cross-Attention하고 **후보 간 Mode Self-Attention**을 거쳐 8개 시점(1~8초)의 연속 잔차 $(\Delta d_{k,1..8}, \Delta a_{k,1..8})$를 생성한다.
- `연결 차체 전개` + `sim_world.dynamics.rollout`을 GPU 배치로 실행해 16개 후보의 80스텝 전차체 자세(`ego_traj`)와 물리 실현 가능 제어열(`controls`)을 얻는다.

### 2.3 Stage C — Ego-Conditioned Multimodal World Model (`N_rel=12`, `M=3`)
- **관련 차량 선별 (`N_rel=12`)**: 최근접 + 최소 TTC(고속 접근차) + 교차로 충돌구역 진입차 우선순위로 최대 12대 선택.
- **2층 조건부 `RelAttn` 디코더**: 각 자차 후보 $k \in \{1..16\}$의 16스텝(0.5s) 궤적 임베딩 $E_k$를 조건으로, 관련 차량 $i$가 자차 후보 $E_k$·타 차량 $j$·주변 차로를 참조한다.
- **출력**: 차량 $i$ · 후보 $k$마다 $M=3$개 미래 2D 모드와 확률 $p_{k,i,m}$:
  $$\hat{Y}_{k,i,m,t} = (\hat{x}, \hat{y}, \hat{v}_x, \hat{v}_y, \log\hat{\sigma}_x, \log\hat{\sigma}_y), \quad t=1..16$$
- `N_rel == 0`(무교통)이면 빈 텐서로 우회한다.

### 2.4 Stage D — 안전 제한 적용 Physics + Hydra-MDP Multi-Criteria Scorer + $V(s_H)$
- **GPU에서 계산하는 충돌 위험과 주행 제약**. 자차 전체를 감싸는 상자와 Stage C가 예측한 상대 차량의 미래 위치 분포($M=3$)를 이용해 충돌 위험의 기댓값과 최댓값을 구한다. 상대 차량이 양보하지 않는 경우도 포함한다. 최소 충돌 예상 시간(TTC)과 최소 간격, 자차의 행동으로 상대 차량이 더 감속한 양 $\Delta a_{\text{ind}}$(자차 행동을 조건으로 주지 않은 예측과의 차이), 도로 이탈, 적색 신호 위반, 정지선 침범, 표지판과 곡선 및 교차로의 제한속도 초과, 저크, 횡가속도, 조향 변화량, 직전 계획과의 연속성 오차를 각각 원래 단위로 계산한다.
- **Hydra-MDP 예측 헤드** (입력: 후보 $k$ Scene Cross-Attn + Stage C 요약 + 명시적 물리 특징):
  - 안전/제약 준수 확률 4개($\in[0,1]$): $\hat{P}_{\text{no\_col}},\ \hat{P}_{\text{drivable}},\ \hat{P}_{\text{signal}},\ \hat{P}_{\text{speed\_curve}}$
  - 품질/효율 점수 4개($\in[0,1]$): $\hat{S}_{\text{prog}},\ \hat{S}_{\text{comf}},\ \hat{S}_{\text{court}},\ \hat{S}_{\text{cont}}$
  - 장기 종단 가치 1개: $\hat{V}_{\text{term}}(k)$ (1~3단계 $w_V=0$, 4~5단계 활성화)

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
  [Dev-Val 5도시 교사 재검증](README.md#수정-후-재검증)에서 충돌 0건, 적색 신호 위반 0건, ACC 비상 원집계 1건, 주행별 저크 p95 평균 0.40 m/s³(이전 탐색기 0.55)를 기록했다. 이번 동결 판정에서만 에르푸르트 68.3초 GPS 점프 직후의 ACC 비상 1건을 제외했다. 다른 지표에는 해당 주행을 포함했다. 종단 가치는 이번에 비활성 상태였다. 교사 동결에는 Locked Test와 실게임 GPU 측정을 사용하지 않았다.
- **항목별 교사 정답 정의 (전부 `[0, 1]` 정규화)**:
  - $P_{\text{no\_col}}$: 전차체-상대차 중첩 시 `0`, 안전간격 미달 시 `1 -> 0.2` 연속 감쇠, 무교통 시 `1.0`.
  - $P_{\text{drivable}}$: 전차체 경계 이탈 $>0.05\text{ m}$ 시 $\exp(-3\cdot\text{edge\_m})$ (이미 이탈한 상태에서는 이탈이 감소하는 회복 후보에 부분 점수 부여).
  - $P_{\text{signal}}$은 앞범퍼가 정지해야 하는 신호의 정지선에 도달하면 0이다. 적색 신호와 적황색 신호, 정지할 수 있는 황색 신호가 여기에 해당한다. 일시정지 표지판 앞에서 아직 멈추지 않은 채 정지선에 도달하거나 목적지 정지선을 1 m 넘게 지나도 0이다. 계획 안에 선을 넘지 않더라도 **8초 뒤 정지할 수 없으면 0**이다. 규칙 스택이 양보로 정지를 요구하는 동안(`stop.reason == 4`)에는 그 선도 같은 정지선으로 다룬다. ACC가 이 선에서 정지하므로 정책 입력에서 빼면 가속 요청과 비상 제동이 번갈아 나온다. 양보가 풀린 관측부터는 선이 남지 않는다. Step 0 교사를 동결할 때는 이 선을 뺐으므로 이미 저장된 정답과 가중치는 그 기준을 따른다. 황색은 관측 시점에 기존 신호 채점기의 정지 가능 조건을 적용한다.
  - **정지 가능 속도**는 가장 가까운 활성 정지선까지 남은 거리 $d(s)=L-s$로 계산한다. $L$은 현재 앞범퍼 기준 거리이고 $s$는 계획의 경로 진행량이다. 제동 감속도 $a$는 `stop_decel` 1.5 m/s², 응답 지연 $\tau$는 `accel_lag_s` 0.4초, 정지 목표 여유 $m$은 `stop_margin_m` 2 m다. 지연 동안의 이동과 이후 제동거리를 합쳐 $v\tau+v^2/(2a)\le\max(d-m,0)$을 만족하는 상한 $v_{\text{stop}}(d)=\sqrt{(a\tau)^2+2a\max(d-m,0)}-a\tau$를 쓴다. 선이 없으면 상한은 무한대다. 종단에서 $v_H>v_{\text{stop}}(L-s_H)$이면 위의 정지 가능 조건을 위반한다.
  - $P_{\text{speed\_curve}}$의 유효 상한은 $v_{\text{cap}}(s)=\min\big(v_{\text{posted}}(s),\,v_{\text{set}},\,v_{\text{junction}}(s),\,\sqrt{1.5/\kappa(s)},\,v_{\text{stop}}(L-s)\big)$이다. 원거리 커브 사전감속(`curves_past`, $a_{\text{lat,max}}=1.5\text{ m/s}^2$)도 반영한다. 이미 초과했다면 허용 감속 곡선 대비 추가 악화만 $\exp(-0.2\cdot\text{excess\_m})$로 감점한다.
  - $S_{\text{prog}}$는 $\text{clip}\big(\Delta s_{\text{nav}} / \max(\int_0^H v_{\text{cap}}\,dt,\,10),\,0,\,1\big)$이다. Step 0 교사는 기준 차로가 목적지로 이어지면 그 차로 안에서 진행한 거리를 센다. 차로 변경 시작 시 기준선은 이미 목표 차로로 이동한다. 기준 차로의 연결이 끊기고 좌우에 연결 차로가 있으면 그 차로 안의 진행만 센다. 연결 정보가 없으면 기존 진행량을 사용한다.
  - $S_{\text{comf}}$는 $\exp\!\big(-(0.15\,\overline{a_{\text{lon}}^2} + 0.60\,\overline{[|a_{\text{lat}}|-1.2]_+^2} + 0.45\,\overline{j^2} + 0.80\,\overline{\dot{\delta}^2})\big)$이다. 윗줄은 각 항의 시간 평균을 뜻한다. 실행 기록에서 ACC 비상이 발생하면 0.2를 빼고 하한 0을 적용한다.
  - $S_{\text{court}}$: 유발 상대 감속 $\Delta a_{\text{ind}}\le 1.0\text{ m/s}^2$이면 `1.0`, $1.0\sim 3.0\text{ m/s}^2$ 선형 감쇠, $>3.0\text{ m/s}^2$이면 `0.0`.
  - $S_{\text{cont}}$: 직전 계획과 0~2초 중첩 오차 $e_{\text{plan}}$에 대해 $\exp(-0.5\,e_{\text{plan}})$.
- **추론 모드 구분**:
  - `신경망 단독`(연구·진급 판정 필수): 신경망이 예측한 $\hat{P},\ \hat{S},\ \hat{V}$만으로 $\text{TotalScore}$ 계산.
  - `안전 제한 적용`(실게임 배포 안전망): 확정 물리 항목(적색 신호의 정지선, 도로 경계, 속도 상한)에 한해 $\min(\hat{P}_{\text{neural}}, P_{\text{phys}})$ 적용.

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


## 학습과 검증의 분리

[경로 분할](../../apps/learn/traj/splits.py)은 개발 도로와 학습 경로를 구별한다. 에르푸르트와 카셀은 오류 분석용이며 학습에 넣지 않는다. 공식 평가 자료를 개발에 쓰지 않는다. 안전 제한의 효과는 신경망 단독 결과와 구분한다.

### 학습한 모델의 도로 이탈 검사

#### REQ-ETS-EDGE

트랙터와 트레일러가 도로 안에서 주행

[학습 정책](../../apps/learn/traj/policy_driver.py) · [공식 평가 전용](README.md)

신경망만으로 경로를 선택하는 18회 주행에서 도로 이탈이 한 번도 없어야 한다. 0.1초마다 트랙터와 트레일러의 모서리를 확인한다. 어느 한 모서리라도 도로 밖으로 5 cm 넘게 벗어난 상태가 이어지면 한 건으로 센다.

## 6. 확장 전 확인할 반례 8개 (하나라도 실패하면 중단)

1. **신경망 단독 안전성**: 필터 OFF(신경망 단독) 상태에서 합법 후보 선택률 ≥ 95%인가?
2. **교사 결함**: 곡선·목적지·적색 신호에서 오프라인 교사 1위가 이전 탐색기보다 부드럽게 감속하는가?
3. **차로 누출**: 규칙 스택 차로변경 상태기를 끄고 `route`를 현재 차로에 고정해도 스스로 출구 차로로 이동하는가?
4. **상대 차량의 양보 여부를 구분해 예측하는가?** 같은 합류 상황에서 Stage C의 세 가지 예측($M=3$)에 상대 차량이 양보하는 경우와 양보하지 않는 경우가 각각 나타나는지 확인한다.
5. **상대 차량의 행동 예측이 자차의 주행 결정에 반영되는가?** Stage C의 예측을 상대 차량이 양보하지 않고 급가속하는 상황으로 바꾸면 Stage D가 즉시 양보하거나 감속하는 쪽으로 결정을 바꾸는지 확인한다.
6. **비양보 차량**: "절대 양보 안 하는 AI"로 바꿨을 때 충돌 없이 정지·후방 합류로 전환하는가?
7. **트레일러 궤적**: 동일 급커브/회전교차로에서 단차 → 싱글 → B더블로 바꿀 때 선택 궤적이 바깥으로 넓어지는가?
8. **실게임 지연·제어 괴리**: ETS2 도심 실행 중 GPU 추론 p99 ≤ 80ms이고 `TrajFollow`/`neural_drive` 추종 오차가 10cm 이내인가?

## 7. 실험과 보고

- **변경 조건**: 6절의 8대 반례 중 하나를 최소 재현 테스트로 반증하기 전에는 아키텍처·손실·채점식을 수정하지 않는다.
- **단일 변수 실험 원칙**: 입력·데이터·손실·배치·디바이스를 한 실험에서 동시에 바꾸지 않는다.
- **필수 보고 5항목**: 모든 실험 보고에는 반드시 ① **필터 OFF(신경망 단독) 성적**, ② **필터 ON 성적**, ③ **교사 자체 성적**, ④ **Dev-Val vs Locked Test 구분**, ⑤ **GPU VRAM 및 추론 p99/max 지연**을 빠짐없이 기재한다.

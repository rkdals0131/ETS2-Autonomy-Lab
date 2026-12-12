[문서](../README.md) › [규칙 기반 주행](README.md) › 48 표준 접근과의 비교

# 48 교차로·회전교차로·합류·차선 변경: 표준 접근과의 비교

2026-12-12 조사입니다. 교차로 양보([39](39_junction_conflicts.md)), 차선 변경([32](32_behavior_planner.md))의 규칙은 게임 측정과 우리 sim에서 직접 만들었고, 문헌이나 다른 스택에서 출발하지 않았습니다. 사용자가 이 점을 짚어(덧대기식 수정이 아닌가), 교통공학·교통 시뮬레이션·공개 자율주행 스택·연구가 같은 상황에서 고른 방식을 조사해 우리 규칙과 맞댔습니다. 표시: ✔ 원문(문서·소스·논문)을 읽고 확인함, △ 2차 자료나 기억(값으로 쓰기 전에 확인할 것).

## 결론

- **교차로 양보의 구조는 표준과 같습니다.** 자차가 충돌 구역을 차지하는 시간 창과 상대의 창을 여유를 두고 겹쳐 보는 방식은 SUMO 교차로 모델(✔ `MSLink.cpp`, 여유 `jmTimegapMinor` 1 s)과 Autoware intersection 모듈(✔ 상대가 들어오기 전 3 s, 나간 뒤 2 s, 0.5 s 이어져야 출발)과 같습니다. 우리 여유 1–2 s는 그 사이이고 예측 오차 측정에서 왔습니다.
- **상대 감속 허용은 RSS의 생각과 같습니다.** RSS 정의 17의 둘째 항(✔ arXiv:1708.06374 3.7절): 우선 차가 반응 시간 뒤 정해진 감속으로 비우선 차 뒤에 남을 수 있으면 비우선 차가 들어가도 됩니다. "우선권은 주어지는 것이지 빼앗는 것이 아니다." RSS 제안값은 상대 반응 2 s, 감속 4 m/s²입니다(✔ ad-rss-lib). Autoware와 Apollo에는 상대가 우리 때문에 감속하는 모델이 없습니다.
- **기다릴수록 허용 감속을 올리는 규칙은 표준보다 훨씬 빠릅니다.** 우리: 5–15 s에 1.0 → 2.0 m/s²(2026-12-11 사용자 결정). SUMO `impatience`: 대기/180 s × 상대 감속(✔ 소스·문서, 기본 0). 이스라엘 회전교차로 7곳 관측: 대기 6.7 s마다 받아들이는 틈이 0.1 s 줄어듦(✔ Polus 외 2005, EJTIR 5(1)). 사용자 결정이라 유지하고, 이 차이를 알고 정한 것으로 둡니다.
- **사람 트럭 운전자는 자기가 구역을 비우는 시간보다 짧은 틈에 들어갑니다.** 미국 회전교차로 6곳의 트럭 2,626건에서 임계 틈은 5.4 s(WB-40)–6.4 s(WB-92D)였습니다(✔ 오리건 DOT 2024, Raff 방법). HCM6의 1차로 회전교차로 승용차 값은 5.0 s입니다(✔ 위스콘신 DOT 2020 보고서 표). 선 트럭은 원 위 차가 맞춰 줘야 들어갈 수 있다는 뜻이고, 상대 감속 허용이 그 역할입니다.
- **원 위 차가 출구로 나가는 것을 사람은 씁니다.** 나가는 차를 고려하면 임계 틈이 4.4–4.8 s에서 3.8–4.3 s로 줄었습니다(✔ 위스콘신 보고서). `yield_use_intent`를 `on`으로 바꾸는 방향과 맞습니다.
- **진입로 흐름:** Autoware roundabout 모듈은 원 안의 충돌 차로만 주의 영역으로 봅니다(✔ 문서; 진입로 상류를 포함하는지는 확인 못 함 △). 표준도 진입로 흐름을 더하지 않습니다.
- **근거 없이 표준과 크게 다른 곳은 둘입니다.**
  - 차선 변경 간격(`control/lane_gap.hpp`): 같은 속도의 뒤차에게 트럭 뒤끝에서 5 m만 요구합니다(✔ 코드: 뒤 `5 + 3 × max(0, 뒤차 속도 − 우리 속도)`). Autoware 실행 단계 검사(✔ 반응 2.0 s + 여유 1.0 s, 양쪽 −1.0 m/s²)는 같은 속도 22 m/s에서 22 × 3.0 = 66 m를 요구합니다. MOBIL의 안전 조건(새 뒤차 감속 ≤ `b_safe` 4 m/s²)도 수십 m 쪽입니다. 우리 sim 교통도 이미 MOBIL `b_safe` 4를 씁니다.
  - 구역 15 m 안에서 3 s 넘게 선 상대를 양보 중으로 보고 세지 않는 규칙: Autoware는 선 상대를 양보 중으로 보면서도 들어가지 않고(✔ `yield_stuck`), Apollo는 8 s 넘게 기다렸고 남은 감시 차가 한 대 이하일 때만 그 차를 두고 갑니다(✔ `stop_sign_unprotected`). 3 s의 출처는 문서에 없습니다. 게임 AI가 양보를 거두는 시간 `ai_yield_timeout`이 3–5 s라([research/ai_reaction](../../research/ai_reaction/README.md)) 우리 3 s 출발과 겹칠 수 있습니다.
- **같은 값 흐름의 선착순**은 교착 회피로만 정했습니다. 독일 StVO §8은 오른쪽 우선이고(△), 게임 AI가 어느 규칙을 쓰는지 확인하지 않았습니다.

## 유지하는 것과 근거

| 우리 규칙 | 표준 | 근거 |
|---|---|---|
| 점유 창 겹침, 트럭 점유를 직접 셈 | SUMO, Autoware와 같은 구조 | 측정 |
| 여유 1.0 + 0.2 t, 최대 2 s | SUMO 1 s, Autoware 3/2 s | 측정, sim |
| 출발 0.75 s + 0.7 m/s² | Autoware는 정지 출발 모델 없음, SUMO trailer 가속 1.0 | 측정(풀림 네 번에 0.3 s 안) |
| 반응 0.6 s + 2.5 m/s² | Autoware 통과 판단선 2.8 m/s²·지연 0 s, ad-rss 자차 반응 1 s | 측정, 사용자 결정 |
| 정지 위치 충돌 지점 − 반경 − 3.0 m | Autoware 3.0 m(교차로), 1.5 m(회전교차로) | 측정 |
| creep 없음 | Autoware는 가림이 있을 때만(우리는 GT라 가림 없음) | 같음 |
| 상대 감속 허용 1.0 m/s² | RSS 정의 17-2 | 측정(AI 0.8–1.2), 사용자 결정 |
| 대기에 따른 증가 5–15 s | SUMO, 사람 관측은 훨씬 느림 | 사용자 결정 |
| 깜빡이 뒤 3 s | Autoware 준비 2–4 s | 범위 안 |

## 표준을 기준선으로 sim에서 비교할 것

모두 원시 값을 나란히 놓고 사용자와 판단합니다. 새 자동 판정 문턱은 만들지 않고, 기준선의 값은 출처의 값입니다. 검증 주행은 고칠 때 쓴 주행과 나눕니다.

1. **차선 변경 간격**(근거 없음, 가장 큼). 기준선 A: Autoware 실행 단계 검사 그대로(반응 2.0 s, 여유 1.0 s, −1.0/−1.0 m/s², 최소 3.0 m, 예측 경로를 0.5 s 간격으로 검사 — 한 순간 판정이라는 [43](43_prediction_aware_planning.md)의 지적도 함께 다룸). 기준선 B: MOBIL 안전 조건(새 뒤차 IDM 가속 ≥ −4 m/s²). 장소: `apps/sim` 고속도로, sim_city 출구·차로 끝. 볼 값: 변경 수와 실패, 놓친 출구, 새 뒤차 최소 가속과 시간 간격, 새 앞차 시간 간격, 접촉.
2. **선 상대 3 s 무시**(근거 없음, 안전 쪽 위험). 기준선 A: Autoware `yield_stuck`(선 상대를 양보 중으로 보되 들어가지 않음). 기준선 B: Apollo(8 s 넘게 기다렸고 남은 차가 한 대 이하일 때만). 볼 값: 대기, 무시한 차가 트럭 진입 뒤 출발한 횟수, 접촉, 충돌 지점 최소 PET.
3. **회전교차로 진입 고정 임계 틈.** 원 위 다음 차가 충돌 지점에 닿기까지 남은 시간 ≥ t_c이면 들어감. t_c는 트럭 5.4–6.4 s(오리건), 승용차 5.0 s(HCM6). 볼 값: 대기, AI가 실제로 낸 최대 감속(우리 허용 1.0–2.0을 넘는지), 최소 PET, 양보 ACC 비상, 접촉.
4. **상대 감속 허용을 RSS 정의 17-2 그대로**(상대 반응 2 s, 감속 4 m/s²). 볼 값: 대기, AI 실제 최대 감속, 최소 PET, 접촉. 게임 AI 실측(0.8–1.2 m/s²)과 RSS 책임 경계의 차이를 봅니다.
5. **같은 값 흐름**: 먼저 게임 기록과 research/ai_reaction으로 AI가 오른쪽 우선을 쓰는지 확인하고, 쓴다면 SUMO `right_before_left`를 기준선으로 비교합니다.
6. **막힌 교통의 차로 끝**(시내 차로 감소, 공사 구간; 가속 차로는 뺌): StVO §7(4)·SUMO zipper(끝 직전까지 유지, 본선 차 한 대씩 번갈아). 볼 값: 합류까지 시간, 본선 차 최대 감속, 끝에서 선 횟수.

추월(10 km/h, 8 s)과 keep right는 `apps/sim`의 `idm_mobil` 정책이 이미 표준 기준선입니다.

## 출처

- SUMO: [교차로](https://sumo.dlr.de/docs/Simulation/Intersections.html), [차종 정의](https://sumo.dlr.de/docs/Definition_of_Vehicles%2C_Vehicle_Types%2C_and_Routes.html), [기본값](https://sumo.dlr.de/docs/Vehicle_Type_Parameter_Defaults.html), [소스 microsim](https://github.com/eclipse-sumo/sumo/tree/main/src/microsim), [LC2013 발표](https://eclipse.dev/sumo/documents/2014/Presentation_LC2013_JakobErdmann.pdf)
- Autoware: [intersection](https://autowarefoundation.github.io/autoware_universe/main/planning/behavior_velocity_planner/autoware_behavior_velocity_intersection_module/), [roundabout](https://autowarefoundation.github.io/autoware_universe/main/planning/behavior_velocity_planner/autoware_behavior_velocity_roundabout_module), [lane change 설정](https://github.com/autowarefoundation/autoware_universe/blob/main/planning/behavior_path_planner/autoware_behavior_path_lane_change_module/config/lane_change.param.yaml), [안전 검사](https://autowarefoundation.github.io/autoware_universe/main/planning/behavior_path_planner/autoware_behavior_path_planner_common/docs/behavior_path_planner_safety_check/)
- Apollo: [stop_sign_unprotected](https://github.com/ApolloAuto/apollo/tree/master/modules/planning/scenarios/stop_sign_unprotected), [yield_sign](https://github.com/ApolloAuto/apollo/tree/master/modules/planning/scenarios/yield_sign)
- RSS: [arXiv:1708.06374](https://arxiv.org/abs/1708.06374), [ad-rss-lib 파라미터](https://intel.github.io/ad-rss-lib/ad_rss/Appendix-ParameterDiscussion)
- MOBIL·IDM: Kesting, Treiber, Helbing 2007 TRR 1999(원문 못 읽음 △), [데모 코드](https://github.com/movsim/traffic-simulation-de)
- 교통공학: [HCM TWSC 값(PTV Visum 도움말)](https://cgi.ptvgroup.com/vision-help/VISUM_2025_ENG/Content/1_Benutzermodell%20IV/1_5_Vorfahrtsgeregelte%20Knoten.htm), [AASHTO 교차로 시거 틈(TxDOT)](https://www.txdot.gov/manuals/des/rdw/chapter-13--intersections/13-5-intersection-sight-distance/13-5-2-case-b-intersections-with-stop-control-on-t.html), [위스콘신 DOT 2020 회전교차로 분석](https://wisconsindot.gov/dtsdManuals/traffic-ops/programs/analysis/roundabout-analysis.pdf), [오리건 DOT 2024 트럭 회전교차로 진입](https://oregon.gov/odot/Planning/Documents/TruckAccess_into_Roundabouts_Final_Research_Note.pdf), [Polus 외 2005](https://journals.open.tudelft.nl/ejtir/article/view/4329), [StVO §7](https://www.gesetze-im-internet.de/stvo_2013/__7.html)
- 연구: 멈춤 로봇 문제와 협조 합류 [arXiv:1906.11021](https://arxiv.org/abs/1906.11021), 밀집 합류 협상 [arXiv:1909.12914](https://arxiv.org/abs/1909.12914), 회전교차로·T자 계획 비교 [arXiv:2412.06405](https://arxiv.org/abs/2412.06405), Hubmann 외 2018 IEEE T-IV 3(1)(POMDP 교차로 △)

## 남은 것

- HCM 원문과 MOBIL 원 논문은 읽지 못했습니다(값은 2차 자료).
- 트럭의 진입로 합류 수치 연구와 유럽 회전교차로의 트럭 임계 틈 자료는 찾지 못했습니다. 위 트럭 값은 모두 미국 자료입니다.

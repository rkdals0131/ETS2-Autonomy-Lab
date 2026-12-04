# 지도 전체 회사 야드 대량 시험의 표 (mass_report.py가 만듦; 설명은 mass_test.md)

회사 item 807개 중 입구가 없는 52개(자리 Load 119, 쉬움 59, 보통 42, 어려움 39)는 돌리지 않았습니다(원인 '입구 없음': no_outline 39, off_outline 13). 실행 1334개.

### 장면·난이도별 성공률 (모형 measured)

| 장면 | 실행 | 성공 | 성공률 (95% 구간) | 엄격 기준 | 첫 계획 성공 | 거친 단계로 찾음 | 재계획 있음 | 전환 수 중앙값 / 최대 | 최대 꺾임각 ° | 최대 침범 m | 주행 거리 중앙값 m | 걸린 시간 중앙값 s |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 주차 쉬움 | 754 | 706 | 93.6 % (92–95) | 667 | 706 | 133 | 0 | 0 / 6 | 53 | 0.00 | 53 | 47 |
| 주차 보통 | 120 | 111 | 92.5 % (86–96) | 109 | 111 | 37 | 0 | 1 / 5 | 52 | 0.00 | 105 | 98 |
| 주차 어려움 | 120 | 101 | 84.2 % (77–90) | 100 | 101 | 46 | 0 | 1 / 5 | 51 | 0.00 | 114 | 108 |
| 연결 | 120 | 114 | 95.0 % (90–98) | 114 | 114 | 1 | 0 | 1 / 5 | 0 | 0.00 | 74 | 85 |
| 나가기 | 120 | 106 | 88.3 % (81–93) | 106 | 106 | 13 | 0 | 0 / 4 | 53 | 0.00 | 79 | 64 |
| 전체 | 1234 | 1138 | 92.2 % (91–94) | 1096 | 1138 | 230 | 0 | 0 / 6 | 53 | 0.00 | 65 | 63 |

### 계획 시간 (모형 measured; ms; 첫 계획 = 입구에서 정차한 채 한 번, 준비 = 목표마다 휴리스틱 표 두 개)

| 장면 | 첫 계획 p50 / p90 / p99 / 최대 | 시간 한도(20 s)에 걸림 | 확장 한도 | 준비 p50 / p90 / p99 | 준비 + 첫 계획 p50 / p90 / p99 | 성공한 실행의 계획 합 p50 / p90 / p99 |
|---|---|---|---|---|---|---|
| 주차 쉬움 | 128 / 5726 / 20060 / 25665 | 33 (4.4 %) | 0 | 1738 / 3760 / 11131 | 2542 / 10107 / 24216 | 112 / 4349 / 13789 |
| 주차 보통 | 1690 / 6573 / 20016 / 25474 | 5 (4.2 %) | 0 | 1716 / 3082 / 8258 | 3505 / 10973 / 23403 | 1629 / 5644 / 12066 |
| 주차 어려움 | 3108 / 20008 / 23281 / 28722 | 18 (15.0 %) | 0 | 1696 / 3552 / 9381 | 5134 / 21505 / 26669 | 2048 / 6566 / 17311 |
| 연결 | 20 / 289 / 20047 / 22726 | 6 (5.0 %) | 0 | 1118 / 2912 / 4420 | 1265 / 3783 / 20959 | 19 / 107 / 2029 |
| 나가기 | 97 / 3630 / 18381 / 20046 | 2 (1.7 %) | 0 | 1221 / 2321 / 4016 | 1552 / 5405 / 19280 | 119 / 3598 / 8552 |
| 전체 | 166 / 6428 / 20071 / 28722 | 64 (5.2 %) | 0 | 1611 / 3501 / 10702 | 2484 / 10410 / 24130 | 154 / 4484 / 14141 |

### 끝 오차 (모형 measured; 닫힌 고리가 끝까지 간 실행)

주차는 판정점(킹핀 뒤 12.111 m)과 자리점, 나가기는 같은 점과 입구 밖 목표점, 연결은 5륜과 킹핀입니다. 판정은 주차 반경 1.2 m·10°(S23 후보), 나가기 반경 1.0 m·10°(이 시험의 기준), 연결 옆 0.25·앞뒤 0.5 m·5°(가정)입니다.

| 장면 | 끝까지 간 실행 | 판정 안 | 오차 m p50 / p90 / 최대 | 옆 최대 m | 앞뒤 최대 m | 방향 최대 ° | 0.3 m 안 | 0.3–0.6 m | 0.6–1.2 m | 1.2 m 밖 | 판정 반경 대비 p90 |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 주차 쉬움 | 706 | 706 | 0.08 / 0.27 / 0.38 | 0.38 | 0.09 | 3.1 | 662 | 44 | 0 | 0 | 22 % |
| 주차 보통 | 111 | 111 | 0.07 / 0.11 / 0.38 | 0.37 | 0.09 | 3.1 | 109 | 2 | 0 | 0 | 9 % |
| 주차 어려움 | 101 | 101 | 0.07 / 0.11 / 0.32 | 0.31 | 0.09 | 2.8 | 100 | 1 | 0 | 0 | 9 % |
| 연결 | 114 | 114 | 0.09 / 0.13 / 0.19 | 0.18 | 0.09 | 3.5 | 114 | 0 | 0 | 0 | 25 % |
| 나가기 | 106 | 106 | 0.08 / 0.26 / 0.41 | 0.40 | 0.09 | 3.3 | 99 | 7 | 0 | 0 | 26 % |

### 실패 원인 (모형 measured)

| 원인 | 주차 쉬움 | 주차 보통 | 주차 어려움 | 연결 | 나가기 | 합 |
|---|---|---|---|---|---|---|
| 시작이 충돌(차체가 막힌 칸에 걸침) | 15 | 4 | 1 | 0 | 10 | 30 |
| 목표 자세가 막힘 | 18 | 3 | 11 | 6 | 0 | 38 |
| 시작 둘레가 막힘(확장 2,000 미만에 경로 없음) | 0 | 0 | 0 | 0 | 2 | 2 |
| 시간 끝(20 s) | 15 | 2 | 7 | 0 | 2 | 26 |
| 실패 합 | 48 | 9 | 19 | 6 | 14 | 96 |
| 실행 | 754 | 120 | 120 | 120 | 120 | 1234 |

### 측정 모형 대 S24 연구 모형(쉬운 주차, 같은 100자리)

| 모형 | 성공 | 첫 계획 성공 | 첫 계획 ms p50 / p90 / 최대 | 확장 p50 | 재계획 있음 | 끝 오차 p50 / 최대 m | 최대 꺾임각 ° | 걸린 시간 p50 s |
|---|---|---|---|---|---|---|---|---|
| 측정 | 94/100 | 94 | 104 / 5327 / 20302 | 612 | 0 | 0.09 / 0.32 | 52 | 44 |
| S24 | 95/100 | 95 | 85 / 5869 / 20030 | 576 | 0 | 0.12 / 0.33 | 52 | 39 |

둘 다 성공 94, 측정만 성공 0, S24만 성공 1. 갈린 자리: finist_volkhov_3d28a43897dc0001 4(측정 plan: time limit, S24 성공)

두 모형 모두 계획한 94자리에서 측정/S24 비: 첫 계획 시간 중앙값 1.01, 확장 수 중앙값 1.00.

### 서술자별 실패(측정 모형, 실패 2개 이상)

| 서술자 | 야드 수(시험한) | 실행 | 실패 | 원인 |
|---|---|---|---|---|
| `/prefab/light_factory/light_factory.ppd` | 11 | 17 | 17 | 시작이 충돌 16, 시간 끝 1 |
| `/prefab2/depot/chemical_plant/chemical_plant_de.ppd` | 8 | 15 | 9 | 시간 끝 6, 시작이 충돌 2, 목표 자세가 막힘 1 |
| `/prefab2/container_plaza/container_plaza_01_it.ppd` | 3 | 6 | 6 | 목표 자세가 막힘 4, 시작이 충돌 2 |
| `/prefab2/ika/ika_01_fr.ppd` | 9 | 16 | 6 | 시간 끝 6 |
| `/prefab2/depot/car_factory/car_factory_01_at.ppd` | 4 | 5 | 5 | 시간 끝 4, 목표 자세가 막힘 1 |
| `/prefab2/depot/cement_works/cement_works_01_de.ppd` | 5 | 11 | 5 | 목표 자세가 막힘 5 |
| `/prefab2/rafinery/rafinery_01_it.ppd` | 4 | 6 | 5 | 목표 자세가 막힘 4, 시작이 충돌 1 |
| `/prefab2/depot/generic_warehouse/generic_warehouse_01_at.ppd` | 13 | 24 | 4 | 목표 자세가 막힘 3, 시작이 충돌 1 |
| `/prefab2/roadworks/roadworks_01b_fr.ppd` | 2 | 5 | 4 | 목표 자세가 막힘 4 |
| `/prefab2/oil_storage/oil_storage_balt.ppd` | 8 | 15 | 3 | 목표 자세가 막힘 2, 시작이 충돌 1 |
| `/prefab2/truck_dealer/scania/scania_truck_dealer_big_01_company.ppd` | 3 | 4 | 3 | 목표 자세가 막힘 3 |
| `/prefab/oil_storage/oil_storage_sc_01.ppd` | 6 | 11 | 2 | 시작 둘레가 막힘 2 |
| `/prefab2/depot/car_parts_factory/car_parts_factory_01_de.ppd` | 6 | 12 | 2 | 목표 자세가 막힘 1, 시작이 충돌 1 |
| `/prefab2/depot/car_parts_factory/car_parts_factory_02_de.ppd` | 2 | 2 | 2 | 시작이 충돌 2 |
| `/prefab2/depot/chemical_factory/chemical_factory_01_blkw.ppd` | 3 | 4 | 2 | 시작이 충돌 2 |
| `/prefab2/depot/construction_site/construction_site_02_blkw.ppd` | 4 | 8 | 2 | 목표 자세가 막힘 2 |
| `/prefab2/depot/wind_factory/wind_factory_01_de.ppd` | 2 | 5 | 2 | 시간 끝 2 |

### 실패가 둘 이상인 야드

| 야드 | 서술자 | 실패 / 실행 | 실패한 장면(원인) |
|---|---|---|---|
| cont_port_it_genova_077fb4bf8be60001 | `/prefab2/container_plaza/container_plaza_01_it.ppd` | 3 / 3 | 주차 쉬움(목표 자세가 막힘), 주차 어려움(목표 자세가 막힘), 나가기(시작이 충돌) |
| trameri_strasbourg_002935de7b8043f1 | `/prefab/light_factory/light_factory.ppd` | 3 / 3 | 주차 쉬움(시작이 충돌), 주차 보통(시작이 충돌), 나가기(시간 끝) |
| ai_ljubljana_4a12bcccd4863830 | `/prefab2/depot/car_parts_factory/car_parts_factory_01_de.ppd` | 2 / 3 | 연결(목표 자세가 막힘), 나가기(시작이 충돌) |
| batisse_road_bordeaux_054df36cec310001 | `/prefab2/roadworks/roadworks_01b_fr.ppd` | 2 / 2 | 주차 쉬움(목표 자세가 막힘), 주차 어려움(목표 자세가 막힘) |
| batisse_road_lemans_054ca24acca10001 | `/prefab2/roadworks/roadworks_01b_fr.ppd` | 2 / 3 | 주차 쉬움(목표 자세가 막힘), 주차 보통(목표 자세가 막힘) |
| cnp_duisburg_4e20e168d28f13f2 | `/prefab2/rafinery/rafinery_01_it.ppd` | 2 / 2 | 주차 쉬움(목표 자세가 막힘), 나가기(시작이 충돌) |
| cont_port_it_trieste_4a12bccc38860c00 | `/prefab2/container_plaza/container_plaza_01_it.ppd` | 2 / 2 | 주차 쉬움(목표 자세가 막힘), 나가기(시작이 충돌) |
| fcp_graz_42bf29e07f8f829e | `/prefab2/depot/car_factory/car_factory_01_at.ppd` | 2 / 2 | 주차 쉬움(목표 자세가 막힘), 주차 보통(시간 끝) |
| gnt_kristiansand_59e5f0f40e270001 | `/prefab2/depot/generic_warehouse/generic_warehouse_01_at.ppd` | 2 / 4 | 주차 어려움(목표 자세가 막힘), 연결(목표 자세가 막힘) |
| ika_bohag_brest_04bdf67d3f050001 | `/prefab2/ika/ika_01_fr.ppd` | 2 / 3 | 주차 쉬움(시간 끝), 주차 보통(시간 끝) |
| ns_oil_amsterdam_574dfa1dcd110357 | `/prefab2/depot/chemical_plant/chemical_plant_de.ppd` | 2 / 3 | 주차 쉬움(시간 끝), 나가기(시작이 충돌) |
| ns_oil_hamburg_4cd14de4e72604c0 | `/prefab2/oil_storage/oil_storage_balt.ppd` | 2 / 4 | 연결(목표 자세가 막힘), 나가기(시작이 충돌) |
| trameri_budapest_002935de15e0c3f5 | `/prefab/light_factory/light_factory.ppd` | 2 / 2 | 주차 쉬움(시작이 충돌), 주차 보통(시작이 충돌) |
| trameri_swansea_002935de93c0993e | `/prefab/light_factory/light_factory.ppd` | 2 / 2 | 주차 쉬움(시작이 충돌), 주차 보통(시작이 충돌) |
| trameri_szeged_013b14cb04400127 | `/prefab/light_factory/light_factory.ppd` | 2 / 2 | 주차 쉬움(시작이 충돌), 주차 어려움(시작이 충돌) |
| trameri_wroclaw_002935de40b035b2 | `/prefab/light_factory/light_factory.ppd` | 2 / 2 | 주차 쉬움(시작이 충돌), 주차 보통(시작이 충돌) |
| wgcc_brussel_589d79d7ea9a0001 | `/prefab2/depot/chemical_plant/chemical_plant_de.ppd` | 2 / 2 | 주차 쉬움(시간 끝), 나가기(시작이 충돌) |

### 쉬운 주차 실패 전부

| 야드 | 서술자 | 자리 | 원인 | 첫 계획 까닭 / 마지막 까닭 | 첫 계획 ms | 확장 | 자리 상자 막힘 / 윤곽 밖 | 시작 여유 0.15 m | 목표 거리 m |
|---|---|---|---|---|---|---|---|---|---|
| batisse_road_bordeaux_054df36cec310001 | `/prefab2/roadworks/roadworks_01b_fr.ppd` | 1 | 목표 자세가 막힘 | time limit / plan: time limit | 20018 | 212224 | 0.91 / 0.00 | 예 | 11 |
| batisse_road_lemans_054ca24acca10001 | `/prefab2/roadworks/roadworks_01b_fr.ppd` | 1 | 목표 자세가 막힘 | time limit / plan: time limit | 20026 | 246272 | 0.91 / 0.00 | 예 | 11 |
| cnp_duisburg_4e20e168d28f13f2 | `/prefab2/rafinery/rafinery_01_it.ppd` | 5 | 목표 자세가 막힘 | time limit / plan: time limit | 24697 | 202496 | 0.43 / 0.00 | 예 | 124 |
| cnp_nurnberg_4b0edd58a3ac07c4 | `/prefab2/rafinery/rafinery_01_it.ppd` | 5 | 목표 자세가 막힘 | time limit / plan: time limit | 20012 | 331264 | 0.43 / 0.00 | 예 | 124 |
| cnp_wien_42bf29e0f1cfbc4f | `/prefab2/rafinery/rafinery_01_it.ppd` | 5 | 목표 자세가 막힘 | time limit / plan: time limit | 20031 | 239616 | 0.43 / 0.00 | 예 | 124 |
| cont_port_duisburg_4e20e1680b8f0b9e | `/prefab2/container_plaza/container_plaza_01_it.ppd` | 3 | 목표 자세가 막힘 | time limit / plan: time limit | 20042 | 121600 | 1.00 / 0.00 | 예 | 166 |
| cont_port_it_genova_077fb4bf8be60001 | `/prefab2/container_plaza/container_plaza_01_it.ppd` | 3 | 목표 자세가 막힘 | time limit / plan: time limit | 20007 | 329472 | 1.00 / 0.00 | 예 | 166 |
| cont_port_it_trieste_4a12bccc38860c00 | `/prefab2/container_plaza/container_plaza_01_it.ppd` | 3 | 목표 자세가 막힘 | time limit / plan: time limit | 20027 | 272896 | 1.00 / 0.00 | 예 | 166 |
| fcp_graz_42bf29e07f8f829e | `/prefab2/depot/car_factory/car_factory_01_at.ppd` | 3 | 목표 자세가 막힘 | time limit / plan: time limit | 20151 | 362496 | 1.00 / 0.00 | 예 | 72 |
| kivisydan_lappeenranta_4f729136693700fc | `/prefab2/depot/cement_works/cement_works_01_de.ppd` | 3 | 목표 자세가 막힘 | time limit / plan: time limit | 20003 | 204800 | 1.00 / 0.00 | 예 | 78 |
| novoneft_kirishi_3ab0ab8ceaa50001 | `/prefab2/rafinery/rafinery_01_it.ppd` | 5 | 목표 자세가 막힘 | time limit / plan: time limit | 20027 | 267008 | 0.44 / 0.00 | 예 | 124 |
| sanbuild_cem_aarhus_577073c546270001 | `/prefab2/depot/cement_works/cement_works_01_de.ppd` | 3 | 목표 자세가 막힘 | time limit / plan: time limit | 20012 | 290304 | 1.00 / 0.00 | 예 | 37 |
| sanbuild_cem_dortmund_4e20e168a60f232b | `/prefab2/depot/cement_works/cement_works_01_de.ppd` | 3 | 목표 자세가 막힘 | time limit / plan: time limit | 20013 | 188928 | 1.00 / 0.00 | 예 | 78 |
| sanbuild_cem_frankfurt_49ce0de4b98f1560 | `/prefab2/depot/cement_works/cement_works_01_de.ppd` | 3 | 목표 자세가 막힘 | time limit / plan: time limit | 20013 | 290048 | 1.00 / 0.00 | 예 | 37 |
| sanbuild_cem_hannover_45f875f099ec0001 | `/prefab2/depot/cement_works/cement_works_01_de.ppd` | 3 | 목표 자세가 막힘 | time limit / plan: time limit | 20034 | 196864 | 1.00 / 0.00 | 예 | 37 |
| scania_dlr_hannover_456b66b0c3ec352d | `/prefab2/truck_dealer/scania/scania_truck_dealer_big_01_company.ppd` | 0 | 목표 자세가 막힘 | time limit / plan: time limit | 20033 | 338176 | 1.00 / 0.00 | 예 | 66 |
| scania_dlr_manchester_002935de08509c58 | `/prefab2/truck_dealer/scania/scania_truck_dealer_big_01_company.ppd` | 0 | 목표 자세가 막힘 | time limit / plan: time limit | 20055 | 133120 | 1.00 / 0.00 | 예 | 66 |
| scania_dlr_stockholm_027f8aa507fa0651 | `/prefab2/truck_dealer/scania/scania_truck_dealer_big_01_company.ppd` | 0 | 목표 자세가 막힘 | time limit / plan: time limit | 20029 | 312320 | 1.00 / 0.00 | 예 | 66 |
| ai_hannover_456b66b0412c3c4c | `/prefab2/depot/car_parts_factory/car_parts_factory_02_de.ppd` | 3 | 시작이 충돌 | no path / plan: no path | 1 | 1 | 0.00 / 0.00 | 아니오 | 98 |
| ai_kassel_54ce3600ef8f0471 | `/prefab2/depot/car_parts_factory/car_parts_factory_02_de.ppd` | 3 | 시작이 충돌 | no path / plan: no path | 1 | 1 | 0.00 / 0.00 | 아니오 | 98 |
| nbfc_berlin_5731ab8b078f48c7 | `/prefab2/depot/chemical_factory/chemical_factory_01_blkw.ppd` | 3 | 시작이 충돌 | no path / plan: no path | 2 | 1 | 0.00 / 0.00 | 아니오 | 17 |
| trameri_brno_002935de05703f24 | `/prefab/light_factory/light_factory.ppd` | 3 | 시작이 충돌 | no path / plan: no path | 1 | 1 | 0.00 / 0.00 | 아니오 | 30 |
| trameri_budapest_002935de15e0c3f5 | `/prefab/light_factory/light_factory.ppd` | 3 | 시작이 충돌 | no path / plan: no path | 1 | 1 | 0.00 / 0.00 | 아니오 | 30 |
| trameri_carlisle_002935de9a8097db | `/prefab/light_factory/light_factory.ppd` | 3 | 시작이 충돌 | no path / plan: no path | 1 | 1 | 0.00 / 0.00 | 아니오 | 30 |
| trameri_krakow_002935dfe650e4a8 | `/prefab/light_factory/light_factory.ppd` | 3 | 시작이 충돌 | no path / plan: no path | 2 | 1 | 0.00 / 0.00 | 아니오 | 30 |
| trameri_lille_002935def6104e9b | `/prefab/light_factory/light_factory.ppd` | 3 | 시작이 충돌 | no path / plan: no path | 2 | 1 | 0.00 / 0.00 | 아니오 | 30 |
| trameri_liverpool_002935de5f409e17 | `/prefab/light_factory/light_factory.ppd` | 3 | 시작이 충돌 | no path / plan: no path | 1 | 1 | 0.00 / 0.00 | 아니오 | 30 |
| trameri_plymouth_002935deb200aea8 | `/prefab/light_factory/light_factory.ppd` | 3 | 시작이 충돌 | no path / plan: no path | 3 | 1 | 0.00 / 0.00 | 아니오 | 30 |
| trameri_strasbourg_002935de7b8043f1 | `/prefab/light_factory/light_factory.ppd` | 3 | 시작이 충돌 | no path / plan: no path | 6 | 1 | 0.00 / 0.00 | 아니오 | 30 |
| trameri_swansea_002935de93c0993e | `/prefab/light_factory/light_factory.ppd` | 3 | 시작이 충돌 | no path / plan: no path | 1 | 1 | 0.00 / 0.00 | 아니오 | 30 |
| trameri_szeged_013b14cb04400127 | `/prefab/light_factory/light_factory.ppd` | 3 | 시작이 충돌 | no path / plan: no path | 2 | 1 | 0.00 / 0.00 | 아니오 | 30 |
| trameri_wroclaw_002935de40b035b2 | `/prefab/light_factory/light_factory.ppd` | 3 | 시작이 충돌 | no path / plan: no path | 2 | 1 | 0.00 / 0.00 | 아니오 | 30 |
| wgcc_aarhus_57707619d4270001 | `/prefab2/depot/chemical_factory/chemical_factory_01_blkw.ppd` | 3 | 시작이 충돌 | no path / plan: no path | 9 | 1 | 0.00 / 0.00 | 아니오 | 17 |
| bcp_munchen_573123a4238f07cf | `/prefab2/depot/car_factory/car_factory_01_at.ppd` | 2 | 시간 끝 | time limit / plan: time limit | 20035 | 220416 | 0.11 / 0.00 | 예 | 32 |
| bcp_stuttgart_49cdd6b49e0f1210 | `/prefab2/depot/car_factory/car_factory_01_at.ppd` | 2 | 시간 끝 | time limit / plan: time limit | 20066 | 170240 | 0.11 / 0.00 | 예 | 32 |
| fcp_dusseldorf_4e20e164c08f06fb | `/prefab2/depot/car_factory/car_factory_01_at.ppd` | 2 | 시간 끝 | time limit / plan: time limit | 20020 | 196608 | 0.11 / 0.00 | 예 | 32 |
| finist_volkhov_3d28a43897dc0001 | `/prefab2/depot/logistic/logistic_01_rus_1.ppd` | 4 | 시간 끝 | time limit / plan: time limit | 20302 | 65536 | 0.00 / 0.00 | 예 | 73 |
| ika_bohag_brest_04bdf67d3f050001 | `/prefab2/ika/ika_01_fr.ppd` | 4 | 시간 끝 | time limit / plan: time limit | 25665 | 383744 | 0.00 / 0.00 | 예 | 163 |
| ika_bohag_clermont_0562d389b7010001 | `/prefab2/ika/ika_01_fr.ppd` | 4 | 시간 끝 | time limit / plan: time limit | 20036 | 376832 | 0.00 / 0.00 | 예 | 163 |
| ika_bohag_montpellier_05227df7d9710001 | `/prefab2/ika/ika_01_fr.ppd` | 4 | 시간 끝 | time limit / plan: time limit | 20014 | 433664 | 0.00 / 0.00 | 예 | 163 |
| ika_bohag_rennes_0522593633490001 | `/prefab2/ika/ika_01_fr.ppd` | 4 | 시간 끝 | time limit / plan: time limit | 20005 | 367872 | 0.00 / 0.00 | 예 | 163 |
| itcc_ostrava_002935df3a70e88e | `/prefab/heavy_factory/heavy_factory.ppd` | 4 | 시간 끝 | time limit / plan: time limit | 20271 | 80640 | 0.00 / 0.00 | 예 | 39 |
| ns_oil_aalborg_58441e2e62270001 | `/prefab2/depot/chemical_plant/chemical_plant_de.ppd` | 3 | 시간 끝 | time limit / plan: time limit | 20009 | 299776 | 0.00 / 0.00 | 예 | 109 |
| ns_oil_amsterdam_574dfa1dcd110357 | `/prefab2/depot/chemical_plant/chemical_plant_de.ppd` | 3 | 시간 끝 | time limit / plan: time limit | 20190 | 278016 | 0.00 / 0.00 | 예 | 109 |
| syschema_kavala_52c030839006155d | `/prefab2/depot/chemical_plant/chemical_plant_de.ppd` | 3 | 시간 끝 | time limit / plan: time limit | 20021 | 174336 | 0.00 / 0.00 | 예 | 109 |
| wgcc_brussel_589d79d7ea9a0001 | `/prefab2/depot/chemical_plant/chemical_plant_de.ppd` | 3 | 시간 끝 | time limit / plan: time limit | 20009 | 432128 | 0.00 / 0.00 | 예 | 109 |
| wgcc_frankfurt_49ce0de42c4f049e | `/prefab2/depot/chemical_plant/chemical_plant_de.ppd` | 3 | 시간 끝 | time limit / plan: time limit | 20009 | 419328 | 0.00 / 0.00 | 예 | 109 |
| wgcc_mannheim_573d1a1e27ac13f0 | `/prefab2/depot/chemical_plant/chemical_plant_de.ppd` | 3 | 시간 끝 | time limit / plan: time limit | 20225 | 133632 | 0.00 / 0.00 | 예 | 109 |

### 목표 자세가 막힌 실패 38개: 어느 몸체가, 꺾으면 비는가

- 막힌 몸체: 트랙터 침범이 전체 침범과 같은 것 38/38(트레일러 상자는 목표 자리로 비워져 있음). 침범 깊이 p50 2.37 m, 최대 2.57 m.
- 주차·나가기 32개 중 트레일러를 자리에 둔 채 트랙터를 킹핀 둘레로 −50..50°(5° 간격) 돌리면 침범 0이 되는 것 1, 0.25 m 이하 8.

| 야드 | 장면 | 자리 | 침범 m(곧게) | 꺾었을 때 최소 m(각 °) | 자리 상자 막힘(지울 앞) |
|---|---|---|---|---|---|
| ai_ljubljana_4a12bcccd4863830 | 연결 | 2 | 2.29 | 2.29 (0) | 0.84 |
| cnp_str_nis_4a12bcccf5c612c1 | 연결 | 0 | 0.09 | 0.09 (0) | 0.93 |
| gnt_kristiansand_59e5f0f40e270001 | 연결 | 2 | 1.75 | 1.75 (0) | 0.71 |
| ns_chem_kristiansand_029326a9f6f505a9 | 연결 | 0 | 0.65 | 0.65 (0) | 0.82 |
| ns_oil_hamburg_4cd14de4e72604c0 | 연결 | 0 | 0.09 | 0.09 (0) | 0.93 |
| wgcc_antwerp_574dedec3b1102d7 | 연결 | 0 | 1.29 | 1.29 (0) | 0.98 |
| batisse_road_bordeaux_054df36cec310001 | 주차 쉬움 | 1 | 2.55 | 0.86 (-50) | 0.91 |
| batisse_road_lemans_054ca24acca10001 | 주차 쉬움 | 1 | 2.53 | 0.94 (-50) | 0.91 |
| cnp_duisburg_4e20e168d28f13f2 | 주차 쉬움 | 5 | 1.16 | 0.15 (-25) | 0.43 |
| cnp_nurnberg_4b0edd58a3ac07c4 | 주차 쉬움 | 5 | 1.25 | 0.25 (-20) | 0.43 |
| cnp_wien_42bf29e0f1cfbc4f | 주차 쉬움 | 5 | 1.22 | 0.17 (-25) | 0.43 |
| cont_port_duisburg_4e20e1680b8f0b9e | 주차 쉬움 | 3 | 2.53 | 1.70 (-50) | 1.00 |
| cont_port_it_genova_077fb4bf8be60001 | 주차 쉬움 | 3 | 2.55 | 1.73 (-50) | 1.00 |
| cont_port_it_trieste_4a12bccc38860c00 | 주차 쉬움 | 3 | 2.55 | 1.66 (-50) | 1.00 |
| fcp_graz_42bf29e07f8f829e | 주차 쉬움 | 3 | 2.05 | 2.05 (0) | 1.00 |
| kivisydan_lappeenranta_4f729136693700fc | 주차 쉬움 | 3 | 2.51 | 0.53 (50) | 1.00 |
| novoneft_kirishi_3ab0ab8ceaa50001 | 주차 쉬움 | 5 | 1.22 | 0.17 (-25) | 0.44 |
| sanbuild_cem_aarhus_577073c546270001 | 주차 쉬움 | 3 | 2.50 | 0.53 (50) | 1.00 |
| sanbuild_cem_dortmund_4e20e168a60f232b | 주차 쉬움 | 3 | 2.55 | 0.55 (50) | 1.00 |
| sanbuild_cem_frankfurt_49ce0de4b98f1560 | 주차 쉬움 | 3 | 2.54 | 0.49 (50) | 1.00 |
| sanbuild_cem_hannover_45f875f099ec0001 | 주차 쉬움 | 3 | 2.51 | 0.53 (50) | 1.00 |
| scania_dlr_hannover_456b66b0c3ec352d | 주차 쉬움 | 0 | 1.38 | 0.05 (-50) | 1.00 |
| scania_dlr_manchester_002935de08509c58 | 주차 쉬움 | 0 | 1.35 | 0.05 (-50) | 1.00 |
| scania_dlr_stockholm_027f8aa507fa0651 | 주차 쉬움 | 0 | 1.34 | 0.05 (-50) | 1.00 |
| batisse_road_bordeaux_054df36cec310001 | 주차 어려움 | 3 | 2.55 | 0.45 (-50) | 1.00 |
| cont_port_it_genova_077fb4bf8be60001 | 주차 어려움 | 5 | 2.45 | 2.45 (0) | 1.00 |
| gnt_kristiansand_59e5f0f40e270001 | 주차 어려움 | 5 | 0.94 | 0.94 (0) | 0.10 |
| ika_bohag_aalborg_5ad7cfa47e860099 | 주차 어려움 | 9 | 2.55 | 2.45 (-30) | 1.00 |
| ika_bohag_groningen_5fce651756b90001 | 주차 어려움 | 9 | 2.54 | 2.46 (30) | 1.00 |
| itcc_maribor_4a12bccc5a06070a | 주차 어려움 | 7 | 2.01 | 0.00 (-30) | 0.47 |
| konstnr_hs_vasteraas_59b500ed36c30001 | 주차 어려움 | 5 | 2.57 | 2.42 (30) | 0.64 |
| lkwlog_luxembourg_574ddfa96c910225 | 주차 어려움 | 6 | 2.55 | 2.45 (-30) | 1.00 |
| nord_crown_aarhus_5770d2f0cd310001 | 주차 어려움 | 8 | 1.74 | 1.70 (-5) | 1.00 |
| transinet_mannheim_573d1a1dd7ac2e36 | 주차 어려움 | 5 | 0.95 | 0.95 (0) | 0.10 |
| vsk_kirishi_3de08244c1560001 | 주차 어려움 | 10 | 1.26 | 1.26 (0) | 1.00 |
| batisse_road_lemans_054ca24acca10001 | 주차 보통 | 2 | 2.51 | 1.08 (-50) | 1.00 |
| konstnr_hs_linkoping_5a9257d618a70001 | 주차 보통 | 4 | 2.55 | 1.45 (-50) | 1.00 |
| sanbuild_hms_salzburg_42bf29dc590f82f7 | 주차 보통 | 4 | 2.56 | 2.43 (-30) | 1.00 |

### 막은 다각형의 UI 지도 색(연구 추출기 `yard_extract`로 다시 읽음; 윤곽(Light, road_over) 뺌)

| 원인 | 장면 | 야드 | 자리 | 본 곳 | 덮은 다각형(색, 크기) |
|---|---|---|---|---|---|
| 시작 둘레가 막힘 | 나가기 | huilant_bordeaux_058005b1a2110001 | 1 | 자리(뒤끝에서 3–18.5 m) | 10 34×33 m |
| 목표 자세가 막힘 | 연결 | ai_ljubljana_4a12bcccd4863830 | 2 | 자리(뒤끝에서 3–18.5 m) | Dark 44×40 m |
| 목표 자세가 막힘 | 주차 쉬움 | batisse_road_bordeaux_054df36cec310001 | 1 | 자리(뒤끝에서 3–18.5 m) | Green 30×22 m |
| 목표 자세가 막힘 | 주차 어려움 | batisse_road_bordeaux_054df36cec310001 | 3 | 자리(뒤끝에서 3–18.5 m) | Green 81×7 m |
| 목표 자세가 막힘 | 주차 쉬움 | batisse_road_lemans_054ca24acca10001 | 1 | 자리(뒤끝에서 3–18.5 m) | Green 35×37 m |
| 목표 자세가 막힘 | 주차 보통 | batisse_road_lemans_054ca24acca10001 | 2 | 자리(뒤끝에서 3–18.5 m) | Green 35×37 m |
| 목표 자세가 막힘 | 주차 쉬움 | cnp_duisburg_4e20e168d28f13f2 | 5 | 자리(뒤끝에서 3–18.5 m) | 없음 |
| 목표 자세가 막힘 | 연결 | cnp_str_nis_4a12bcccf5c612c1 | 0 | 자리(뒤끝에서 3–18.5 m) | Dark 17×15 m |
| 목표 자세가 막힘 | 주차 쉬움 | cont_port_duisburg_4e20e1680b8f0b9e | 3 | 자리(뒤끝에서 3–18.5 m) | Dark 67×77 m |
| 목표 자세가 막힘 | 주차 쉬움 | cont_port_it_genova_077fb4bf8be60001 | 3 | 자리(뒤끝에서 3–18.5 m) | Dark 17×86 m |
| 목표 자세가 막힘 | 주차 어려움 | cont_port_it_genova_077fb4bf8be60001 | 5 | 자리(뒤끝에서 3–18.5 m) | Dark 17×74 m |
| 목표 자세가 막힘 | 주차 쉬움 | fcp_graz_42bf29e07f8f829e | 3 | 자리(뒤끝에서 3–18.5 m) | 10 72×31 m |
| 목표 자세가 막힘 | 주차 어려움 | gnt_kristiansand_59e5f0f40e270001 | 5 | 자리(뒤끝에서 3–18.5 m) | Dark 12×27 m |
| 목표 자세가 막힘 | 연결 | gnt_kristiansand_59e5f0f40e270001 | 2 | 자리(뒤끝에서 3–18.5 m) | Dark 61×55 m |
| 목표 자세가 막힘 | 주차 어려움 | ika_bohag_aalborg_5ad7cfa47e860099 | 9 | 자리(뒤끝에서 3–18.5 m) | 10 73×37 m; 10 120×46 m |
| 목표 자세가 막힘 | 주차 어려움 | itcc_maribor_4a12bccc5a06070a | 7 | 자리(뒤끝에서 3–18.5 m) | Dark 109×88 m |
| 목표 자세가 막힘 | 주차 쉬움 | kivisydan_lappeenranta_4f729136693700fc | 3 | 자리(뒤끝에서 3–18.5 m) | Dark 61×62 m |
| 목표 자세가 막힘 | 주차 보통 | konstnr_hs_linkoping_5a9257d618a70001 | 4 | 자리(뒤끝에서 3–18.5 m) | Dark 48×48 m |
| 목표 자세가 막힘 | 주차 어려움 | konstnr_hs_vasteraas_59b500ed36c30001 | 5 | 자리(뒤끝에서 3–18.5 m) | Dark 68×68 m |
| 목표 자세가 막힘 | 주차 어려움 | lkwlog_luxembourg_574ddfa96c910225 | 6 | 자리(뒤끝에서 3–18.5 m) | Dark 35×43 m |
| 목표 자세가 막힘 | 주차 어려움 | nord_crown_aarhus_5770d2f0cd310001 | 8 | 자리(뒤끝에서 3–18.5 m) | Dark 50×38 m |
| 목표 자세가 막힘 | 주차 쉬움 | novoneft_kirishi_3ab0ab8ceaa50001 | 5 | 자리(뒤끝에서 3–18.5 m) | 없음 |
| 목표 자세가 막힘 | 연결 | ns_chem_kristiansand_029326a9f6f505a9 | 0 | 자리(뒤끝에서 3–18.5 m) | 10 41×41 m |
| 목표 자세가 막힘 | 연결 | ns_oil_hamburg_4cd14de4e72604c0 | 0 | 자리(뒤끝에서 3–18.5 m) | Dark 16×17 m |
| 목표 자세가 막힘 | 주차 쉬움 | sanbuild_cem_aarhus_577073c546270001 | 3 | 자리(뒤끝에서 3–18.5 m) | Dark 60×58 m |
| 목표 자세가 막힘 | 주차 보통 | sanbuild_hms_salzburg_42bf29dc590f82f7 | 4 | 자리(뒤끝에서 3–18.5 m) | 10 64×60 m |
| 목표 자세가 막힘 | 주차 쉬움 | scania_dlr_hannover_456b66b0c3ec352d | 0 | 자리(뒤끝에서 3–18.5 m) | Green 23×76 m |
| 목표 자세가 막힘 | 주차 어려움 | transinet_mannheim_573d1a1dd7ac2e36 | 5 | 자리(뒤끝에서 3–18.5 m) | Dark 5×27 m |
| 목표 자세가 막힘 | 주차 어려움 | vsk_kirishi_3de08244c1560001 | 10 | 자리(뒤끝에서 3–18.5 m) | Dark 54×33 m |
| 목표 자세가 막힘 | 연결 | wgcc_antwerp_574dedec3b1102d7 | 0 | 자리(뒤끝에서 3–18.5 m) | Dark 37×34 m |
| 시작이 충돌 | 주차 쉬움 | ai_hannover_456b66b0412c3c4c | 3 | 입구 안 0.5–3.5 m | Dark 47×44 m |
| 시작이 충돌 | 나가기 | ai_ljubljana_4a12bcccd4863830 | 2 | 자리(뒤끝에서 3–18.5 m) | Dark 44×40 m |
| 시작이 충돌 | 나가기 | cnp_duisburg_4e20e168d28f13f2 | 2 | 자리(뒤끝에서 3–18.5 m) | Dark 17×24 m |
| 시작이 충돌 | 나가기 | cont_port_it_genova_077fb4bf8be60001 | 2 | 자리(뒤끝에서 3–18.5 m) | Dark 17×86 m |
| 시작이 충돌 | 나가기 | itcc_dortmund_4e20e168980f23bf | 1 | 자리(뒤끝에서 3–18.5 m) | Dark 112×93 m |
| 시작이 충돌 | 주차 쉬움 | nbfc_berlin_5731ab8b078f48c7 | 3 | 입구 안 0.5–3.5 m | Dark 15×15 m |
| 시작이 충돌 | 나가기 | ns_oil_amsterdam_574dfa1dcd110357 | 1 | 자리(뒤끝에서 3–18.5 m) | Dark 36×23 m |
| 시작이 충돌 | 나가기 | ns_oil_hamburg_4cd14de4e72604c0 | 0 | 자리(뒤끝에서 3–18.5 m) | Dark 16×17 m |
| 시작이 충돌 | 주차 쉬움 | trameri_brno_002935de05703f24 | 3 | 입구 안 0.5–3.5 m | 10 11×2 m |
| 시작이 충돌 | 주차 쉬움 | trameri_budapest_002935de15e0c3f5 | 3 | 입구 안 0.5–3.5 m | 10 12×4 m |
| 시작이 충돌 | 주차 보통 | trameri_budapest_002935de15e0c3f5 | 4 | 입구 안 0.5–3.5 m | 10 12×4 m |
| 시작이 충돌 | 주차 쉬움 | trameri_szeged_013b14cb04400127 | 3 | 입구 안 0.5–3.5 m | 10 2×11 m |
| 시작이 충돌 | 주차 어려움 | trameri_szeged_013b14cb04400127 | 5 | 입구 안 0.5–3.5 m | 10 2×11 m |
| 시작이 충돌 | 나가기 | transinet_frankfurt_49ce0de42acf2338 | 2 | 자리(뒤끝에서 3–18.5 m) | Dark 63×65 m |
| 시작이 충돌 | 주차 쉬움 | wgcc_aarhus_57707619d4270001 | 3 | 입구 안 0.5–3.5 m | Dark 14×13 m |
| 시작이 충돌 | 나가기 | wgcc_brussel_589d79d7ea9a0001 | 0 | 자리(뒤끝에서 3–18.5 m) | Dark 31×38 m |

색별 수: Dark 29, 10 11, Green 5(9·10은 추출기에 이름이 없는 색 번호)

### 지도 전체: 장애물 다각형 안에 선 자리(C6 파일 807개, custom 자리 뺌)

| 자리 | 수 | 트레일러 상자가 다각형 안 | 트랙터 자리(앞 15.5·18.5 m)가 다각형 안 |
|---|---|---|---|
| park_easy | 798 | 36 (4.5 %) | 44 (5.5 %) |
| park_medium | 911 | 83 (9.1 %) | 44 (4.8 %) |
| park_hard | 831 | 98 (11.8 %) | 105 (12.6 %) |
| load | 2500 | 256 (10.2 %) | 194 (7.8 %) |

이런 자리가 있는 야드 159곳. 장애물 다각형 5499개 중 자리(트레일러 상자)를 품은 것 240개.

### 무엇과 함께 실패가 느는가(측정 모형, 모든 장면)

| 묶음 | 실행 | 성공 | 시간 끝 | 시작 충돌·여유 | 첫 계획 ms p50 / p90 |
|---|---|---|---|---|---|
| 입구 node_joins_road | 525 | 472 (90 %) | 15 | 12 | 126 / 9683 |
| 입구 node_joins_prefab | 435 | 412 (95 %) | 10 | 2 | 192 / 8018 |
| 입구 prefab_exit | 274 | 254 (93 %) | 1 | 16 | 199 / 4734 |
| 입구를 10 m로 넓혀 찾음(outline_gap_m > 3) | 50 | 50 (100 %) | 0 | 0 | 405 / 3391 |
| 입구 1개 | 1042 | 966 (93 %) | 15 | 28 | 151 / 5798 |
| 입구 2개 이상 | 192 | 172 (90 %) | 11 | 2 | 382 / 14872 |
| 시작–목표 직선 거리 0–40 m | 591 | 567 (96 %) | 4 | 13 | 70 / 4188 |
| 시작–목표 직선 거리 40–70 m | 323 | 300 (93 %) | 3 | 7 | 243 / 5943 |
| 시작–목표 직선 거리 70–100 m | 205 | 188 (92 %) | 3 | 6 | 542 / 11904 |
| 시작–목표 직선 거리 100– m | 115 | 83 (72 %) | 16 | 4 | 3564 / 20029 |
| 격자 0.0–1.5 M칸 | 448 | 410 (92 %) | 7 | 18 | 105 / 7007 |
| 격자 1.5–4.0 M칸 | 707 | 654 (93 %) | 15 | 12 | 178 / 5911 |
| 격자 4.0– M칸 | 79 | 74 (94 %) | 4 | 0 | 664 / 17562 |
| 주차 쉬움: 자리점이 윤곽 밖 | 0 | – | – | – | – |
| 주차 쉬움: 자리 상자 절반 이상 윤곽 밖 | 0 | – | – | – | – |
| 주차 쉬움: 자리 상자 절반 이상 막힘(지울 앞) | 14 | 0 (0 %) | 0 | 0 | 20027 / 20051 |
| 주차 보통: 자리점이 윤곽 밖 | 0 | – | – | – | – |
| 주차 보통: 자리 상자 절반 이상 윤곽 밖 | 0 | – | – | – | – |
| 주차 보통: 자리 상자 절반 이상 막힘(지울 앞) | 6 | 3 (50 %) | 0 | 0 | 16068 / 22745 |
| 주차 어려움: 자리점이 윤곽 밖 | 0 | – | – | – | – |
| 주차 어려움: 자리 상자 절반 이상 윤곽 밖 | 0 | – | – | – | – |
| 주차 어려움: 자리 상자 절반 이상 막힘(지울 앞) | 8 | 0 (0 %) | 0 | 0 | 20010 / 21228 |
| 연결: 자리점이 윤곽 밖 | 0 | – | – | – | – |
| 연결: 자리 상자 절반 이상 윤곽 밖 | 0 | – | – | – | – |
| 연결: 자리 상자 절반 이상 막힘(지울 앞) | 8 | 2 (25 %) | 0 | 0 | 20032 / 20851 |
| 나가기: 자리점이 윤곽 밖 | 0 | – | – | – | – |
| 나가기: 자리 상자 절반 이상 윤곽 밖 | 0 | – | – | – | – |
| 나가기: 자리 상자 절반 이상 막힘(지울 앞) | 12 | 3 (25 %) | 0 | 9 | 1 / 981 |

### 흔한 서술자(회사 item 8곳 이상)의 성공(측정 모형, 모든 장면)

| 서술자 | 회사 item | 실행 | 성공 | 쉬운 주차 성공 | 첫 계획 ms p50 / 최대 | 실패 원인 |
|---|---|---|---|---|---|---|
| `/prefab/tradeaux_warehouse/tradeaux.ppd` | 25 | 42 | 42 | 25/25 | 130 / 4662 |  |
| `/prefab/warehouse_orange/warehouse_orange.ppd` | 21 | 39 | 39 | 21/21 | 3172 / 11586 |  |
| `/prefab/sellplan/sellplan.ppd` | 20 | 35 | 35 | 20/20 | 199 / 6227 |  |
| `/prefab2/depot/logistic/logistic_01_at.ppd` | 18 | 30 | 30 | 18/18 | 44 / 2996 |  |
| `/prefab/warehouse_small/warehouse_small.ppd` | 14 | 25 | 25 | 14/14 | 3781 / 14747 |  |
| `/prefab/logistic_company/logistic_company_sc_01.ppd` | 13 | 24 | 24 | 13/13 | 856 / 12563 |  |
| `/prefab2/load_unload_plaza/load_unload_plaza_sc.ppd` | 13 | 26 | 26 | 13/13 | 98 / 260 |  |
| `/prefab2/depot/generic_warehouse/generic_warehouse_01_at.ppd` | 13 | 24 | 20 | 13/13 | 5 / 20140 | 목표 자세가 막힘 3, 시작이 충돌 1 |
| `/prefab/nbfc/nbfc.ppd` | 13 | 20 | 20 | 13/13 | 552 / 13780 |  |
| `/prefab2/airport_cargo/airport_cargo_01_fr.ppd` | 12 | 20 | 20 | 12/12 | 38 / 2695 |  |
| `/prefab/logistic_company/logistic_company_sc_02.ppd` | 12 | 23 | 23 | 12/12 | 84 / 6460 |  |
| `/prefab/sawmill/sawmill_02.ppd` | 12 | 20 | 20 | 12/12 | 170 / 6480 |  |
| `/prefab/car_factory/car_factory.ppd` | 11 | 22 | 22 | 11/11 | 3911 / 8409 |  |
| `/prefab2/car_dealer/car_dealer_01_fr.ppd` | 11 | 15 | 15 | 11/11 | 28 / 9514 |  |
| `/prefab2/depot/grocery_warehouse/grocery_warehouse_01_at.ppd` | 11 | 17 | 17 | 11/11 | 2 / 3612 |  |
| `/prefab2/depot/supermarket/ika_01_de_1.ppd` | 11 | 17 | 16 | 11/11 | 46 / 20013 | 목표 자세가 막힘 1 |
| `/prefab/warehouse_grey/warehouse_large_grey_v2.ppd` | 11 | 17 | 17 | 11/11 | 152 / 2228 |  |
| `/prefab2/railway_terminal/railway_terminal_01_balt.ppd` | 11 | 18 | 18 | 11/11 | 39 / 4166 |  |
| `/prefab/light_factory/light_factory.ppd` | 11 | 17 | 0 | 0/11 | 1 / 20030 | 시작이 충돌 16, 시간 끝 1 |
| `/prefab2/sawmill/sawmill_balt.ppd` | 10 | 20 | 20 | 10/10 | 957 / 8426 |  |
| `/prefab/farm/farm.ppd` | 10 | 17 | 17 | 10/10 | 38 / 3106 |  |
| `/prefab2/marina/marina_plaza_01_fr.ppd` | 10 | 12 | 12 | 9/9 | 6 / 26 |  |
| `/prefab/car_dealer/car_dealer_sc_01.ppd` | 9 | 14 | 14 | 9/9 | 480 / 10760 |  |
| `/prefab2/depot/supermarket/supermarket_01_at.ppd` | 9 | 15 | 14 | 9/9 | 332 / 20033 | 목표 자세가 막힘 1 |
| `/prefab/logistic_company/logistic_company_sc_04.ppd` | 9 | 15 | 15 | 9/9 | 6039 / 11705 |  |
| `/prefab2/ika/ika_01_fr.ppd` | 9 | 16 | 10 | 5/9 | 3605 / 25665 | 시간 끝 6 |
| `/prefab2/depot/farm/farm_family_01_at_b.ppd` | 8 | 10 | 9 | 8/8 | 3595 / 20073 | 시간 끝 1 |
| `/prefab2/depot/chemical_plant/chemical_plant_de.ppd` | 8 | 15 | 6 | 2/8 | 5602 / 22726 | 시간 끝 6, 시작이 충돌 2, 목표 자세가 막힘 1 |
| `/prefab2/oil_storage/oil_storage_balt.ppd` | 8 | 15 | 12 | 8/8 | 1 / 20042 | 목표 자세가 막힘 2, 시작이 충돌 1 |
| `/prefab2/depot/river_port/river_port_01_blkw.ppd` | 8 | 14 | 14 | 8/8 | 109 / 5517 |  |
| `/prefab2/depot/farm/farm_animal_01_at.ppd` | 8 | 11 | 11 | 8/8 | 1 / 774 |  |
| `/prefab/farm/farm_2.ppd` | 8 | 12 | 12 | 8/8 | 26 / 91 |  |
| `/prefab2/supermarket/supermarket_01_fr.ppd` | 8 | 14 | 14 | 8/8 | 7 / 4200 |  |
| `/prefab2/depot/supermarket/supermarket_small_01_at.ppd` | 8 | 13 | 13 | 8/8 | 19 / 380 |  |
| `/prefab2/depot/construction_site/construction_site_basement_01_de.ppd` | 8 | 10 | 10 | 8/8 | 2099 / 14346 |  |
| `/prefab/meat_processing_co/meat_processing_co_sc.ppd` | 8 | 11 | 11 | 8/8 | 2 / 3779 |  |
| `/prefab2/depot/quarry/quarry_blke.ppd` | 8 | 16 | 16 | 8/8 | 3061 / 7362 |  |

### 시험한 장면이 셋 이상이고 모두 성공한 야드(준비 + 첫 계획 최대가 짧은 순, 앞 20개)

| 야드 | 서술자 | 장면 | 준비 + 첫 계획 최대 ms | 전환 수 최대 | 끝 오차 최대 m |
|---|---|---|---|---|---|
| eolo_lines_marseille_2fee5d0c44c30001 | `/prefab2/load_unload_plaza/load_unload_plaza_sc.ppd` | 주차 쉬움, 주차 보통, 주차 어려움 | 923 | 1 | 0.08 |
| ns_oil_goteborg_53fb8308fa271cb4 | `/prefab/oil_storage/oil_storage_sc_02.ppd` | 주차 쉬움, 주차 보통, 연결 | 1012 | 1 | 0.16 |
| lkwlog_magdeburg_54ce4bdf0f0f1067 | `/prefab2/depot/logistic/logistic_01_at.ppd` | 주차 쉬움, 연결, 나가기 | 1092 | 1 | 0.21 |
| polarislines_nynashamn_034d0b3b49000000 | `/prefab2/load_unload_plaza/load_unload_plaza_sc.ppd` | 주차 쉬움, 주차 어려움, 연결 | 1104 | 1 | 0.26 |
| marina_esbjerg_02be7097bd860105 | `/prefab2/marina/marina_plaza_sc.ppd` | 주차 쉬움, 주차 어려움, 나가기 | 1169 | 1 | 0.38 |
| marina_olbia_2c4fbc340c070001 | `/prefab2/marina/marina_plaza_01_fr.ppd` | 주차 쉬움, 주차 어려움, 연결 | 1214 | 1 | 0.23 |
| polarislines_hirtshals_034a41ee96e00001 | `/prefab2/load_unload_plaza/load_unload_plaza_sc.ppd` | 주차 쉬움, 주차 보통, 나가기 | 1231 | 1 | 0.11 |
| kaarfor_budapest_002935deacf0c2d2 | `/prefab/sellplan/sellplan.ppd` | 주차 쉬움, 주차 보통, 주차 어려움 | 2103 | 1 | 0.11 |
| sellplan_dresden_5731ab89be8f6275 | `/prefab2/depot/supermarket/supermarket_small_01_at.ppd` | 주차 쉬움, 연결, 나가기 | 2110 | 1 | 0.08 |
| euroacres_liverpool_002935deaaa0b4cc | `/prefab/farm/farm_2.ppd` | 주차 쉬움, 주차 어려움, 연결 | 2110 | 1 | 0.25 |
| voitureux_rennes_0662dfe0fb510001 | `/prefab2/car_factory/car_factory_01_fr.ppd` | 주차 쉬움, 주차 어려움, 연결 | 2248 | 1 | 0.10 |
| sanbuilders_nurnberg_49ce229824cf06d9 | `/prefab2/depot/construction/construction_01_blke.ppd` | 주차 쉬움, 주차 보통, 나가기 | 2253 | 1 | 0.13 |
| stokes_zurich_4e411320830f5131 | `/prefab2/depot/generic_warehouse/generic_warehouse_01_at.ppd` | 주차 쉬움, 연결, 나가기 | 2313 | 1 | 0.07 |
| nucleon_paluel_04d04c7481b30001 | `/prefab2/nuc_powerplant/nuc_powerplant_01_fr.ppd` | 주차 쉬움, 주차 보통, 연결, 나가기 | 2354 | 2 | 0.26 |
| tras_med_genova_077fb4ecc3e60001 | `/prefab2/logistic_company/logistic_company_01_it.ppd` | 주차 쉬움, 주차 어려움, 연결 | 2360 | 1 | 0.10 |
| ai_hamburg_4cd14de465a604b7 | `/prefab2/depot/car_parts_factory/car_parts_factory_01_de.ppd` | 주차 쉬움, 주차 보통, 주차 어려움 | 2535 | 1 | 0.16 |
| lkwlog_brno_002935ded2003f26 | `/prefab/warehouse_grey/warehouse_large_grey_v2.ppd` | 주차 쉬움, 주차 보통, 주차 어려움 | 2543 | 1 | 0.11 |
| transinet_szczecin_002935dede903267 | `/prefab/tradeaux_warehouse/tradeaux.ppd` | 주차 쉬움, 주차 어려움, 나가기 | 2562 | 1 | 0.15 |
| eurogoodies_kassel_54ce3600138f0d4d | `/prefab2/depot/grocery_warehouse/grocery_warehouse_01_at.ppd` | 주차 쉬움, 주차 보통, 주차 어려움 | 2568 | 1 | 0.07 |
| fle_toulouse_04c6302d46080001 | `/prefab2/airport_cargo/airport_cargo_01_fr.ppd` | 주차 쉬움, 주차 보통, 나가기 | 2845 | 1 | 0.29 |

(이런 야드는 모두 78곳)

### 시간 끝 실패의 재시도(계획 시간 한도 3배: 세밀 9 s, 전체 60 s, 재계획 24 s; 같은 부하)

| 묶음 | 재시도 | 성공 | 첫 계획 성공 | 첫 계획 ms p50 / 최대(성공한 것) | 여전히 시간 끝 | 다른 실패 |
|---|---|---|---|---|---|---|
| 전체 | 32 | 11 | 11 | 29061 / 50070 | 2 | 19 |
| 목표 자세가 막힘 | 6 | 0 | 0 | – / – | 1 | 5 |
| 목표 자세가 비어 있음 | 26 | 11 | 11 | 29061 / 50070 | 1 | 14 |

한도를 늘려 찾은 실행: finist_volkhov park_easy 4 13 s(확장 219,451, 성공); syschema_kavala park_easy 3 20 s(확장 381,943, 성공); gnt_helsingborg park_hard 5 21 s(확장 269,964, 성공); itcc_ostrava park_easy 4 22 s(확장 288,831, 성공); ika_bohag_rennes park_easy 4 26 s(확장 601,393, 성공); boisserie_lemans park_hard 6 29 s(확장 414,751, 성공); ns_oil_amsterdam park_easy 3 30 s(확장 453,694, 성공); ns_oil_aalborg park_easy 3 38 s(확장 544,489, 성공); vitas_pwr_magdeburg park_hard 5 40 s(확장 504,085, 성공); vitas_pwr_rostock park_hard 5 43 s(확장 523,860, 성공); euroacres_graz park_hard 5 50 s(확장 560,655, 성공)

### 목표가 빈 시간 끝 26개: 설정 하나씩 바꿔 다시(같은 부하, 3개 프로세스)

| 바꾼 것 | 성공 | 첫 계획 ms p50 / 최대(성공한 것) | 준비 ms p50 / 최대 | 시간 끝 | 확장 한도 | 경로 없음 |
|---|---|---|---|---|---|---|
| 시간 한도 3배(60 s) | 11 | 29061 / 50070 | 1259 / 3421 | 1 | 11 | 3 |
| `guide_cap_m` 90 → 250 m | 4 | 15916 / 19329 | 2216 / 11738 | 22 | 0 | 0 |
| 여유 `margin_m` 0.15 → 0.05 m | 6 | 6181 / 13170 | 1127 / 2643 | 20 | 0 | 0 |

| 야드 | 장면 | 자리 | 목표 거리 m | 시간 한도 3배(60 s) | `guide_cap_m` 90 → 250 m | 여유 `margin_m` 0.15 → 0.05 m |
|---|---|---|---|---|---|---|
| bcp_munchen | 주차 쉬움 | 2 | 32 | no path 49 s | time limit 20 s | time limit 20 s |
| bcp_stuttgart | 주차 쉬움 | 2 | 32 | no path 50 s | time limit 20 s | time limit 20 s |
| boisserie_lemans | 주차 어려움 | 6 | 104 | 성공 29 s | time limit 20 s | 성공 7 s |
| charmey_geneve | 주차 어려움 | 8 | 103 | expansion limit 55 s | time limit 20 s | time limit 20 s |
| euroacres_graz | 주차 어려움 | 5 | 64 | 성공 50 s | time limit 20 s | 성공 13 s |
| fcp_berlin | 주차 어려움 | 8 | 83 | time limit 66 s | time limit 20 s | time limit 20 s |
| fcp_dusseldorf | 주차 쉬움 | 2 | 32 | no path 57 s | time limit 21 s | time limit 20 s |
| fcp_graz | 주차 보통 | 5 | 67 | expansion limit 48 s | time limit 20 s | time limit 20 s |
| finist_volkhov | 주차 쉬움 | 4 | 73 | 성공 13 s | 성공 16 s | 성공 6 s |
| gnt_helsingborg | 주차 어려움 | 5 | 71 | 성공 21 s | 성공 19 s | time limit 20 s |
| ika_bohag_bayonne | 나가기 | 0 | 112 | expansion limit 35 s | time limit 20 s | time limit 20 s |
| ika_bohag_brest | 주차 쉬움 | 4 | 163 | expansion limit 32 s | time limit 20 s | time limit 20 s |
| ika_bohag_brest | 주차 보통 | 5 | 162 | expansion limit 32 s | time limit 20 s | 성공 4 s |
| ika_bohag_clermont | 주차 쉬움 | 4 | 163 | expansion limit 31 s | time limit 20 s | time limit 20 s |
| ika_bohag_montpellier | 주차 쉬움 | 4 | 163 | expansion limit 33 s | time limit 20 s | time limit 20 s |
| ika_bohag_rennes | 주차 쉬움 | 4 | 163 | 성공 26 s | time limit 20 s | time limit 20 s |
| itcc_ostrava | 주차 쉬움 | 4 | 39 | 성공 22 s | 성공 16 s | 성공 9 s |
| ns_oil_aalborg | 주차 쉬움 | 3 | 109 | 성공 38 s | time limit 20 s | time limit 20 s |
| ns_oil_amsterdam | 주차 쉬움 | 3 | 109 | 성공 30 s | time limit 20 s | 성공 3 s |
| syschema_kavala | 주차 쉬움 | 3 | 109 | 성공 20 s | 성공 16 s | time limit 20 s |
| trameri_strasbourg | 나가기 | 2 | 44 | expansion limit 40 s | time limit 20 s | time limit 20 s |
| vitas_pwr_magdeburg | 주차 어려움 | 5 | 106 | 성공 40 s | time limit 20 s | time limit 20 s |
| vitas_pwr_rostock | 주차 어려움 | 5 | 106 | 성공 43 s | time limit 20 s | time limit 20 s |
| wgcc_brussel | 주차 쉬움 | 3 | 109 | expansion limit 41 s | time limit 20 s | time limit 20 s |
| wgcc_frankfurt | 주차 쉬움 | 3 | 109 | expansion limit 36 s | time limit 20 s | time limit 20 s |
| wgcc_mannheim | 주차 쉬움 | 3 | 109 | expansion limit 42 s | time limit 20 s | time limit 20 s |

### 제안한 C6 장애물 규칙으로 다시(자리가 선 다각형과 입구 축 위 다각형을 뺀 C6 사본)

| 처음 원인 | 실패 | 규칙 뒤 성공 | 규칙 뒤 남은 원인 |
|---|---|---|---|
| 시작이 충돌 | 30 | 28 | 시작이 충돌 2 |
| 목표 자세가 막힘 | 38 | 28 | 목표 자세가 막힘 10 |
| 시작 둘레가 막힘 | 2 | 0 | 시작 둘레가 막힘 2 |
| 시간 끝 | 26 | 10 | 시간 끝 16 |
| 합 | 96 | 66 | |

바뀐 야드의 성공 60개(시드 40 표본)는 규칙 뒤 60개 성공, 첫 계획 시간 비(뒤/앞) 중앙값 0.90, p90 1.39, 끝 오차 최대 0.30 m. 

규칙 뒤 결과로 실패를 바꿔 넣은 장면별 성공률(측정 모형): 주차 쉬움 741/754, 주차 보통 118/120, 주차 어려움 112/120, 연결 118/120, 나가기 115/120

### 연구 야드 7곳 재현(이 도구, C6 파일, 측정 모형) 대 S34 헤더 시험

| 방식 | 성공 | 첫 계획 ms p50 / 최대 | 끝 오차 p50 / 최대 m | 실패 |
|---|---|---|---|---|
| park | 24/24 | 491 / 9794 | 0.08 / 0.38 |  |
| couple | 28/28 | 10 / 413 | 0.08 / 0.14 |  |

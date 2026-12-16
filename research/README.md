# 실측과 게임 버전별 자료

[실행 흐름](../docs/README.md) · [원본과 라이선스](../SOURCES.md) · [GT 범위](../docs/game/41_gt_inventory.md)

## 결과를 다시 볼 때

- [차량 제원과 신호](../docs/vehicle/30_can_like_signals.md)는 `truck_spec.py`로 읽은 저장 차량 사양과 SDK·동력계 실측을 연결한다. [동역학](../docs/vehicle/31_plant_parameters.md)에는 기준 차량과 적용 범위가 있다.
- [실제 주행](drive_reference/README.md)과 [교통 반응](ai_reaction/README.md)은 시뮬레이터의 제어·반응 가정을 검증하는 자료다. `ai_intent_analysis.py --check-yield-intent <bag>`는 양보 시점에 예상한 출구를 녹화에서 실제로 이동한 경로와 대조한다. 과거의 원시 교통 관측은 `world_probe.py`와 `ai_path_decode.py`가 공유하는 형식이다.
- [교차로](junction_turn/README.md), [야드](yard_parking/README.md), [주행 가능 영역](yard_surface/README.md), [목적지](job_target/README.md)는 지도와 실제 경로가 달라진 경우의 근거다. [지도 제공기](../bridge/map_lane_provider/README.md)에서 경로를 재검사한다.

## 게임 업데이트

게임이 갱신되면 [플러그인](../ot/README.md)의 빌드별 일치 검사가 GT 접근을 제한한다. `ot/schema/<버전>/rebase.json`은 그 버전의 대조 기록이다. `rebase_rvas.py`와 `xref_crosscheck.py`는 서로 다른 근거로 결과를 대조한다. 일치 확인과 구조체 속성·단위·유효 범위 확인은 별개다. 특히 주행 중 기어·리타더·클러치는 정차 표본만으로 검증할 수 없다.

현재 기준은 [1.62.4.2](../ot/schema/1.62.4.2/rebase.json)다. 1.62.3.3에서 옮긴 140곳 중 문자열로 재확인한 62곳은 일치했다. 주차 표시 색상 두 곳은 문자열 기준 위치가 8바이트 앞서서 실제 참조와 녹색·흰색 RGBA 값으로 확인했다. 세 곳은 상대 호출 대상이 바뀌어 기존 바이트 패턴이 맞지 않았고, 나머지 73곳에는 문자열 규칙이 없었다.

1.62.3.3에서 2026-11-23 정차 시동 상태로 측정한 SDK와 물리 위치 차는 1–7 µm였고 `/ets2/vehicle/powertrain`은 59.7 Hz로 들어왔다. [카메라 병렬 처리](snowymoon/README.md)의 검증 범위도 빌드에 종속된다.

## 로컬 입력

`sdk/`, `tools/`, `sources/`에는 SDK와 외부 도구가 있다. `findings/`, `extracted/`, `live/`와 분석 프로젝트는 Git에서 제외한 원본이다. 1.61 계열의 신호 탐색, RenderDoc 프레임 분석, 버전별 조사 도구와 세부 판정은 `git show 8c7553e:research/README.md`에서 확인한다. 새 녹화는 [보관 지침](../docs/project/35_remaining_work_plan.md)을 따른다.

## 도구와 취득 기록

- [SDK 1.15 ZIP](https://download.eurotrucksimulator2.com/scs_sdk_1_15.zip), 취득 SHA256 `77504f14d2ac1405ba70ee3a97351662adbb39c0cf9d3a085423f01d37bc28ec`.
- [SCS packer 1.55+](https://download.eurotrucksimulator2.com/scs_packer_1_55.zip), 취득 SHA256 `82f716a0261d1fd1582f2df30f536612a52ac267c74f1fd3c0f93115bf49d1ce`.
- [Extractor 2026-07-29](https://github.com/sk-zk/Extractor/releases/tag/2026-07-29), asset digest 대조 기록 `findings/extractor_download.json`.
- [Ghidra 12.1.4](https://github.com/NationalSecurityAgency/ghidra/releases/tag/Ghidra_12.1.4_build), `ghidra_12.1.4_PUBLIC_20260921.zip` 취득 SHA256 `ddac49f903da9d5bac833e5cc79395098b9c33cfd3279be5f31bd00387d2d4db`(릴리스 공지 값과 일치). JDK 21 이상이 필요하고 이 머신은 JDK 23을 씁니다.
- [ConverterPIX 3cd4e73a86d0](https://github.com/mwl4/ConverterPIX/tree/3cd4e73a86d0c6bd28e117664c50a36cabeccf38), 실행 파일 Git blob 대조·SHA256·LICENSE는 `tools/converterpix-3cd4e73a86d0/`의 취득 기록에 있습니다.

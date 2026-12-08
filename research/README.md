# 로컬 조사 자료

ETS2 1.61.1.1의 설치 파일·SDK·엔진 분석 원본입니다. 현재 해석은 [설치 분석](../docs/legacy/10_installed_game_static_analysis.md), [물리 상태](../docs/legacy/11_idle_memory_and_telemetry.md), [DX11 렌더](../docs/legacy/12_dx11_mirror_render_path.md)에 있습니다.

| 위치 | 용도 |
| --- | --- |
| sdk/ | 공식 SDK 1.15 헤더·예제·라이선스 |
| sources/, findings/source_revisions.json | 참고 소스와 고정 commit·원본 URL |
| findings/sdk_1_15_channels.csv | SDK 채널·타입·헤더 위치 |
| findings/archive_inventory.csv, binary_summary.json, ets2la_* | 아카이브·PE·패턴·주소 조사 |
| extracted/ | 정의·UI·재질·셰이더·차량 메시 선택 추출 |
| extracted/fh5-mount-models/, live/2026-10-08-camera-rig/ | FH5 로케이터·표면 마운트·SDK와 모델 좌표 정렬 |
| extracted/scania-s-mount-models/, scania-s-mount-pix/, live/2026-10-14-scania/ | Scania S 캐빈·미러·선바이저 원본과 ConverterPIX 변환, SDK 트럭 구성·native 미러 위치, 장착 확인 영상 |
| tools/ | SCS packer·Extractor·ConverterPIX·RenderDoc·Ghidra |
| ghidra/ | 실행 파일 Ghidra 프로젝트(`projects/`, Git 제외)와 조회 스크립트 `ghidra.py`·`scripts/`([27](../docs/legacy/27_main_thread_parallel_research.md#ghidra-영구-프로젝트)) |
| rebase_rvas.py | 게임 업데이트 뒤 주소 옮기기(아래) |
| live/2026-10-08-render-path/ | 카메라·물리·가시성 disassembly와 표본 |
| live/2026-10-08-renderdoc/, live/2026-10-08-render-probe/ | frame3160 GPU 상수·깊이 복원, DLL 모델·픽셀 정합 |
| live/2026-10-09-side-artifact/ | 하우징 가림의 on/off 비교·메시 교차·수정 영상 |
| live/2026-10-09-optimization/ | 0.22.0 전경 성능 원본 |

이전 관측 파일은 기존 경로에 보존합니다. frame3160 전용 추출·복원 스크립트는 Git 기록에서 복구할 수 있으며, 같은 기능의 현재 수집·오프라인 처리는 ot를 사용합니다. 신규 대용량 ROS 결과는 마운트와 여유 공간을 확인한 외장 SSD의 `~/Storage/ROS2_Workspace_offload/ETS2-Autonomy-Lab/<run>/`에 저장합니다. 추출 게임 자산·다운로드·제3자 소스·대용량 캡처는 Git에서 제외합니다.

## 도구와 취득 기록

- [SDK 1.15 ZIP](https://download.eurotrucksimulator2.com/scs_sdk_1_15.zip), 취득 SHA256 `77504f14d2ac1405ba70ee3a97351662adbb39c0cf9d3a085423f01d37bc28ec`.
- [SCS packer 1.55+](https://download.eurotrucksimulator2.com/scs_packer_1_55.zip), 취득 SHA256 `82f716a0261d1fd1582f2df30f536612a52ac267c74f1fd3c0f93115bf49d1ce`.
- [Extractor 2026-07-29](https://github.com/sk-zk/Extractor/releases/tag/2026-07-29), asset digest 대조 기록 `findings/extractor_download.json`.
- [Ghidra 12.1.4](https://github.com/NationalSecurityAgency/ghidra/releases/tag/Ghidra_12.1.4_build), `ghidra_12.1.4_PUBLIC_20260921.zip` 취득 SHA256 `ddac49f903da9d5bac833e5cc79395098b9c33cfd3279be5f31bd00387d2d4db`(릴리스 공지 값과 일치). JDK 21 이상이 필요하고 이 머신은 JDK 23을 씁니다.
- [ConverterPIX 3cd4e73a86d0](https://github.com/mwl4/ConverterPIX/tree/3cd4e73a86d0c6bd28e117664c50a36cabeccf38), 실행 파일 Git blob 대조·SHA256·LICENSE는 `tools/converterpix-3cd4e73a86d0/`의 취득 기록에 있습니다.

## 실차 CAN에 해당하는 값 찾기

- `can_scan.py`: 플레이어 vehicle과 그 포인터 대상(2단계)을 주행 중에 읽어 float 칸마다 SDK 채널(회전수, 스로틀, def 기대 토크, 엔진브레이크, 리타더, 브레이크, 속도, 기어)과의 상관을 누적합니다. `--report`로 대상별 상위 칸을 봅니다.
- `can_probe.py`: 고른 객체를 30 Hz로 바이트째 읽고 모든 SDK 채널과 대조합니다(`--label`). `can_scan_region.py`는 스캔 결과에서 한 객체의 변하는 칸을 나열합니다.
- `truck_spec.py`: 최신 세이브의 현재 트럭 부품으로 def(추출한 모드 → 기본 게임 순)를 읽어 엔진·변속기·섀시·타이어·전역 물리 사양을 JSON으로 냅니다. 세이브 복호는 `savedec/`(TruckLib, `tools/dotnet10/dotnet.exe build research/savedec -c Release`)입니다. 모드 def는 `tools/extractor`로 `extracted/mod_*`에 풉니다.
- `trailer_brake_find.py`·`trailer_brake_drive.py`: 트럭 vehicle에서 닿는 객체 가운데 차량과 같은 구조(+0x150 → +0x260 → 바퀴별 토크)를 찾고, 트레일러 브레이크 키(텐키 0)와 서비스 브레이크로 어느 배열이 트레일러 바퀴인지 가립니다. 트레일러 차량은 vehicle+0x15a8입니다.
- 모두 `PROCESS_VM_READ`(와 모듈 목록용 `PROCESS_QUERY_INFORMATION`)만 씁니다. 결과와 찾은 위치는 [docs/30](../docs/vehicle/30_can_like_signals.md)에 있습니다. 게임이 업데이트되면 `ot/schema/<버전>/fields.json`의 `vehicle_drivetrain` 오프셋은 `rebase_rvas.py`가 옮기지 않으므로 이 스크립트로 다시 확인합니다.

## 게임 업데이트 뒤 주소 옮기기

Steam이 실행 파일을 바꾸면 core의 해시 게이트가 Tier 1을 끕니다. 처음부터 다시 분석하지 않고 이전 빌드의 분석 결과를 옮깁니다.

```powershell
py -3 research/ghidra/ghidra.py --version <이전 버전> image     # 업데이트 전에 분석한 빌드의 이미지 덤프(프로젝트에서 읽기만 함). 마지막의 "디스크 공간" 오류는 TEB 블록이라 무시
py -3 research/ghidra/ghidra.py --version <이전 버전> export    # 이전 빌드의 함수 목록(out/<이전 버전>/eurotrucks2.functions.csv)
# ot/schema/<새 버전>/game.json 작성(game_version, exe_sha256). 버전은 exe의 VERSIONINFO(ProductVersion)
py -3 research/rebase_rvas.py --old-version <이전 버전> --new-version <새 버전> --analyzed   # 표 확인, research/ghidra/out/<새 버전>/rebase.json
py -3 research/xref_crosscheck.py generate --old-version <이전 버전> --from-rebase research/ghidra/out/<새 버전>/rebase.json   # 규칙을 이전 빌드 기준으로 다시 만듦
py -3 research/xref_crosscheck.py apply --new-version <새 버전> --rebase research/ghidra/out/<새 버전>/rebase.json   # 검산(일치/불일치/규칙 없음), research/ghidra/out/<새 버전>/xref_crosscheck.json
py -3 research/rebase_rvas.py --old-version <이전 버전> --new-version <새 버전> --layout     # 구조체 오프셋 변화와 ot/native 오프셋 대조(4분)
py -3 research/rebase_rvas.py --old-version <이전 버전> --new-version <새 버전> --write [--accept <RVA>[@<새 RVA>]=<확인 내용>]
.\ot\build.cmd -DOT_GAME_VERSION=<새 버전>
```

- `--old-version`을 빼면 `ot/schema`에서 새 버전보다 낮은 가장 최신 스키마를 쓰고 첫 줄에 출력합니다. 1.61.1.1에서 옮기면 그 뒤에 추가된 `fields.json` 키가 빠지므로 직전 빌드를 명시합니다.
- `ot/native`의 16진 리터럴 중 게임 RVA가 아닌 것(크기, snowymoon dxgi.dll RVA, docs/28이 쓰는 1.61.1.1 주소로 된 훅 이름)은 `rebase_not_rvas.json`에 이유와 함께 적으며, 그 구간의 리터럴은 옮기지도 바꾸지도 않습니다.
- `--write`가 다시 읽는 서명은 `find_target(배열,조정,상수)`, pool_guard의 `sites` 표, `slice_rvas`/`slice_signatures` 쌍입니다. 다른 형태의 `find_target` 호출은 거절합니다.
- 함수 본문이 바뀐 경우 도구의 새 위치는 함수 안 바이트 창 이동량의 최빈값이라 삽입된 코드 뒤의 위치는 틀릴 수 있습니다. 손으로 찾은 위치는 `--accept 옛@새=근거`로 넣습니다.

- `rebase_rvas.py`는 스키마의 `*_rva`와 `ot/native`의 주소 리터럴, 훅 위치를 확인하는 바이트 서명(`find_target`; 상대 변위가 섞여 있어 새 위치에서 다시 읽음)을 옮깁니다. 다시 실행해도 이미 옮긴 리터럴을 한 번 더 옮기지 않습니다. 함수는 본문 바이트 창 투표로 찾은 뒤 capstone으로 명령어 단위 비교를 하고, 분기·RIP 상대·이미지 상대 대상을 정규화해 "이동만 있음"을 판정합니다. 이 판정이 나면 함수 안의 구조체 오프셋도 그대로입니다. 데이터는 이전 코드의 참조를 새 코드에서 찾아 새 변위로 옮기고, vtable(이 게임은 RTTI가 없음)은 슬롯 함수 대응으로 확인합니다.
- `xref_crosscheck.py`는 `rebase_rvas.py`와 독립인 두 번째 검산입니다. `research/xref_rules.json`의 규칙(빌드에서 한 번만 나오는 문자열 → 그 문자열을 참조하는 명령 → 그 명령이 속한 함수(.pdata) → 함수 시작, n번째 call, RIP 목표, 바이트 서명 중 하나)을 새 실행 파일에 적용해 구한 주소를 `rebase.json`과 비교합니다. 불일치는 두 값과 근거를 모두 남기고 자동으로 고르지 않습니다. 규칙은 이전 빌드 이미지로 만듭니다(`xref_crosscheck.py generate`, 이전 주소를 되찾는 것만 남김). 새 빌드를 분석 기준으로 삼을 때 다시 만듭니다.
- `--analyzed`는 `ghidra/out/decomp/`의 근거 함수 전체를 비교해 구조체 레이아웃 변화를 찾습니다. `--layout`은 바이너리 전체에서 바뀐 구조체 변위를 모으고, `ot/native`에 박힌 오프셋(`+0x…`) 중 어디선가 바뀐 값을 나열합니다. 같은 숫자를 여러 클래스가 쓰므로 각 후보는 그 객체를 읽는 코드에서 확인합니다. `--write`는 사용 중인 주소가 하나라도 확정되지 않으면 거절합니다. 손으로 확인한 것만 `--accept`에 이유와 함께 적으며, 그 기록이 `ot/schema/<새 버전>/rebase.json`에 남습니다.
- 문서(docs/)의 주소는 발견한 빌드 기준입니다. 현재 빌드 주소는 그 `rebase.json`으로 찾습니다.
- 새 빌드를 Ghidra로 디컴파일하려면 `ghidra.py --version <새 버전> import`(30분 정도, 메모리 8 GB 이상)가 필요합니다. 주소 옮기기 자체에는 필요 없습니다.

1.61.1.9(2026-10-15 업데이트) 결과입니다.
- 사용 중인 주소 82개 중 80개가 자동 확정이고, 나머지 2개(카메라 리그의 호출 복귀 주소)는 디스어셈블로 확인했습니다. `.text`는 43개 구간으로 나뉘어 +0x70~+0x1E80 이동했고, `.data`·`.rdata` 항목도 균일하지 않게(+0xFA0~+0x1408) 이동했습니다.
- 근거 함수 140개 중 136개는 이동만 있습니다. 0x4CFDB0(뷰 준비, core는 쓰지 않음)은 호출 몇 개가 빠졌고, 0xECD610·0x147B0E0은 읽는 상수 하나씩의 값이 다릅니다. 구조체에 걸린 실제 변경은 0x4D0D80에서 드러난 차량 객체 레이아웃입니다. 0x688까지는 그대로이고 0x690부터 +0x28입니다(바이너리 전체에서 0x690 이상 316곳이 일관되게 이동). 스키마가 쓰는 차량 오프셋(body 0x30, origin shift 0x464)은 경계 아래라 그대로입니다. 경계 위에 있던 카메라 리그의 캐빈 카메라 포인터(0x1098 → 0x10C0)는 `--layout` 대조로 찾아 고쳤습니다. 훅 서명 4개는 상대 변위만 바뀌어 새 바이트로 옮겼습니다.
- 1.61.1.1 스키마의 `parallel_loop_vtable_rva`(0x21EC888)는 iostream 문자열 안을 가리키는 오타였고, 코드와 디컴파일이 쓰는 0x21EC488로 고쳤습니다.

1.62.3.3(2026-11-19 업데이트, exe sha256 055ec534…, Steam build 26765198) 결과입니다. ot 0.63.0은 디스어셈블 정렬만 썼고, 0.64.0에서 새 빌드를 Ghidra로 가져와 분석했습니다(`ghidra.py --version 1.62.3.3 import`, 2026-11-23, 약 32분; 함수 목록 `out/1.62.3.3/eurotrucks2.functions.csv`, 71,190개).
- 1.61 → 1.62 판 올림이라 `.text`가 +0x33D70 커졌고 본문이 바뀐 함수가 많습니다. 사용 주소 125개 중 자동 확정 35개, 손으로 확인해 받아들인 것 90개입니다(0.63.0의 `--accept` 75개 중 25개는 도구 위치가 함수 안쪽이라 `@새 위치`로 고침, 0.63.0에서 `--defer`한 15개는 0.64.0에서 확정). 근거는 `ot/schema/1.62.3.3/rebase.json`에 있습니다. 0.64.0의 15개는 `rebase_rvas.py --write`를 다시 돌리지 않고 이 표와 `ot/native` 리터럴을 손으로 고쳤습니다.
- 병렬 패스 기록(0.64.0): 훅을 거는 함수와 그 호출 대상 21쌍을 두 빌드에서 디컴파일해 정규화 비교했습니다(`out/1.62.3.3/decomp/`, `out/1.61.1.9/decomp/`). 호출 대상 집합과 공유 쓰기는 모두 같고, 바뀐 것은 장치 객체 구간 변위(−0x120, −0x1A0, −0x338, −0x340), `array_t` 늘리기 코드(개수 −1 검사), 아이템 키 비트 배치(재질 번호 `>> 0x28` → `>> 0x29`, `0x2E7380`이 쓰고 `0x2ED6D0`·`0x2EE6B0`·`0x2BEC80`이 읽음, ot는 키를 읽지 않음)입니다. ot가 기대는 값은 그대로입니다: 아이템 0x18 간격과 `item+0x10` 재질 객체(묶음 락), 배열 `+8`·`+0x10`과 정렬 문맥 `{&(첫 인자 & ~0xFF), 0x148D70}`, 패스 저장소 `ctx+0xF0`에 아이템당 10 dword, 샘플러 표 `device+0x363FAF8`·개수 `+0x363FB00`(적중은 읽기만, 놓치면 `CreateSamplerState`가 칸에 직접 씀), uniform 세그먼트 {id, GPU +8, CPU +0x10, 커서 +0x18}, `ID3D11Device` `device+0x363F9D8`(`0x2C0BC0`이 슬롯 7을 부름), 작업 대기 `0x16B640`(동일). 균일 링 조각 훅은 `0x2ED90E`·`0x2ED94D`·`0x2ED95C`로 옮겼고(장치 레지스터 rdi → r15), 첫 훅이 덮는 `test rcx,rcx; je`는 SafetyHook이 near je로 옮기며 설치할 때 그 결과를 확인합니다. 덮는 바이트 안으로 들어오는 참조는 없습니다(Ghidra refs). `0x294E40` 프롤로그 서명은 0.63.0에 옛 바이트로 남아 있어 고쳤습니다. 합류 지점 `0x22F23F`로 오는 길(루프 끝, 저장소 배열이 찬 경우, 빈 루프)은 1.61.1.9와 같습니다.
- `vehicle_drivetrain`(0.64.0): 1.61.1.9에서 vehicle+0x1820으로 닿던 "계기 객체"는 플레이어 actor였습니다(리타더 설정 함수 `0x5E7D10`이 `[controller+0x31B0]`로 불림, 그 객체 +0x18이 vehicle). 1.62.3.3은 actor를 직접 읽고(`instruments_object: actor`), 리타더 비율 +0x3E8 → +0x3F0, 엔진브레이크 +0x3F0 → +0x3F8입니다(설정 함수 `0x5E66C0`·`0x5E6880`, 생성자 `0x5D2D70`도 +8). 구동계 물리 객체는 생성자 `0x8E4310`이 0x2FC에 8바이트를 끼워 넣어 0x2F4까지(엔진 회전·출력축·엔진 토크·출력 토크·기어비)와 브레이크 배열 +0x260은 그대로, 클러치 +0x330 → +0x338입니다(`0x8E6AB0`). `physics_offset` 0x150과 `trailer_vehicle_offset` 0x1580은 0.63.0 그대로입니다. 2026-11-23 0.64.0으로 게임에서 읽었습니다(도심 정차, 시동 끔, 트레일러 없음): `engine.drivetrain.available` true, 리타더 0·엔진브레이크 0·엔진 회전 0·출력축 회전 약 1e-5 rad/s·기어비 0(중립)·출력 토크 0·클러치 0·엔진 토크 −215.8 Nm(마찰 항)이고, SDK `truck.brake.retarder` 0·`truck.brake.motor` false·`truck.engine.rpm` 0·`truck.effective.clutch` 0과 맞습니다. 바퀴 브레이크 토크는 뒤 차축 4바퀴만 1.6만–2.6만 Nm이고 앞 2바퀴는 0입니다. SDK의 주차 브레이크·브레이크 입력이 0인데도 값이 줄었다가(02:16 2.6만 → 02:17 1.6만 Nm, 2초에 약 300 Nm씩) 다시 올라가며(02:39 2.6만), 02:17–03:16 동안 공기압이 126.9 → 118.2 psi로 내려가고 브레이크 온도가 27.4 → 29.9 °C로 올랐으므로, 게임이 정차 중 뒤 차축 브레이크를 스스로 다시 거는 값으로 봅니다(△). 시동을 건 상태의 값(회전·토크·클러치·기어비·리타더 단·엔진브레이크 켬)은 아직 보지 못했습니다.
- `vehicle_drivetrain` 시동 켬(2026-11-23 09:37–09:40, core 0.64.0, Tier 1, 10 Hz × 150초 1,496표본, 같은 도심 정차, 공회전 550 rpm, 중립, 사람이 조작하지 않음): 엔진 회전 57.5959 rad/s는 SDK `truck.engine.rpm`·2π/60과 차 8e-6 rad/s로 맞습니다(✔, 공회전 한 점). 출력축 회전은 SDK 뒷바퀴 4개 각속도 평균(회전/초 × 2π)의 2.5901배이고(상관 0.9999999, 잔차 rms 1.4e-7 rad/s, 정차 중 ±1.6e-3 rad/s의 미세한 흔들림으로만 잼), 이 값은 트럭 설정의 차동비 2.59라 변속기 출력축(추진축) 회전입니다(✔). 엔진 토크는 공회전 내내 0.0014 Nm(시동 끔 −215.8 Nm), 출력 토크는 중립에서 −0.59–+0.61 Nm로 그럴듯하지만 SDK 대응값이 없고 부하는 보지 못했습니다. 기어비 0(SDK `truck.engine.gear` 0), 클러치 0(SDK 0), 리타더 0(SDK 0), 엔진브레이크 0(SDK false)은 입력이 바뀌지 않아 맞는지 가르지 못했습니다(리타더 `단 × 0.2` 배율도 미확인). 바퀴 브레이크 토크는 시동을 켜자 6바퀴 모두 0입니다(SDK 주차 브레이크 false, 브레이크 입력 0, 공기압 144.8 → 144.4 psi, 경고·비상 false). 시동 끔 때 뒤 차축 1.6만–2.6만 Nm였던 값은 주차 브레이크·페달이 아니라 시동 상태를 따르는 것으로 봅니다(△, 두 상태를 따로 봤을 뿐 전환은 보지 못함). 이 배열(`physics+0x258`의 `array_t<float>` 데이터 포인터 +0x260)에 float를 쓰는 코드를 실행 이미지 정적 스캔(capstone, `[r+0x260]` 적재 뒤 첨자 쓰기, 경계 검사 `[r+0x268]`)으로 찾았으나 후보 3곳(`0x1131B50`, `0x963EA0`, `0x12CCED0`)은 모두 다른 구조체였습니다.
- 렌더 차량 함수 6개(액터 경계, 모델 배치 get/set 등)는 0x95xxxx에서 0x128xxxx~0x12Exxxx로 통째로 옮겨져 주변 반경 탐색으로는 못 찾았고, `.text` 전체의 고유 바이트 창으로 찾아 명령어 단위로 모두 일치시켰습니다. model_vtable은 유일한 참조(생성자)를 정렬해 0x2416BE8입니다.
- `.bss` 앞부분과 그 안의 디바이스 필드는 −0x340 이동했습니다(0x363FCF0 → 0x363F9B0, image_pool_offset 0x363FE58 → 0x363FB18).
- 확인한 구조체 변경: 차량의 캐빈 카메라 포인터 0x10C0 → 0x1098(0x5442C0 → 0x550010), 트레일러 차량 0x15A8 → 0x1580(4개 함수), 차량 객체 0xC98~0x15F8 구간 −0x28/−0x30. 컨트롤러 +0x31B0, +0x3260, interior +0x118, +0x13A8, camera +0x4D4는 그대로입니다. 나머지 `*_offset`은 근거 함수가 변위 변화 없이 정렬된 것까지만 확인했고, 게임에서 다시 봐야 합니다(`vehicle_drivetrain`은 정차 값만 확인: 시동 끔, 시동 켬 공회전·중립).
- 동작 코드 변경: camera_rig `dimensions()`의 슬롯 번호 레지스터 rdi → rsi(호출부 0x4DFD33 `mov esi,eax`).
- 0.63.0은 병렬 패스 기록을 모든 모드에서 거절했고, 0.64.0은 위 확인으로 `sites_ported=true`이며 snowymoon 2.5.15 Layout(`research/snowymoon/v2.5.15.md` §6, sha256 고정)을 넣었습니다. 링 push가 같은 카메라를 연달아 받으면 마지막 칸을 덮어쓰므로, 기각된 게이트 `proxy_gate`의 링 표시는 마지막 칸의 push 횟수(+0xE0)가 바뀌어도 다시 훑습니다. 재생·그림자 검증은 push 함수를 그대로 부르거나 그 입구만 보므로 바뀐 것이 없습니다.
- 게임 확인(2026-11-23, core 0.64.0, 도심 정차·시동 끔, 스노위문 2.5.15 켬): 0.63.0에서 게임 실행 중 교체했습니다. SDK·물리 자세(SDK와 위치 차 수 µm, yaw 차 1e-9 rad)·교통 GT(82대, 크기·움직임 정상)·카메라 4대와 라이다 3개(10 Hz, 영상 구도 정상)는 0.63.0과 같이 동작합니다. 구동계는 위 `vehicle_drivetrain` 항목입니다. 2.5.15 배치는 프록시 sha로 인식되어 리그의 `pause_without_mirrors`가 기본으로 켜지고, 병렬 패스 기록은 `serial`, `serial --proxy-check`(불일치 0), 교대 비교, `parallel --order concurrent`(센서 켬 15분 포함)와 언로드가 모두 문제없이 돌았습니다([docs/28 §11.25](../docs/legacy/28_render_pass_parallel_prototype.md)). 주행과 HUD 데칼은 0.64.0에서 다시 보지 않았습니다. 시동 켬 정차(같은 날 09:37–09:59)에서 SDK·물리 자세(위치 차 1–7 µm, yaw 차 1e-7 rad 이하)·교통 GT(16–18대, 게임 시각 19:03)·`version`(0.64.0, exe sha 일치)을 다시 봤고, 릴레이를 띄운 동안 `/ets2/vehicle/powertrain`이 상태 주기(59.7 Hz)로 Tier 1 값을 NaN 없이 실었습니다(`drivetrain_available` true).

`inspect_renderdoc_capture.py`는 RenderDoc의 Python Scripting에서 실행합니다. 외부 읽기 도구 `read_live_memory.py`·`read_render_memory.py`는 해당 게임 빌드의 짧은 관측에 사용합니다. `world_probe.py`(1.62.3.3)는 신호등·차단기 상태와 AI 차량의 트레일러·이름·경로 목록을 읽기만 하는 프로브입니다([34](../docs/game/34_game_traffic_state.md#프로브)).

- `world_probe.py --once --paths [--vehicles 12]`: 가까운 AI 차량(과, 같은 오프셋에 그럴듯한 목록이 있으면 플레이어 객체)의 경로 항목 앞 0x80바이트와 경로 규칙 객체 앞 0xA0바이트를 16진과 8바이트 단위 분류(실행 파일 안 포인터와 RVA, 힙 객체의 vtable·교통 종류·지도 item 종류와 uid, 실수, 작은 정수)로 `paths-HHMMSS.json`에 냅니다. 2026-12-01부터 경로 항목마다 [0x80, 0x100) 바이트(`tail`), 길이(+0x70), +0x18·+0x48 배열의 앞 16개 원소(차량·규칙·경로 항목을 가리키면 표시), +0x78 교통 item 객체(문서에 한 번, `traffic_items`; 그 안에서 닿는 kdop 지도 item의 종류와 uid는 `map_item`)도 냅니다. 규칙마다 객체만 잘라 낸 `alone`(다음 교통 객체가 시작하는 곳에서 자름, 못 찾으면 1.62.3.3에서 본 크기)과 그 안의 포인터(경로 항목 번호, 다른 규칙, 그 밖의 힙 객체는 `rule_targets`에 한 번)를 냅니다. 상한은 `LIMITS`의 `path_*`·`traffic_*`·`rule_*` 값입니다.
- `ai_path_decode.py <paths 파일> [--map <provider --dump-junction-near JSON>]`: 게임 없이 `--paths` 덤프를 풉니다. 차량마다 경로 항목(종류, 길이, 경로 위 시작 거리, 풀리지 않은 칸)과 규칙(객체 경계, 종류별 칸 표와 확실도, 규칙이 놓인 항목과 그 위 구간), 관계 점검(규칙 → 항목, 항목 +0x48 배열 크기 = 규칙 수 등)을 `<입력>.decoded.json`으로 냅니다. `--map`을 주면 prefab 항목을 내비 곡선 묶음에 맞추고 우선권·깜빡이·교차 레코드·세마포어·곡률·제한속도 표지판과 대조합니다.
- `world_probe.py --watch-raw 60 --hz 10 [--vehicles 12] [--max-mb 64]`: 시작할 때 고른 차량들의 객체 [0, 0x600)와 규칙 객체 앞 0xA0바이트, 위치·자세·속도·가속도를 표본마다 `watch-raw-HHMMSS.jsonl.gz`에 남깁니다. 첫 표본만 통째로, 그 뒤는 바뀐 구간만 적고, 압축 전 글자 수가 상한을 넘으면 멈추고 끝 줄에 그렇게 적습니다. 사라진 차량은 한 번 `gone`으로 적습니다.
- `ai_intent_analysis.py <watch-raw 파일>`: 게임 없이 그 파일에서 깜빡이·브레이크등 후보(1–4초 뒤의 방향 변화·옆 이동, −1.0 m/s² 아래 감속과의 상관)와 경로 항목 목록이 주행에 따라 어떻게 바뀌는지를 `<입력>.intent.json`으로 냅니다.
- `ai_intent_analysis.py --check-yield-intent <bag 폴더>` (P1-17): planner의 교차로 양보가 기록한 AI 출구 의도 판정(`/ets2/planning/debug`의 차량별 `intent`)을 그 차의 실제 경로(교통 GT를 차로 파일 `conflict` event의 흐름 선과 대조)와 맞춰 셉니다. "나간다"로 판정했는데 지나간 경우(위험한 틀림), "지난다"로 판정했는데 나간 경우, uid·위치 방식 각각의 판정, `on`이면 뺐을 차, 양보 대상이었던 차를 `<bag 폴더>/yield-intent-check.json`으로 냅니다. mcap 읽기가 필요해 `apps/learn/.venv-cuda/Scripts/python`으로 돌립니다. 실시간 수집·DLL 교체는 [ot 도구](../ot/README.md), 현재 지도 provider는 `tools/dotnet10`과 `sources/TruckLib` 계열의 고정 소스를 사용합니다. 제품 의존성은 [THIRD_PARTY](../ot/THIRD_PARTY.md)에 있습니다.

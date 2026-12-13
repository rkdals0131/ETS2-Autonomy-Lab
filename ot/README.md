# ot — 게임 DLL과 개발 도구

저장소 core와 설치본 모두 0.66.0입니다(sha256 `9F26C6C1…A034`, 2026-12-01 01:44 게임 실행 중에 교체. 0.65.0은 교통 GT에 AI 트레일러와 신호·차단기 상태를, 0.66.0은 주차 차량을 더했습니다: [docs/34](../docs/game/34_game_traffic_state.md)). 아래는 0.64.1 때의 기록입니다(sha256 `8208EB02…0098`). 게임 1.62.3.3(2026-11-19 실행 파일)에 맞춰 빌드했습니다. 0.64.1은 두 가지를 고쳤습니다: 카메라 리그가 시작 직후 present 30개 동안 조건 없이 센서를 쉬던 초기값(`sensor_rest.hpp`, docs/28 §11.25 끝)과, 프록시 설치 보고에서 늘 비어 실패처럼 읽히던 `scene_stub_handler_refs`(빼고 `scene_stub_path`·`scene_stub_head`를 남김). 0.64.1은 2026-11-23 10:02 게임 실행 중에 교체 설치했고(이전 0.64.0은 `ot/backup/2026-11-23-core-0.64.0`), 같은 날 도심 정차·시동 켬 공회전에서 `version`·Tier 1 자세·`engine.drivetrain`, 릴레이 세 번·구독 시작 9번 동안 리그 `recordless_skips`·`head_out_skips` 0, `serial --proxy-check`(센서 끔·켬) 불일치 0과 `scene_stub_path`(두 주소)·`scene_stub_head`를 확인했습니다. 같은 시험에서 새 릴레이의 `mixed_frame_lidars`는 0이었습니다(docs/28 §11.25 끝). 0.64.0은 2026-11-23 게임 실행 중에 교체 설치했고(이전 0.63.0은 `ot/backup/2026-11-23-core-0.63.0`), 같은 날 도심 정차·시동 끔 상태에서 Tier 1 구동계 읽기(`engine.drivetrain.available` true, 시동 켬 값은 미확인), 자세·교통 GT, 카메라 4대·라이다 3개, 스노위문 2.5.15 배치 인식, `parallel_passes`의 `serial`·`--proxy-check`·교대 비교·`parallel --order concurrent`(센서 켬 15분)와 언로드를 확인했습니다([docs/28 §11.25](../docs/legacy/28_render_pass_parallel_prototype.md)). 0.64.0에서 HUD 데칼과 주행은 아직 보지 않았습니다. 0.63.0은 2026-11-22 설치했고, 2026-11-23 게임에서 SDK·자세·미러·교통 GT·카메라 리그·라이다·HUD를 확인했습니다(`engine.drivetrain`은 `invalid_drivetrain_value`로 거절됨). 1.61 → 1.62 주소는 처음에 명령어 단위 정렬로 옮겼고(사용 주소 125개 중 자동 확정 35개, 근거를 적고 손으로 받아들인 것 75개, 미룬 것 15개), 0.64.0에서 새 빌드의 Ghidra 분석으로 미룬 15개를 모두 확정했습니다(`schema/1.62.3.3/rebase.json`). 0.64.0의 변경: 병렬 패스 기록(`parallel_passes`, uniform 링 조각 훅 위치·장치 레지스터, `r_cmd_storage_t::allocate` 프롤로그)을 1.62.3.3에 옮겨 다시 켤 수 있게 함, snowymoon v2.5.15의 배치를 프록시 공존 코드에 넣음([분석](../research/snowymoon/v2.5.15.md)), worker 합류가 2초를 넘으면 기록하고 모드를 끔(`frames.stalled_joins`), 리타더 비율·엔진브레이크를 플레이어 actor에서 읽고 클러치 오프셋을 0x338로 고침(`engine.drivetrain`, 근거는 `schema/1.62.3.3/fields.json`의 `vehicle_drivetrain.evidence`), 리그의 머리 위치 측정(docs/28 §11.24)은 `head_out_m > 0`일 때만 메인 패스에 이름을 붙임. 게임에서 다시 확인할 것은 [research README](../research/README.md#게임-업데이트-뒤-주소-옮기기)의 1.62.3.3 결과에 있습니다. 이전 0.61.5는 `ot/backup/2026-11-22-core-0.61.5`에 백업했습니다. 상주 loader는 0.48.0 그대로입니다(같이 빌드되는 loader는 번호만 바뀜). 아래는 게임 1.61.1.9에서의 기록입니다. 그때 마지막 설치본은 0.61.5였습니다(2026-10-24 설치; 0.61.5는 스노위문 기록 없음 판정을 직전 선택과 비교하도록 고쳐 주행 중 센서가 계속 쉬던 문제를 고침, 0.61.4는 쓰이지 않던 센서 카메라 판별 코드를 걷어 냄; 0.61.x는 센서를 게임 미러가 쓰지 않는 엔진 칸에서 묶음 교대로 렌더해 미러 7개를 되살리고, 스노위문이 프레임 카메라를 기록하지 못한 프레임에는 센서를 쉬어 창밖을 볼 때의 GPU 폭주를 없앰, `gpu_profile` 구간 계측, docs/28 §11.21–11.23; 0.59.0은 SDK 프레임 끝의 교통 JSON·직렬화·게시를 게시 스레드로 옮겨 메인 스레드 몫을 1.89 → 0.52 ms로 줄임, 도심·센서 ABAB에서 동시 기록 CPU busy −4.64 ms, docs/28 §11.20; 0.58.3은 합류 50 ms 초과가 30프레임 연속일 때만 off, 센서 켬 상태에서도 언로드되도록 종료 순서 수정, docs/28 §11.19; 0.58.2는 2026-10-23 설치; 0.58.x는 큰 draw 배치를 아이템 범위로 나눠 남는 실행자가 함께 기록(M4, 스노위문 켬 정차 CPU busy −2.47 ms, docs/28 §11.18); 0.57.0·0.57.1은 배열 락 공유, 재질 락 스핀, 긴 패스 먼저 배분으로 스노위문 켬 정차 CPU busy −2.97 ms, docs/28 §11.17, 0.54.3 백업 `ot/backup/2026-10-23-core-0.54.3`). 0.56.0·0.56.1은 큐 묶음 준비를 묶음별 락으로, `draw_items`·`resource_ready`를 재질 락으로 옮겨 풀 락 대기를 8분의 1로 줄였습니다(스노위문 켬 정차 CPU busy −1.70 ms, docs/28 §11.16), 상주 loader는 0.48.0입니다(게임 1.61.1.9). 0.55.0은 스노위문 프록시(AA 켬)와 `parallel_passes --order concurrent`의 공존(B안: 장면 키·합성 잎 훅, 합류 재생, 장치 슬롯 락, 직렬 프레임 그림자 검증, `serial --proxy-check`)을 더합니다. 2026-10-23 정차 교대 비교 4,819 동시 프레임에서 크래시·불일치 0이었고(성능 비교·장시간은 미측정), 내용은 [docs/28 §11.15](../docs/legacy/28_render_pass_parallel_prototype.md)입니다. 0.52.0–0.54.3은 동시 기록(M3c·M3d, docs/28 §11.6–11.14)입니다. 0.52.0은 `parallel_passes --order concurrent`(M3c: 패스를 동시에 기록, worker별 프레임 할당 아레나와 장치 풀 함수 8개의 SRW 락, 프록시 없는 세션 전용, 게임 시험 전, docs/28 §11.6)를 더합니다. 0.51.1–0.51.3은 `parallel_passes`만 바꿉니다: `alternate --report-only`(끄지 않고 구조 차이 키를 보고), 교대 패턴 직렬·직렬·병렬·병렬(엔진이 홀짝 프레임에 다르게 그리는 패스 때문, docs/28 §11.5), 직렬에서 병렬로 바로 바꿀 때 자기 훅을 외부 패치로 오인하던 게이트 수정. 0.51.0은 `proxy_coexistence trace`·`dump`(프록시 링 커서와 히스토리 레코드를 읽기만 하는 추적, [조사 §9](../research/snowymoon/sensor_coexistence.md))를 더합니다(core만). 0.50.1·0.50.2는 이 설정을 lease 없이 켜게 하고 AA 값 범위를 0..6(DLSS 포함)으로 고쳤습니다. 2026-10-22 첫 게임 시험에서 게이트는 메인 깨짐을 더 심하게 만들어 기각했습니다. 0.50.0은 snowymoon 프록시와 센서 카메라 렌더의 공존을 위한 "렌더 스레드 구간 설정"(core 명령 `proxy_sensor_coexistence`, 설정 `allow_proxy_sensor_coexistence`, 기본 꺼짐)을 더합니다. core만 바뀌며(같이 빌드되는 loader는 번호만 0.50.0), 근거는 정적 분석뿐이고 라이브 검증 전이며 게임 설치 전입니다(아래 "snowymoon 프록시와 센서 카메라"). 0.49.0은 `parallel_passes`의 합류점 직렬 실행 모드 이름을 `defer`에서 `serial`로 바꿉니다(core 명령 값, `ot.cmd` 인자, 상태 키 `frames.serial`·`joined_frame_mean`). core만 바뀌며(같이 빌드되는 loader는 번호만 0.49.0이고 동작은 0.48.0과 같음), 0.48.0 이하가 설치된 동안에는 core가 `serial`을 거절하므로 설치 뒤에 새 이름을 씁니다. 0.48.0은 loader의 `ot_drive` 장치에 semantical `lblinker`·`rblinker`(방향지시등 레버, 게임 mix `lblinker`·`rblinker`가 이미 `semantical.*?0`을 받아 다시 연결할 필요 없음)를 등록하고, 운전 API에 선택적 ABI-1 꼬리 `signal`(무장된 소유자·epoch의 레버 한 번 누르기, 100 ms 누르고 100 ms 쉼, 4개까지 대기, 해제 시 버림)과 core 파이프 `drive` 동작 `signal`(`side` −1/1)을 더합니다. loader가 바뀌므로 게임을 정상 종료하고 설치한 뒤 재시작해야 하며, 예전 loader에서는 core가 `signal`을 "updated resident loader" 오류로 거절합니다(나머지는 그대로). △ 게임 설치·시험 전입니다. 0.47.1은 교통 GT에 차체 상자 중심 높이 `z`와 상자 높이 `height_m`을 더합니다(core만, 2026-10-22 설치). 아래는 그 전 기록입니다. 0.43.0은 HUD 궤적 데칼([docs/24](../docs/legacy/24_hud_overlay_design.md): `overlay` 명령, `Local\OT_Overlay`, render_probe `overlay` 모드)을 더합니다. core만 바뀌며(같이 빌드되는 loader는 번호만 0.43.0이고 동작은 0.42.0과 같음) 게임 시험 전입니다([사용법](#hud-궤적-데칼)). 0.42.0은 운전 API에 보조 제동(축 4: 리타더 단 0–5와 엔진브레이크, ABI-1 `request_aux` 꼬리)을 더하고 loader의 `ot_drive` 장치에 semantical `retarder0`–`retarder5`·`motorbrake` 입력을 등록합니다. loader가 바뀌므로 게임을 정상 종료하고 설치한 뒤 재시작해야 하며, 예전 loader와 새 core, 새 loader와 예전 core 조합은 보조 제동 없이 그대로 동작합니다([운전 명령 API](../bridge/README.md#운전-명령-api)). 0.41.0은 Tier 1 `engine.drivetrain`에 첫 트레일러의 바퀴별 브레이크 토크를 더합니다. 0.40.0은 첫 트레일러 채널(`trailer.0.*`, 바퀴별 채널 포함)과 트럭 외 SDK 구성(`configs`: 트레일러, 작업·화물, 조작의 변속 방식 등)을 받습니다. 0.39.0은 Tier 1 `engine.drivetrain`에 실제 엔진 토크·변속기 출력 토크·축 회전·바퀴별 브레이크 토크를 더했습니다([docs/30](../docs/vehicle/30_can_like_signals.md)). 0.38.0은 설치 후 Tier 1·렌더 훅·카메라 리그·릴레이를 확인했습니다. 0.37.0(실차 CAN에 해당하는 SDK 채널·트럭 구성 값)과 0.38.0도 core만 바뀝니다. 0.31.1(lease 반납을 `panic` 대신 `disconnected`로 기록), 0.32.0(자세만 남은 카메라는 미리보기 주기로만 렌더, `sdk_timing`), 0.33.0(GT 메타데이터도 rider, 리그 `native_mirrors`, `main_profile`·`traffic` 명령), 0.34.0(`main_profile` 호출 스택), 0.34.1(`main_profile`의 `thread_id`로 다른 게임 스레드 샘플), 0.35.0(`parallel_passes` 직렬 모드, 당시 이름 `defer`), 0.36.0(`parallel`·`alternate`)은 core만 바뀌어 설치된 loader 0.31.0을 그대로 씁니다. 0.31.0 loader는 custom modifier(`!`·`&`·`joy.bN`·빈 mix)가 있는 controls 프로필도 수동 개입 판정에 읽습니다(loader 교체 후 게임 재시작 필요). 센서와 독립된 운전 명령·AI traffic GT를 연결하며, 선택적 ABI-1 확장으로 ACC·LCC 축 소유권을 분리합니다. 입력 장치는 상주 loader가 공식 Input SDK로 등록합니다. 센서 수집과 독립된 가상 3축 장치이며, 저장소 기본 권한은 꺼져 있습니다. 실제 지도 차로·GT 위치 기반 주행은 core 0.28.0에서 처음 확인했습니다. 구 host prefix는 유지하며, 독립 ACC/LCC 모드에는 새 상주 loader 설치 후 정상 게임 재시작이 필요합니다. [입력 API와 남은 게임 시험](../bridge/README.md#운전-명령-api), [독립 ACC/LCC 사용법](../bridge/README.md#gt-도로-자동-주행).

브리지는 카메라 30 Hz·라이다 10 Hz·표시용 JPEG 10 Hz를 요청합니다. FH4·Scania S private 프리셋의 센서 뷰는 core 0.61부터 게임 미러가 쓰지 않는 엔진 미러 칸(드로어블이 없는 칸)에서만 렌더하고, 빈 칸보다 뷰가 많으면 칸 번호 순서로 빈 칸 수만큼씩 묶어 차례로 렌더합니다(`camera_rig.cpp`의 `CameraRig::select`; Scania S 2016은 게임 미러가 0–6번을 써서 7·8번에서 [C_FN, C_FW]와 [C_RL, C_RR]을 번갈아 렌더, [docs/28 §11.22](../docs/legacy/28_render_pass_parallel_prototype.md)). 프리셋의 칸 번호(mirrorN)는 뷰 이름으로만 남고, 게임 미러는 엔진이 고른 대로 렌더되며 native mirror 배열은 보존합니다. 일반 사용은 [브리지 런처](../bridge/README.md)에서 시작합니다.

## 빌드와 설치

```powershell
.\ot\build.cmd
```

x64 MSVC Build Tools, CMake·Ninja, 공식 SCS SDK가 필요합니다. 기계별 절대 경로는 저장소에 두지 않습니다. MSVC는 vswhere로 찾고 `OT_VS` 환경 변수로 지정할 수 있습니다. SCS SDK는 저장소 상대 경로 `research/sdk/include`(또는 `-DSCS_SDK=`)를 사용합니다. 게임 EXE는 `-DETS2_EXE=` → `ETS2_DIR` 환경 변수(게임 설치 폴더) → Steam 라이브러리 순으로 찾고, 처음 찾은 값이 `build/` CMake cache에 남습니다. 주소는 `schema/<게임 빌드>/`에서 관리하고 `-DOT_GAME_VERSION=`(기본 1.61.1.9)으로 고릅니다. 게임이 업데이트되면 [주소 옮기기](../research/README.md#게임-업데이트-뒤-주소-옮기기)로 새 디렉터리를 만듭니다. 그 전에 SDK 기능만 다시 빌드하려면 `-DOT_SDK_ONLY_BUILD=ON`을 씁니다(Tier 1은 런타임 게이트가 끕니다).

| 파일 | 설치 위치·용도 |
| --- | --- |
| dist/ot_loader.dll | 게임 bin/win_x64/plugins/의 상주 SDK 플러그인 |
| dist/ot_core.dll | plugins/ot_runtime/의 교체 가능한 기능 DLL |
| dist/ot_config.json | plugins/ot_runtime/의 실행 권한·초기 상태 |
| dist/ot_ipc.dll | Python 프로세스의 shared-memory reader |

최초 설치는 게임을 종료한 상태에서 수행합니다. DX11 실행 후 SDK 알림을 확인하고 운전석으로 들어갑니다. 초기 Tier는 0입니다. 내부 접근에는 `singleplayer_research`, `allow_tier1`, 렌더에는 `allow_render_probe`, 리그에는 `allow_camera_rig` 설정이 필요합니다. 싱글플레이 연구용이며 멀티플레이에서는 플러그인을 제거합니다.

0.27.0의 최초 입력 장치 등록에는 loader 교체 후 게임 재시작이 필요합니다. SDK 입력 콜백은 게임의 `scs_input_shutdown`까지 loader에 남으며 core hot reload로 다시 등록하지 않습니다. ABI 1의 기존 core/loader는 센서 기능을 유지하고 선택적 입력 확장만 건너뜁니다. 설치된 `ot_config.json`의 `allow_drive`·`singleplayer_research`와 활성 프로필의 `drive_controls_path`를 명시적으로 설정해야 arm이 가능합니다. 저장소 기본값은 `allow_drive: false`입니다.

## 상태·패닉·DLL 교체

```powershell
.\ot\ot.cmd ping
.\ot\ot.cmd version
.\ot\ot.cmd snapshot
.\ot\ot.cmd state
.\ot\ot.cmd panic
.\ot\ot.cmd loader status
.\ot\ot.cmd loader unload
# module_state=unloaded 확인 후 plugins/ot_runtime/ot_core.dll 교체
.\ot\ot.cmd loader load
```

먼저 브리지를 중지한 뒤 기능 DLL을 교체합니다. 로더는 남아 있고 기존 FFB 플러그인은 유지됩니다. `loader reload`는 파일 교체 없이 기능 모듈을 재초기화합니다. F11은 내부 접근·리그·수집을 해제하고 SDK 수신을 유지합니다.

## 렌더 패스 미루기와 worker 기록 (M3a·M3b)

```powershell
.\ot\ot.cmd parallel_passes serial  # 타입 1 패스를 패스 반복 끝(0x227B1F)에서 원래 순서로 기록
.\ot\ot.cmd parallel_passes         # 프레임·패스·합류 시간, 패스별(이름/공간) 시간·dword 상위 60
.\ot\ot.cmd parallel_passes off
```

렌더 패스 병렬 기록([docs/28](../docs/legacy/28_render_pass_parallel_prototype.md))의 첫 단계입니다. `serial`은 메인 스레드에서 합류점에 원래 순서대로 기록하므로 성능 이득은 없고, 미루기·splice·패스별 카운터를 확인하는 용도입니다.

M3b는 미룬 패스를 엔진 작업 관리자(`parallel_loop_task_t`)로 worker에 나눕니다. 아직 한 번에 한 패스만 기록하므로 이득은 없고, worker 스레드에서 렌더 기록이 도는지를 확인하는 단계입니다.

```powershell
.\ot\ot.cmd parallel_passes parallel --order ticket --accept-foreign-hooks   # 원래 순서로 한 번에 한 패스(스레드 전환만 검증)
.\ot\ot.cmd parallel_passes alternate --order ticket --accept-foreign-hooks  # 프레임마다 serial과 parallel을 번갈아 키별 명령 요약 비교
.\ot\ot.cmd parallel_passes parallel --order free                           # 순서 자유 + 락 하나(외부 패치 없는 .text에서만)
```

`--order`는 필수입니다. 외부 코드 패치가 기록 경로에 있으면(status `gate.workers_allowed`가 false) worker 모드는 거절되고, `order=ticket`만 `--accept-foreign-hooks`로 예외를 둡니다. 큐에 같은 패스 객체가 두 번 있으면 그 프레임은 직렬로 기록합니다. alternate는 직렬·직렬·병렬·병렬 4프레임 주기로 기록하고 각 패스 본체를 요약해 2프레임 전(다른 모드, 교차)과 4프레임 전(같은 모드, 기준선)을 비교하고, 교차 불일치율이 기준선의 두 배와 기준선+1%p를 모두 넘으면 꺼집니다(`--report-only`면 끄지 않고 status `alternate.structure_keys`에 키별로 보고). 이 판정은 세 단계 합계, 구조(크기·토큰) 단계만, 토큰 단계만(여유 +0.1%p)에 각각 적용합니다. 게임에서는 내용 단계가 정차 중에도 77% 다르기 때문입니다(저장소 다음 core부터, docs/28 §11.2). status의 `parallel`(순서 대기·패스 보유 시간, 스레드별 패스 수)과 `alternate`(비교 수·불일치율·처음 어긋난 키)가 결과입니다. 설치된 `ot_config.json`에 `allow_parallel_passes`(저장소 기본값 false), `allow_tier1`, `singleplayer_research`가 필요합니다. 브리지 lease와 무관하게 켜고 끄며, F11·lease 종료·권한 재읽기에서 꺼집니다. 끄기는 미룬 패스가 있는 프레임이 합류를 마칠 때까지 기다렸다가 훅을 내립니다. 일시정지 프레임과 장치가 바뀐 프레임은 원래 경로로 기록합니다. `perf` 표본에 이 상태의 증가분이 함께 저장됩니다.

켤 때 게임 `.text`를 exe 파일(현재 베이스로 `.reloc` 적용)과 비교해 다른 구간을 우리 훅, `ot_config.json`의 `accepted_text_patches`(`[{"rva": "0x…", "size": n}]`), 외부로 나눠 status의 `gate`에 냅니다. 기록 경로 함수(`fields.json`의 `render_parallel.closure_rvas`)와 우리 훅 자리의 앞 32바이트는 켜져 있는 동안 1초마다 다시 비교하고, 바뀌면 off로 내려갑니다. 외부 패치가 있어도 `serial`은 켭니다. 메인 스레드에서 원래 순서로 기록하기 때문이며, snowymoon `dxgi.dll`과 함께 2,200프레임을 확인했습니다. 외부 패치가 있으면 `gate.workers_allowed`가 false가 되고, worker 기록(M3b 이후)은 이 값을 따릅니다.

```powershell
# 주행 판정 세트(docs/28 §6): 20 km/h를 10초 유지하면 off/serial을 30초씩 번갈아 2쌍
.\ot\ot.cmd passes_abab pp-drive --pairs 2 --min-kmh 20 --profile-hz 250
# 다른 두 모드: --a/--b, worker 모드는 --order(필요하면 --accept-foreign-hooks)
.\ot\ot.cmd passes_abab pp-ticket --a serial --b parallel --order ticket --accept-foreign-hooks --min-kmh 20
```

티켓 순서(M3b-1)는 정합성 시험용입니다. 2026-10-22 시험에서 worker 기록이 엔진 assert·alien 경고 없이 메인 기록과 같은 명령을 만들었지만, 차례 넘김 때문에 합류가 가끔 50 ms를 넘어 자동으로 꺼지고 주행에서 fps가 떨어졌습니다(docs/28 §11).

같은 프레임에서 패스를 두 번 기록해 비교하는 방식은 쓸 수 없습니다. 2026-10-15 시험에서 두 번째 기록이 엔진 assert(`array_t<rg_blit_pair_t>` 인덱스 범위, blit 패스 콜백 `0x151BF80`)로 게임을 종료시켰습니다. 패스 콜백이 기록하면서 자기 패스 객체의 blit 쌍 배열(`pass+0xDB8`)을 소비하기 때문입니다.

## snowymoon 프록시와 센서 카메라 (검증 전 가설, 0.50.0)

**원인과 해결(2026-10-22)**: 프록시가 시간축 AA 히스토리를 렌더 타깃 크기로 찾아서, 메인 내부 해상도와 같은 크기의 센서 타깃이 메인 히스토리를 가져갔습니다. 비공개 센서 프리셋을 1288x720·968x540(미러 배율 2배로 2576x1440·1936x1080)으로 바꿔 해결했고, 아래 게이트는 메인을 더 깨뜨려 기각했습니다([조사 §10](../research/snowymoon/sensor_coexistence.md)). 게임 렌더 배율·창 크기를 바꿔 메인 내부 해상도가 센서 타깃과 같아지면 센서 해상도를 비킵니다. 기록용으로 남긴 원래 설명: snowymoon `dxgi.dll`이 있으면 센서 카메라가 10 Hz로 렌더될 때 메인 화면이 깨집니다([lessons](../docs/project/lessons.md), [조사](../research/snowymoon/sensor_coexistence.md)). 이 설정은 센서 패스가 도는 동안만 프록시의 AA 설정 사본(`dxgi+0xC7382C`)을 0으로 두고 구간이 끝나면 `dxgi+0xA3D840`을 읽어 되돌리며, 센서 장면 패스가 프록시 링에 남긴 항목의 건너뜀 바이트를 1로 세웁니다. 프록시 코드는 패치하지 않고 데이터만 씁니다. **정적 분석만 근거이고 라이브 검증 전입니다.** 증상이 사라지는지, 센서 영상이 어떻게 달라지는지 모릅니다. 게임 세션에서 확인할 것은 [sensor_coexistence.md](../research/snowymoon/sensor_coexistence.md) §6의 8개 항목입니다(문서 번호 §6, 요청서는 §5로 적음).

- 켜는 법: 설치된 `ot_config.json`에 `allow_proxy_sensor_coexistence: true`(저장소 기본값 false), `allow_tier1`, `singleplayer_research`, `allow_render_probe`가 필요하고, `ot.cmd render_probe on`(observe 모드)과 `camera_rig apply`(`private_outputs`) 뒤에 `ot.cmd proxy_coexistence on`을 씁니다. `off`는 구간이 열려 있으면 되돌린 뒤 끕니다. 센서 슬롯이 `private_outputs`가 아니면 소유 판정이 센서를 찾지 못해 아무것도 하지 않습니다. F11·lease 종료·권한 재읽기·render_probe off에서도 꺼지고 값이 복원됩니다.
- 사전 검사(하나라도 틀리면 켜지 않고 status의 `proxy_sensor_coexistence.reason`에 이유를 남김): 게임 폴더의 로드된 `dxgi.dll`, 그 파일 sha256 `d819c168…f4dc`, `dxgi+0x9FE10`·`+0x17580`의 .text 32바이트, `0xC737AC==1`·`0xC7381C==0x3D`·`0xA3D840<=6`·`0xB10FE8<=4`, 쓰는 자리가 `.data`의 쓰기 가능 페이지. 켠 뒤에도 구간 진입마다 `0xC737AC==1`을 다시 보고 틀리면 값을 복원하고 멈춥니다. 프록시 내부 오프셋은 모두 `native/proxy_gate.hpp`의 `Layout`에 있고 출처 절을 달아 두었습니다. 프록시 버전이 바뀌면 sha256에서 걸러집니다.
- 동작: 렌더 스레드의 기존 `0x2B3203` 훅에서 `PassCommands`로 패스 소유를 판정합니다(이름 없는 패스는 메인). 켜 있는 동안 센서 슬롯의 모든 패스(라이팅·블러 포함)에 이름을 붙이는 모드가 컴파일 훅에서 같이 켜집니다. 센서 진입 때 프록시가 프레임이 바뀔 때 하는 재복사를 먼저 재현한 뒤 0을 씁니다. Present 훅은 쓰지 않습니다(스레드가 다를 수 있어서). 프레임이 바뀌면 프록시의 재복사가 값을 되돌리므로 열린 구간이 다음 프레임까지 남지 않습니다.
- status `proxy_sensor_coexistence`: `enabled`, `reason`, `in_sensor_interval`, `counters`(`interval_entries`·`interval_exits`·`sensor_binds`·`main_binds`·`lookup_miss`(이름 없는 패스, 메인 대부분 포함)·`ring_flagged`·`ring_invalid`·`ring_count_max`·`entries_with_nonidle_draw_state`·`recopies`). 시험: `cmake --build build --target ot_proxy_gate_test`(가짜 프록시 메모리 블록으로 사전 검사 분기, 쓰기·복원 순서, 링 표시).
- 아직 코드로 확인하지 못한 가정(△): 링 키가 센서 `pass` 포인터와 같음, `private_outputs`의 네임스페이스 라벨이 `mirrorN`, 프레임 브래킷과 렌더 스레드의 관계, 장치 vtable `[0x108]` 확인(조사 §4.2 항목 6)은 구현하지 않았고 훅 시그니처 검사(`find_target`)만 걸립니다.

## HUD 궤적 데칼

메인 화면의 도로 위에 계획 궤적을 반투명하게 그립니다([설계와 구현 상태](../docs/legacy/24_hud_overlay_design.md)). 평소에는 릴레이가 `/ets2/overlay/path`를 받아 그립니다([브리지 문서](../bridge/README.md#hud-궤적-오버레이)). 릴레이 없이 world 경로 파일을 그리는 시험 명령은 다음과 같습니다. 런처·릴레이를 중지한 상태에서 실행합니다.

```powershell
.\ot\ot.cmd overlay --file bridge\recordings\gt-path\current-lane.json   # lease를 잡고 Ctrl+C(또는 --duration)까지 표시
.\ot\ot.cmd overlay status          # 다른 창: main0 카메라·pass span·블릿 판정·데칼 통계
.\ot\ot.cmd overlay capture --png   # 다른 창: 데칼이 그려진 연속 2프레임(main0/composition_out) 저장
.\ot\ot.cmd overlay clear           # 공유메모리의 경로를 숨김으로
```

`--file`은 `frame_id: "world"`, `points: [[x, y], …]`(ROS world = SCS X, −Z) JSON입니다. 1초마다 SDK 자세에서 트럭에 가장 가까운 점부터 앞쪽 200 m(최대 256점)를 골라 쓰고, 노면 높이는 core `resolve_layout`의 base_link 원점(구동축 아래 명목 지면점)으로 정합니다. `--width`(기본 3.5 m)·`--alpha`(0.22), 노면 판정 `--z-tolerance`(1 m)·`--slope-deg`(8°), 블릿 판정 `--detector compiled_span|backbuffer_usage`를 고릅니다. 설치된 `ot_config.json`의 `allow_tier1`·`singleplayer_research`·`allow_render_probe`가 필요합니다. 종료하면 overlay를 끄고 lease를 반납합니다.

`status`(lease 불필요)의 `main_passes.scene_cameras`는 graph buffer 0–2별 `scene defattr` 카메라(`viewport_depth`·projection), `compiled`는 main pass compile 수, `blit_detection`은 composition_out 다음 첫 단일 RT bind의 판정 집계(`both`가 정상), `decal.skips`는 그리지 않은 이유별 수입니다. 렌더 스레드 비용은 `hooks`의 `overlay.blit_observation` 항목(QPC tick)입니다. `capture`는 `%LOCALAPPDATA%\ETS2AutonomyLab\ot\<게임 PID>\overlay-capture-*`(또는 `--out`)에 raw·`capture.json`을 쓰고, 같은 프레임 카메라로 투영한 경로 시작·페이드 시작·끝의 픽셀(`marks`)을 함께 남깁니다. `--png`에는 NumPy·Pillow가 필요합니다.

## Phase 1 고속도로 4뷰

[phase1-highway-fh4-private.json](presets/phase1-highway-fh4-private.json)과 [phase1-lidar-private.json](presets/phase1-lidar-private.json)을 함께 사용합니다. Scania S는 [phase1-highway-scania-s-private.json](presets/phase1-highway-scania-s-private.json)을 씁니다. 장착 좌표와 해상도는 [차량별 리그](../docs/legacy/14_phase1_highway_sensors.md)에 있습니다.

전방은 선바이저 바깥에, 측면은 미러 하우징 뒤쪽에 부착했습니다. 네 카메라는 캐빈 서스펜션을 따릅니다. 자차 body는 엔진의 full-list 제출 경로를 사용합니다.

core 0.26.1의 브리지 private 리그는 `capture_warmup: true`를 사용합니다. 유휴 뒤 요청된 뷰를 한 프레임 준비하고, 바로 다음 Present의 같은 뷰에서 수집합니다. 요청이 없으면 센서 렌더를 생략합니다. 이전 queued graph가 끝난 뒤 private 배열을 갱신합니다. rig-only와 non-private 리그는 연속 렌더하며, 비교용으로 `capture_warmup: false`를 지정할 수 있습니다.

## 실시간 미리보기

```powershell
.\ot\ot.cmd preview --config .\ot\presets\phase1-highway-fh4-private.json --format rgbd8 --duration 60
.\ot\ot.cmd camera_rig apply --config .\ot\presets\phase1-highway-fh4-private.json --rig-only
.\ot\ot.cmd panic
```

Python 미리보기는 장착 위치·회전·FOV를 편집하는 개발 UI입니다. 수집은 릴레이와 같은 native stream/IPC를 사용하고 종료 시 자기 lease만 해제합니다. `--duration`으로 실행 시간을 명시합니다.

core는 Tier·render probe·camera rig·stream 변경과 운전 명령을 lease 소유자에게만 허용합니다. 따라서 `camera_rig apply`는 lease를 잡고 heartbeat를 보내며 Ctrl+C(또는 `--duration`)까지 리그를 유지하고, 끝나면 lease 해제로 Tier 0에 돌아갑니다. lease 없이 CLI 단독으로는 `tier`·`render_probe`·`stream`·`camera_rig`의 상태 조회, `panic`, 그리고 `parallel_passes`가 동작합니다. `parallel_passes`는 무엇을 수집하는지가 아니라 패스를 언제 기록하는지만 바꾸므로 lease와 무관하게 켜고 끌 수 있습니다. 켜려면 게임 EXE 일치, 설치 권한 `singleplayer_research`·`allow_tier1`·`allow_parallel_passes`가 필요하고, F11·lease 종료·권한 재적재 때 core가 원래 경로로 되돌립니다(`ot/native/core.cpp`의 `parallel_passes` 명령). 런처는 릴레이가 첫 상태를 보고할 때마다 이 명령으로 다시 켭니다. 장착 원점 계산은 DLL과 릴레이가 같은 SDK 기반 함수를 사용합니다. 일반 실시간 표시는 apps 런처와 Foxglove를 사용합니다.

## 기록·오프라인 도구

```powershell
.\ot\ot.cmd lidar '<frame.tar.zst>' --config .\ot\presets\phase1-lidar-private.json --output lidar.npz
```

디렉터리·ZIP·TAR.ZST 묶음은 `otpy.bundles`에서 읽습니다. Zstandard 의존성은 `requirements-recording.txt`에 있습니다. ROS 기록은 [런처](../bridge/README.md#기록과-재생)에서 관리하며, 차량 상태는 기본 `bridge/recordings`, 영상·라이다는 지정한 저장 폴더에 남깁니다.

### 오프라인 객체 박스 투영과 가림 판정

`otpy project_boxes`는 해당 pass의 카메라와 렌더 모델 자세로 차량 박스를 투영합니다. `otpy reconstruct`는 geometry DSV 또는 attributes Z를 선택해 복원합니다. 명령별 입력은 `ot.cmd <command> --help`에서 확인합니다. 이동 AI 2대·6시점에서 현재 자세의 RGB/DSV 정합이 ±0.5초 자세보다 높았습니다.

## IPC·시각

명령 pipe는 `\\.\pipe\ot`, 로더는 `\\.\pipe\ot_loader`입니다. SDK 상태는 `Local\OT_State`, 센서 묶음은 `Local\OT_Bundles`, HUD 궤적은 `Local\OT_Overlay`(seqlock generation, 쓰는 쪽 하나)를 사용합니다. 슬롯은 원자적 소유권 전환 뒤 읽고 즉시 반환합니다. 공유 GPU stream 소비자는 fence 반환까지 담당합니다.

**`OT_State`는 한 번에 한 리더만 읽습니다.** 읽기가 슬롯을 가져가는 링이라 SDK 프레임 하나는 리더 하나에게만 갑니다. 리더가 둘이면 서로 프레임을 조용히 빼앗아 양쪽 다 프레임이 빕니다. 평소에는 런처의 릴레이가 그 리더이고, 다른 도구는 릴레이의 ROS 토픽을 읽습니다. `otpy.StateReader`는 살아 있는 동안 이름 있는 mutex `Local\OT_State_Reader`를 잡고, 이미 잡혀 있으면 이 규칙을 적은 오류로 열기를 거절합니다. 일부러 함께 읽는 연구 도구(`research/can_scan.py`, `can_probe.py`의 `--share-state`)만 `StateReader(share=True)`로 잠금을 건너뜁니다. 이 잠금을 쓰는 직접 리더는 `ot.cmd watch`, `apps/sysid`의 주행 스크립트(`sysid_drive.Session`), `research/can_scan.py`·`can_probe.py`·`trailer_brake_drive.py`입니다. 릴레이(`bridge/windows/state_source.cpp`)는 아직 이 mutex를 잡지 않으므로, 릴레이가 도는 동안 위 도구를 띄우면 잠금이 막지 못하고 둘 다 프레임을 잃습니다. 그때는 런처를 중지한 뒤 실행합니다.

카메라·차량 관측은 `render_sample.*`의 숫자 구조체로 전달합니다. SDK 스냅샷은 참조로 공유하고, 완성된 슬롯의 JSON은 전송 작업자가 생성합니다. `ros` 형식은 촬영 자세·시각·요청한 GT를 담고, `raw`·`raw+ros` stream과 진단 관측은 pass·이미지 연결·전체 SDK 진단도 유지합니다.

`hooks`는 훅별 호출 시간, `sdk_timing`은 SDK channel·frame_start·frame_end 콜백의 누적·최대 QPC tick을 돌려줍니다. 둘 다 게임 메인 스레드 비용입니다. `main_profile`은 메인 스레드의 명령 포인터를 10–1000 Hz로 최대 120초 샘플해 모듈별 비중과 256바이트 단위 hot RVA를 돌려줍니다(샘플당 정지 평균 약 25 µs). `depth`(0.34.0, 최대 64)를 주면 정지한 동안 호출 스택도 풉니다. 락을 잡는 `RtlLookupFunctionEntry`·`RtlVirtualUnwind` 대신 시작 때 읽어 둔 모듈 `.pdata`와 대상 스택 범위만 읽는 자체 unwinder(`stack_unwind.cpp`)라, 로더 락이나 힙 락을 쥔 채 멈춘 메인 스레드와 교착하지 않습니다(정지 평균 약 31 µs, depth 48). 끝난 뒤 `action:"stacks"`가 같은 스택을 묶어 페이지 단위로 돌려줍니다(`ot.cmd main_profile stacks --out <file>`). `thread_id`(0.34.1, CLI `--thread`)를 주면 메인 스레드 대신 다른 게임 스레드를 샘플합니다. `traffic`은 교통 차량 목록을 읽습니다. 둘 다 읽기 전용이라 lease가 필요 없습니다. 측정은 `.\ot\ot.cmd perf <label> --profile-hz 250`으로 PresentMon과 이 카운터들, 게임 스레드별 CPU를 한 JSON(`research/live/<날짜>-perf/`)에 남기고 `perf_table`로 비교합니다. 스택은 `<label>.stacks.json`에 남고 `ot.cmd hotspots <json...> [--focus eurotrucks2.exe+0xRVA] [--folded out.txt]`가 함수별 ms/프레임으로 묶습니다([성능](../docs/legacy/18_performance.md#cpu-병목-분석), [계획](../docs/legacy/26_cpu_optimization_plan.md)).

SDK frame_end는 물리 결과 이후이며 렌더 보간·장면 준비가 뒤따릅니다. 센서 묶음은 실제 pass Present ID를 기준으로 맞춥니다. [좌표·시각](../docs/base/04_sensors_and_data.md), [렌더 구조](../docs/legacy/12_dx11_mirror_render_path.md).

## 게임 업데이트

새 게임 빌드에서는 실행 파일·SDK와 `schema`의 주소·필드를 대조하고, 정차 상태에서 SDK·물리 자세 → 한 센서의 RGB·DSV·투영 → 전체 리그 순으로 확인합니다. 기본 미러·자차 가림·같은 프레임 정합과 메타로더 해제·패닉 복구를 확인한 뒤 사용자에게 알리고 전경 성능을 측정합니다.

| 증상 | 확인할 경로 |
| --- | --- |
| 영상 이름과 픽셀 혼합 | pass 명령 구간·pool 리소스 재사용 |
| HUD 미러 더미 그림 | 출력 namespace·alias·같은 index의 camera/drawable |
| 차체 일부 누락 / 가까운 검은 띠 | geometry subset / 픽셀 depth와 외판 메시 교차 |
| 먼 차량 누락 | LOD·도로 visibility·cut plane·pass 제출 목록 |
| 깊이·박스 불일치 | DSV·실제 projection·pass 시각의 렌더 모델 자세 |
| 프레임 저하 | 전경 PresentMon·hook 비용·readback·ROS 부하 |

RenderDoc 캡처는 일반 hook 실행과 분리합니다. Steam이 새 프로세스를 만들면 RenderDoc 로딩 여부를 확인하고 스크립트는 RenderDoc의 Python 환경에서 실행합니다.

[포팅 계획](../docs/legacy/20_windows_native_port_plan.md), [성능](../docs/legacy/18_performance.md), [중요한 시행착오](../docs/project/lessons.md).

## 게임 이벤트와 activate 입력 (loader 0.49.0, core 0.67.0)

loader 0.49.0과 core 0.67.0은 빌드와 게임 없는 시험만 마쳤고 게임에는 아직 설치하지 않았습니다(P2-7, P2-3b). loader는 이제 자기 버전을 따로 가집니다(`CMakeLists.txt`의 `OT_LOADER_VERSION`). 전에는 같이 빌드되는 core의 번호를 따랐으므로, 앞으로는 loader 코드가 바뀔 때만 이 번호를 올립니다.

**게임 이벤트(P2-7).** loader가 SDK 초기화 때 `SCS_TELEMETRY_EVENT_gameplay`(텔레메트리 1.01)를 등록해 두고, core가 브리지로 구독하면 SDK가 준 이벤트 구조체를 그대로 넘깁니다. core는 콜백이 돌아가기 전에 이벤트를 JSON으로 복사합니다(`native/game_events.hpp`). SDK 헤더(`research/sdk/include/common/scssdk_telemetry_common_gameplay_events.h`)의 id 8개(`player.fined`, `player.tollgate.paid`, `player.use.ferry`, `player.use.train`, `job.delivered`, `job.cancelled`, `car_job.delivered`, `car_job.cancelled`)와 속성 이름·타입을 바꾸지 않고 씁니다. s64 금액은 정수로 남고, 헤더에 없는 id도 그대로 지나갑니다.

- 상태의 `game_events`는 `available`, 쓸 수 없을 때의 `reason`, `received`(마지막 `seq`), `dropped`, `invalid`, `events`를 담습니다. 각 이벤트는 SDK 프레임 600개 동안 실린 뒤 빠집니다. 64개나 16 KiB를 넘으면 오래된 것부터 일찍 빠지고 `dropped`에 셉니다. 16 KiB는 상태 슬롯의 base 예산 안이라 `OT_State` ABI는 2 그대로입니다.
- 이벤트 하나는 `{"seq","id","frame_id","game_time_min","paused_simulation_time_us","steady_ns","attributes"}`입니다. `game_time_min`은 SDK 채널 `game.time`(게임 안 분)이며, 이 값을 위해 `schema/1.62.3.3/fields.json`의 `sdk_fields`에 `game.time`을 더했습니다. `steady_ns`는 `DriveCommand.sent_steady_ns`와 같은 시계(QPC)입니다.
- 릴레이는 각 이벤트를 `seq` 순서로 한 번씩 `/ets2/game/events`(`std_msgs/String`, reliable, depth 50, latched 아님)에 JSON 한 줄로 냅니다. 예: `{"attributes":{"fine.amount":300,"fine.offence":"red_signal"},"frame_id":81234,"game_time_min":4925,"id":"player.fined","paused_simulation_time_us":5250123,"seq":3,"steady_ns":123456789012345}`. 릴레이가 시작하기 전에 받은 이벤트는 내지 않고, 어느 상태에도 실리지 못한 `seq`는 `/diagnostics`의 `game_events.lost`에 셉니다. 런처의 상태 기록에 이 토픽을 더했습니다.

**activate 입력(P2-3b).** loader의 `ot_drive` 장치에 semantical `activate`를 13번째 입력으로 등록했습니다. 사용자 프로필 두 개의 `controls.sii`가 모두 `` mix activate `keyboard.enter?0 | joy.b1?0 | semantical.activate?0` ``이라 따로 연결할 필요가 없습니다(1.62.3.3, 읽기만 함). 운전 API에 ABI-1 꼬리 `activate`, core 파이프 `drive` 동작 `activate`(`epoch` 필요), `DriveCommand.activate_presses`를 더했습니다. 방향지시등과 같은 규칙입니다: 무장된 소유자·epoch의 누르기 한 번을 100 ms 누르고 100 ms 쉬며, 자기 대기열에 4개까지 두고, 해제하면 대기 중인 것을 버립니다. 릴레이는 같은 소유자의 epoch에서 처음 본 count부터 새 count마다 한 번 누르고, 1 Hz 상태의 `activate_presses`·`rejected_activate_presses`에 셉니다.

**호환.** module API에 선택적 꼬리 `attach_loader`(`OtLoaderInfo`: loader 버전과 기능 비트)를 더했습니다. loader 0.49.0은 module 크기가 닿는 꼬리만 부르므로, 크기가 40바이트인 core 0.66.0에는 `attach_drive`만 부르고 core는 전처럼 동작합니다(게임 이벤트는 loader가 받아 `unforwarded`에 셉니다). loader 0.48.0은 `attach_loader`를 부르지 않으므로 core 0.67.0은 게임 이벤트를 등록하지 않습니다. 이때 상태의 `game_events.reason`은 `loader_before_0.49.0`, `drive.activate`는 false이고, `drive` 동작 `activate`는 loader 0.49.0이 필요하다는 오류로 거절됩니다. 나머지 기능과 실행 파일 해시 게이트는 그대로입니다. 확인할 곳은 `ot.cmd loader status`의 `loader_version`·`features`·`gameplay_events`(`received`, `unforwarded`)와 `ot.cmd version`의 `loader`·`game_events`입니다. 게임 없는 시험은 `cmake --build build --target ot_game_events_test ot_drive_test`이고, `pixi run test-portable`에도 들어 있습니다.

**설치(게임을 껐다 켤 때).** 게임을 정상 종료한 뒤 `dist/ot_loader.dll`을 `bin/win_x64/plugins/`에, `dist/ot_core.dll`을 `plugins/ot_runtime/`에 넣고 게임을 다시 켭니다. 릴레이와 스택(`ros2/install`)은 바뀐 `DriveCommand`로 함께 다시 빌드합니다. 예전 빌드와 섞으면 새 릴레이가 예전 노드의 짧은 메시지를 읽지 못해 운전 명령이 빠질 수 있습니다. 게임에서 아직 확인하지 않은 것(△): SDK가 실제로 이벤트를 보내는지와 속성 값, 이벤트가 오는 프레임, 100 ms 누르기로 수동 요금소 결제가 되는지, Enter를 같이 쓰는 다른 상호작용(주유소, 회사 입구 등)에서 activate가 무엇을 하는지.

## 게임 GT 토픽과 트레일러·주차 입력 (loader 0.50.0, core 0.68.0)

loader 0.50.0과 core 0.68.0은 빌드와 게임 없는 시험만 마쳤고 게임에는 아직 설치하지 않았습니다(P2-10, [docs/41](../docs/game/41_gt_inventory.md)의 칸 번호). 함께 바뀐 릴레이와 `ets2_msgs` 0.7.0을 같이 설치해야 새 토픽과 입력이 나옵니다.

**core 0.68.0: 더 읽는 SDK 채널.** `schema/1.62.3.3/fields.json`의 `sdk_fields`에 마모(`truck.wear.engine/transmission/cabin/chassis/wheels`, `trailer.0.wear.body/chassis/wheels`, A11), `job.cargo.damage`(A12), 실제 램프(`truck.light.lblinker/rblinker/beacon/aux.front/aux.roof`, A13), `truck.fuel.warning`·`truck.adblue.warning`·`truck.adblue.consumption.average`(A9), 축 올림 표시(`truck.lift_axle.indicator`, `truck.trailer.lift_axle(.indicator)`), `local.scale`(A29), `rest.stop`·`mandatory.break`, `trailer.0.acceleration.angular`를 더했습니다. 새 목록 `sdk_extra_trailer_fields`는 둘째부터 열째 트레일러(`trailer.1`–`trailer.9`)의 `connected`, `world.placement`, `cargo.damage`, `wear.*`입니다(A27). 이 목록만 `no_value` 플래그 없이 등록하므로, 없는 트레일러는 상태에 아무것도 더하지 않고, 있다가 빠진 트레일러는 마지막 칸이 `available: false`로 남습니다. 모두 SDK 채널이라 loader와 상관없이 core만 바꿔도 읽힙니다.
- 상태 맨 위에 `configs_revision`이 생겼습니다. 트럭 외 SDK 구성(`job`, `trailer.N`, `controls`, `substances` 등)이 올 때마다 1씩 늘고, 파이프 `configs`의 각 id에도 그때의 `revision`이 붙습니다. 릴레이는 이 값이나 `truck_generation`이 바뀔 때 `configs`·`truck_config`를 다시 읽습니다.
- 상태 크기: `tests/world_read_test.cpp`의 가장 넓은 기본 상태가 21,215 → 29,452바이트입니다(새 채널 전부와 트레일러 열 개 모두 있을 때. 기본 상태 허용치 106,496 안). `OT_State` ABI는 2 그대로입니다.
- `fields.json`이 16,380바이트를 넘어 MSVC의 문자열 리터럴 한도(C2026)에 걸리므로, `CMakeLists.txt`가 스키마를 약 8,000바이트마다 줄 끝에서 나눈 raw 리터럴 여러 개로 내장합니다(`OT_SCHEMA_LITERAL`, 컴파일러가 이어 붙임).
- `version`의 capabilities에 `drive_controls`, `configs_revision`, `trailers_1_to_9`, `wear_lights_job_damage`를, `loader`에 `controls`(loader가 등록한 입력 이름)를 더했습니다. 상태의 `drive.controls`는 누를 수 있는 입력의 비트(OtDriveControl)입니다.

**loader 0.50.0: 게임 입력 20개(G5–G13).** `ot_drive` 장치의 13번부터 32번에 semantical 입력 `attach`, `parkingbrake`, `gearup`, `geardown`, `gear0`, `geardrive`, `gearreverse`, `drive`, `reverse`, `light`, `hblight`, `flasher4way`, `horn`, `liftaxle`, `liftaxlet`, `engine`, `cruiectrl`, `cruiectrlinc`, `cruiectrldec`, `cruiectrlres`를 이 순서로 등록했습니다(SDK 한도 400개). 사용자 프로필 두 개의 `controls.sii`에서 이 mix가 모두 `| semantical.<이름>?0`으로 끝나는 것을 확인했습니다(읽기만 함). docs/41 5b의 결론대로 `hlight`·`hblinker`는 없고 상향등은 `hblight`, 비상등은 `flasher4way`입니다. 변속 방식(A7)을 아직 게임에서 보지 못해 변속 mix 일곱 개를 모두 넣었습니다. 어느 것이 듣는지는 `VehicleConfiguration.shifter_type`과 게임에서 확인합니다.
- 운전 API에 ABI-1 꼬리 `press(control)`와 `controls`(등록한 입력의 비트)를 더했습니다(`drive_api.hpp`의 `OtDriveControl`, 번호는 ABI라 뒤에만 더함). core 파이프 `drive` 동작 `press`는 `control`(위 이름)과 `epoch`를 받습니다.
- 받아들이는 규칙은 activate와 같습니다: 무장된 소유자와 epoch이면 축과 상관없이 받고, 한 번 누르면 100 ms 누르고 100 ms 쉽니다. 다른 점 둘. (1) 주차 브레이크·변속·엔진·크루즈(`ot_drive_pedal_controls`)는 그 epoch이 페달을 가진 동안만 받습니다. 리타더·엔진브레이크가 페달을 따라가는 것과 같은 이유로, 사람이 페달을 잡은 LCC 단독 주행이나 운전자가 브레이크로 페달을 되찾은 뒤에는 스택이 차의 움직임을 바꾸는 입력을 넣지 않습니다. 연결·등화·경적·축 올림은 축과 상관없이 받습니다. (2) 입력 20개가 대기열 하나(8개)를 같이 써서 보낸 순서대로 게임에 갑니다(예: 중립 → 후진). 해제하면 대기 중인 것을 버리고 누르고 있던 것은 마칩니다. 속도로 막는 규칙은 넣지 않았습니다. 게임 안에서만 결과가 생기고, 잘못 누른 것은 기록(`drive_commands.control_presses_by_name`)에 남기 때문입니다.
- 스택 없이 게임에서 눌러 보려면 `.\ot\ot.cmd press attach`(여러 개는 순서대로, 예: `press parkingbrake gear0 reverse`, `activate`도 됨)를 씁니다. 브리지 lease를 잡으므로 런처의 릴레이를 먼저 멈추고, 게임 창을 앞에 두면 arm한 뒤(페달 입력이 있으면 축 3, 없으면 1) 누르고 해제합니다. arm 동안 조향은 0, 페달 입력이 있으면 페달도 0으로 잡습니다. `ot_config.json`의 `allow_drive`와 운전 프로필이 필요합니다.
- `DriveCommand`에 `attach_presses`부터 `cruise_resume_presses`까지 누른 횟수 칸 20개를 더했습니다(activate_presses와 같은 규칙). 릴레이는 같은 소유자의 epoch에서 처음 본 count부터 새 count마다 한 번씩, 한 명령 안에서는 칸 순서대로 `press`를 보내고, 1 Hz 상태의 `control_presses`, `rejected_control_presses`, `control_presses_by_name`(누른 것만)에 셉니다.

**릴레이의 새 토픽(ets2_msgs 0.7.0).**
- `/ets2/game/job` `ets2_msgs/JobInfo`(latched, 바뀔 때만, B1): 화물 id·이름·질량·단위, 적재 여부, 출발·도착 도시와 회사(id와 이름), 수입, 기한(`delivery_time_min`, 게임 시각), 계획 거리, 시장, 특수 여부, 모든 속성의 JSON(`attributes_json`), 구성 revision. 일이 없으면 `active: false`.
- `/ets2/vehicle/configuration` `ets2_msgs/VehicleConfiguration`(latched, 바뀔 때만, A7·A21·A26): 트럭 id·브랜드·이름, `shifter_type`, 5륜(`hook_base_m`)과 캐빈 관절(`cabin_base_m`, base_link), 노면 이름 표(`substances`), 속성이 있는 트레일러마다 `TrailerConfiguration`(킹핀 `hook_position_m`과 바퀴 위치·반경·플래그는 트레일러 원점의 ROS 축, 차체·체인 종류, 번호판).
- `/ets2/vehicle/trailers` `ets2_msgs/TrailerState`(SDK 프레임마다, A22·A23·A27): 상태에 채널이 있는 트레일러마다 `TrailerStatus`(연결 여부와 그 유효 여부, 연결과 상관없이 SDK가 준 world 위치·자세 쿼터니언·yaw, 첫 트레일러의 속도·각속도·가속도·각가속도, 화물 손상, 마모). 예전 `/ets2/ground_truth/trailer/pose`는 그대로입니다.
- `/ets2/vehicle/status` `ets2_msgs/VehicleStatus`(100 ms마다, 그리고 플래그·램프가 바뀌는 즉시, A8·A9·A11·A12·A13·A28·A29·C3): 게임 시각, 지도 축척, 휴식까지 남은 시간, 마모, 일의 화물 손상, 엔진·전기, 램프, 비상등 스위치, 와이퍼, 차동 잠금, 축 올림 표시, 공기압 경고, 연료 남은 거리·경고, AdBlue 경고·평균 소비, 내비 남은 거리·시간, 주행거리계.
- `/ets2/wheels/state`에 같은 순서로 `suspension_deflection_m`, `substance`, `lift`를 더했습니다(A4, core가 이미 읽던 채널).
- 구성은 상태 스레드를 막지 않도록 따로 읽고, 둘 중 하나라도 실패하면 아무것도 내지 않고 1초 뒤 다시 읽습니다. 1 Hz 진단에 `configurations`(읽은 횟수, 실패와 마지막 오류, 발행 수, 본 revision)와 `status_published`가 있습니다.

**섞인 조합.**
- loader 0.49.0 + core 0.68.0: 새 채널, 트레일러 1–9, `configs_revision`은 그대로 됩니다(SDK 채널은 loader를 거치지 않음). 0.49.0의 운전 호스트는 activate에서 끝나므로 `drive.controls`는 0이고 `press`는 "resident loader 0.50.0" 오류로 거절되어 릴레이가 `rejected_control_presses`에 셉니다. 이벤트·activate·깜빡이는 그대로입니다.
- loader 0.50.0 + core 0.67.0: core는 호스트를 activate까지만 읽어 전처럼 동작합니다. 입력 20개는 등록되지만 누를 길이 없습니다. module API는 0.49.0과 같습니다(크기 48).
- loader 0.48.0 + core 0.68.0: 0.67.0 때와 같습니다(이벤트·activate·입력 없음).
- 새 릴레이 + core 0.67.0: `configs_revision`이 없으면 구성을 2초마다 읽어 바뀐 것만 냅니다. 0.68.0 채널은 모름 값(NaN, `-1`, `255`, `INT32_MIN`)으로 나가고 트레일러는 첫째만 나옵니다. `press`는 core가 모르는 동작이라 거절로 셉니다.
- 예전 릴레이 + core 0.68.0: 상태의 새 칸을 무시하고 전처럼 동작합니다(ABI 2 그대로).
- 스택과 릴레이는 같은 `ets2_msgs`(0.7.0)로 다시 빌드합니다. `DriveCommand`의 타입이 달라 섞으면 운전 명령이 이어지지 않을 수 있습니다.
- 게임 없는 시험: `pixi run test-portable`의 `drive_control`(입력 대기열·페달 규칙·장치 입력 순서), `ot_game_events`(꼬리 크기), `ot_world_read`(상태 크기), colcon `ets2_relay`의 `messages_test`(새 메시지 네 개와 바퀴 칸을 생성된 타입으로 역직렬화, 구성 발행 규칙, 옛 core의 모름 값), `ros_endpoint_test`(칸 순서, 대기열 8, 옛 core 거절, epoch).

**`ot_sampler` 시험.** `main_profile`의 샘플러가 매 표본 뒤 타이머를 한 주기로 다시 걸어, 깨어나는 지연과 정지 시간이 주기마다 더해졌습니다. 모든 코어가 바쁠 때(낮은 우선순위 학습 작업, CPU 80–97%) 1 kHz 요청이 초당 360–650개로 떨어져 시험의 50% 기준 아래로 내려갔습니다(교착이나 실패는 없었음). 0.68.0의 `thread_sampler.cpp`는 QPC로 정한 시각표에 맞춰 표본을 뜨고, 한 주기 넘게 밀리면 몰아서 뜨지 않고 건너뜁니다. 같은 부하에서 97–100%였습니다. 시험은 "스스로 끝남(교착 없음), 오류 없음, 길이 안에 끝남"과 "요청의 5% 이상(도중에 멈추지 않음)"으로 나눠 보고, 실제 비율은 줄마다 출력합니다. 보통 우선순위의 부하는 샘플러 스레드의 CPU도 가져가므로(이 시험 여섯 개를 학습·빌드와 동시에 돌리면 스택 실행이 18–19%) 비율 자체는 시험 조건으로 두지 않았습니다.

**설치(게임을 껐다 켤 때).** 게임을 정상 종료한 뒤 `dist/ot_loader.dll`을 `bin/win_x64/plugins/`에, `dist/ot_core.dll`을 `plugins/ot_runtime/`에 넣고 게임을 다시 켭니다. 릴레이와 스택(`ros2/install`)은 `ets2_msgs` 0.7.0으로 함께 다시 빌드합니다. 이전 파일은 `dist/backups/`(`ot_loader-0.49.0.dll`, `ot_core-0.67.0.dll`과 pdb, `ot_schema-0.67.0.json`)에 있습니다. core만 0.68.0으로 먼저 바꿀 수도 있습니다(게임을 켠 채 위 "상태·패닉·DLL 교체"의 `loader unload` → 교체 → `loader load`. 그러면 loader 0.49.0 + core 0.68.0 조합이라 입력 20개는 없음).

**게임에서 아직 확인하지 않은 것(△).** 새 채널 값(특히 마모가 충돌 때 오르는지, 램프·비상등, `local.scale`), 연결하지 않은 트레일러에서 `trailer.0.world.placement`가 나오는지와 그 값, `trailer.1`–`trailer.9`가 더블 트레일러에서 나오는지, 각 입력이 100 ms 누르기로 듣는지(특히 `attach`, `engine`, `horn`), 변속 방식에 따라 어느 변속 mix가 드는지.

## AI 차량의 의도 (core 0.69.0, ets2_msgs 0.8.0)

core 0.69.0은 빌드와 게임 없는 시험만 마쳤고 게임에는 아직 넣지 않았습니다(P4-2, [docs/34](../docs/game/34_game_traffic_state.md), [docs/41](../docs/game/41_gt_inventory.md) E4·E5). loader는 0.50.1 그대로입니다. 이전 core는 `dist/backups/ot_core-0.68.0.dll`(pdb, `ot_schema-0.68.0.json`)에 있습니다.

**무엇을 내는지.** 교통 GT(`engine.traffic`)의 AI 차량 가운데 트럭에서 가까운 48대에 `path`가 붙습니다. 릴레이는 이것을 `TrafficState`의 평평한 배열로 넘깁니다(칸 설명은 `ros2/src/ets2_msgs/msg/TrafficState.msg`).

- 앞 구간 최대 8개: 종류(1 도로 차로, 2 prefab 부분), 길이, 지도 item uid, 들어오고 나가는 지도 node 번호, prefab 서술자의 첫·끝 곡선 번호. 구간 0은 차가 지금 있는 구간입니다.
- 깜빡이 구간 최대 4개: 쪽(1 왼쪽, 2 오른쪽), 구간 0의 시작에서 잰 시작·끝 거리(끝이 열려 있으면 null).
- 교차로 충돌 칸 최대 8개: 구간 번호와 교차 레코드의 서술자 곡선 번호. provider의 `conflict` event에 나오는 `others[].curve`와 같은 번호입니다.
- 구간 0에서의 진행 거리는 null입니다. 1.62.3.3에서 읽을 자리를 아직 모릅니다(스키마에 `progress_offset`이 생기면 읽습니다).
- node uid 칸은 0입니다. 지도 uid와 node 번호로 provider 지도에서 찾습니다(메모리에서 읽는 길은 다음 프로브 덤프로 찾음).

**읽는 방법.** 오프셋은 `schema/1.62.3.3/fields.json`의 `traffic_intent`에 있고 근거도 거기에 적었습니다. 차량의 `path_items`(+0xF0)·`path_rules`(+0x198) 목록을 따라가며, 차로 객체·규칙 객체·교통 item은 한 프레임 안에서 한 번만 읽습니다(같은 차로의 차들이 같은 객체를 씀). 게임 포인터는 프레임을 넘겨 기억하지 않습니다. 값 검사에 걸리면 그 구간이나 칸만 빠지고 이유가 교통 `error`에 남습니다. 실행 파일 SHA 게이트는 전과 같습니다.

**메인 스레드 비용과 조절.** 읽기는 다른 교통 GT처럼 SDK 프레임 끝(게임 메인 스레드)에서 합니다. 프레임마다 읽기 횟수가 `read_limit`(4,096)에 닿으면 남은 먼 차는 의도 없이 냅니다. `ot.cmd sdk_timing`의 `intent`(QPC 틱)·`intent_reads_last_frame`·`intent_vehicles_last_frame`으로 잽니다. 설치된 `ot_config.json`에 `"traffic_intent_vehicles": N`(0이면 끔, 없으면 스키마의 48)을 넣고 `ot.cmd reload_permissions`(Tier 0으로 돌아감)나 `loader reload`로 바꿀 수 있습니다.

**상태 크기.** `OT_State`는 ABI 2·칸 262,144바이트 그대로입니다. 예산은 교통 256 × 512 + 신호 64 × 384 + 의도 48 × 1,024 + 나머지 57,344(전에는 106,496, 잰 최댓값 29,452)입니다. 게임 없는 시험(`ot_world_read`)의 값:

| 상태 | 바이트 |
|---|---|
| 차량 150 + 트레일러 30 + 신호 64, 의도 없음(0.68.0과 같음) | 87,830 |
| 같은 장면, 가까운 48대에 실측 같은 경로(구간 5, 깜빡이 1, 칸 2) | 101,990 |
| 상한 최악(가장 넓은 항목 256, 가장 넓은 경로 48, 신호 64), 0.68.0 | 178,268 |
| 상한 최악, 0.69.0 | 225,308 |

**호환.** 예전 릴레이 + core 0.69.0: `path`를 무시합니다(ABI 그대로). 새 릴레이 + 예전 core: 의도 배열의 개수가 모두 0입니다. 스택(`ros2/install`)과 릴레이는 `ets2_msgs` 0.8.0으로 함께 다시 빌드합니다.

**설치(게임을 켠 채).** 위 "상태·패닉·DLL 교체"의 `loader unload` → `dist/ot_core.dll` 교체 → `loader load`. 스키마는 DLL 안에 들어 있습니다.

## 일의 주차 자리와 일 트레일러 (core 0.70.0, ets2_msgs 0.9.0)

core 0.70.0은 2026-12-04 05:40에 게임이 꺼진 동안 설치했고(해시 `E55B1665…`), 게임에서는 아직 돌리지 않았습니다(P5-2, [research/job_target](../research/job_target/README.md), [docs/42](../docs/learning/42_trajectory_yard_sample_contracts.md) C6). loader는 0.50.1 그대로입니다. 이전 core는 `dist/backups/ot_core-0.69.0.dll`(pdb, `ot_schema-0.69.0.json`)에 있습니다.

**무엇을 내는지.** Tier 1 상태에 `job_target`이 붙습니다. economy와 지금 일이 있는지, 일의 하차 자리 넷(쉬움·보통·어려움·rigid, 일에 없는 자리는 `valid` false)과 출발 자리, 고른 자리(`selected_target`, 고르기 전 0xFFFFFFFF), 출발·도착 회사 id(회사 sort name, SDK `source.company.id`·`destination.company.id`와 같은 뜻), 일 트레일러(플레이어 actor +0xC8)의 연결 여부·자세·사슬 길이·판정점(사슬 마지막 트레일러의 local (0, 0, [+0x2C]))입니다. 좌표는 ROS world(x = SCS X, y = −SCS Z, z = SCS Y)이고 yaw는 트레일러 뒤끝에서 코로 향하는 방향입니다. 릴레이가 `/ets2/game/job_target`(`ets2_msgs/JobTarget`, latched)으로 내용이 바뀔 때 냅니다.

**읽는 방법.** economy 전역은 core가 실행 파일의 두 코드 자리(`job_probe.py`와 같은 두 패턴)에서 직접 찾고, 둘이 한 값을 가리키지 않을 때만 스키마의 1.62.3.3 값(0x30AA900)을 씁니다. 찾기는 처음 Tier 1 프레임 끝에 별도 스레드에서 한 번 합니다(설치된 실행 파일을 게임 없이 같은 방법으로 훑은 시간 약 0.46초). 그 뒤 SDK 프레임 끝(게임 메인 스레드)에서 500 ms마다(`read_period_ms`) 읽고, 일시정지 중에도 읽습니다. 게임 함수를 부르지 않고 메모리에 쓰지 않습니다. 클래스 이름은 서술자 getter의 코드를 풀어 확인하고, 다른 클래스면 그 값을 읽지 않고 `error`에 적습니다. 오프셋과 근거는 `schema/1.62.3.3/fields.json`의 `job_target`에 있습니다. 실행 파일 SHA 게이트는 전과 같습니다.

**확인 명령.** `ot.cmd job_target`은 찾은 전역과 두 코드 자리, 마지막 프레임 끝 읽기, 그리고 파이프 스레드에서 지금 한 번 더 읽은 값(`fresh`, 버전 게이트와 `allow_tier1` 필요, lease 불필요)을 돌려줍니다. 비용은 `ot.cmd sdk_timing`의 `job_target`(QPC 틱)·`job_target_reads_last`로 봅니다.

**게임 없는 시험.** `py -3 ot/test/job_target_fixture.py`가 가짜 메모리 일곱 장면(economy 없음, 일 없음, 일 받은 직후, 연결 뒤 선택 전, 쉬움 선택, 2연결 트레일러와 보통 선택, 트레일러가 아닌 unit)과 그 메모리를 `job_probe.py`가 읽은 값을 `test/job_target_fixture.json`에 씁니다(`--check`는 다시 만들어 비교). `ot_job_target_test`(이 폴더 CMake, `EXCLUDE_FROM_ALL`)가 같은 메모리를 core 경로로 읽어 비교하고, 실행 파일을 주면 두 코드 자리도 `job_probe.py`의 결과와 비교합니다:

```powershell
cmake --build ot\build --target ot_job_target_test
ot\build\ot_job_target_test.exe ot\schema\1.62.3.3\fields.json ot\test\job_target_fixture.json "<게임>\bin\win_x64\eurotrucks2.exe"
```

**호환.** 예전 릴레이 + core 0.70.0: `job_target`을 무시합니다(ABI 그대로). 새 릴레이 + 예전 core 또는 Tier 0: `available` false 메시지 하나를 냅니다. 스택(`ros2/install`)과 릴레이는 `ets2_msgs` 0.9.0으로 함께 다시 빌드합니다.

**설치(게임을 켠 채).** 위 "상태·패닉·DLL 교체"의 `loader unload` → `dist/ot_core.dll` 교체 → `loader load`. 스키마는 DLL 안에 들어 있습니다.

## 배달 진행 상태: HUD·연결·표시 색·일의 플래그 (core 0.71.0, ets2_msgs 0.10.0)

core 0.71.0은 2026-12-04에 `dist/`에 빌드만 했고 게임에는 넣지 않았습니다(S46, 해시 `956AD593…1AA1`). loader는 0.50.1 그대로입니다(`dist/ot_loader.dll`도 다시 만들지 않음). 이전 core는 `dist/backups/ot_core-0.70.0.dll`(pdb, `ot_schema-0.70.0.json`)에 있습니다.

**무엇을 더 내는지.** `job_target`에 게임이 메모리에만 두는 값을 더했습니다. 위치와 뜻은 1.62.3.3 정적 분석([research/job_target](../research/job_target/README.md) 9절, S41)이고 `job_probe.py`의 `delivery_state`와 같은 오프셋입니다. 게임에서는 아직 읽지 않았습니다(△). 무리마다 `read`가 있어서, 그 객체가 없거나(economy·player·트럭·일·트레일러 없음) 검사에 걸리면 false이고 값은 null입니다.

| 칸 | 자리 | 뜻(정적 분석) |
|---|---|---|
| `hud.activation` | `[base_ctrl+0x2B30]` 로컬 게임 모드(vtable 0x2317BE0일 때만 읽음) +0x14 | Enter가 지금 시작할 것: 0xE 배달(선택 화면), 0xD 도우미 자동 주차 제안, 0x14 하차·0x13 상차(자기 트레일러), 0x17 자동 상차 제안 |
| `hud.job_state` | 모드 +0x198 | 0–8(9.2 표). 자기 트레일러 경로에서만 씀 |
| `hud.parked_spot` | 모드 +0x1A0 (s64) | 판정이 받아들인 자리(0부터), −1 없음. 자기 트레일러 경로 |
| `marker.rgba`, `marker.color` | player +0xC4 (float 4개) | 판정(1.2 m·10°)이 맞으면 녹색 (0,1,0,1), 아니면 흰색 (1,1,1,1) |
| `coupling.state`, `coupling.legs_fraction` | 트럭 vehicle +0x14B8, +0x4C4 | 0 없음, 1 분리 중(지지대 내림 3초), 2 분리 요청, 3 연결·지지대 내림, 4 연결 중(지지대 올림 3초), 5 연결됨. 지지대 위치 0–1 |
| `coupling.attach_disabled`, `detach_disabled` | 플레이어 actor +0x52, +0x53 | 연결·분리 금지 |
| `trailer.attached` | 일 트레일러 +0xFB0 ≠ 0 | 트럭에 붙어 있음(선택 화면 autopark 버튼 조건) |
| `auto_load_used`, `auto_park_used`, `auto_park_not_placed`, `delivered_spot` | 일 +0x130, +0x131, +0x132, +0x134 | 자동 상차, 자동 주차(건너뛰기·도우미), 자동 주차가 옮기지 못하고 배달함(뜻 △), 배달된 자리(1부터, 0 아직) |

오프셋과 근거는 `schema/1.62.3.3/fields.json`의 `job_target.runtime`에 있습니다. 이 칸이 없는 스키마(다른 게임 판을 새로 분석할 때)에서는 0.70.0 값만 읽고 `error`에 이유를 적습니다. 실행 파일 SHA 게이트는 그대로입니다.

**주기.** 100 ms마다 읽습니다(`read_period_ms`). 자세·판정점·지지대 위치·게임 시각을 뺀 부분(`job_target.hpp`의 `state_part`: 선택, HUD, 표시 색, 연결 상태, 일의 플래그, 일과 트레일러의 유무 등)이 바뀌면 그 읽기를 곧바로 상태에 넣고, 그 밖에는 500 ms마다(`publish_period_ms`) 넣습니다. 그래서 선택·연결·분리·배달은 약 0.1 s(+ 한 프레임과 릴레이) 안에 `/ets2/game/job_target`에 나오고, 트레일러가 움직일 때의 발행 빈도는 0.70.0과 같은 초당 2번입니다. 읽기 한 번은 보호된 복사 100번 아래입니다(fixture 장면에서 많아야 79번, 상태 JSON은 많아야 1,572바이트. `ot.cmd sdk_timing`의 `job_target`, `job_target_reads_last`, `job_target_published`).

**SDK 채널.** 1.62에 없는 `truck.adblue.consumption.average`를 `sdk_fields`에서 뺐습니다. game.log의 등록 오류 한 줄이 사라지고, `VehicleStatus.adblue_consumption_average_lpkm`은 NaN입니다(전에도 값이 없었음).

**확인 명령.** `ot.cmd job_target`은 전처럼 전체 응답을 내고, `read_period_ms`·`publish_period_ms`·`runtime_usable`·`runtime_error`가 붙었습니다. `ot.cmd job_target --watch 0`(초, 0은 Ctrl+C까지)은 파이프에서 5 Hz로 읽어 상태가 바뀔 때만 한 줄을 냅니다: 선택, HUD 활성·상태, 표시 색, 연결 상태와 지지대, 트레일러 연결, 판정점에서 고른 자리까지의 거리·각도, 일의 플래그. `--out <파일>`은 바뀐 읽기 전체를 JSONL로 남깁니다.

**게임 없는 시험.** `job_target_fixture.py`(fixture 판 2)의 일곱 장면에 실행 중 값의 메모리를 더했고, `ot_job_target_test`가 같은 메모리를 `delivery_state`가 읽은 값과 맞춰 봅니다. 장면마다 값을 바꿔 두었을 뿐 그 장면에서 게임이 그 값을 낸다는 뜻은 아닙니다. 다른 모드 객체(vtable)·모드 없음·runtime 칸 없는 스키마·유한하지 않은 값, 그리고 곧바로 내는 변화와 500 ms를 기다리는 변화(`state_part`)도 봅니다. relay `messages_test`는 core의 JSON을 `JobTarget`으로 옮긴 값과 0.70.0 JSON(새 칸 없음)의 모름 값을 봅니다.

**호환.** 예전 릴레이 + core 0.71.0: 새 칸을 무시합니다(ABI 그대로). 새 릴레이 + core 0.70.0: 새 칸이 모두 `*_read` false, `VALUE_UNKNOWN`·NaN·−1입니다. `ets2_msgs` 0.10.0은 `JobTarget` 끝에 칸을 더하고 `Trajectory.SOURCE_YARD_EXIT=5`를 더했으므로 릴레이와 스택(`ros2/install`)을 함께 다시 빌드합니다.

**설치(게임을 켠 채).** 위 "상태·패닉·DLL 교체"의 `loader unload` → `dist/ot_core.dll` 교체 → `loader load`. 스키마는 DLL 안에 들어 있습니다.

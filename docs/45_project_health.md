# 45 프로젝트 체질개선(빌드·실행 지연·학습 속도·디스크)

2026-12-08에 시작했습니다. 다른 세션이 코드·빌드·실행·학습·디스크를 읽기만 하며 훑은 개선 목록을 받아, 이 세션이 항목마다 실제 코드와 대조한 뒤 꾸러미로 나눴습니다. 기능은 바꾸지 않고, 같은 결과를 더 빨리·덜 쓰고 내는 것이 목표입니다.

## 항목과 확인 결과

| 층 | 항목 | 확인 결과 | 처리 |
| --- | --- | --- | --- |
| 빌드 | `ets2_autonomy`의 큰 모듈이 헤더 전용이라 한 번역 단위가 무겁고, 헤더 하나를 고치면 노드와 시험 수십 개가 다시 컴파일됨 | 맞음. 마지막 -j16 전체 빌드의 `.ninja_log`: `gt_drive_node.cpp` 108 s, `planner_node.cpp` 68 s, planning_test 번역 단위 10개가 각 34–54 s | S80 |
| 빌드 | `ets2_relay`가 `ros_endpoint.cpp` 등 4개를 실행 파일과 시험에서 두 번씩 컴파일 | 맞음(`ros_endpoint.cpp` 한 번에 약 38 s) | S80 |
| 빌드 | sccache를 빠뜨린 곳 3군데(`test-portable`, `apps/sim`, `ot/build.cmd`) | 해당 없음. sccache는 2026-12-08에 쓰지 않기로 했습니다(CLAUDE.md 4절) | 없음 |
| 빌드 | `ot/build.cmd`가 `--parallel 2`, RelWithDebInfo(`/Zi`, `/INCREMENTAL`)로 `ot_core.pdb` 157 MB·`.ilk` 43 MB를 만듦 | 사실이지만 `ot/`는 다른 세션의 구역입니다 | 제안으로만 남김 |
| 실행 | 런처 밖의 모든 ROS 프로세스(`pixi run`, colcon gtest, `ros2 bag play`, replay)가 아직 Fast DDS 공유메모리 128 MiB 프로필을 씀 | 맞음 | ✔ `43c7a63`: `bridge/config/fastdds.xml`을 127.0.0.1 UDP 전용으로 바꾸고 pixi 환경을 `SYSTEM_DEFAULT` + `FASTDDS_BUILTIN_TRANSPORTS=UDPv4`로 바꿈 |
| 실행 | 릴레이 센서 파이프라인 3단(읽기 → 인코딩 → 송신)이 `sleep_for(2ms)`로 폴링해서, Windows 타이머 15.6 ms 단위로 늦어짐 | 맞음(`bridge/windows/main.cpp:173,191,195`, `relay_workers.hpp`의 `LatestQueue`에 대기 수단 없음) | S82 |
| 실행 | `hud`·`occupancy`·`planner` 노드가 `spin_some` + `sleep_for(5ms)`로 돎 | 맞음(`hud_node.cpp:329`, `occupancy_node.cpp:247`, `planner_node.cpp:693`) | S81 |
| 실행 | `gt_drive_node`·`drive_session.hpp`의 대기도 같은 방식 | 맞음. 제어 주기에 직접 닿으므로 이번에는 측정과 제안만 합니다 | S81 조사 |
| 실행 | `/ets2/hud/markers`(30 Hz, 41–45 KB)에 게임 노면용 `road/*`와 Foxglove용 `scene/*`·`debug/*`가 섞여서, 릴레이가 늘 구독하는 탓에 장면 전체를 매번 만듦 | 맞음 | S81: 릴레이용 `/ets2/hud/road`를 따로 내고, `/ets2/hud/markers`는 구독자가 있을 때만 만듦. 사용자 Foxglove 배치는 그대로 동작 |
| 실행 | `/ets2/perception/obstacles` 마커를 구독자 확인 없이 매번 만듦 | 맞음 | S81. 녹화에는 계속 넣습니다(개입 원인을 기록만으로 설명하려고) |
| 연산 | `occupancy.hpp`의 상자 판정이 점마다 같은 yaw의 cos/sin을 다시 계산하고, 경로 거리 계산이 점×선분마다 sqrt/hypot를 부름. 경로 파일을 수정 시각 확인 없이 1초마다 다시 읽음 | 맞음 | S81(결과가 같은 칸인지 기록 라이다로 대조) |
| 연산 | 릴레이 `LidarBeamPublisher::append`가 번들마다 빔 방향 전체를 다시 계산해 비교함 | 확인 예정 | S82 |
| 학습 | 세계 모델 학습이 배치마다 GPU 동기화(`cv_prior`의 `nonzero`, `float(loss)`), 워커마다 캐시 전체 복사, TF32 꺼짐, 수동 attention 등으로 느림(83–105 표본/s) | 확인 예정 | S83(GPU, 2차) |
| 디스크 | 죽은 빌드 폴더, 옛 CPU venv, MATLAB 캐시, 옛 회전 시험 기록, 방치된 작업 트리 | 일부만 맞음. 아래 "디스크" | 이 세션 |

## 꾸러미

| 꾸러미 | 내용 | 상태 |
| --- | --- | --- |
| S80 | `ets2_autonomy` 빌드 구조: 번역 단위별 시간 측정(`/Bt+`, `/d1reportTime`) → 미리 컴파일한 헤더 또는 무거운 모듈의 `.cpp` 분리, `ets2_relay` 공용 소스 한 번만 컴파일. 헤더 수정 뒤 다시 빌드하는 시간을 전후로 잼 | ✔ `8846e40`(아래 진행 기록) |
| S80b | S80이 옮긴 `.cpp`를 같은 헤더를 직접 컴파일하는 시뮬레이터(`apps/sim`), `tests/`, `research/junction_turn`·`yard_parking`에도 넣기: 소스 목록 하나를 함께 씀 | ✔ `3525da0` |
| S81 | 노드 대기 루프(`hud`·`occupancy`·`planner`), 점유 연산, 표시 마커를 구독자 있을 때만 만들기, `/ets2/hud/road` 분리, `gt_drive_node` 대기 조사 | ✔ `b239707`, `e58be68` |
| S82 | 릴레이 파이프라인: 큐 대기를 조건 변수로, 매핑 읽기는 고해상도 타이머로, 빔 방향 재계산 없애기, 번들마다의 힙 할당 줄이기, 단계 사이 대기 시간을 진단 로그에 싣기 | ✔ `455f582` |
| S84 | `gt_drive_node` 제어 주기: 타이머 해상도 1 ms, 상태 메시지가 오면 바로 틱(20 ms 마감은 예비), `drive_session.hpp`의 제어권 요청 대기를 future 대기로 | ✔ 작업 트리 브랜치(아래 진행 기록). 게임에서 LCC 거동 확인 남음 |
| S85 | `gt_drive_node.cpp`를 번역 단위 여럿으로 나누기(ROS 배선을 따로): 증분 빌드 약 71 s → 35–40 s 예상 | ✔ `42f0941`. 헤더 수정 뒤 다시 빌드 72.9 → 53.8 s, 이제 `planner_node.cpp`가 상한 |
| S83 | 세계 모델 학습 속도: 배치마다의 동기화 제거, 워커는 캐시를 mmap으로 열기, TF32·bf16·SDPA 등. 같은 결과인지 확인 | ✔ `a78ba61` |

## 디스크

옮긴 것은 `C:\Users\kikiw\Desktop\삭제후보\ETS2-Autonomy-Lab\` 아래 같은 상대 경로에 있습니다(합계 약 4.3 GB). 지우는 것은 사용자가 합니다.

- **옮김(2026-12-08)**
  - `ros2/build-py314`·`build-s58`·`-s67`·`-s68`·`-s69`, `install-s58`–`-s69`, `log-py314`, `log-s58`–`-s69`: 끝난 꾸러미의 빌드 폴더입니다. 지금 쓰는 것은 `build-main`·`install`·`log-main`·`log`입니다. `build-py314`는 2026-12-05에 HEAD 사본(`%TEMP%\ets2-head`, `ebab19d`)을 소스로 configure돼 있어서, 거기서 빌드하면 옛 코드가 설치되는 함정이었습니다.
  - `%TEMP%\ets2-head`(방치된 작업 트리, `ebab19d`): `삭제후보\ETS2-Autonomy-Lab\_temp\ets2-head`로 옮기고 `git worktree prune`으로 목록에서 뺐습니다.
  - `apps/sim/build-defaults`·`build-s58`·`build-s68`: 지금 쓰는 시뮬레이터 빌드는 `apps/sim/build`(2026-12-08 03:29)입니다. `city_batch.py run`의 기본 `--exe`가 없는 `build-s42`를 가리키고 있어서 `apps/sim/build/sim_city.exe`로 고쳤습니다.
  - `apps/control/matlab/{acc,lcc}/{slprj,cache}`: Simulink 빌드 캐시입니다. MATLAB 기록(모델 `.slx`, 스크립트 `.m`, `generated/`, `results/`, README)과 코드 생성 보고서가 든 `codegen/`은 남겼습니다.
  - 저장소 곳곳의 `bash.exe.stackdump` 18개.

- **남김**
  - `bridge/recordings/turn-20261201-*`: 옛 회전 시험 클립이 아니라 2026-12-01 동역학 식별 원자료입니다. docs/29, `rig_model.hpp`, `tests/rig_plant.hpp`, 야드 연구가 참조합니다.
  - `apps/learn/.venv`(CPU용 PyTorch): 감사 도구(`apps/audit`, `mcap`)와 bev 스크립트·시험 안내가 이 환경을 씁니다. `.venv-cuda`로 합치려면 `mcap` 등을 옮기고 안내를 바꾸는 일이 따로 필요합니다.
  - `ot/.tools`(`ot/build.cmd`가 쓰는 CMake·Ninja), `ot/dist/backups`(ot README가 적은 되돌리기용 사본): `ot/`는 다른 세션의 구역입니다.
  - `ros2/log`: pixi `build` 작업의 기본 로그 폴더입니다.

## 진행 기록

- 2026-12-08: 목록을 코드와 대조했습니다. sccache 항목은 해당 없음, 디스크 항목 일부는 틀림(위 "남김"). DDS 공유메모리를 모든 프로세스에서 없앴습니다(`43c7a63`: 런처 전송 시험 4/4, pixi 환경도 공유메모리 포트 0개; `ros_endpoint_test` 3/3, `longitudinal_test` 31/31, `occupancy_test` 8/8을 각자 도메인에서 UDP로 통과; `fastrtps_interprocess`에 새 파일 없음). S80·S81을 띄웠습니다.
- 2026-12-08 S80 합침(`8846e40`).
  - **측정**: 번역 단위를 하나씩 `/Bt+ /d1reportTime /d2cgsummary`로 쟀습니다. 외부 헤더(rclcpp·메시지·nlohmann·BT) 파싱은 단위 시간의 8–25%뿐이었습니다. 비싼 것은 프로젝트 인라인 함수를 단위마다 `/O2`로 다시 컴파일하는 일이었습니다(시험 단위 back end 상위: `prediction::decide` 1.6 s, `Context::end` 1.0 s, `register_nodes`·`junction_path::plan`·`yield_detail::decide` 각 0.9 s; 이 헤더를 단위 13–18개가 include). 그래서 미리 컴파일한 헤더 대신 정적 라이브러리를 골랐습니다.
  - **바꾼 것**: 함수 53개를 `.cpp` 16개로 글자 그대로 옮겨 `ets2_autonomy_core`·`ets2_behavior`로 묶었습니다(주 세션이 줄 단위로 대조: 몸체는 같고 다른 줄은 기본 인자를 뺀 서명뿐). `ets2_relay`는 공용 소스 4개를 정적 라이브러리로 한 번만 컴파일합니다.
  - **효과**(16 job, 게임 꺼짐, 두 번씩): 전체 빌드 118 s → 113 s. 헤더 3개 수정 뒤 다시 빌드 86 s → 71 s. `junction_yield.cpp`만 고치면 10 s(오브젝트 1개 + 링크; 전에는 단위 13개). planning_test 단위 하나 14.5 s → 10.0 s.
  - **시험**: gtest 481건, 실패 0, 건너뜀 9건.
  - **남은 병목**: `gt_drive_node.cpp` 한 단위(단독 49 s, 대부분 rclcpp 템플릿과 main 람다)가 이제 전체·증분 빌드의 상한입니다. ROS 배선을 다른 단위로 나누면 증분이 약 35–40 s가 될 것으로 봅니다. 다음 후보는 junction_turn·yard 모듈 이동, 시험용 미리 컴파일 헤더입니다.
  - **빠뜨린 것**: 같은 헤더를 직접 컴파일하는 시뮬레이터·`tests/`·연구 빌드에 새 `.cpp`가 들어가지 않아 링크가 깨질 것이라, S80b를 띄웠습니다.
- 2026-12-08 S81 합침(`b239707`), occupancy `/bigobj`(`e58be68`).
  - **대기 정밀도**(이 PC에서 잼): ROS 노드 안의 `sleep_for(5ms)`·`sleep_for(1ms)`는 15.5 ms, 대기형 executor만으로도 33 ms 타이머가 평균 8.2 ms(최대 16 ms) 늦었습니다. rclcpp·Fast DDS는 타이머 해상도를 올리지 않습니다. 그래서 `control/node_spin.hpp`에 대기형 executor와 `timeBeginPeriod(1)`(프로세스 단위, Windows 10 2004부터)을 함께 넣었습니다: 타이머 지연 평균 1.0 ms, 최대 2.0 ms.
  - **노드별**: HUD 자세 → 마커 나이 평균 25.9 → 10.9 ms(p95 34.8 → 20.2). planner·occupancy 100 ms 틱 간격 p5–p95가 91–111 → 99–101 ms. CPU는 planner 625 → 328 ms, occupancy 406 → 297 ms(약 18 s 동안).
  - **점유 연산**: 상자 판정을 상자마다 cos/sin 한 번 + 경계원 거르기로, 쓸고 가는 몸체의 거리 검사를 제곱 거리로 바꿨습니다. 2026-12-07 21:35 녹화 앞 300 s(1,722 스캔, 스캔당 점 63.8k)를 노드에 다시 흘려 옛 코드와 새 코드의 결과(칸, 점 목록, `blocked_m`)가 비트 단위로 같았습니다. 스캔당 `analyze` 평균 31.2 → 5.6 ms, p95 70.5 → 10.8 ms, 최대 456 → 86 ms. 차로 파일은 수정 시각이 바뀔 때만 다시 읽습니다.
  - **표시 마커**: `/ets2/hud/road`(노면 `road/*`만)를 새로 내고 릴레이가 이것만 구독합니다. `/ets2/hud/markers`는 모든 namespace를 그대로 담아 Foxglove 배치가 그대로 동작하고, 구독자가 있을 때만 만듭니다. `/ets2/perception/obstacles`도 구독자가 있을 때만 만듭니다(녹화 중에는 기록기가 구독). **설치 순서 주의**: 새 릴레이 + 옛 hud면 노면 표시가 사라지므로 두 패키지를 함께 설치합니다.
  - **시험**: 두 패키지 gtest 482건, 실패 0, 건너뜀 9. `occupancy_test`에 상자 판정 대조(손으로 푼 경계 5점 + 기존 판정과 상자 24개 × 여유 3종 × 90점)를 더했습니다.
  - **`gt_drive_node` 조사**(고치지 않음): 제어 주기는 상태 도착이 아니라 20 ms 격자의 `sleep_until`이고, 입력은 틱 처음의 `spin_some`에서만 받습니다. 같은 녹화의 `/ets2/drive/command` 63,519개 간격은 평균 20.1 ms지만 14–17 ms(48%)와 30–33 ms(20%) 두 갈래입니다(15.6 ms 틱에 20 ms 마감을 맞추는 모양). 명령 시점의 가장 최근 상태 나이는 평균 11.3 ms, p95 23.4 ms입니다. → S84 후보.
  - **새로 본 것**: S81이 이 녹화를 `ros2 bag play`·`rosbag2_py`로 열려다 access violation으로 죽어서, mcap에서 직접 읽어 다시 보냈습니다(`ros2 bag info`는 됨). 원인은 아직 모릅니다. planner의 옆 차로 파일 읽기(`planner_node.cpp:98`)도 수정 시각을 보지 않습니다.
- 2026-12-08 S80b 합침(`3525da0`): `ros2/src/ets2_autonomy/core_sources.cmake` 한 파일이 컴파일할 소스 목록과 라이브러리 만드는 함수를 갖고, `ets2_autonomy`·`apps/sim`·`tests/`·`research/junction_turn`·`research/yard_parking`이 모두 이것을 씁니다(옛 트리를 `ETS2_STACK_ROOT`·`STACK_SRC`로 주면 헤더만 씀; `8846e40` 한 커밋만 예외). 확인: `planning_test` 172, `drive_logic_test` 166(건너뜀 1), 시뮬레이터 ctest 48, `tests/` 16, 연구 빌드 2개 링크 성공. 사용자 요청으로 S84·S85를 이어서 띄우기로 함(무거운 작업 2개 규칙과 같은 파일 때문에 S84 → S85 순서). S84를 띄움.
- 2026-12-08 S82 합침(`455f582`, 게임 없이 잰 값).
  - **단계 사이 넘김**: `LatestQueue`에 조건 변수로 기다리는 `pop_wait`를 넣어 인코딩·송신 단계가 값이 들어오는 즉시 깹니다. 30 Hz 넣기 → 꺼내기 지연 p50 14.6–15.2 ms → 0.02 ms. 멈출 때와 워커 하나가 실패할 때 큐를 닫아 기다리던 워커가 바로 나옵니다(큐와 워커는 세션마다 새로 만듦).
  - **번들 읽기**: core는 새 번들을 알리는 신호를 내지 않습니다(`ot/native/transport.cpp`의 `publish_bundle`은 슬롯 상태와 카운터만 바꿈; core의 송출 워커는 2 ms 루프). 그래서 고해상도 대기 타이머(`PollTimer`, `windows_support.hpp`; `state_source.cpp`도 같은 것을 씀)로 매핑이 있으면 2 ms, 없으면 20 ms마다 보고, 읽은 직후에는 바로 다시 봅니다. 2 ms 요청 시 실제 대기 p50 15.5 → 2.5 ms. 대신 깨어남이 초당 약 64 → 400회로 늘었고 CPU는 재지 않았습니다.
  - **라이다 빔 표**: 구성(열 수, 고도각, 방위각)이 같으면 빔 방향을 다시 계산하지 않습니다. 실제 리그 구성(빔 약 108k개)에서 번들당 4.67 → 0.006 ms. 미러 이름 문자열 만들기도 슬롯 번호 비교로 바꿨습니다.
  - **진단 로그**: 1 Hz 줄과 `/diagnostics`에 `encode_wait`(읽기 → 인코딩 시작)·`send_wait`(인코딩 끝 → 송신 시작)를 p50/p95/p99/max로 싣습니다. 다음 주행 릴레이 로그에서 실제 값을 봅니다.
  - **시험**: `relay_workers_test`(넣으면 2 ms 안에 깸, 닫으면 바로 깸, 최신 두 개만 남김)와 `messages_test`의 `LidarBeamsFollowAChangedGrid`를 더함. 릴레이 ctest 4/4.
  - **확인 못 한 것**: 게임 프로세스가 타이머 해상도를 올리는지. 올리지 않으면 core의 2 ms 송출 루프 자체가 15.6 ms 단위로 돌 수 있습니다(`ot/`는 다른 세션 구역).
- 2026-12-08 설치: `3525da0`(S80·S80b·S81)으로 `ets2_relay`·`ets2_autonomy`를 다시 빌드해 설치(`planning_test` 172, `drive_logic_test` 167, `occupancy_test` 9 통과). S82가 그 빌드 도중 합쳐져서 릴레이만 `455f582`로 한 번 더 빌드해 설치했습니다(`ros_endpoint_test` 3, `overlay_writer_test` 7, `messages_test` 19, `relay_workers_test` 3 통과). S83을 띄움.
- 2026-12-08 S83 합침(`a78ba61`). 같은 데이터·시드·배치 12로 300단계 + 검증 4,271표본을 고정해 두 번씩 쟀습니다.
  - **결과**: 학습 98 → 166 표본/s(1.7배), 검증 46 → 15 s(3배), 한 epoch 약 191 → 100 s, GPU 최대 2.6 → 1.8 GiB, 메모리 7.4 → 5.5 GB.
  - **무엇이 얼마나**: 작업 프로세스가 `grids.bin`을 직접 memory-map하고 비트 평면만 보내며 풀기는 GPU에서 합니다(표본 11.2 → 4.1 ms, 배치 100 → 5.2 MB; 검증 3배와 메모리 감소는 거의 이것). GPU 한 단계 87.5 → 64.6 ms: SDPA, `nonzero` 없는 `cv_prior`, 위치 부호화·`pos_weight` 캐시, fused AdamW, `cudnn.benchmark`, 단계마다의 동기화 제거, GroupNorm을 autocast 형식으로(기본은 fp32라 conv–norm–GELU마다 형 변환 복사). bf16·TF32 자체의 속도 차이는 없었고 GradScaler가 필요 없어서 기본으로 둠(`--amp-dtype fp16`, `--no-tf32`로 되돌림). channels_last는 느려져서 뺌. BC/PPO의 `devices.py`(TF32 끔)는 그대로.
  - **같은 학습인지**: fp32로 옛 구현과 새 구현을 같은 가중치로 비교해 `cv_prior`·위치 부호화·mirror·GPU 풀기는 같고, `LatentMixer` 최대 차이 1.2e-6, 모델 전체 2.6e-6. 300단계 손실 곡선의 bf16과 fp16 차이는 fp16과 fp32 사이 폭 안이고, 검증 IoU(0.5/2/6 s)는 모든 실행이 0.8841/0.6325/0.4395. 옛 코드의 첫 300단계 손실은 S65 `b_cv_mirror`와 같아서 결정적입니다. ONNX(opset 17) 내보내기는 명시적 MatMul/Softmax 경로로 됩니다.
  - **시험**: bev 시험 45개 통과(main, 데이터 있음). `cv_prior` 대 옛 칸 이동, GPU 풀기 대 `cache.unpack`, SDPA 대 명시적 softmax 시험을 더함.
  - **남은 것**: 이제 GPU 계산이 상한입니다(GPU 단계 64.6 ms, 실제 72 ms). 더 줄이려면 `torch.compile`로 GroupNorm·GELU·손실을 묶어야 하는데, `.venv-cuda`에 triton이 없어서 설치 여부를 정해야 합니다. 첫 배치 약 10 s는 spawn 작업 프로세스의 torch import 시간입니다. 학습 중에는 작업 프로세스가 `grids.bin`을 열고 있어 Windows에서 그 파일을 바꿀 수 없습니다(새 기록 추가는 됨).
- 2026-12-08 S84 `gt_drive_node` 제어 주기(작업 트리 브랜치, 설치 안 함).
  - **먼저 본 것: 상태는 60 Hz로, 묶여서 옵니다.** 같은 녹화에서 `/ets2/drive/state`는 매번 `sdk_frame`이 1씩, 헤더 시각이 정확히 16.666 ms씩 늘어납니다(게임 시뮬레이션 스텝). 도착 간격은 평균 16.7 ms이고, 27%는 앞 상태 3–4 ms 뒤에 옵니다(렌더 프레임 하나에 시뮬레이션 두 스텝). S81이 본 "p50 19.8 ms"는 이 묶음을 가린 값입니다. 한 프레임의 토픽은 vehicle → drive state → GT 자세(+0.08 ms) → traffic(+0.19 ms) → wheels(+0.27 ms) 순서로 붙어서 옵니다.
  - **제어기의 표본 시간**: LCC MPC는 고정 스텝 0.02 s 생성 코드입니다(지연 2.5 스텝 = 50 ms, 입력 지연선 u(k−1)…u(k−3), 바이어스 관측기). 호출 한 번에 한 스텝 나아가므로 틱 간격이 곧 모델의 스텝입니다. ACC MPC는 자기 50 ms 일정으로만 스텝하고 사이에는 출력을 유지하므로 틱 간격과 상관이 없습니다. SpeedPid·VirtualEps·야드 추종은 잰 dt를 씁니다(VirtualEps·야드는 0–0.1 s로 자름). 그래서 **틱의 평균 주기를 LCC 스텝 20 ms로 지키는 것**을 조건으로 잡았습니다. 이 조건에서는 60 Hz 상태를 매번 1–2 ms 안에 쓸 수 없습니다(상태 6개 가운데 1개꼴은 틱 없이 지나감).
  - **규칙**(`control/frame_pacer.hpp`): 20 ms 격자. 새 drive·vehicle 상태가 오면(GT를 쓰면 그 프레임의 자세·traffic까지, 최대 2 ms 기다림) [격자점 − 3 ms, 격자점 + 5 ms] 안에서 바로 틱하고, 앞 틱에서 17 ms 안에는 틱하지 않습니다. 상태가 없으면 격자점 + 5 ms에 틱합니다(200 ms·1 s 늦은 상태 처리는 그대로). 격자보다 늦은 틱은 따라잡지 않고 그때부터 격자를 다시 셉니다. 녹화 도착 시각 49,213개를 후보 규칙에 다시 흘려 골랐습니다: "최소 간격 20 ms + 예비 마감 25 ms"는 나이 평균 8.9 ms이지만 평균 간격이 20.3 ms(하네스에서는 깨우기 지연까지 21.3 ms)로 늘어납니다. 예비 마감을 20 ms로 두면 상태가 오기 직전에 예비 틱이 나가서 나이가 9.8 ms로 나빠집니다. 격자형은 평균 정확히 20 ms, 나이 평균 8.4 ms입니다.
  - **하네스**(`tools/drive_frame_timing.py`): 가짜 relay가 녹화의 도착 간격 그대로 vehicle·drive state를 내고, 제어권 서비스와 속도 플랜트를 돌립니다. drive_speed는 시작 모드, 차로 없음입니다. 60 s씩 잰 결과입니다. 이전 값은 실제 녹화(나이 평균 11.3, p95 23.4 ms, 간격 15/31 ms 두 갈래)와 같은 모양입니다.

    | | 이전 | 이후 |
    | --- | --- | --- |
    | 명령 시점 상태 나이 평균 / p50 / p95 | 12.5 / 12.0 / 25.1 ms | 8.4 / 6.6 / 22.9 ms |
    | 나이 1 ms 미만 | 2.4% | 25.6% |
    | 명령 간격 평균 / p5 / p50 / p95 / 최대 | 20.0 / 15.0 / 15.7 / 31.6 / 33.2 ms | 20.0 / 17.3 / 19.7 / 25.0 / 28.9 ms |
    | 간격 분포 | 14–17 ms 71%, 30–34 ms 28% | 17–21 ms 77%, 21–26 ms 20%, 26 ms 이상 3% |

  - **바꾼 것**: 프로세스 전체에 `TimerResolution`. 주행 세션과 야드 루프의 `spin_some` + `sleep_until`을 `FramePacer::wait`로. `request_drive_control`은 `spin_until_future_complete`(1 s)로 기다리고, 시간이 넘으면 `remove_pending_request`. 무장 확인 대기(`sleep_for(2ms)`·`5ms`)는 그대로 두었습니다(타이머 해상도 덕에 이제 2–6 ms). `drive_hold`는 바꾸지 않았습니다.
  - **시험**: `drive_rules_test`에 `FramePacerTest` 5건(DDS 위): 창 안에 온 상태는 4 ms 안에 틱, 이른 상태는 최소 간격까지 기다림, 상태가 없으면 창 끝, 덜 온 프레임은 settle만큼 기다림, 60 Hz 상태에서 평균 간격 20 ± 0.5 ms. `ets2_autonomy` 전체 gtest 446건, 실패 0, 건너뜀 9.
  - **S82 뒤의 상태 도착**: S82가 릴레이 전달 지연을 없앴으므로 묶음 도착이 줄었을 수 있습니다(게임 없이는 못 잼). 상태가 고르게 60 Hz로 오면 20 ms 틱과의 위상이 100 ms마다 한 바퀴 돌아서, 어떤 규칙이든 간격을 고르게 두는 한 나이는 0–16.7 ms에 고르게 퍼집니다(오프라인: 평균 8.3, p95 15.8 ms; 이 규칙도 고정 격자와 같음). 나이를 늘 0 근처로 두려면 간격이 16.7/33.3 ms로 갈라져야 합니다. 둘 다 원하면 LCC를 상태마다(16.7 ms) 도는 모델로 다시 만들어야 합니다.
  - **남은 것**: 게임에서 LCC 거동 확인(틱 간격이 15/31 ms에서 17–25 ms로 바뀜, 평균은 같음; 나이가 줄어 실제 지연이 LCC 모델의 3프레임 50 ms보다 짧아질 수 있음). S82 릴레이에서 상태 도착 간격을 다시 재기. p95 나이 23 ms는 60 Hz 묶음 도착과 20 ms 격자의 한계입니다(오프라인 재생 18 ms + 하네스 잡음).
- 2026-12-08 설치: `72637ae`(S84)로 `ets2_autonomy`를 다시 설치했습니다(`planning_test` 172, `drive_logic_test` 167, `drive_rules_test` 11, `lateral_sim_test` 21 통과·7 건너뜀). 이로써 설치본에 S80–S84가 모두 들어 있습니다. 다음 주행은 런처를 다시 켜면 적용되고, S84 때문에 차로 유지 거동을 봐야 합니다.
- 2026-12-08 S85 `gt_drive_node.cpp` 나누기(main에 합침).
  - **먼저 잰 것**(`/Bt+ /d1reportTime /d2cgsummary`, 단독): 단위 45.6 s = front end 22.2 s + back end 23.0 s(back end 스레드 합 104.7 s, 함수 48,909개). front end 함수 정의 16.8 s 가운데 `std::` 12.8 s·`rclcpp::` 4.1 s는 대부분 구독 17종·발행 5종·제어권 클라이언트의 rclcpp 템플릿(`AnySubscriptionCallback`의 variant, intra-process 버퍼 등)입니다. back end 상위는 세션 람다 4.2 s, `main` 2.1 s, 그다음 헤더 인라인 프로젝트 함수(`YardSession` 7개 1.8 s, `junction_turn::Turns` 0.9 s, `yard_detail::Search::run`·`ZonePlanner::plan`·`StartSequence::update`·`YardLibrary::load` 각 0.3–0.5 s)입니다.
  - **바꾼 것**: `src/drive_speed/ros_io.hpp`에 `drive_io::subscribe<M>`·`advertise<M>`(`Publisher<M>::publish`)·`control_client`·`request_control`을 선언만 하고, `ros_io.cpp`에서 노드가 쓰는 메시지 형식마다 한 번 명시적으로 인스턴스화합니다. `gt_drive_node.cpp`는 호출 42줄만 바뀌었습니다(`node->create_subscription<M>(` → `drive_io::subscribe<M>(*node,` 등). 람다·순서·QoS·스레드는 그대로이고, 콜백은 여전히 `FramePacer`·`spin_some`·`request_drive_control` 안에서만 돕니다. `ros_io.cpp`는 프로젝트 헤더를 `drive_session.hpp`만 include하므로 계획·제어 헤더를 고쳐도 다시 컴파일되지 않습니다.
  - **효과**(16 job, 게임 꺼짐, 다른 cl.exe 0개, 두 번씩; `cmake --build`):

    | | 이전 | 이후 |
    | --- | --- | --- |
    | (a) 패키지 깨끗한 빌드 | 107.4 / 105.7 s | 101.3 / 98.8 s |
    | (b) `junction_yield.hpp`·`driving_style.hpp`·`gt_drive_node.cpp` 수정 뒤 | 74.5 / 71.2 s | 51.5 / 56.1 s |
    | (c) `gt_drive_node.cpp`만 수정 뒤 | 48.3 / 48.4 s | 28.7 / 28.8 s |
    | (c) `ros_io.cpp`만 수정 뒤 | – | 30.1 / 30.1 s |
    | (d) 단위 단독(ninja 기록) | `gt_drive_node` 43.8 / 43.9 s | `gt_drive_node` 24.1 / 24.2 s, `ros_io` 25.6 / 25.5 s |

    `/d2cgsummary`로 본 `gt_drive_node.cpp`는 함수 48,909 → 14,680개, back end 스레드 합 104.7 → 47.4 s. (b)에서 이제 `gt_drive_node.cpp`(경합 중 47 s)와 `planner_node.cpp`(46 s)가 함께 상한이고, (a)는 `ros_io.cpp`·`gt_drive_node.cpp`·`planner_node.cpp`가 83–90 s로 비슷합니다.
  - **같은 동작인지**: 자동조종 대기 상태(`zone_detour` 켬)로 띄운 노드의 발행·구독 토픽, 형식, QoS(신뢰성·지속성), 서비스·클라이언트 목록 40줄이 분리 전후 같았습니다. S84 하네스 60 s(같은 도착 간격 파일): 명령 시점 상태 나이 평균 8.36 → 8.33 ms(p95 22.74 → 22.85), 명령 간격 평균 20.00 → 20.00 ms(p5 17.28 → 17.26, p95 25.01 → 24.86), 명령 2,942개로 같음. gtest 446건, 실패 0, 건너뜀 9.
  - **남은 것**: 세션 람다와 야드 람다를 다른 단위로 옮기는 일은 하지 않았습니다. 둘 다 `main`의 지역 변수 수십 개를 참조로 잡고 있어 상태 구조체로 바꾸는 큰 수정이 필요하고, (b)는 이미 `planner_node.cpp`가 상한이라 (c)에서만 약 8 s를 벌 것으로 봅니다. (b)를 더 줄이려면 `planner_node.cpp`에 같은 방식(rclcpp 배선을 따로)을 쓰고, 헤더 인라인으로 남은 야드·`junction_turn`·`zone_planner` 함수를 `core_sources.cmake`의 `.cpp`로 옮깁니다(S80 방식; 시험·시뮬레이터 단위도 함께 빨라짐).
- 2026-12-08 1차 끝(S80–S85 모두 main에 합치고 설치). 마지막 설치는 `42f0941`(S85): `planning_test` 172, `drive_logic_test` 167, `drive_rules_test` 11, `lateral_sim_test` 21 통과·7 건너뜀. 끝난 에이전트 작업 트리는 `삭제후보\ETS2-Autonomy-Lab\.claude\worktrees`로 옮겼습니다.
- 2026-12-08 학습 `torch.compile`(사용자 결정: triton 설치). `triton-windows==3.9.0.post30`(torch 2.15 짝), 학습 단계 컴파일 기본(CUDA + triton). 학습 1.5–1.75배(224–228 표본/s), 검증 IoU 같음, 검증 손실 차이는 eager끼리의 차이 안. 자세한 것은 docs/44와 `apps/learn/README.md`.
- 2026-12-08 S86 차량 치수 한 곳(`RigModel`, `1c3e298`). gtest 447건(새 1건), 실패 0, 컴파일 경고 0. `planning_test` 172, `drive_logic_test` 167, `drive_rules_test` 11, `lateral_sim_test` 28(건너뜀 7) 모두 통과.
  - **HUD 트레일러**: `/ets2/ground_truth/ego/pose`는 `base_link`(구동축)이고, `trailer/pose`는 트레일러 모델 원점(SDK placement)입니다. 녹화 두 개(`20261207-021022`, `-213520`)에서 게임의 킹핀(트레일러 원점 + 구성의 hook 5.066 m)은 `base_link` 0.499·0.502 m **뒤**(중앙값, p5–p95 0.48–0.51, 옆 0.000)였습니다. 예전 HUD는 0.5 m **앞**에 두어 중앙값 1.00 m 틀렸고, 이제 `perception::rig_boxes`(점유 노드와 같은 함수, `RigModel{}`의 0.513 m)로 그려 0.011–0.014 m입니다. HUD 트레일러는 13.6 m·폭 2.55 m·앞 1.6 m에서 정본의 13.84 m·2.55 m·앞 1.73 m로, 트랙터는 AssistState의 앞(구성 앞축 + `front_overhang_m`)은 그대로 쓰고 뒤·폭은 `RigModel`(뒤 2.0 m, 폭 2.5 m; 예전 마지막 축 − 1 m = 2.295 m, 폭 2.55 m)입니다.
  - **`junction_path::Vehicle`**: 숫자 복사를 없애고 `Vehicle(const RigModel&)`로 만듭니다. 기본값은 `RigModel::research_s24()`(LCC 맞춤: 축거 3.158, 오륜 0.478, 트레일러 축 7.851 m)이고, 차체는 정본과 같습니다. 주행 노드는 다른 곳에서 `RigModel{}`(측정: 3.126 + 0.276 δ², 0.513, 7.937 m)을 쓰므로 교차로 경로만 옛 운동학입니다. 동작을 바꾸지 않으려고 그대로 두었습니다(아래 남은 것). 필드 `front_overhang`은 `front`(구동축 → 앞 범퍼, `RigModel::front_m`)로 바꿨습니다. 앞 범퍼가 3.158 + 1.5 = 4.6579999999999995에서 4.658로 1 ulp 바뀌었습니다. 실제 교차로 51곳(`research/junction_turn` lanes)에서 예전 값과 비교하면 경로·선택·clear·차로 밖 구간이 모두 같았고, 후보의 트랙터 밖 거리만 5곳에서 최대 1.1e-13 m 달랐습니다.
  - **시험**: `occupancy_test`에 `TrailerBoxHangsFromTheKingpin` 1건을 넣었습니다. 기대값은 녹화의 킹핀 0.50 m, 구성의 hook 5.066 m, job target의 검사점 7.045 m에서 왔습니다(꺾인 자세에서 뒤 끝 ±0.03 m, 중심선이 킹핀을 지남, 폭 2.55 m). 예전 HUD 식이면 뒤 끝이 1.1 m 어긋나 실패합니다.
  - **Python 상수(바꾸지 않음)**: `grid.py` `DEFAULT_REAR_M` 2.29는 AssistState `truck_rear_m`(마지막 축 −1.295 m − 1 m = 2.295)의 기본값입니다. 표본에는 실제 AssistState 값이 들어갑니다. `DEFAULT_TRAILER_FRONT_M` 1.489는 13.6 − 12.111(13.6 m 차체가 검사점에서 끝남)입니다. C++ 1.73은 "13.6 m 차체가 모델 원점 중심"이라는 옛 가정의 앞쪽이고, 뒤를 측정값으로 바꾼 뒤에도 남아 상자가 13.84 m입니다. EU 규정(96/53/EC: 킹핀에서 트레일러 앞 어느 점까지 2.04 m 이하)에 대 보면, 폭 2.55 m에서 앞은 킹핀 앞 1.59 m를 넘을 수 없습니다. 1.73은 앞 모서리가 2.15 m라 이를 넘고, 1.489는 1.96 m라 맞습니다. 그래서 **1.489 쪽이 맞을 가능성이 큽니다**(게임 bbox 앞 끝을 재면 확정). 트랙터 뒤 2.0(태그축 + 0.7)과 2.29(태그축 + 1)는 둘 다 추정입니다.
  - **다른 복사본(고치지 않음)**: `junction_turn.hpp:292` `rear_m=.478+5.066+7.045`, `:321` `front_m=4.66`(S87 구역). `yard_session.hpp:231` `kingpin_ahead_m=5.066`(S87 구역). `gt_drive_node.cpp:1540` `truck_rear_m=last_axle-1`(2.295, 정본 2.0과 다름. 지금은 Python만 읽음). `defaults.hpp:40` `front_overhang_m=1.5`(구성 앞축에 더하는 매개변수). `lcc_state.hpp:33`·`world.hpp:393` `truck_half_width_m=1.275`(EU 폭 상한으로 쓰는 여유값). `yard_map.hpp:312` 남의 job 트레일러 13.6 m. 그 밖: `apps/audit/audit_lib.py:922`(HUD의 옛 식을 그대로 베낌: 오륜 0.5 m 앞, 13.6 m, 앞 1.6), `apps/sim/src/sim.hpp:109`·`city_sim.cpp:68`(오륜 0.478, 트레일러 앞 1.2, 13.6 m), `apps/sim/src/city/truck_plant.hpp:30`(측정값 0.513·7.937 복사), `apps/sim/python/city_render.py:30`, `research/junction_turn/junction_sim.cpp:68-83`, `research/yard_parking/yard_sim.cpp`.
  - **남은 것**: 교차로 경로를 `RigModel{}`(측정 운동학)로 바꿀지 사용자 결정(경로 선택이 바뀜, 게임 확인 필요). `trailer_front_m` 1.73 → 약 1.49(바꾸면 야드·구역·교차로 차체와 점유가 바뀜). `apps/audit`의 HUD 식 고치기. AssistState `truck_rear_m`을 `RigModel`에서 낼지(바꾸면 새 녹화의 C10 자차 상자가 바뀜).
- 2026-12-08 S86 합침(`1c3e298`·`fcaaf8c`를 main으로). 이어서 `apps/audit`의 트럭 상자(`audit_lib.truck_boxes`)를 HUD와 같은 `RigModel` 기준으로 고쳤습니다. 예전 식은 HUD를 베껴 킹핀을 기준점 0.5 m 앞에 두었습니다. 이제 0.513 m 뒤이고, 트레일러 13.84 m, 트랙터 뒤 2.0 m·폭 2.5 m입니다. 곧은 자세와 90° 꺾인 자세를 손 계산과 대조했습니다. S86이 남긴 결정 둘(교차로 경로의 운동학이 LCC 맞춤값, 트레일러 앞 1.73 대 1.489 m)은 사용자에게 올렸습니다. 설치는 S87과 함께 합니다.
- 2026-12-08 사용자가 S92(교차로 경로 모델 비교, 트레일러 앞 길이 측정)를 승인했습니다("그래"). 순서: S87 합침·설치 → S90 → S92(무거운 빌드 2개 상한).
- 2026-12-08 S87 빌드 2차(main `fa7a275`·`8c10104`).
  - **먼저 잰 것**(`/Bt+ /d1reportTime /d2cgsummary`, 단독): `planner_node.cpp` 29.4 s = front end 18.8 s + back end 10.3 s(back end 스레드 합 56.6 s, 함수 26,156개). front end 함수 정의 13.2 s 가운데 `std::` 9.7 s·`rclcpp::` 3.4 s가 구독 10개·발행 7개의 rclcpp 템플릿이고, back end 상위는 타이머 람다 1.4 s·`main` 1.2 s 다음이 헤더 인라인인 `YardLibrary::load`·`yard_map_from_json`·`choose_yard_library`(합 1.0 s)입니다. `gt_drive_node.cpp`의 back end 목록에서는 `YardSession` 2.0 s, `Turns` 1.1 s, `Search` 0.6 s, `ZonePlanner` 0.5 s, `StartSequence` 0.5 s, `YardLibrary` 0.4 s, `Maneuver` 0.3 s였습니다.
  - **바꾼 것 1**: `src/node_io/node_io.hpp`에 `subscribe<M>`·`Publisher<M>`·`advertise<M>`·`wall_timer`를 선언만 두고 정의는 `node_io_impl.hpp`에 둡니다. 실행 파일마다 단위 하나가 자기 메시지 형식만 인스턴스화합니다(`planner/ros_io.cpp`: 구독 8종·발행 6종, `drive_speed/ros_io.cpp`: S85의 목록 그대로). `drive_io`는 `node_io`의 이름을 그대로 쓰고 제어권 클라이언트만 따로 가집니다. `planner_node.cpp`는 `create_*` 17줄만 바뀌었습니다(람다·QoS·순서·스레드 그대로, 타이머 콜백은 `std::function`으로 같은 기본 콜백 그룹).
  - **바꾼 것 2**: 헤더 인라인 본문을 `core_sources.cmake`의 `.cpp` 9개로 옮겼습니다(선언은 헤더에 남김): `planning/yard_session.cpp`(`YardSession` 38개·`run_yard_plan`·`parse_game_event`), `yard_planner.cpp`(`Search`·`YardPlanner`·guide·dubins), `yard_library.cpp`, `yard_map.cpp`(`edt`·`build_yard_grid`·`build_yard_world`), `zone_planner.cpp`(`ZonePlanner`·`build_zone_world`·`sweep_lane`), `control/junction_turn.cpp`(`Turns`·`SpanSource`·`SceneSource`·`occupant`), `maneuver.cpp`, `autopilot.cpp`(`StartSequence`·`SteerWatch`·`Arrival`), `yard_follow.cpp`(`YardFollower`·`CrawlSpeed`). 템플릿·`constexpr`·초기화 목록이 있는 생성자·짧은 접근자와 내부 루프에서 부르는 작은 함수(`rect_clear`·`collision_free`·`ZoneLane::project` 등)는 인라인으로 두었습니다. 옮긴 주석의 세션 번호 10줄은 지웠습니다.
  - **효과**: 측정하는 동안 다른 세션의 시뮬레이터 묶음(`sim_city.exe` 10–20개)이 CPU를 100%까지 써서 벽시계 빌드 시간은 비교가 안 됩니다(같은 단위가 30–95 s로 흔들림). 그래서 같은 명령줄로 이전(시작 커밋 `bc053eb`의 소스)과 이후를 번갈아 단독 컴파일하고 `cl.exe`의 CPU 시간(모든 스레드의 user+kernel)을 쟀습니다. 두 번씩:

    | 단위(단독 컴파일) | 이전 CPU / 벽시계 | 이후 CPU / 벽시계 |
    | --- | --- | --- |
    | `planner_node.cpp` | 93.5 / 93.6 s · 40.3 / 37.2 s | 37.2 / 43.3 s · 21.4 / 25.9 s |
    | `gt_drive_node.cpp` | 104.2 / 97.9 s · 64.9 / 46.6 s | 56.5 / 66.8 s · 36.9 / 41.9 s |
    | `drive_speed/ros_io.cpp` | 104.8 / 107.1 s | 105.0 / 118.8 s(같음) |
    | `planner/ros_io.cpp`(새 단위) | – | 67.6 / 71.4 s |
    | `test/yard_drive_test.cpp`(야드 헤더를 쓰는 시험 단위) | 32.7 / 33.3 s · 15.4 / 15.6 s | 16.3 / 19.0 s · 7.5 / 8.7 s |
    | `yard_session.cpp`·`junction_turn.cpp`(새 core 단위) | – | 각 20–21 s · 8–9 s |

    패키지 빌드(16 job, `cmake --build`, 부하 아래라 참고값): (b) `junction_yield.hpp`·`driving_style.hpp`·`gt_drive_node.cpp` 수정 뒤 이전 71.4 / 85.7 s, 이후 63.4 / 78.0 s(시뮬레이터 10개 실행 중), (c) `planner_node.cpp`만 이전 39.8 / 89.9 s(S86 빌드와 겹침), 이후 30.8 s, `gt_drive_node.cpp`만 이전 53.2 / 35.9 s, 이후 47.3 s. (a) 깨끗한 빌드는 단위가 91 → 101개로 늘었고 상한은 그대로 `drive_speed/ros_io.cpp`(CPU 약 105 s)입니다. 이제 (b)·(c)의 상한 두 단위가 CPU로 절반가량이므로, 조용한 기계에서는 S85의 (b) 53.8 s가 30 s 안팎으로 줄 것으로 봅니다(추정, 조용한 때 다시 재야 함).
  - **같은 동작인지**: 배선 — 이전·이후 실행 파일을 같은 인자로 띄워 그래프에서 본 발행·구독 토픽, 형식, QoS, 서비스·클라이언트가 planner 26줄(`junction_c9`·`command`·`toll_activate`·`barriers` 켬, `speed_cap` 발행 포함), drive_speed 38줄(자동조종 대기, `zone_detour` 켬) 모두 같았습니다. S84 하네스 60 s(같은 도착 간격 파일): 명령 2,941 → 2,940개, 상태 나이 평균 8.34 → 8.15 ms(p95 23.62 → 22.29), 명령 간격 평균 20.01 → 20.01 ms(p5 17.36 → 17.32, p95 25.07 → 25.11). `ets2_autonomy` gtest 446건, 실패 0, 건너뜀 9(S85와 같음). 소비자: `apps/sim` 빌드와 ctest 통과(장시간 1건 건너뜀), `tests/`의 스택 시험 4개(`junction_path`·`trajectory`·`yard_parking`·`yard_session`) 통과. `tests/`의 `ot_game_events_test`는 작업 트리에 SCS SDK 헤더(`scssdk_telemetry.h`)가 없어 컴파일되지 않습니다(이 변경과 무관).
  - **남은 것**: 조용한 기계에서 (a)–(c) 벽시계를 다시 재기. 깨끗한 빌드의 상한인 `drive_speed/ros_io.cpp`·`planner/ros_io.cpp`·`hud_node.cpp`·`occupancy_node.cpp`는 rclcpp 템플릿 자체라 남습니다(`ros_io.cpp`를 메시지 형식별로 둘로 나누면 깨끗한 빌드 상한이 줄지만 증분에는 효과 없음). `gt_drive_node.cpp`의 나머지 back end는 세션·야드 람다(S88). 본문을 뺀 헤더 7개는 주석 비율 30% 초과 경고가 납니다(오류 아님; 본문이 빠져 설명 주석의 비율이 오름).
- 2026-12-08 설치: `3e20638`(S86·S87)로 `ets2_autonomy`를 다시 빌드해 설치했습니다(4 min 43 s, S91 시뮬레이터 묶음이 도는 중). 전체 ctest 10/10 통과. 다음 주행은 런처를 다시 켜면 적용됩니다(HUD 트레일러 위치 포함).
- 2026-12-08 S92 트럭·트레일러 모델의 두 결정(게임 없이, 작업 트리 `worktree-agent-a8206ccd1b0f68a1e`).
  - **교차로 경로의 운동학 → 측정 모델.** 녹화 5개의 박스 트레일러 회전 43개에서 녹화된 `base_link` 경로로 두 모델을 몰았습니다. 20 km/h 아래 30개에서 꺾임각 오차 RMS 중앙값이 측정 모델 0.06°, LCC 맞춤값 0.25°이고 27/30에서 측정 모델이 더 맞았습니다. 트레일러 뒤 점의 off-track은 측정 모델이 녹화와 +0.001 m, LCC 맞춤값은 −0.043 m(안쪽 쏠림을 작게 봄)입니다. 20 km/h 이상 13개는 LCC 맞춤값이 조금 낫습니다(0.11 대 0.15°). 51곳 계획: clear 29/50 그대로, 경로 선택이 3곳에서 0.25 m 더 바깥으로(칼레 10R, 카셀 02R, 쾰른 12L), 차로 그대로일 때 트레일러 안쪽 넘음 +0.044 m(중앙값). 자세한 표와 근거는 [36](36_junction_turn_path.md) "경로의 운동학을 측정 모델로". `junction_path::Vehicle`의 기본값이 `RigModel{}`이 되어 `planning::body_rear_m`·`junction_turn::Settings::rear_m`(12.589 → 12.624 m)·`ego_sweep`도 같은 값을 씁니다.
  - **트레일러 앞 길이 → 1.588 m(게임 모델).** 1.62.3.3 `base_vehicle.scs`에서 `/vehicle/trailer_owned/scs_box`의 차체·섀시 모델을 뽑아(`research/tools/extractor`, TruckLib.Models) 읽었습니다. 섀시 `ch_3.pmd`의 `hook` 로케이터가 원점 앞 5.0658 m(SDK hook과 같음), 13.6 m 차체 `dry_van_136.pmc`의 충돌 상자가 13.66 × 2.5 × 2.85 m, 중심 원점 뒤 0.176 m라서 앞 끝이 원점 앞 6.654 m, 곧 **킹핀 앞 1.588 m**입니다. 화면 모델은 모서리 6.636 m(킹핀 앞 1.570 m), 가운데 공기·전기 커플링(|y| < 0.35 m)만 6.840 m입니다. 냉동기(`tk_a_360`, 충돌 모델 없음, 원점 위 1.6–4.0 m)는 7.065 m(킹핀 앞 2.0 m)까지 나옵니다. 뒤는 충돌 상자 7.006 m, 뒷문 7.053 m로 검사점 7.045 m(정본의 뒤 12.111 m)와 같습니다. 폭은 충돌 상자 2.5 m, 화면 2.541 m(정본 2.55 m 유지). EU 회전 반경(2.04 m)에 대 보면 1.588 m 앞·2.55 m 폭의 모서리는 2.036 m라 맞습니다. 정본 차체는 13.84 → 13.70 m입니다. 게임 상수 셋(`kBoxTrailerKingpinAheadOfOriginM` 5.066, `kBoxTrailerFrontAheadOfOriginM` 6.654, `kBoxTrailerCheckPointBehindOriginM` 7.045)을 `rig_model.hpp`에 두고, `junction_turn`의 `rear_m`·`front_m`(4.66 → 4.658)과 `yard_session`의 `kingpin_ahead_m`이 그것을 씁니다.
  - **바뀌는 곳:** 트레일러 앞 1.73 → 1.588 m는 `RigModel`을 쓰는 모든 곳에 들어갑니다. 점유 노드의 자기 차체 제외(`perception::rig_boxes`), HUD 트레일러, 야드·구역 플래너의 충돌 판정(`yard_detail::Bodies`, `collision_free`, 연결 때 비워 둘 칸), 교차로 경로의 트레일러 윤곽(`junction_path`), `apps/audit`의 `RIG_TRAILER_FRONT_M`. `tests/python/test_audit_lib.py`의 `test_truck_boxes`는 S86 뒤 바뀐 `truck_boxes` 인자를 따르지 않아 실패하던 것을 게임 값(킹핀 0.50 m 뒤, 앞 6.654 − 5.066, 뒤 7.045 + 5.066)으로 다시 썼습니다. `occupancy_test`의 트레일러 상자 시험은 앞 끝을 "킹핀 앞"에서 "킹핀 앞 1.588 ± 0.03 m"로 좁혔습니다.
  - **Python C10 상수(바꾸지 않음):** `apps/learn/bev/grid.py`의 `DEFAULT_TRAILER_FRONT_M` 1.489(13.6 − 12.111)는 게임 값 1.588보다 0.10 m 짧습니다. 뒤 12.111 m(`bag_scene.py`)는 같습니다. 맞추려면 C10 격자와 캐시를 다시 만들어야 합니다.
  - **시험:** `ets2_autonomy` gtest 447건, 건너뜀 9, 실패 0(처음 전체 ctest에서 `JunctionC9.TheRealRearLeavesTheZoneSooner`가 옛 값 12.589 m를 박아 두어 실패. 기대값을 게임의 킹핀 0.50 m + 5.066 + 7.045 ± 0.03 m로 바꾸고 `planning_test` 172건 다시 통과). portable `junction_path`·`trajectory`·`yard_parking`·`yard_session` 통과, Python `test_audit_lib` 55건 통과. `junction_path_test`의 실제 회전(본 트리 lanes): 50곳 계획, clear 29, 트레일러까지 영역 안 14; 차로 그대로의 트레일러 안쪽 넘음이 P2-4a 연구(LCC 맞춤 플랜트) 값보다 중앙값 +0.10 m(검사 한도 0.25 m 안).
  - **남은 것:** 연구용 복사본 `research/yard_parking/yard_sim.cpp`(앞 1.73, 뒤 11.87), `research/junction_turn/junction_sim.cpp`, `apps/sim/src/sim.hpp`·`city_sim.cpp`(5륜 0.478, 앞 1.2, 13.6 m)는 그대로입니다. `apps/sim`은 `planning::body_rear_m`을 통해 새 뒤 끝(12.624 m)을 씁니다. 냉동기처럼 충돌 모델이 없는 높은 부속은 상자에 넣지 않았습니다. 게임 확인(G5)은 그대로입니다.
- 2026-12-08 설치: `2329276`(S92: 교차로 경로 측정 운동학, 트레일러 앞 1.588 m)로 `ets2_autonomy`를 다시 빌드해 설치했습니다(1 min 21 s). 전체 ctest 10/10, `tests/python/test_audit_lib.py` 55건 통과. 다음 주행은 런처를 다시 켜면 적용됩니다. 바뀐 교차로 3곳(칼레 X 10R, 카셀 T 02R, 쾰른 X 12L)은 게임 확인이 남았습니다.
- 2026-12-08 S90 근거리 고해상도 점유(docs/46 Stage 0, 코드 `1c5f90b`, 설치함).
  - `occupancy_node`가 구독자가 있을 때만 `/ets2/perception/occupancy_near`(세계 축 0.25 m 칸, 트럭 뒤 10 m·앞 60 m·옆 20 m)를 내고, `zone_detour`를 켜면 `gt_drive_node`가 0.5 m 격자 대신 이것을 지도에 넣습니다. 우회를 끈 기본 상태에서는 아무것도 바뀌지 않습니다(0.5 m 결과 363틱 비트 단위로 같음).
  - 합성 검문소: 근거리 격자로는 4.0 m 부스가 3.55 m로 보여 1 ms에 계획이 나오고, 같은 점의 0.5 m 격자로는 2.90 m로 보여 실패합니다. 21:35 녹화 300 s: `analyze` 평균 3.21 → 3.24 ms, 지도 넣기 4.67 → 2.10 ms, 메시지 평균 67 KB. 자세한 것은 docs/46 진행 기록.
  - 빌드·시험: 작업 트리에서 패키지 전체 빌드 2 min 13 s(게임 꺼짐), 전체 ctest 10/10 통과(`occupancy_test` 11, `zone_planner_test` 10). 본 트리 `ros2/install`에는 넣지 않았습니다.
- 2026-12-08 설치: `6dcaf02`(S90: `/ets2/perception/occupancy_near`, `zone_detour`가 켜지면 그 격자를 씀)로 `ets2_autonomy`를 다시 빌드해 설치했습니다(31 s). 전체 ctest 10/10 통과. `zone_detour`는 기본 꺼짐이라 켜지 않으면 주행은 그대로입니다.
- 2026-12-08 S86·S87·S90·S91·S92를 모두 합치고 설치한 뒤, 게임 없이 할 수 있는 S88(`gt_drive_node` 람다 → 상태 구조체)과 S93(학습 궤적 망 DAgger)을 띄웠습니다.
- 2026-12-08 S88 `gt_drive_node.cpp`의 세션·야드 람다를 구조체로(`543eb05`).
  - **구조**: `main`의 본문은 `GtDrive::run()`(`gt_drive_node.cpp`, 722줄: 매개변수·구독·대기 루프)이 되고, 람다가 참조로 잡던 지역 변수는 세 구조체의 멤버가 됩니다. `DriveNode`(`drive_speed/drive_node.{hpp,cpp}`: 노드·발행자·제어권 클라이언트, `live` 입력, epoch·`taken`·`axes()`·`control()`, 방향지시등·activate 누름, 패드, 차로 파일과 `find_lane`)를 바탕으로 `DriveSession`(`session.{hpp,cpp}`: 기능 스위치, 플래너 상한·정지점, 차로 파일의 제한속도·교차로, `session()`)과 `YardMode`(`yard.{hpp,cpp}`: 야드 입력·라이브러리·세션·기동, `yard_step`·`yard_drive`·`yard_stop` 등 14개)가 `virtual` 상속으로 같은 `DriveNode` 하나를 나눠 씁니다. 세션은 야드 멤버를, 야드는 세션 멤버를 보지 않습니다. `GtDrive`가 둘을 상속합니다.
  - **옮긴 방식**: 본문 1,467줄을 스크립트로 잘라 옮겼고, 글자가 달라진 줄은 람다 머리·닫는 줄·헤더로 간 주석 말고는 `pacer.wait(frame_fresh,frame_complete)` 두 곳(멤버 함수라 람다로 감쌈)과, 멤버 `taken`을 가리게 된 지역 변수 이름(`taken` → `over`, 6줄, 경고 C4458) 뿐입니다. `run()`에서는 멤버가 된 선언 줄이 대입으로 바뀌었습니다(`auto node=` → `node=` 등 40줄).
  - **같은 동작인지**: 
    - 배선: 같은 인자(자동조종 대기, `zone_detour` 켬)로 띄운 이전·이후 실행 파일의 발행 10·구독 20 토픽의 형식과 QoS, 클라이언트 1개가 같았습니다(새 도메인에서 각각; 서비스 목록 조회는 rclpy `get_service_names_and_types`가 access violation으로 죽어 빼고, 노드 기본 매개변수 서비스뿐).
    - S84 하네스 60 s(21:35 녹화의 도착 간격): 명령 2,942 → 2,942개, 상태 나이 평균 8.35 → 8.33 ms(p95 23.32 → 22.44), 명령 간격 평균 20.00 → 20.00 ms(p5 17.25 → 17.26, p95 25.23 → 25.07).
    - 세션 판단(새 도구 `tools/drive_replay.py`): 21:35 녹화의 300–420 s 입력(상태·차량·구동계·GT 자세·traffic·트레일러·바퀴·플래너 정지점·상한·방향지시등, 6만 개)을 가짜 relay가 그 시각대로 다시 보내고, drive_speed는 자동조종 모드(GT 경로로 만든 차로 파일, 크루즈 버튼으로 켬)로 120 s 동안 LCC·ACC MPC·트레일러·차로 끝까지 돕니다. 트럭은 명령에 따르지 않으므로(열린 고리) 두 실행의 입력이 같고, 프레임마다의 AssistState를 GT 자세 스탬프로 맞춰 32개 필드를 비교했습니다. 이전 2번(b1·b2), 이후 2번(a1·a2)을 돌렸습니다.

      | 쌍 | 함께 틱한 프레임 | `acc_mode` 다름 | `accel_target` 같음 | `steering_input` 같음 | `mass_kg` 최대 차 | 로그 사건 줄(숫자 뺌) |
      | --- | --- | --- | --- | --- | --- | --- |
      | b1·b2(이전끼리) | 5,522 | 0 | 54% | 30% | 160 kg | 63/63 같음 |
      | a1·a2(이후끼리) | 5,662 | 2 | 54% | 30% | 384 kg | 63/63 같음 |
      | b1·a1 / b2·a1 / b1·a2 / b2·a2 | 5,381–5,792 | 1–3 | 53–54% | 29–32% | 9–385 kg | 63/63 같음 |

      프레임마다 결정되는 필드(LCC 상태, 차로 s·오프셋·헤딩 오차, 목표·설정 속도, 앞차 유무, 차로 바꾸기, 방향지시등, LCC MPC 상태, 트럭 윤곽 등 17개)는 모든 쌍에서 100% 같았습니다. 앞차 id·ACC 표시는 이전끼리에서도 1프레임 달랐습니다. 다른 필드는 잰 dt(VirtualEps 조향 입력, 질량 추정, 경사, ACC MPC의 50 ms 일정)와 어느 프레임에 틱했는지에 따라 달라지고, 그 폭이 이전끼리·이후끼리와 이전·이후 사이에서 같습니다. 명령 수 5,987–6,000개, 끝 이유(`node_stopped`, 차로 끝 앞 긴급 감속)도 같습니다.
  - **컴파일 시간**(단위 단독, `cl.exe` CPU 시간·벽시계, 두 번씩; 다른 세션의 `sim_city` 10개가 도는 중이라 벽시계는 참고값): 이전 `gt_drive_node.cpp` 64.5 / 65.0 s(41.3 / 41.2 s). 이후 `gt_drive_node.cpp` 41.7 / 43.3 s(25.4 / 27.7 s), `session.cpp` 41.5 / 41.9 s(29.5 / 29.7 s), `yard.cpp` 28.2 / 28.9 s(19.5 / 20.3 s), `drive_node.cpp` 21.0 / 22.0 s(15.1 / 16.3 s). 세션만 고치면 42 s, 야드만 고치면 28 s 단위 하나만 다시 컴파일되고, 공용 헤더를 고치면 네 단위가 나란히 돌아 상한이 65 → 43 s로 줄어듭니다. 합한 CPU는 65 → 134 s로 늘어납니다(rclcpp·메시지 헤더를 단위마다 다시 읽음). 남은 `gt_drive_node.cpp` 42 s는 구독 콜백·대기 루프와 rclcpp 헤더 자체입니다.
  - **시험**: 패키지 빌드 경고 0(기존 C4819 말고), 전체 ctest 10/10. 주석 린트(`--diff 84fcf70`) 오류 0, 새 헤더 셋은 주석 비율 30% 초과 경고(S87과 같은 이유).
  - **남은 것**: 야드 모드는 게임(job·트레일러·야드 라이브러리)이 있어야 돌아서 재생 비교에 들지 않았습니다(본문은 글자 그대로 옮긴 것과 컴파일로만 확인). 재생은 시작 모드·크루즈 모드, 차로 바꾸기(옆 차로 파일 없음), 교차로(장면 파일 없음)도 다루지 않습니다.
- 2026-12-08 설치: `d3145de`(S88)로 `ets2_autonomy`를 다시 빌드해 설치했습니다(2 min 5 s). 전체 ctest는 낮은 우선순위로 돌린 판에서 `drive_rules_test`의 `FramePacerTest` 2건(`AnIncompleteFrameWaitsTheSettleTime` 1.79 < 2 ms, `StateAt60HzKeepsThePeriod` 평균 21.6 ms)이 실패하고 9/10이었습니다. S88은 `frame_pacer`를 고치지 않았고, S93 시뮬레이터 10개가 CPU를 쓰던 때였습니다. 보통 우선순위로 `drive_rules_test`만 두 번 다시 돌려 두 번 다 통과했습니다. 이 두 시험은 실시간 시계를 재므로 CPU가 바쁘고 우선순위가 낮으면 실패할 수 있습니다. 다음 주행은 런처를 다시 켜면 적용됩니다.
- 2026-12-08 S93 합침(`a912e50`, 작업 트리 커밋 하나). 학습 궤적 망의 이탈은 좌표·부호 버그가 아니라 방향 오차를 이어 가는 분포 이동이었습니다(`traj.drift`: 옆으로 옮긴 교사 장면에서는 경로로 돌아오지만, 망이 몬 상태에서는 1 s 점이 벗어나는 쪽으로 0.25–1.1 m 더 나감). 하네스 버그 하나를 고쳤습니다: 정책이 몰 때 planner 레버가 막혀 망 입력 `ego.lever`가 늘 0이었습니다(회전·차선 변경 앞 장면의 22–27 %). 이제 레버는 트럭에 가고, S91 방식은 `--traj-no-lever`. 1회차 자료: 망과 교사가 번갈아 모는 실행 345개 + 경로 선을 옆으로 흔든 실행 115개, 교사가 몬 미래만 표본으로(115,450 표본). 기준선 평가(시뮬레이터 10개)와 캐시·학습이 겹쳐 메모리가 모자라 학습 4 epoch째에 멈췄습니다. 본 트리 `apps/sim/build`로 같은 사슬을 평가 → 학습 순서로 다시 돌립니다.
- 2026-12-08 S93 1회차를 본 트리에서 마쳤습니다(평가와 학습을 순서대로 돌려 메모리 문제 없음). `r1-100k` 완주 7/36(충돌 12, 적색 통과 8, 목적지 지남 5), S91 망은 같은 하네스에서 0/36. 표는 apps/sim README "입력 점검과 DAgger 자료".
- 2026-12-08 S95 게임 전 녹화·시험 준비(사용자 요청, 코드 `eadbf7d`).
  - **미리보기 정차 감속**: `LidarRangeSchedule`을 `MotionSchedule`(`bridge/windows/messages.hpp`)로 바꾸고, 카메라마다 하나씩 쓰는 `PreviewSchedule`을 더했습니다. 움직이는 동안은 core가 `preview_hz`로 렌더한 미리보기를 모두 내고, 서 있을 때(이동 0.10 m·회전 1° 미만, 라이다와 같은 기준)는 `preview_still_hz`로 냅니다. 건너뛴 미리보기는 `preview/camera_info`도 같이 빠집니다. core는 서 있어도 `preview_hz`로 렌더하고, 줄어드는 것은 relay의 JPEG 인코딩과 발행입니다. `preview_still_hz`가 없으면 `preview_hz`와 같아 다른 설정은 그대로입니다. 런처는 `relay.local.json`에 `preview_hz` 2.0·`preview_still_hz` 0.2를 넣고 `bridge.local.json`이 이깁니다. `bridge/configure.py`가 만드는 설정에서 `preview_hz` 10을 뺐습니다(relay를 혼자 띄우면 예전처럼 10 Hz).
  - **`zone_detour` 스위치**: `launcher.local.json`에 `"zone_detour": true`를 적으면 `drive_speed`에 `-p zone_detour:=true`가 넘어갑니다. 창 UI는 없고, 기본은 꺼짐입니다.
  - **시험**: `messages_test` 22건(새 3건: 정차 감속 시각을 손으로 푼 값, 건너뛴 미리보기와 camera_info, libjpeg-turbo로 디코드하는 JPEG 왕복), 런처 시험 55건.
  - **jpegli**: conda-forge win-64 `libjxl` 0.13.0에는 jpegli 헤더·라이브러리가 없고(`jxl.dll`에 `jpegli_` 심볼 0개), `libjxl-tools`에도 없으며, `jpegli` 패키지도 없습니다. 그래서 인코더는 바꾸지 않았습니다. JPEG는 미리보기에만 쓰고(녹화의 `preview/camera_info`로는 원본 해상도: C_FW·C_FN 1288×720, C_RL·C_RR 968×540; 처음에 적은 "절반 해상도 644×360"은 틀림), 원본 해상도 영상은 `image_raw`(rgb8)라 인코딩 부하는 카메라 수 × `preview_hz`입니다.
  - **측정**(저장소 밖에서 jpegli를 빌드해 잼; 녹화에는 카메라 토픽이 없어 원본은 옛 무손실 캡처 13장을 644×360으로 맞춘 것이라 지금 미리보기와 다를 수 있음):

    | 설정 | 크기(WIC 0.8 대비) | PSNR | SSIM | 인코딩 |
    | --- | --- | --- | --- | --- |
    | WIC 0.8(지금) | 37.4 KB(1.00) | 35.74 dB | 0.9579 | 1.60 ms |
    | libjpeg-turbo q80 | 37.4 KB(1.00) | 35.74 dB | 0.9579 | 1.01 ms |
    | jpegli q85 4:2:0 baseline | 37.4 KB(1.00) | 36.75 dB | 0.9613 | 3.31 ms |
    | jpegli q85 4:2:0 progressive | 34.4 KB(0.92) | 36.75 dB | 0.9613 | 7.26 ms |
    | jpegli distance 1.5 4:2:0 progressive | 33.1 KB(0.89) | 36.41 dB | 0.9600 | 7.16 ms |

    WIC 0.8은 libjpeg-turbo q80과 바이트까지 같아서, 환경의 libjpeg-turbo로 바꾸면 화질 이득이 없습니다. jpegli q85 progressive는 8 % 작으면서 PSNR +1.0 dB입니다. 인코딩은 카메라 4대 × 2 Hz면 초당 약 58 ms입니다. 모든 출력이 baseline/progressive 8비트 YCbCr이고 Pillow와 libjpeg-turbo의 디코드 결과가 같습니다. 측정 파일: 스크래치 `jpeg_eval/summary.txt`.
  - **jpegli 빌드 비용**(스크래치에서 잼): google/jpegli `c7d342c`(0.12.0) 55파일 13,358줄 + `lib/base` 헤더 24파일, highway 1.3.0 약 49파일 109,866줄(6.3 MB), libjpeg-turbo 헤더 3개. 위쪽 CMake는 third_party·tools를 끌어와서 40줄짜리 CMakeLists를 따로 써야 합니다. MSVC 14.44에서 고칠 곳 없음, 빌드 61 s(-j8, 부하 중), `jpegli-static.lib` 4.1 MB + `hwy.lib` 0.6 MB. 이름이 `jpegli_*`라 libjpeg-turbo와 함께 링크할 수 있지만 두 `jpeglib.h`가 달라 번역 단위를 나눠야 합니다. jpegli는 APP 마커(JFIF·ICC)를 쓰지 않고 기본이 4:4:4라 4:2:0을 직접 정해야 합니다.
  - **남은 것**: jpegli를 넣으려면 google/jpegli(와 highway)를 저장소에 넣거나 CMake FetchContent로 빌드해야 해서 사용자 결정이 필요합니다. 게임에서 볼 것: 서 있을 때 Foxglove 미리보기가 5 s마다 갱신되는지, 움직이는 동안 2 Hz인지, `zone_detour` 켬으로 톨게이트를 지나는지.
- 2026-12-08 설치: S95 감속·스위치로 `ets2_relay`를 다시 빌드해 설치했습니다(4 min 26 s). `ets2_relay` ctest 4/4(`messages_test` 포함), 런처 시험 55건 통과. 런처를 다시 켜면 적용됩니다.
- 2026-12-08 S94 DAgger 2회차(작업 트리, 게임 없이). 도착으로 끝나면 마지막 8 s가 표본이 되지 못해 목적지에 서는 라벨이 거의 없던 것을 고쳤고, `r2-100k` 완주 8/36(가중치 없는 판 9/36), 목적지 지남 0, 충돌 21(17)이 거의 다 앞차 추돌입니다. 표는 apps/sim README "2회차".
- 2026-12-08 사용자 결정: jpegli는 넣지 않습니다("jpegli는 철폐"). 카메라 미리보기 JPEG는 WIC 0.8 그대로입니다. 측정과 빌드 비용은 위 S95 기록에 남깁니다. 이어서 사용자가 게임을 켭니다(S84–S95 설치본).
- 2026-12-08 녹화 용량(사용자: "용량 왜이렇게 커??"). `20261208-130432` 센서 녹화 137 s가 717 MB(18.8 GB/h)였습니다.
  - 토픽별(압축 전): `/ets2/perception/obstacles` 548 MiB(57 %, 9.3 Hz × 440 KiB: 점마다 `geometry_msgs/Point` double 3개, zstd로 1.1배밖에 안 줄어듦), `/ets2/ground_truth/traffic` 179 MiB(19 %, 56 Hz × 24 KiB, 메시지마다 차 약 102대인데 150 m 안은 17 %, 거리 중앙값 364 m), 라이다 거리 영상 3개 76 MiB, 카메라 미리보기 4개 60 MiB(1.1 Hz, C_FW 128 KiB), 나머지 약 95 MiB.
  - 사용자 결정으로 obstacles를 녹화에서 뺐습니다(`1c5036e`, 런처를 다시 켜면 적용). 기록된 거리 영상·beams·GT로 다시 만들 수 있습니다.
  - obstacles를 뺀 같은 녹화를 0.75 MiB 청크로 다시 압축해 본 추정: zstd 수준 −5에서 3.44 GB/h, 1에서 3.01, 3에서 2.83, 6에서 2.75 GB/h. 그 가운데 카메라 미리보기(JPEG라 압축 안 됨) 1.66 GB/h, 라이다 거리 영상 0.55, traffic 0.40(수준 3이면 0.28), 나머지 상태 토픽 약 0.8 GB/h. 앞서 말한 "8 GB/h"는 압축 전 크기로 잘못 셈한 것입니다.
- 2026-12-08 녹화 압축을 zstd_fast에서 수준 `Slow`로 바꿨습니다(사용자: "zstd3만 적용해줘"). rosbag2 MCAP 플러그인은 zstd 수준을 이름으로만 받습니다(mcap C++: Fastest −5, Fast −3, Default 1, Slow 5, Slowest 19). 그래서 3과 가장 가까운 Slow(5)를 골랐습니다. `apps/launcher/mcap_storage.yaml`을 `ros2 bag record --storage-config-file`로 넘깁니다.
  - 확인: 같은 137 s 녹화를 obstacles를 빼고 `ros2 bag convert`로 다시 쓰면 Fastest 136.7 MB(3.58 GB/h), Default 119.5 MB(3.13), Slow 110.4 MB(2.89 GB/h)입니다. 크기 비율이 zstd −5/1/5로 다시 압축한 값과 맞습니다. 변환에는 717 MB 입력에 각 7–9 s가 걸렸습니다. Slow 파일을 mcap Python 리더로 읽어 traffic 7,703개를 그대로 디코드했습니다. 런처 시험 55건 통과. 런처를 다시 켜면 적용됩니다.
- 2026-12-08 13:28 주행 녹화(`20261208-132816-b7063dfc`, 34.6분, 2.19 GB = 3.80 GB/h; 로그 2.8 MB). obstacles 없음, 청크는 zstd이며 표본 청크를 수준 5로 다시 압축하면 저장 크기와 같습니다(수준 −5면 1.20배): `Slow`가 적용됐습니다. 청크 6,590 MiB → 2,046 MiB(3.22배).
  - 남은 용량의 약 64 %가 카메라 미리보기입니다(1,317 MiB, JPEG라 압축 안 됨, 평균 1.7 Hz: 이번엔 달린 시간이 길어 2 Hz 구간이 많음, 2.4 GB/h). traffic은 압축 전 2,751 MiB(42 %)지만 압축 뒤 약 0.25 GB/h로 추정합니다.
  - 주행: 13:32:30–13:59:27 목적지 주행 27분이 개입 없이 `destination_arrived`(주차 브레이크)로 끝났습니다. 앞의 개입 두 번(13:29:24 2 km/h, 13:32:14 정지 중)은 둘 다 회전 대기(시험 기능) 중에 운전자 브레이크였고, 기다린 상대가 둘 다 "braking to a stop"인 차였습니다.
  - 야드 주차(S88 뒤 처음): 14:00:11 plan 8(spot 4 medium, 63.1 m, 방향 전환 1번) 후진 중 "the follower: hitch error"로 세 번 다시 계획한 뒤 굴절각 61°로 실패했습니다. 14:01:04 다시 켜도 6.8 s 만에 같은 이유로 실패했습니다. 후진 중 `steering_applied`가 −0.998(끝까지 꺾음)에 붙어 있었습니다. 개입 기록(`disengage.jsonl`)의 표본에는 굴절각·경로 오차가 없어 실패 원인을 기록만으로는 설명하지 못합니다. 원인 분석은 아직 하지 않았습니다(12-08의 야드 경로 변경: `543eb05` S88, `22a520f`, `31edef2` S92).
- 2026-12-08 S96 야드 주차 실패 분석(13:28 녹화, 읽기만). **12-08 커밋의 회귀가 아니라 원래 있던 한계입니다.**
  - 이번 주행은 태그축(바퀴 4·5)이 내려가 있었습니다(`/ets2/wheels/state` 6바퀴 모두 접지, lift 0; 본 세션이 13:30–14:01 여섯 시점을 다시 확인). 성공한 두 주차(12-07 03:37, 21:57)는 올림이었습니다.
  - 야드 계획기와 추종기는 늘 올림 모형을 씁니다(`drive_speed/yard.hpp:54` `const control::RigModel yard_model{};`, ede6d5a부터; S88은 옮기기만). docs/29의 "`truck.lift_axle`로 두 모형 가운데 하나를 고름"은 연결된 적이 없습니다. `RigModel::tag_axle_lowered()`는 있습니다.
  - 실측 곡률이 내림 모형과 1–2 % 안에서 맞고(u=−1: 실측 0.2195, 내림 0.2211, 올림 0.2565), 실측 조향으로 히치를 적분하면 내림 모형은 1.4–3.0° 안, 올림 모형은 15–27° 틀립니다. 추종기를 Python으로 옮겨 내림 플랜트로 돌리면 게임과 같은 곳에서 다시 계획합니다(plan 8 히치 47.2° 대 게임 47.1°).
  - 14:01:04 재시도가 6.8 s 만에 실패한 것: 계획기는 시작 히치를 `max(50°, |시작|+5°)`까지 받아(`yard_planner.cpp:212`) 60.9°에서 후진 계획을 내고, Maneuver는 60° 한도(`maneuver.hpp:139`)로 첫 틱에 다시 계획을 요구합니다. 한도가 서로 다릅니다.
  - 개입 기록에는 히치·계획 히치·오차·구간·추종기가 원한 조향이 없고, 링이 10 s라 처음 벌어진 plan 8이 남지 않았습니다.
  - 고칠 일(S99, 무거운 빌드 자리가 나면): 바퀴 lift 상태로 모형 고르기(make-room·zone 후진의 `RigModel{}`도), 계획기·실행기 히치 한도 맞추기, 야드 개입 기록에 위 값과 쓴 모형 넣기.
- 2026-12-08 사용자 요청(주행 뒤): "이유없이 개처멈추는 경우 너무 많음 … 좀 처 들어갔으면", "신호도 파란불이면 그냥 가고", "크게 도는것도 너무 옆차선 침범 … 옆차로에 차가 있으면 얌전히 본 차로에서 … 케바케로", "합류차로에서 너무 끝까지 가서 들어가려고 함 … 여유있을때 바로바로". `launcher.local.json`에 `"zone_detour": true`를 넣었습니다(런처를 다시 켜면 적용).
  - 13:28 주행의 회전 대기를 보면, 15–30 s 뒤에 올 차를 "끝이 없는 칸"으로 보고 기다린 것(`in from 29.2 s on`, 트럭 쪽 시간 inf), 도착 시간에 비례해 커지는 여유(29 s에 6.9 s), 트럭 때문에 서는 차를 기다리는 서로 기다리기가 보였습니다(개입 두 번 모두).
  - S97(회전 대기 줄이기, `prediction/st_plan*`·`interaction`·`junction_yield`)과 S98(녹색이면 진행 + 합류차로에서 일찍 합류)을 작업 트리에서 띄웠습니다. 크게 돌기를 옆 차로 사정에 따라 바꾸는 일(S100)은 무거운 빌드 자리가 나면 띄웁니다.
- 2026-12-08 사용자: "좋다 그렇게 하자 지금 할 수 있는거 하자". 게임 중이라 무거운 빌드는 S97·S98 두 개로 두고, 빌드 없는 꾸러미를 띄웠습니다.
  - 2a 준비(docs/46 2a, 작업 트리): 주변 차마다 K개 미래 궤적과 확률, S65와 같은 검증셋·지표로 `line`과 비교하는 평가까지. CPU로 작은 시험만 하고 GPU 본 학습은 게임 뒤.
  - 1a 라벨 출처 조사(읽기만): 게임 렌더러의 재질·물체 정보, 사전학습 분할 교사(CPU), 라이다 높이 투영, 트럭이 지나간 자리. 13:28 녹화의 C_FW 프레임으로 비교.
  - S101 연결 후진 경로 분석(읽기만). 사용자: "공차에서 트레일러 붙이러갈때 꼭 항상 후진으로 360도 가까이 뱅 돌아서 하려고 하더라고. 완벽한 평행 0도 결착을 target으로 한 탓인지 의심중." 기록된 연결 계획의 모양, 목표 자세 허용치와 탐색 비용, 느슨한 목표로 다시 풀어 본 비교.
  - 대기: S99(야드 모형을 태그 상태로 고르기, 히치 한도, 야드 개입 기록), S100(크게 돌기를 옆 차로 사정에 따라). 무거운 빌드 자리가 나면 띄웁니다.
- 2026-12-08 S98(녹색 진행·이른 합류) 병합 `dff35f3`, `f5e7a06`(설치는 게임·런처가 꺼진 뒤).
  - 녹색: 도착 때의 신호를 주기로 예측하던 `state_after`를 지웠습니다. 녹색이면 늘 갑니다. 13:28 주행에서는 13:30:16에 "green, red on arrival"로 248 m 앞에서 정지를 정했습니다. 황색·적색 규칙은 그대로입니다.
  - 합류: provider 차로 파일은 가속 차로를 끝까지 따라가 테이퍼에서 본선으로 합쳐지고(`lane_end` event), planner는 `lane_end`를 판단에 쓰지 않아 차선 변경 요청이 한 번도 없었습니다. 본선 차로가 옆에 나타난 위치는 끝 78–165 m 전이었습니다(13:43, 13:51, 13:54, 12-07 21:48). 이제 `LaneEndMerge`(400 m 안, 옆 차로가 한 차로 옆일 때; 끝이 신호 거리 max(150 m, 10 s·v) 안이면 차로가 생기기 전에 깜빡이)로 바로 바꾸고, 틈 판단은 기존 규칙입니다. `plan_lane_change`는 따라가는 차로가 목표 차로로 끝나며 합쳐지면 Merges를 Beside로 봅니다. behavior.xml이 바뀌어 planner를 다시 켜야 합니다.
  - 시험: planning_test 172, drive_logic_test 168, 전체 ctest 10/10(작업 트리). 시내의 차로 감소에서도 일찍 옮기는 부작용은 게임에서 봐야 합니다 △.
- 2026-12-08 S97(회전 대기 줄이기) 병합 `b749981`(설치는 게임 뒤).
  - 13:28·21:35·03:08 세 주행의 회전 대기를 칸 종류로 나눴습니다. 끝없는 칸(움직이는 차가 예측 끝에 아직 공간 안) 27.3 / 51.0 / 14.2 s, 가까운 칸 24.6 / 21.4 / 22.5 s, 먼 칸 8.0 / 37.1 / 10.3 s, no gap 8.0 / 8.4 / 11.1 s. GT로 보면 13:28에 트럭을 붙잡은 차 34대 가운데 24대가 30 s 안에 트럭이 지난 자리에 오지 않았습니다(03:08은 34대 중 25대).
  - 첫 개입(13:29:24): 붙잡은 차 셋 가운데 둘은 오지 않았고, 하나는 트럭 때문에 서서 20.8 s 뒤에 지났습니다. 두 번째 개입(13:32:14)은 적색 정지선에서 서 있던 중이었습니다(회전 판단이 세운 것이 아님).
  - 바꾼 것: (1) 끝없는 칸은 서 있는 상자에서만(움직이는 가설은 예측 끝에서 칸이 끝남), (2) 시간 여유 상한 3 s(29 s 뒤 차에 6.9 s이던 것), (3) 먼저 들어가기: 0.5 m/s보다 빠르고 가속하지 않는 차가 1 m/s²로 칸 앞에 설 수 있는 시각보다 트럭이 먼저 칸에 들어가면 Go("go first before vehicle N"). 시뮬레이터 `--first-yield-decel`(0이면 끔).
  - 시험: 기록 장면 두 개(13:29:12.5, 13:31:59; GT로 오지 않은 차 → Go, 3.0 s 뒤 2.3 m/s²가 필요한 차 → Wait), 옛 규칙에서 실패 확인. 전체 ctest 10/10(작업 트리). 서로 기다리기(트럭 때문에 선 AI의 출발 가설)는 그대로이고 creep이 4 s 뒤 풉니다.
  - 남은 것: 게임 뒤 `turn_scenes` 시뮬레이터 비교(전 / 후 / 규칙 3 끔), 명령은 S97 보고(scratchpad `s97`)에 있습니다.
- 2026-12-08 S101(연결 후진 360° 고리, 읽기만). **목표 0°의 엄밀함 때문이 아니라, 탐색이 처음 성공한 후진 꼬리를 비용 비교 없이 받기 때문입니다.**
  - `planning/yard_planner.cpp:259`(직선 꼬리)·`:270`(곡선 꼬리)에서 처음 성공한 꼬리로 끝내고(`:276`), 꼬리의 길이·비용은 g에 더하지 않습니다(`:295-296`; 본 세션이 코드로 확인). 꼬리는 전환 없는 후진 Dubins CSC라, 옆으로 어긋나거나 방향이 다르면 가장 짧은 CSC가 270–390° 고리가 됩니다.
  - 12-07 02:20 hannover 연결 계획: 87.2 m, 전진 29.0 / 후진 58.2 m, 방향 변화 합 297°. 손으로 푼 ㄱ자는 후진 24.6 m, 약 94°이고 계획기 자신의 비용으로도 더 쌉니다(110.0 대 124.3).
  - Python으로 옮긴 계획기가 기록된 계획 둘을 숫자까지 재현했습니다. 허용치를 0.3 m / 10°로 넓혀도, 전환 비용·후진 가중을 바꿔도 같은 고리입니다. 꼬리 비용을 더하고 가장 싼 목표를 고르면 75.0 m, 후진 7.0 m, 188°입니다. 합성 시작점 66개에서 270°를 넘는 경우가 21 → 6.
  - 게임 연결 조건: 5륜–킹핀 1.0 m 원 안, 굴절 ≤ 108°, 1 km/h 미만(research/job_target 정적 분석). 계획기 허용치는 0.15 m / 3°.
  - 고칠 일(S102, S99 뒤 같은 파일): 꼬리 비용을 세고 가장 싼 목표를 들고 탐색을 이어 가기(추가 예산), 후진 꼬리의 방향 변화 150–180° 넘으면 버리기, 연결 전용 허용치 약 8° / 0.3 m(선택). 시험 T1–T5는 S101 보고(scratchpad `s101`).
- 2026-12-08 S99(야드 모형을 바퀴 lift 상태로 고르기, 히치 한도 맞추기, 야드 개입 기록)와 S100(크게 돌기를 옆 차로 사정에 따라) 띄움(작업 트리, 무거운 빌드 2개).
- 2026-12-08 S100(크게 돌기를 옆 차로 사정에 따라) 병합(설치는 게임 뒤).
  - 기록 측정: 13:28 주행 49cdb580 우회전(+1.0 m)에서 트랙터가 바깥 차로선을 1.08 m, 트레일러가 0.73 m 넘었고 10.4 s 그 상태였습니다(사용자가 느낀 침범으로 봄). 차로 그대로일 때 트레일러 안쪽 초과는 plan 로그와 독립 tractrix가 6건 모두 0.05 m 안에서 맞았습니다. 다른 세 건은 따라간 차로가 투영한 lane 파일과 달라 침범량을 믿기 어렵습니다 △. 기록된 넓은 회전 중 바깥 차로에 차가 있던 경우는 없어, 차가 있을 때의 동작은 시험으로만 봤습니다.
  - 바꾼 것: 확정한 폭 하나 대신 두 후보를 매 0.1 s 다시 고릅니다. wide = 바깥 차로선 초과 ≤ 1.0 m 안에서 연석을 피하는 가장 작은 넓히기, own = 바깥 초과 ≤ 0.1 m. 바깥 공간에 차가 있거나 올 예정이면(GT 등속 예측, 최대 30 s) own, 1 s 비면 wide. 바꾸기는 새 경로의 시작이 3 m 넘게 앞일 때만(조향을 시작하기 전), 쓰는 경로 시작 3 m 전에 확정. turn conflicts가 켜져 있고 own의 트레일러가 wide보다 0.3 m 넘게 더 연석 밖이면 wide를 두고 C9이 기다림("the turn waits for the space"). 설정 `max_outer_m` 1.0, `own_lane_tolerance_m` 0.1, `kerb_wait_m` 0.3.
  - 시험: 손 기하(R 10, 차로 5 m에서 바깥 앞모서리 초과 −0.09 / 0.84 / 1.07 m)와 ±0.06 m 일치, 선택·전환 시험 4개, 기존 junction 24개·drive_logic Junction/TurnConflicts 28개 통과. plan 한 번 3.9 → 6–7 ms(게임 중). 작업 트리 전체 ctest 9/10: `FramePacerTest.AnIncompleteFrameWaitsTheSettleTime`이 게임 중 -j4 부하에서 실패, 단독 3/3 통과(타이밍 시험, 바뀐 파일과 무관).
  - 게임에서 볼 것: drive.log "body X m over the outer lane edge"가 1.0 m 이하인지, 차가 있을 때 "own lane …(… occupied: vehicle …)"로 바뀌는지, "waits for the space"가 잦으면 `kerb_wait_m`을 키움. 시뮬레이터 전후 비교 명령은 S100 보고(scratchpad `s100`)에 있습니다.
- 2026-12-08 S99(야드 모형을 태그축 상태로, 굴절각 한계 맞추기, 야드 개입 기록) 병합 `dd67c83`, `afc1058`(설치는 게임 뒤).
  - 모형: SDK `truck.wheel.lift`(0이면 내림, 없으면 접지)로 들 수 있는 비조향 축이 내려갔는지 보고 `RigModel::tag_axle_lowered()`/`RigModel{}`을 고릅니다. 궤적이 계획기의 모형 전체를 들고 가서 follower·Maneuver가 같은 모형을 씁니다. 주행 중 태그축이 바뀌면 멈추고 다시 계획합니다(replan 3회에 세지 않음). make-room과 구역 우회도 같은 모형.
  - 한계: 후진 60°(`kReverseHitchLimitRad`)를 계획기와 Maneuver가 같이 씁니다. 계획기는 후진 상태를 57° 안에 두므로 61°에서 시작하면 먼저 전진하고, 길이 없으면 "over the 57 deg reverse limit: forward moves only from here"로 거절합니다(같은 후진 계획을 되풀이하던 것 없어짐). 전진은 max(60°, 계획 첫 굴절각 + 10°)까지.
  - 기록: 야드 모드는 개입 기록을 epoch 전체(최대 900 s) 남기고, 표본마다 측정·계획 굴절각, follower 오차, segment, phase, plan id, replans, 원하는 steering unit을, at_end에 모형(tag 상태, L1, P, c, L2)과 바퀴별 lift를 남깁니다.
  - 시험(기대값은 bag): 12-08 바퀴 상태 → lowered, u=−1 곡률 0.2200(기록 0.2195); 12-07 → raised, u=0.911에서 0.2280(기록 0.2335, −2.4 %). 14:00:24.5–33.3 재생 끝 굴절각 53.0°(기록 50.1°, 기준 3° 안이지만 여유 작음; raised로는 76.7°). lowered 모형 plant에서 plan 8 후진 56 m를 굴절각 오차 최대 10.8°로 끝까지(raised + 기록 feed-forward는 9.0 m에서 replan, 게임 8.8 m와 비슷). ros2 ctest 10/10. portable 17/18의 `ot_game_events` 실패는 작업 트리에 git 밖 `research/sdk/include`가 없어서입니다.
  - 남은 것: L2는 고정 측정값(트레일러 축 구성으로 바꾸지 않음). 게임에서 "Yard: the tag axle is lowered: plans use L1 3.747 …" 줄과 후진 추종, 태그축을 바꿨을 때 다시 계획하는지 봐야 합니다. 그때까지는 태그축을 올리고 주차하는 것이 안전합니다.
- 2026-12-08 S102(연결 꼬리 탐색: 꼬리 비용, 가장 싼 목표, 후진 꼬리 방향 변화 상한)와 꾸러미 A([47](47_gpu_resident_pipeline.md) 계측 코드, 결과가 바뀌지 않는지 확인, 게임 뒤 측정 스크립트) 띄움(작업 트리 둘).
- 2026-12-08 꾸러미 A(실행 시간 계측) 병합 `a5bfc2e`–`d52cd2e`. 결과 바이트 동일 확인. S94 DAgger 실행 시간의 큰 몫은 provider 시작 20 %, LCC MPC 25 %, 단계 밖 21 %, 정책 첫 호출 14 %이고 정책 정상 호출은 1.7 %입니다. 자세한 표와 게임 뒤 측정은 [47](47_gpu_resident_pipeline.md) 진행 기록.
- 2026-12-08 15:37 주행(7분, `20261208-153754-6833c65e`, 로그 `20261208-153713`, 설치 전 바이너리: S97–S100 미반영). 1a 라벨용 야드 녹화(사용자 말 "야드 백" = 야드 bag; 본 세션이 처음에 후진으로 잘못 읽음).
  - 1a 쓸모: 센서 켬(카메라 4대 각 744–745장, 약 1.6 Hz; 라이다 3대). 야드 안 134 s(28 s, 48 s, 58 s 세 번), 야드 안 후진 없음. 요청한 양(야드 2곳 × 5분, 전진 진입 + 후진 주차)보다 짧습니다. 1a에는 사람이 운전한 녹화면 되고 작업·트레일러·설치는 필요 없습니다.
  - 트랙터만(트레일러 없음, `job_target` trailer_present false), 작업 없음(`job` false) 상태였습니다. GPS 목적지를 회사 야드 쪽에 두고 주행했습니다.
  - 야드 안에서 버튼을 두 번 눌렀고(15:43:28 정지 중, 15:45:10 20 km/h) 두 번 다 "Yard: nothing to start (nothing to do in the yard (no job)); the autopilot instead"였습니다. 야드 모드의 일은 셋뿐입니다: 작업 + 연결됨 + 목적지 야드 → 주차, 작업 + 미연결 + 트레일러 있음 → 연결, 연결됨 + 차로 밖 + 야드 안 → 나가기(`yard_session.cpp:168-180`). 트랙터만·작업 없음은 어느 것에도 해당하지 않아 후진이 시작되지 않았습니다(만들지 않은 기능).
  - 대신 켜진 자동주행은 차로 밖(11.6 m, 32 m)이라 조향하지 못하고 멈추거나(15:43:32 `autopilot_no_lane`) 운전자가 조향해 끊겼습니다(15:45:27).
- 2026-12-08 S102(연결 꼬리 탐색) 병합(설치는 게임 뒤).
  - 바꾼 것: 연결(트랙터만)에서 꼬리가 성공해도 탐색을 끝내지 않고, 꼬리 비용을 primitive와 같은 가중치로 세어 가장 싼 목표를 들고 더 찾습니다(open 최소 f가 그 비용에 닿거나, 확장 수가 첫 목표까지의 3배(최소 5,000)를 넘거나, 1 s 더 지나면 멈춤). 후진 중 방향 변화 합을 180°로 제한(5 m 넘게 전진하면 0으로). 주차(트레일러 연결 상태)는 예전 규칙 그대로. 연결 끝 허용치 8°/0.3 m는 하지 않음(고리에 효과 없음, maneuver 허용치도 같이 바꿔야 함).
  - C++ 전후: T1(han_expo 시작) 81.8 m·후진 58.8 m·293° → 77.9 m·후진 6.9 m·193°(0.3 s), T2(평행 12 m 앞 12 m 옆) 후진만 55.6 m·389° → 전진 3 m + 후진 21.2 m·154°, T3(Rotterdam) 36.7 m·188° → 후진 하나 34.3 m·29°. 시작점 66개: 평균 후진 43.8 → 27.8 m, 270° 초과 18 → 5, 최대 후진 회전 389 → 180°. 끝 위치는 5륜–킹핀 0.02–0.13 m, 2.7° 이하.
  - research/yard_parking 실제 야드 연결 28건(닫힌 고리 시뮬레이션): 성공 28/28 그대로, 평균 후진 52.7 → 17.8 m, 최대 후진 회전 349 → 180°, 평균 주행 84.5 → 66.6 s. 예전 규칙에서는 거의 모두 300° 안팎 고리였습니다(사용자 말 재현).
  - 주의: 가장 느린 첫 계획 210 → 780 ms. 옆으로 40 m 떨어져 트레일러와 평행한 시작점 3개는 3 s를 넘겨 coarse 단계로 가 3.4–4.4 s(전에는 10 ms 정도), 전환 2회 계획. Couple의 `w_reverse` 2.0이면 1.3 s 이하로 줄지만 보통 계획이 약 0.5 s로 늘어 넣지 않았습니다(선택지).
  - 시험: 새 `tests/yard_couple_test.cpp`(T1–T5, 성질 시험; 수정 전 코드에서 T1·성질 시험 실패 확인), portable 18/19(`ot_game_events`는 작업 트리에 git 밖 SDK 헤더 없음), ros2 ctest 10/10.
- 2026-12-08 16:19 설치(게임·런처 꺼짐, 사용자 확인): `colcon build --merge-install --packages-select ets2_autonomy`로 S97–S102를 `ros2/install`에 넣었습니다(behavior.xml 포함). 설치한 빌드의 ctest 10/10 통과. 다음 런처 실행부터 적용, `zone_detour`도 그때 켜집니다.
- 2026-12-08 게임이 꺼진 동안 시작: 2a GPU 학습 40 epoch(`apps/learn/runs/bev/agents/k6`, 로그 `k6-chain.log`), S97·S100 시뮬레이터 전후 비교(`apps/sim/out/s97`, `s100`), S103(루트 끝에서 회사 야드로 자동 진입, 작업 없이 빈 칸 주차, 라이다 근거리 격자를 야드 격자에) 꾸러미. 꾸러미 A 측정은 이것들이 끝난 뒤 따로 돌립니다(경합).
- 2026-12-08 S103(루트 끝에서 회사 야드로 넘겨받기, 작업 없는 빈 칸 주차, 라이다 근거리 격자를 야드 계획에) 병합 `53180a2`, `dc3af52`. 사용자 요청(루트가 끝나면 멈추는 것 대신 알아서 이어 가기)의 회사 야드 807곳 부분입니다. 목록에 없는 곳(주유소, 휴게소)은 의미 BEV(1a/1b) 뒤입니다.
  - 빈 칸 주차(`YardTask::FreePark`): 작업 없이 알려진 야드 안에 서 있으면 제안합니다(트랙터만이든 트레일러를 달았든; 연결 상태로 도착 전에는 기존 나가기가 먼저). Unload 칸을 거리 + 25 m × 난이도 단계로 정렬하고, 서 있는 GT 차량 상자나 라이다 셀 2개 이상이 든 칸은 건너뜁니다. 빈 칸 앞쪽 3개를 차례로 계획해 처음 성공한 것을 씁니다. 트랙터만이면 뒤끝을 칸 점에 맞춥니다(연결 동작 없음). 방금 작업이 끝난 야드에서는 다른 곳에 다녀오기 전까지 제안하지 않습니다.
  - 넘겨받기(`yard_handover`, 기본 켬): autopilot이 `destination_arrived`로 서면 1 km/h 미만, 알려진 야드 안, 세션에 준비된 일(연결, 칸 선택 뒤 주차, 빈 칸 주차)이 있을 때 버튼 없이 시작합니다. 아니면 5 s 안에 "Yard: no hand-over (이유)"를 남기고 버튼에 맡깁니다. 작업 없는 도착은 작업이 생기거나 야드 밖으로 나갈 때까지 유지합니다.
  - 라이다: drive_speed가 autopilot + 야드 목록이면 `/ets2/perception/occupancy_near`를 구독(구독이 곧 근거리 격자 계산 요구; `zone_detour`가 켜져 있으면 원래 구독하던 것). 최근 1 s 안의 격자만 계획 시점에 막힌 칸으로 넣고, 목표 칸·연결할 트레일러·자기 트레일러 안의 셀은 뺍니다.
  - 시험: yard_session_test 손 야드(0번 칸 주차된 차, 1번 칸 라이다 셀 3개, 4번 칸 셀 1개 → "spot 4 hard (35.5 m)"), 15:43:28 Erfurt 녹화 자세 → free_park, 실제 계획기로 spot 3 easy(18.2 m) 29.5 m·전환 1회·뒤끝 0.04 m, 닫힌 고리 12/12(새 트랙터만 빈 칸 주차 99 s, 0.04 m·0.2°). ros2 ctest 10/10(-j8에서 FramePacerTest 시간 초과 3개는 단독·-j4에서 통과).
  - 추정 △: 게임 안 동작, 실제 기록으로 본 넘겨받기(15:37은 driver_brake로 끝나 destination_arrived 없음), 칸 판정 셀 2개·칸 폭 1.275 m.
  - 게임에서 해 볼 것: 런처 "야드 자동" 켬, 센서(라이다) 켬, 작업 없이 트랙터만으로 야드 파일이 있는 회사(예: euroacres Erfurt)에 GPS 목적지 → autopilot으로 루트 끝까지 → "Yard: arrived without a job in a known yard", "Yard: hand-over at the route's end: the free_park starts", "Yard free park … chosen".
- 2026-12-08 S103 포함 재설치(`ros2/install`, ctest 10/10). 꾸러미 B 병합(자세한 내용 [47](47_gpu_resident_pipeline.md) 진행 기록).

## 남은 일

| 종류 | 항목 | 비고 |
| --- | --- | --- |
| 게임에서 확인 | S84 이후 차로 유지(LCC) 거동: 틱 간격이 15/31 ms 두 갈래에서 17–25 ms로 바뀌고 상태 나이가 줄었음 | 이상하면 S84(`72637ae`)만 되돌릴 수 있음 |
| 게임에서 확인 | 릴레이 로그의 `encode_wait`·`send_wait` 실제 값, 번들 읽기 단계 CPU(깨어남 초당 약 400회) | S82 |
| 게임에서 확인 | 게임 프로세스가 타이머 해상도를 올리는지. 아니면 core의 2 ms 송출 루프가 15.6 ms 단위로 돎 | `ot/`는 다른 세션 구역 |
| 빌드 | ~~`planner_node.cpp`의 rclcpp 배선을 S85처럼 따로 빼기~~ ✔ S87. `gt_drive_node.cpp`의 세션·야드 람다 ✔ S88 | |
| 빌드 | 헤더에 인라인으로 남은 야드(`YardSession`, `yard_detail::Search::run`, `YardLibrary::load`)·`junction_turn::Turns`·`ZonePlanner::plan`·`StartSequence::update`를 `core_sources.cmake`의 `.cpp`로 | 시험과 시뮬레이터도 빨라짐 |
| 빌드 | 시험 타깃에 nlohmann·gtest·BT 미리 컴파일한 헤더: 깨끗한 빌드 CPU 약 60 s | 벽시계 효과는 작음 |
| 학습 | ~~`torch.compile`~~ ✔ 학습 1.5–1.75배(아래 진행 기록) | 끝남 |
| 도구 | `ros2 bag play`·`rosbag2_py`가 2026-12-07 21:35 녹화를 열다 access violation(`bag info`는 됨) | 원인 모름 |
| 실행 | planner의 옆 차로 파일 읽기(`planner_node.cpp`)도 수정 시각을 보지 않음; `drive_hold`의 대기 루프 | 작음 |
| 디스크 | `apps/learn/.venv`를 `.venv-cuda`로 합치기(`mcap` 등 옮기고 안내 고치기) | |
| 다른 세션 | `ot/build.cmd`의 `--parallel 2`, RelWithDebInfo `/Zi`·`/INCREMENTAL`(pdb 157 MB, ilk 43 MB) | 제안만 |

## 2차: 학습 방향·구조 부채 검토 (2026-12-08)

사용자가 다른 세션의 검토를 붙여 넣었습니다(세계 모델 방향 1건, 구조 부채 6건). 각 주장을 코드와 기록에 대 보았습니다.

| 항목 | 주장 | 확인 | 판정 |
| --- | --- | --- | --- |
| 학습 ① | S65는 데이터 부족이 아니라 문제 설정이 맞지 않음 | `runs/bev/wm/a_cv/eval/report.md` 수치(0.5 s IoU 0.884 대 등속 0.933, 2 s 길목 놓침 69.3 % 대 `line` 57.4 %, 6 s 97.0 %)와 epoch 5 뒤 검증 손실 상승은 그대로 맞음. 모델의 0.5 s가 격자 칸 이동 사전 분포와 같고 물체 단위 등속에 진다는 것도 기록과 같음 | 맞음. "벡터 궤적 모델과 40배 효율 차이"는 자차 궤적과 모든 물체의 점유를 비교한 것이라 같은 일의 비교가 아님 |
| 학습 ② | 사용자가 막힌 것(지도에 없는 장애물)과 S65가 푼 것(GT에서 6 s 뒤 차량 점유)이 다름 | 2026-12-07 넷째 주행의 사용자 말(docs/35)과 S65 과제를 대 보면 맞음. 다만 G4(2026-12-07)가 이미 저속 구역은 라이다 점유(S68 정지, S70 국소 경로), 카메라는 3단계로 정해 둠 | 맞음. 새로운 것은 "픽셀 미래 예측을 접고 현재 정적 인지로", "구역 고해상도 점유", "닫힌 고리 평가 먼저" |
| 학습 ③ | `apps/learn`에 A(C2 이산 정책)·B(`traj/`)·C(`bev/`) 세 갈래가 연결 없이 있음 | 맞음 | 맞음 |
| 구조 ① | `gt_drive_node`가 제어 + 교차로 회전 + 야드 + 구역 우회 플래너를 다 가진 노드 | 2,329줄, `main`의 `[&]` 람다들, `junction_turn`·`YardSession`·`ZonePlanner`가 이 프로세스 안. 야드·구역 플래너는 이미 C5 궤적을 내고, 도로(`LanePath`)와 광폭 회전(`junction_path`)은 각자 형식 | 맞음(경로 형식은 절반: 야드·구역은 C5) |
| 구조 ② | 차량 치수 정본이 깨짐 | `hud_node.cpp:195`가 킹핀을 기준점 0.5 m **앞**에 둠. `rig_model.hpp`는 오륜이 기준점 0.48–0.51 m **뒤**라서, HUD 트레일러 상자가 약 1 m 앞으로 그려짐. HUD 트레일러는 13.6 m·앞 1.6 m, 정본은 13.84 m·앞 1.73 m. `junction_path.hpp:70-80`이 `RigModel` 값을 숫자로 베껴 둠. `bev/grid.py`의 트레일러 앞 1.489 m·트랙터 뒤 2.29 m는 정본(1.73, 2.0)과 다름. `bag_scene.py`의 12.111 m는 정본 5.066 + 7.045와 같고, `junction_turn.hpp`의 4.66은 4.658의 반올림 | 대체로 맞음(HUD는 표시만 틀림, 12.111은 주장이 틀림) |
| 구조 ②' | 폴리라인 투영과 회전 상자가 여러 벌 | 투영: `LanePath::project`, `zone_planner.hpp:78`, `junction_path.hpp:431`, `trajectory.hpp:176`, Python. 상자: `perception::Box`, `junction_yield.hpp:463` `Box`, `YardBox` | 맞음 |
| 구조 ③ | 야드·구역 플래너가 Hybrid A*를 따로 구현, 로컬 지도가 0.5 m 격자를 0.25 m로 쪼갬 | 탐색 반복문은 두 벌(`yard_planner.hpp:468`, `zone_planner.hpp:303`)이지만 충돌 판정·휴리스틱·차체는 `yard_detail`을 같이 씀. `LocalObstacleMap`은 0.5 m 칸을 0.25 m 점으로 나눠 넣음. S70이 이미 "0.5 m에서는 4.0 m 부스가 2.9 m로 보여 못 지나감"을 찾음(docs/35) | 절반 맞음(탐색만 두 벌) / 맞음 |
| 구조 ④ | C++ 예측기를 Python으로 손으로 옮김 | `bev/occupancy.py`의 `LineSettings`가 `predict.hpp` 기본값을 베낌. docs/44 표 아래에 이미 "C++로 옮기고 Python이 그것을 부름" 계획이 있음 | 맞음 |
| 구조 ⑤ | 지도 입력이 파일 감시에 기댐 | `gt_drive_node`(`lane_source.hpp`, `junction_turn.hpp`, `speed_limit_preview.hpp`), `planner_node`(수정 시각 안 봄), `hud_node`, `occupancy_node`가 각자 파일을 읽음. `map_files_node`는 내용 전체를 래치 토픽 `/ets2/map/*`로 냄(녹화용). `apps/replay`는 provider를 다시 돌려 파일을 만듦 | 맞음 |
| 구조 ⑥ | 헤더에만 있는 큰 파일 5,000줄 이상 | `yard_session.hpp` 1,319, `junction_turn.hpp` 971, `yard_planner.hpp` 804, `control/maneuver.hpp`, `zone_planner.hpp` 510, `yard_map.hpp` 365, `control/yard_follow.hpp`. `planner_node.cpp`의 ROS 배선도 그대로 | 맞음 |

**꾸러미**

| 꾸러미 | 내용 | 상태 |
| --- | --- | --- |
| S86 | 차량 치수 한 곳: HUD 트럭·트레일러를 `RigModel`로(킹핀 위치 고침), `junction_path`의 `Vehicle`을 `RigModel`에서 만들기, 다른 복사본 목록. Python 상수는 근거만 조사(바꾸면 C10 격자와 캐시가 바뀜) | ✔ `1c3e298`(위 진행 기록). 교차로 운동학·트레일러 앞 1.73은 결정 남음 |
| S87 | 빌드 2차: `planner_node.cpp`의 rclcpp 배선을 따로, 헤더에 인라인으로 남은 야드·`junction_turn`·구역 플래너 등을 `core_sources.cmake`의 `.cpp`로 | ✔ `fa7a275`·`8c10104`(아래 진행 기록), 설치함 |
| S88 | `gt_drive_node` `main`의 주행 세션·야드 람다를 상태 구조체로(동작 같음, S84 하네스·배선 비교) | ✔ 작업 트리 브랜치(아래 진행 기록). 세션·야드 모두 옮김, 녹화 재생 비교 도구 `tools/drive_replay.py` |
| S89 | 지도 입력을 `/ets2/map/*` 토픽으로 통일(재생이 녹화만으로 되게). 먼저 지금 파일 읽기와 토픽 경로의 지연을 잼 | 후보(S86·S87과 같은 파일을 고침) |
| S90 | 저속 구역 점유를 고해상도(0.2 m 안팎, 좁은 범위)로, `LocalObstacleMap`이 그 칸 크기를 그대로 받기(docs/46 Stage 0) | 코드·합성 장면 ✔ `1c5f90b`(아래 진행 기록, docs/46). 톨게이트 라이다 녹화 없음, 게임 확인 남음 |
| S91 | 시뮬레이터 닫힌 고리 평가: 학습 궤적 망이 `sim_city`에서 몰고 규칙 교사와 비교(docs/46 2b) | ✔ 하네스·점검(`dfc068a`, `e28d5cc`); 첫 망 완주 0/36 대 교사 34/36(분포 이동, docs/46) |
| S92 | S86이 남긴 결정 둘: 교차로 경로 운동학을 측정 모델(`RigModel{}`)로 바꿀지 51곳 교차로 계획을 오프라인 비교, 트레일러 앞 길이(1.73 대 1.489 m)를 게임 파일의 모델 앞 끝으로 재서 정본 고치기 | ✔ 교차로 경로를 측정 모델로(녹화 저속 회전 27/30에서 더 맞음), 트레일러 앞 1.588 m(게임 충돌 상자). 아래 진행 기록 |
| S93 | S91에서 학습 궤적 망이 경로를 벗어난 것(완주 0/36) 고치기: 먼저 입력·좌표 버그가 아닌지 확인, 그다음 시뮬레이터에서 망이 몬 상태에 교사 라벨(DAgger)이나 흔든 교사 시연으로 자료를 더해 다시 학습, 시드 8·9 닫힌 고리 비교(docs/46 2b) | ✔ 1회차: 레버 입력 고침, 이탈은 분포 이동, DAgger 자료 115k로 `r1-100k` 완주 7/36(S91 망 0/36, 교사 34/36; docs/46) |
| S94 | DAgger 2회차: `r1-100k`가 짧게(0.5–3 s, 벗어나면 바로 넘김) 몬 상태의 교사 라벨, 넘겨받은 직후 표본 가중치, 세로 방향(적색·목적지·앞차) 표본 세기, `r2-100k` 시드 8·9 비교 | ✔ 목적지 표본 구멍 고침(목적지 지남 5 → 0), 159k로 `r2-100k` 완주 8/36·가중치 없는 판 9/36, 충돌 21·17은 거의 다 앞차 추돌(docs/46). 3회차: 앞차 다가가는 상태 모으기 |
| S95 | 게임 전 녹화·시험 준비(사용자 요청): 카메라 미리보기 JPEG를 jpegli로, 미리보기 정차 감속(`preview_still_hz`), 런처 `zone_detour` 스위치 | 감속·스위치 ✔ `eadbf7d`, 설치함. jpegli는 사용자 결정으로 접음(2026-12-08, 미리보기는 WIC 0.8 그대로) |
| 학습 | 픽셀 미래 점유를 접고 지금 시점 정적 BEV와 벡터·토큰 동역학으로 나눔 | ✔ 사용자 결정 2026-12-08, [46](46_learning_direction_v2.md) |

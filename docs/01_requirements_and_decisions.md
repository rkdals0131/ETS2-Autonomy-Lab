# 요구사항과 결정

2026-10-12 기준, 2026-11-22에 G2·G3과 게임 버전을 고침, 2026-11-30에 G4·S4를 더함. 이전 판은 [legacy/01](legacy/01_requirements_and_decisions.md)입니다.

## 목표

ETS2 안에서 트럭이 **게임 ground truth 없이** 센서만으로 고속도로를 스스로 달리면 끝입니다. 실차 적용·제품화는 없습니다. "실차 스택"이라는 표현은 실차에서 쓰는 종류의 코드(인지·위치 추정·계획·제어가 GT를 소비하지 않음)를 뜻하며, 실차 이식성을 뜻하지 않습니다.

Phase 1 범위는 운전자 감독 아래 고속도로 ACC·차로 유지·사각지대 감시입니다. 램프·톨게이트는 운전자가 담당합니다. 운전 중 유일한 추가 화면 요소는 메인 시점의 도로 위에 반투명하게 그리는 계획 궤적입니다.

## 결정

| ID | 항목 | 결정 | 이유 |
| --- | --- | --- | --- |
| G1 | 목표 | 게임 내 자율주행만. 실차·창업 없음 | 사용자 확인 2026-10-12 |
| G2 | GT 사용 | 목표 스택의 입력은 `/sensing/*`와 `/ets2/camera|lidar|imu|wheels|gnss`이고, `/ets2/ground_truth/*`·`world→base_link`(GT)는 평가 기준이다. 지금 단계의 스택은 GT를 입력으로 쓰며(G3), 입력을 인지 결과로 하나씩 바꾼다 | 목표 G1 |
| G3 | 개발 순서 | GT 기반 제어(ACC·LCC)와 판단 계층(행동 트리·차선 변경 상태기계)을 먼저 만들고, 인지로 단계적으로 옮긴다. 2026-11-22 현재 `ets2_autonomy`의 노드는 모두 `/ets2/ground_truth/*`를 받고 `/sensing/*`를 구독하는 노드는 없다. `ets2_sensor_degradation`은 빌드·시험되지만 실행·소비되지 않는다 | 사용자 결정 2026-10-20(제어·판단 먼저), 2026-10-22(판단 계층 계획). 판단 계층은 세계 모델(`planning/world.hpp`)만 보므로 그 구조체를 채우는 쪽만 바꾸면 된다([32](32_behavior_planner.md)) |
| G4 | 판단 계층의 방향 | 인지로 옮기는 일(G2)은 PC를 바꾸고 게임의 DX12 렌더러가 고쳐진 뒤로 미룬다. 그때까지 스택은 게임 메모리에서 읽은 GT를 입력으로 쓰고, 판단 계층을 학습형 플래너로 바꾼다. 센서와 다중 카메라는 그대로 두되 주행 로직의 입력으로 쓰지 않는다. 구성은 [33](33_learned_planner_research.md)의 추천안이다: 학습 정책은 이산 전술 판단만 내고 기존 ACC·LCC가 실행하며, 자체 시뮬레이터에서 학습하고, 고속도로부터 한다. 판단 계층에 필요한 게임 내부 상태는 [34](34_game_traffic_state.md)의 방법으로 읽고, 남은 작업의 순서는 [35](35_remaining_work_plan.md)에 있다 | 사용자 결정 2026-11-30 |
| P1 | 실행 환경 | **Windows 네이티브 ROS 2 Jazzy(RoboStack/pixi)**. ✔ 2026-10-12 P1로 이전 실행 환경 코드 삭제 | Ubuntu가 필요했던 이유(Autoware 패키지 그대로 의존, 실차 이식)가 G1으로 사라짐. [포팅 계획](20_windows_native_port_plan.md) |
| P2 | ROS 범위 | 메시지 버스·rosbag2·Foxglove·Python 인지와의 경계만. 알고리즘은 rclcpp 비의존 라이브러리 + 얇은 노드 래퍼 | 기록·재생·시각화를 다시 만들지 않기 위해 ROS를 남기고, 그 밖의 결합은 피함 |
| P3 | Autoware | 메시지 패키지는 선택(win-64 바이너리 있음). 알고리즘 패키지 의존 없음. 필요하면 알고리즘 소스를 복사해 라이브러리로 감쌈 | ✔ 알고리즘 패키지(예: autoware_simple_pure_pursuit)는 win-64 빌드가 없음 |
| P4 | 릴레이 | Windows 릴레이가 단일 ROS 노드(`ets2_relay`)가 됨. TCP 전송·세션 pairing·wire_version 삭제(✔ 2026-10-12) | 같은 프로세스에서 CDR을 바로 publish. ✔ 릴레이는 이미 XCDRv1 바이트를 만듦 |
| P5 | 프로세스 경계 | 자율주행 스택은 릴레이와 **별도 프로세스**. 게임 공유메모리 소비자는 릴레이 하나. SDK 상태 링 `OT_State`는 이름 있는 mutex `Local\OT_State_Reader`로 reader를 하나만 허용하며, 릴레이(`bridge/windows/state_source.cpp`)와 Python `StateReader`(`ot/py/otpy/client.py`)가 이를 잡고 이미 잡혀 있으면 시작을 거절함 | 릴레이가 lease·GPU를 소유하므로 알고리즘 크래시와 수집 복구를 분리. ✔ 번들 reader mutex는 단일 소유. `OT_State`는 읽으면 칸을 가져가는 링이라 reader가 둘이면 서로 프레임을 빼앗음 |
| P6 | HUD | 스택은 궤적을 `base_link`+센서 stamp로 내고, **릴레이**가 자기 SDK 자세 이력으로 `world`로 바꿔 공유메모리 블록으로 core에 넘긴다. core는 world 폴리라인을 그 프레임의 렌더 카메라로 투영해 톤매핑 결과(`main0/composition_out`)에 블릿 직전 데칼로 그린다. 가림은 외부 pass 깊이 범위 비교로. pipe는 enable/disable만 | 스택은 궤적을 `base_link`+센서 stamp로만 넘기므로, 지금 단계의 GT 기반 스택(G3)이 인지 입력으로 바뀌어도(G2) 이 계약은 그대로이고, 게임 DLL 변경은 최소화. ✔ 실내는 별도 pass·깊이 [0.9,1.0]이라 범위 비교로 가려짐([20 §0 A4](20_windows_native_port_plan.md#0-2026-10-12-읽기-전용-실측)). ✔ pipe는 단일 인스턴스라 표시 데이터를 안전 명령 채널에 태우지 않음 |
| P7 | 후퇴 경로 | 포팅 P0 스파이크가 실패하면 ROS 없이 공유메모리 + C++ 단일 프로세스 + Foxglove SDK | P0 전에는 아무것도 지우지 않으므로 후퇴 비용 0 |
| S1 | 조향 명령 | 프로필 상대 조향 유지. 바퀴각 명령은 가상 EPS(L2)로 회전 속도 입력에 변환. 절대 조향 비채택 | ✔ `c_relatsteer`는 프로필 전역, 토크 입력·텔레메트리 없음. [legacy/19 D2](legacy/19_real_stack_interface_plan.md) |
| S2 | TF | `world→gt/base_link` 항상, `world→base_link`는 `gt_localization_tf`(기본 true)일 때. 동적 TF는 상태 경로 | 스택 localization이 생기면 false로 전환 |
| S3 | 최우선 | 프로필 파서 보완(W00), 게임 업데이트 대비(W01), armed 안전 시험(W02) | ✔ 현재 프로필(`no_cstm_mod`, `joy.b5`)을 파서가 못 읽어 `profile_supported=false`, arm 거절. ✔ Steam은 `AutoUpdateBehavior 0`이며 exe SHA가 바뀌면 core가 SDK 전용으로 닫히므로 업데이트는 안전 문제가 아니라 **기능 상실** 문제. 대비는 설치본 전체 복사 + SHA 게이트 + (△) beta 브랜치 고정 |
| S4 | 게임 버전과 오프셋 | 게임 밖에서 읽기만 하는 도구(`research/world_probe.py` 등)는 게임 버전·해시가 다르다는 이유로 실행을 거절하지 않는다. 확인한 버전은 힌트로 적어 두고, 다르면 경고를 낸 뒤 패턴 찾기·객체 종류 판별·값 검사로 다시 찾는다. 찾지 못한 항목만 빼고 계속한다. **게임 안 core의 실행 파일 해시 게이트(S3)는 유지한다.** core가 새로 읽는 값도 항목마다 검사해 걸린 항목만 빼지만, 게이트 자체는 그대로다. 게임 업데이트 뒤에는 프로브로 오프셋을 다시 찾아 `ot/schema/<버전>/fields.json`을 고치고 core를 다시 빌드한다 | 사용자 결정 2026-11-30. 게임이 자주 업데이트되고 오프셋은 대부분 다시 찾을 수 있음. core는 게임 프로세스 안에서 후킹과 메모리 패치를 하므로, 주소가 틀린 채 걸리면 게임이 바로 죽음 |
| L1 | 라이선스 | 루트 Apache-2.0, `map_lane_provider`는 GPL-2.0 별도 프로세스 | [legacy/19 D5·D7](legacy/19_real_stack_interface_plan.md) |

## 유지하는 전제

| 항목 | 결정 |
| --- | --- |
| 게임·렌더러 | ETS2 1.62.3.3(2026-11-19 실행 파일), DX11 64-bit. 제3자 dxgi 프록시 snowymoon v2.5.15(2026-11-21)와 함께 실행 |
| 사용자 화면 | FHD 운전석 POV와 기본 미러 유지 |
| Phase 1 영상 | 전방 협각·광각, 좌우 포드 측후방 4뷰 |
| 시간 | 정상 게임 속도, 같은 렌더 상태의 센서 묶음 |
| 인지 | 카메라·라이다, 뷰별 경량 모델과 객체 수준 융합. 추론은 게임과 같은 GPU |
| 원본 RGB-D | 데이터셋·검증 때만 구독, 평상시 축소 인지 영상·JPEG |
| 차량 | 센서 리그 기본은 FH4 4x2(`bridge/configure.py --rig` 기본 `fh4`), Scania S 2016은 `--rig scania-s`, 다른 차량은 프리셋 보정. ACC·LCC의 플랜트 식별과 제어기는 Scania S 2016 6x2 태그리프트(`vehicle.scania.s_2016`) 기준([29](29_reference_truck_dynamics.md), [31](31_plant_parameters.md)) |
| 입력 API | 단일 소유권·200 ms 만료·수동 개입·패닉 해제 |
| 상태 센서 | 영상 수집·연결과 독립적으로 측정 이력 유지. 가상 레이더 비범위 |
| 설정·기록 | `bridge/config/bridge.local.json`, 차량 상태 기록 `bridge/recordings`, 영상·라이다는 지정 폴더. 기록은 Git 제외 |
| 후속 범위 | 시내·주차, BEV/E2E, ATS 이식 |

장비는 Ryzen 7 3700X, RTX 3060 Ti 8 GiB, 메모리 약 23.95 GiB입니다. [성능 실측](18_performance.md)으로 영상 채널과 모델 예산을 정합니다.

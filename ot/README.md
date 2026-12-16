# 게임 플러그인

[설치 순서](../docs/README.md) · [브리지와 입력 계약](../bridge/README.md) · [외부 소스](THIRD_PARTY.md)

상주 `ot_loader.dll`이 SDK와 입력 장치의 수명을 관리한다. `ot_core.dll`이 상태·GT와 렌더 데이터를 생산하고 `ot_ipc.dll`은 호스트에서 쓴다. 이 구성은 싱글플레이 연구용이다. 멀티플레이에서는 제거한다.

core 0.74.0은 [ETS2 1.62.4.2](schema/1.62.4.2/game.json)를 지원한다. 이전 빌드의 CMake 캐시가 남아 있으면 PowerShell에서 `.\ot\build.cmd "-DOT_GAME_VERSION=1.62.4.2"`로 갱신한다. 기존 GT 메시지 형식은 유지한다.

core 0.73.0에서는 카메라 이력을 바꾸던 `proxy_coexistence on`을 제거했다. [진단](../research/snowymoon/sensor_coexistence.md)에는 읽기 전용 `trace`·`dump`와 `status`·`off`를 쓴다.

## 빌드와 설치

1. MSVC x64 Build Tools, SCS SDK(`research/sdk/include`), CMake와 Ninja가 필요하다. [빌드 스크립트](build.cmd)는 `ot/.tools`를 사용한다. 게임은 `ETS2_DIR` 또는 Steam 라이브러리에서 찾는다. 새 게임 버전에서는 [스키마](schema/)와 실제 실행 파일의 대응을 확인한다.
2. 루트에서 `.\ot\build.cmd`를 실행한다. 빌드 산출물은 `ot/dist`다. 소스 버전과 게임에 설치된 파일은 별도로 확인한다.
3. 게임을 정상 종료한 상태에서 기존 파일과 설정을 백업하고 `ot_loader.dll`을 게임의 `bin/win_x64/plugins/`에, `ot_core.dll`과 초기 `ot_config.json`을 그 아래 `ot_runtime/`에 설치한다. 기존 사용자 설정은 보존한다. 입력 장치 등록을 바꾼 경우 게임 재시작이 필요하다.
4. 기본 권한은 꺼져 있다. 내부 접근은 `singleplayer_research`와 `allow_tier1`, 렌더는 `allow_render_probe`, 카메라는 `allow_camera_rig`를 쓴다. 운전 권한과 프로필은 [운전 명령 API](../bridge/README.md#운전-명령-api)를 따른다.

## 실행 중 확인

- 사용자가 DX11로 실행하고 운전석에 들어간 뒤 `.\ot\ot.cmd loader status`와 `.\ot\ot.cmd snapshot`으로 확인한다. `F11`은 내부 읽기·리그·수집을 해제한다.
- 브리지를 먼저 중지한다. 기능 DLL만 교체해야 하면 `.\ot\ot.cmd loader unload`로 `module_state=unloaded`를 확인하고 파일 교체 후 `.\ot\ot.cmd loader load`를 쓴다. `reload`는 파일 교체 없이 다시 초기화한다.
- 기본 미러와 센서 뷰는 슬롯을 공유한다. 게임 미러가 쓰지 않는 슬롯에만 센서를 배치하고, 부족할 때 묶음 단위로 교대한다. 구독 여부와 실제 발행률을 함께 확인한다. 스캔과 녹화 자료는 [시각과 좌표계](../docs/base/04_sensors_and_data.md)를 따른다.

게임 업데이트 후에는 [버전별 자료](../research/README.md)와 [카메라 호환성](../research/snowymoon/README.md)와 [실제 GT의 범위](../docs/game/41_gt_inventory.md)를 확인한다. 이전 버전별 렌더·프로파일링 기록은 `git show 8c7553e:ot/README.md`에 있다.

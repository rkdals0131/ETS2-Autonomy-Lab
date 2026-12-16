# 좌표·시각·센서 데이터

- `base_link`는 구동 후축 중심 아래 명목 지면점으로 +x 전방·+y 좌측·+z 위다. `p_model = base_origin + (-base_y, base_z, -base_x)`. SDK 질량중심 속도는 장착점에서 `ω × r`로 보정한다.
- SDK 프레임마다 `world → gt/base_link`와 `world → base_link`를 발행한다. 자체 위치 추정이 `odom → base_link`를 발행하면 `gt_localization_tf: false`로 후자를 끈다.
- 센서 묶음의 `base_link → cabin`에는 서스펜션과 렌더 보간을 반영한다. 카메라 광학축은 오른쪽·아래·전방, 라이다는 전방·좌측·위 순이다.

## 시각

- 카메라·깊이·라이다·렌더 GT와 TF는 같은 패스의 stamp와 `render_frame_id`를 쓴다. SDK 상태는 별도 관측 시각을 유지한다.
- `/clock`은 pause를 반영한 시뮬레이션 시각입니다. pause 동안 상태 전송은 계속되고 센서 발행은 멈춥니다.
- 네 pass가 다른 Present 구간에 속하면 묶음을 폐기합니다.

## 영상·깊이

RGB8은 GPU 노출·Reinhard·sRGB 변환 결과입니다. 자동 노출 gain은 `/ets2/frame_info/exposure`에 기록합니다. CameraInfo는 실제 projection·viewport에서 계산하며 축소 영상은 보정값도 함께 축소합니다.
깊이는 DSV를 실제 projection과 viewport 깊이 범위로 복원한 광축 거리(m), 32FC1입니다. 유효 깊이가 없는 픽셀은 NaN입니다. 라이다 range는 광축 깊이를 빔 방향 거리로 변환한 값입니다.
GT 차량 박스는 해당 pass 준비 시점의 렌더 모델 자세를 사용합니다. 제출 목록의 차량은 최종 영상에서 다른 물체에 가려질 수 있습니다.

ROS bag은 수신 시각으로 기록하고 `/clock`·TF·센서·frame_info를 함께 보존합니다. 기록에 `--use-sim-time`, 재생에 `--clock`을 넣지 않습니다. 재생 소비자는 `use_sim_time=true`로 설정하고 실시간 브리지는 중지합니다.
런처의 차량 상태 기록은 기본 `bridge/recordings/<run>/bag`에 저장합니다. 영상·라이다 기록은 가용 공간을 확인한 `sensor_recording_root`에 저장합니다. 기록은 Git에서 제외합니다.

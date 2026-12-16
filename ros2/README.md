# ROS 소스

- `ets2_msgs`는 메시지, `ets2_relay`는 [브리지](../bridge/README.md), `ets2_autonomy`는 [주행 판단](../docs/driving/32_behavior_planner.md)과 제어를 담당한다.
- 센서 열화는 `pixi run ros2 launch ets2_sensor_degradation sensor_degradation.launch.py`로 선택 실행한다. 이상 센서 `/ets2`에 잡음·지연·누락을 적용해 `/sensing`으로 발행한다.

## 빌드와 테스트

런처에서 브리지를 중지하고 루트에서 실행한다. [환경 활성화](activate.bat)가 설치 경로·도메인 42·로컬 UDP를 설정하므로 ROS 명령에는 `pixi run` 또는 `pixi shell`을 사용한다.

```powershell
pixi run build
pixi run test
```

버전 규칙: `ets2_msgs`의 메시지를 바꾸면 `ets2_msgs/package.xml` 버전과 `bridge/common/topics.hpp`의 `msgs_version`을 함께 올립니다(`tests/topics_test`가 둘을 대조). 릴레이는 이 레이아웃으로 CDR을 직접 만들므로 `pixi run build`로 릴레이와 메시지 패키지를 함께 빌드합니다. 실행 중인 버전은 `/ets2/sensors/config`의 `core_version`·`msgs_version`에서 확인합니다.

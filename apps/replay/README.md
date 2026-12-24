# 녹화에서 ROS 주행 계획 재생

[실행](../../docs/README.md) · [회귀 결과](../../docs/learning/55_recorded_regression.md) · [폐루프 비교](../sim/README.md)

녹화된 위치와 교통을 고정하고 현재 ROS 설치본의 planner에 같은 관측을 입력한다. 실제 게임의 입력 권한을 잡지 않는다. 별도 ROS 도메인(기본 72)을 사용한다. [빌드](../../ros2/README.md)를 마친 뒤 루트에서 새 출력 폴더를 지정한다.

```powershell
$dest = 'apps/replay/out/turn-recheck'
$dump = [IO.Path]::GetFullPath("$dest/scenes.jsonl.gz").Replace('\','/')
pixi run --frozen python apps/replay/replay.py bridge/recordings/20261213-014145-c8320b7b `
  --from 01:43:16 --to 01:44:12 --recorded-map --occupancy --neural shadow --neural-samples `
  --param "neural_args:=--dump $dump" --priority normal --out $dest --no-report
pixi run --frozen python apps/replay/report.py $dest
```

| 선택 | 바뀌는 것 |
|---|---|
| `--recorded-map` | 시작 직전의 차로·경로 파일을 복원하고 녹화된 순서로 갱신한다. 제공기 자체를 검증할 때는 빼고 `--route` 또는 `--route-at`으로 같은 GPS를 지정한다. |
| `--provider` | 차로를 다시 만드는 경우 [런처용 Release 빌드](../../bridge/map_lane_provider/README.md)를 쓴다. 이전 제공기와 비교할 때는 그 DLL을 직접 지정한다. `--recorded-map`은 제공기를 실행하지 않는다. |
| `--occupancy` / `--perception` | 거리 영상으로 인식을 다시 계산하거나, 당시 인식 출력을 사용한다. |
| `--neural shadow` | 신경망의 응답을 기록한다. `--neural-samples`를 함께 쓰면 후보와 TF를 `foxglove/foxglove_0.mcap`에 모은다. [레이아웃](../../bridge/config/foxglove.json)을 사용한다. |
| `--install` / `--speed-offset` | ROS 설치본과 속도 보정을 명시한다. 현재 설정으로 덮어쓰기 전에 당시 `drive.log`의 보정값을 확인한다. |

계획 응답은 `neural.jsonl`, 덤프는 위 예시의 `scenes.jsonl.gz`다. `t`로 연결하고 `neural.csv`에서 같은 시각 구간을 비교한다. 범위의 시작은 포함하고 종료 시각 이후의 응답은 제외한다. 도착 지연과 실제 풀이 시간을 구분한다. [고정 장면 전진](../learn/mppi/README.md)은 첫 점유만 고정하고 트럭을 움직인다. 두 경우 모두 상대 차량이 반응하는 배송 주행을 대신할 수 없다.

## 하위 제어만 재생

[drive_replay.py](../../tools/drive_replay.py)의 `export`로 직접 만든 신뢰할 수 있는 중간 파일만 `run`에 넘긴다. 실제 위치로 만든 단일 주행선과 녹화 상태를 입력하고, 게임과 분리된 임시 릴레이가 제어 명령을 받는다. 두 결과를 `compare <a.json> <b.json>`으로 비교하면 공통 시각의 조향·가속 요청과 제어 상태를 볼 수 있다.

```powershell
$py = 'apps/learn/.venv-cuda/Scripts/python.exe'
$bag = 'bridge/recordings/20261213-014145-c8320b7b/bag/bag_0.mcap'
$exe = 'ros2/install/lib/ets2_autonomy/drive_speed.exe'
& $py tools/drive_replay.py export $bag "$dest/window.pkl" --start 1300 --seconds 24
pixi run --frozen python tools/drive_replay.py run $exe "$dest/window.pkl" "$dest/control.json"
& $py tools/drive_frame_timing.py export $bag "$dest/intervals.txt"
pixi run --frozen python tools/drive_frame_timing.py run $exe "$dest/intervals.txt" --seconds 30
```

위에서 만든 `$dest`를 쓴다. [타이밍 재생](../../tools/drive_frame_timing.py)은 기록의 프레임 간격만 사용한다. 단순한 속도 모형에 제어 명령을 적용하고 초기 명령 50개를 제외한 간격과 최신 입력의 경과 시간을 잰다.

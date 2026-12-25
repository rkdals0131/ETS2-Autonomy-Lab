# 도시 SIL과 경량 시뮬레이터

## 12월 21일 녹화 기반 개발 주행

[계획 생성기](python/reproduction_plan.py)는 녹화 `20261221-221341-faa6a099`의 경로와 설치된 게임 지도를 사용한다. 게임은 실행하지 않는다. 지도 제공기 Release 빌드, CUDA Python 환경, 기존 개발 지도 `out/maps-s42`의 drive4-rb와 drive2-exit, `out/maps-s57`의 hannover가 필요하다. 저장소 루트에서 새 출력 경로를 사용한다.

```powershell
$py = 'apps/learn/.venv-cuda/Scripts/python.exe'
$env:PYTHONPATH = 'apps/learn;apps/sim/python;tools'
$root = 'apps/sim/out/repro-' + (Get-Date -Format yyyyMMdd-HHmmss-fff)
New-Item -ItemType Directory $root -ErrorAction Stop
& $py apps/sim/python/reproduction_plan.py --prepare --maps "$root/maps" --out "$root/plan.json"
& $py apps/sim/python/city_batch.py run --plan "$root/plan.json" --out "$root/teacher" --summary-only --jobs 2
$v4 = 'apps/learn/runs/onpolicy-90a1fc1/balanced/last.pt'
foreach ($name in 'v3','v4raw','v4hybrid') {
    $mode = if ($name -eq 'v4raw') { 'raw' } else { 'hybrid' }
    $model = if ($name -eq 'v3') { 'apps/learn/runs/v3-stage5/v3/r0_s5/best.pt' } else { $v4 }
    & $py apps/sim/python/vec_eval.py --plan "$root/plan.json" --out "$root/$name" --summary-only --batch-size 16 --threads 6 --mode $mode --model $model
}
```

같은 지도로 새 계획을 만들 때는 기존 maps 경로와 새 출력 파일을 지정하고 `--prepare`를 생략한다. 개발 시드 61221, 자동 추월, ETS2 응답 지연을 사용한다. 배경 교통은 끄고 지정한 차량만 넣는다.

실게임 기록이 있는 경우, V3 실행에 `--compare-inputs <같은 체크포인트의 정책 로그.jsonl.gz>`를 추가하면 패딩을 제외한 채널별 분포가 `inputs.json`에 남는다. `sil_replay.py events <세션 로그 폴더> <여러 episodes.jsonl 경로> --policy <bag 폴더> <정책 로그.jsonl.gz>`로 게임과 SIL 사건을 대조한다. `--policy`를 지정하면 수신 직전 100 ms 이내의 주행 상태별로 전 후보 탈락을 집계하고 상태 유실과 응답 미수신을 구분한다. 장면부터 응답까지 걸린 시간과 대기열을 제외한 처리 시간도 비교한다. `game_fine`은 게임 이벤트에서, `left_strip`은 주행 종료 사유에서 확인한다. 해당 입력이 없는 쪽은 null이다.

V3 Stage 5와 V4 도로 앵커의 `episodes.jsonl`에는 정책 관측 시점의 `speed_samples`도 남는다. `above_cap`은 기존 평가 속도(도로·곡선·정지선 제한, 감속 여유 적용 전), `above_cruise`는 운전자 설정과 접근 감속을 반영한 현재 목표의 초과 표본 수다. `mean_positive_mps`는 전체 관측 수로 나눈 양의 초과량, `peak_mps`는 최대 초과량이며 둘 다 설정 목표를 기준으로 한다. 관측한 도로 제한속도를 초과한 비율은 유효한 제한이 있는 표본만 사용해 `above_posted / posted_samples`로 계산한다.

별도 계획은 `--delayed-merge`로 생성한다. 독일 양쪽 차로에 `--closed-tolls --manual-toll-delay-s 7`을 적용하고 인접 부스의 차단기 너머에 통과 0.5초, 3.5초 뒤 차량을 한 대씩 넣는다. 7초는 실제 개방 시작까지의 6.898초를 근사했다. 두 차량의 주입 시각과 결제 횟수는 `episodes.jsonl`에서 확인한다. [녹화와 SIL 차이](../../docs/sim_to_real_20261221.md)에 사건·입력 분포 비교 방법을 기록했다.

같은 지연과 합류를 녹화 위치에서 시작하려면 `reproduction_plan.py --maps <기존 개발 지도> --recorded-approach --out <새 파일>`을 사용한다. 12월 21일 독일 부스 접근 중 SDK 프레임 142964, 143265, 143350, 143405, 143467의 위치와 방향을 시각으로 결합하고 속도·제한속도·적용 조향·기어를 프레임별로 읽는다. 기록 당시 태그축을 내린 단독 트랙터와 +9% 설정을 사용한다. 각 주행은 그 지점에서 새로 제어를 시작한다. 이전 제어 이력과 차로 파일의 교체 시각은 재생하지 않는다. 이 시험은 기본 29개 조건과 별도로 비교한다.

`--recorded-corner`는 같은 녹화의 22:15:10.142, SDK 프레임 82534에서 회전 출구 8초만 재현한다. 트랙터와 트레일러의 방향을 같은 SDK 시각으로 결합하고 기록된 화물과 기본 차체 질량으로 25,755.5 kg을 설정한다. 측정한 굴절각 −21.50°에서 이미 트레일러 왼쪽 앞 모서리가 도로 경계를 넘는다. 최초 관측부터 5 cm 이탈을 집계한다. 이때의 이탈과 주행 중 추가 이탈을 구분한다.

`reproduction_plan.py --recorded-latency`는 12월 21일의 첫 `stale` 직전부터 정책 작업자의 처리 시간만 읽어 각 주행에 같은 순서로 적용한다. 이 계획은 외부 정책을 쓰는 `vec_eval.py` 등에서 실행한다. 규칙 교사와 기본 48 ms 비교에는 위의 기본 계획을 쓴다. 녹화의 위치·결정·점수는 지연 입력에 넣지 않는다. 시뮬레이터가 가상 시간으로 대기열을 계산하므로 기록에서 이미 기다린 시간을 별도로 더하지 않는다. 녹화의 부하를 다른 도로에서도 반복하는 시험이다.

- 독일 `4cd14de44866b317` 2차로, 프랑스 `53b3632b2d10001` 3차로와 `4df141890370001` 2차로에서 실제 진입 차로마다 빈 도로, 대기열, 통과 후 합류를 비교한다. 번호는 왼쪽 0부터 시작한다. 대기열은 부스 접근 45 m에서 정지한 차량을 넣는다. 합류 차량은 통과 0.5초 뒤 인접 부스에서 출발한다.
- 기본 차단기는 열려 있다. `--closed-tolls`에서는 수동 결제 후 4초, 자동 부스 정지 후 1초를 가정한다. 앞차가 빠져나가면 다시 닫힌다. 접촉 판정은 지도 기반 근사 형상이다. 통과 후 30초 이내 비상 제동 진입을 세며, 앞차나 정지 제약이 없는 경우도 따로 센다.
- 녹화의 회전 `279696e4ae4d0051`과 회전교차로, 합류, 고속도로에서 빈 도로와 교통을 비교한다. 뒤 세 구간은 각각 45초 관찰한다. 잘라낸 경로이므로 GPS 완주율 대신 부스 통과와 구간 동작을 확인한다.
- 각 출력의 `episodes.jsonl`에서 자유주행 효율은 제약 없는 구간의 주행 거리 합을 목표 거리 합으로 나눈다. 저속 비율은 해당 시간 중 목표 속도 절반 미만인 비율이다. 코너 멈칫은 5 km/h 미만 구간을 센다.

[지도 제공기](../../bridge/map_lane_provider/README.md)와 [정책 환경](../learn/README.md)을 준비하고 루트에서 `pixi run test-city`로 빌드·시험한다.

- `sim_city.exe`는 게임 없이 지도·교통·차량을 모사한다. 외부 정책은 [직접 제어](../../docs/requirements.md#req-ets-trajectory)만 사용한다.
- 개발 주행과 학습 분기는 `sim_city`와 `city_vec`에서 실행한다. 합성 도로의 정적 코어는 도시 주행과 `sim_baseline`, `sim_test`가 공유한다.
- `mppi_world.dll`은 [MPPI의 장면 준비](../learn/mppi/README.md)를 수행한다. 시뮬레이터 바이너리와 Python의 장면·정책 버전을 맞춘다.

## 개발 경로 검사

루트에서 `python apps/sim/python/map_sanity.py --plan 계획.json` 또는 `python apps/sim/python/map_sanity.py 도시.strip.json --lane 0`을 실행한다. 한 편당 JSON 한 줄을 출력한다. 잘못된 참조·기하, 시작 자세나 정지선 침범, 금지 차로 없이 경로를 따라 끝점 10 m 안까지 갈 수 없는 경우 종료 코드가 1이다. 분기 수집에서도 이 경로를 제외한다. 기존 평가 분모는 유지한다.

`spawn_exit`는 시작 속도에서 필요한 차로마다 3초씩 점등할 거리보다 출발 차로의 남은 길이가 짧음을 뜻한다. 끊긴 지선, 폭·방향 변화, 교차로 여유 폭 소멸, 회전 반경과 13.6 m 트레일러의 안쪽 쏠림은 검토용 경고다. 검사 통과만으로 차체 통과나 GPS 완주가 보장되지는 않는다.

## Windows V3·V4 배치 주행

Windows x64와 AVX2, 저장소의 .NET 10 SDK와 PyTorch CUDA 환경에서 `pixi run test-city`로 `city_vec.dll`을 빌드한다.
루트에서 `apps/learn/.venv-cuda/Scripts/python.exe -E apps/sim/python/vec_eval.py --plan apps/sim/scenarios/stage5_demo.json --out apps/sim/out/vec-demo --ets2-parity --model apps/learn/runs/v3-stage5/v3/r0_s5/best.pt --mode hybrid --batch-size 16`을 실행한다.
개발용 직접 제어 계획의 `policy`는 양쪽 모두 `v3`이고 실제 구조는 체크포인트로 식별한다. `--model`과 `--mode`를 생략하면 계획의 가중치와 RAW·Hybrid 설정을 유지한다. 배치 크기는 1, 4, 8, 16, 32 중 고른다.
새 폴더에 주행별 `metrics.json`, 정책 기록과 기존 GPS 요약, 배치 비용 `profile.json`을 남긴다. 반복 시험은 `--summary-only`로 에피소드 요약과 워크벤치 이력을 보관한다.
장면 덤프와 `--v3-audit`는 추가 비용이 든다. `CityVec.snapshot_copy`는 현재 상태를 공유하고 첫 쓰기 전에 분리한다. 분기 직후 `step_until_policy(slots=[...])`로 지정한 슬롯만 전진시킬 수 있다. [Stage 5 분기 수집기](../learn/traj/v3_stage5_branches.py)는 원주행을 한 번만 진행하며 각 분기점에서 후보 두 개를 함께 실행한다.

[분기 수집](../learn/traj/v3_stage5_branches.py)의 `drive`와 `complete`는 `--batch-size 16`이 기본이다. 원주행을 시각순으로 재생하고 후보를 복제한 뒤 첫 8초는 해당 후보, 이후 30초는 V3로 주행한다. 짧게 끝난 분기와 마지막 묶음은 실제 요청만 제출한다. 학습 자료를 만들 때는 후보 전체를 저장하는 `dump`를 켠다.

## 도시 주행의 차량과 가상 시간

<details>
<summary>sim_city 실행 인자</summary>

~~~text
  sim_city --graph <C1 lane graph> [--junctions <provider --dump-junction JSON>] [--signals <plans>]
           --provider <map_lane_provider.dll> --game <game folder> [--dotnet <dotnet.exe>]
           --out <folder> [--seconds 900] [--seed 1] [--start x,y,heading_deg] [--goal x,y]
           [--start-base x,y,yaw_deg,steering_applied[,hitch_deg]] [--start-limit-kmh km/h] [--speed-offset-percent 10]
           [--start-speed 30] [--start-offset-m 0] [--set-speed 60] [--density 10] [--spawn-route 420] [--spawn-branch 180] [--no-traffic]
           [--closed-tolls [--manual-toll-delay-s 4]]
           [--no-samples] [--no-goal] [--ai-speed 50|map] [--ai-style normal|yielding|assertive|mixed]
           [--recorded-traffic <python/bag_replay.py's traffic.json> (with --no-traffic: the recorded vehicles and speed limits)]
           [--traffic-window entry_m,exit_m] [--virtual-lead-range 0 (> 0: also drop the virtual leads beyond it)]
           [--planner-debug] [--complete-prefabs (the dump's curves the strip left out, e.g. a roundabout's exits)]
           [--rig solo|solo-lowered|single|single-lowered] [--mass-kg kg] [--start-gear SDK] [--actuation-delay-ms 0] [--policy-latency-ms 0]
           [--policy-service-us <JSON array of measured worker times>]
           [--lateral drive|snap (drive_speed's lateral chain on the measured plant, the default; snap: the drive
            axle on the lane)] [--junction-paths (drive_speed's wide turns)] [--overtake confirm|auto]
           [--lane-departure-s 1] [--max-standing-s 0 (> 0 ends the episode standing that long)] [--sample-every 0.5] [--future-step 0.1] [--future-s 8] [--past-step 0.5] [--past-s 1]
           [--route-ahead 120] [--lane-radius 80] [--object-radius 80]
            --traj-policy 사용 시 관측 범위의 기본값은 planning/neural_scene.hpp의 policy_settings를 따른다.
           [--map-name <name> (samples.meta.json; default the graph file's stem)] [--commit <sha> (default git rev-parse HEAD)]
           [--commit-dirty 0|1 (with --commit: the tree had changes to tracked files)]
           [--provider-pipe <name> (a resident provider, map_lane_provider --follow --snapshot - --serve <name>, in place of a child)]
           [--inject "<spec>" (repeatable: an AI vehicle put on the lanes at a set time, city_traffic.hpp Injection:
            lane=<C1 id>;back=<m>|s=<m> or pos=<x>,<y>[,<heading_deg>]; at=<s> or near=<x>,<y>,<m>; delay=<s>; speed=<km/h>;
            kind=car|van|bus; length=<m>; stand=1; name=<text>; it may drive no_vehicles roads)]
           [--turn-conflicts (drive_speed's turn_conflicts)]
           [--turn-predictor velocity|line|intent (drive_speed's turn_predictor; default L3's)]
           [--make-room (reverse along the driven path when the AI waits in front at a turn)]
           [--ai-ego-timing game|s47 (the AI times the truck for right of way as game 1.62.3.3 times the player;
            s47: as an AI vehicle)] [--ai-ego-far-m 5] [--ai-ego-accel 0.7] [--ai-ego-margin-s 2] [--ai-move-aside 1 (0: no move
            aside for an oncoming truck)] [--ai-stop-short 1 (an AI hold stops short of the truck's path ahead; 0 at
            its stop line)] [--ai-ego-force 1 (0: an AI waiting for the truck never gives up, as the game)]
           [--ai-merge-headway-s 3] [--ai-ego-path-m 60] [--ai-short-decel 3] [--ai-short-clear 0.5] [--ai-short-parallel-deg 25] [--ai-short-pass 0] (city_traffic.hpp TrafficParams, README "AI 규칙" 9 and 10)
           [--traj-policy "<command line>"] [--direct-control]
           [--ets2-parity] [--no-driver-taps] (직접 제어의 명령 경로는 CityConfig::direct_control 참조)
~~~

</details>


[전진 플랜트의 반영 범위](../../docs/vehicle/31_plant_parameters.md)를 참고한다. 고속도로 합성 실험의 가속도 상한과 저속 양보 후진은 별도 모형을 쓴다.

| sim_city 옵션 | 설정 |
|---|---|
| `--rig single` | 기본값. 태그축을 올린 싱글 트레일러, 공차 20,300 kg |
| `--rig single-lowered` | 태그축이 접지한 싱글 트레일러 |
| `--rig solo` | 단독 트랙터, 공차 11,967 kg |
| `--rig solo-lowered` | 태그축이 접지한 단독 트랙터 |
| `--mass-kg` | 차량 전체 질량. 생략하거나 0이면 해당 구성의 공차 질량 |
| `--start-base x,y,yaw_deg,steering_applied[,hitch_deg]` | ROS 세계 좌표계에서 측정한 `base_link` 위치와 방향, 적용 조향(−1~1)을 유지한다. 트레일러 연결 시 트랙터 방향에서 트레일러 방향을 뺀 각도(−180~180°, 기본 0)를 지정할 수 있다. 도로 높이는 지도에서 구한다. `--lateral drive`에서 `--start`, `--start-offset-m`과 함께 쓸 수 없다. 기존 `--start`는 차로 중심으로 정렬한다. |
| `--start-limit-kmh` | 시작 전에 지난 표지의 SDK 제한속도. 다음 속도 표지를 지날 때까지 유지한다. |
| `--speed-offset-percent` | 자동 주행의 제한속도 가산율(0~50%). 기본값은 주행 제어기 설정을 따른다. |
| `--start-gear` | SDK 2~13단은 표시 1~12단에 해당한다. 기본값 0은 시작 속도에 따라 선택한다. |
| `--policy-latency-ms` | 추론 한 건의 가상 처리 시간. 기본값 0 |
| `--policy-service-us` | 외부 정책의 작업별 처리 시간. 예를 들어 `[160000,180000,40000]`은 세 작업에 160, 180, 40 ms를 쓴다. 고정 지연만 교체한다. 대기 중 폐기한 장면에는 값을 쓰지 않으며 입력을 소진하면 오류로 종료한다. |
| `--actuation-delay-ms` | 조향과 종방향 명령 전달 시간. 20 ms 제어 주기 단위로 올림하며 기본값은 0 |
| `--static-world <띠.objects.bin>` | 지도에 놓인 고정 물체. 트럭이나 트레일러가 닿으면 주행을 끝낸다. |
| `--no-near-grid` | 고정 물체와의 접촉만 보고 가상 라이다 격자는 만들지 않는다. |

`sim_city`, `closed_loop.py`, `vec_eval.py`의 Python MPPI·V3 교사·V3 주행은 `--ets2-parity`가 기본이다. 10 Hz로 정책에 요청하고 응답은 48 ms 뒤, 차량 명령은 18 ms 뒤부터 적용한다. 자동 가속 입력은 없다. 규칙 스택은 자체 정지 해제 판단을 따른다. `metrics.json`의 `execution`과 주행 요약에 실제 실행 설정이 기록된다. 5단 공회전 접근에는 `--rig solo --start-gear 5 --start-speed 5.33`을 추가한다.

[가상 시계](src/city/policy_clock.hpp)는 작업 중 들어온 장면 중에서 가장 최근 것만 보관한다. 추론을 시작할 수 있는 시각부터 지연을 계산하고 제어기는 원래 장면 시각부터 응답 나이를 계산한다. 실제 GPU 실행 시간은 처리량에만 영향을 준다. `metrics.json`의 `policy.age_ms`는 직접 제어가 적용된 프레임의 나이별 건수, `policy.dropped`는 대기 중 교체된 장면 수다. `episode.jsonl`의 `powertrain`은 SDK 기어, rpm, 적용 스로틀, 적용 브레이크, 리타더 단계, 엔진 브레이크, 경사각(rad) 순이다.

처리 시간 배열을 쓰면 `execution.ets2_parity=false`, `policy_latency_ms=null`로 기록하고 `policy_service_samples`와 `policy_service_used`에 전체 길이와 실제 사용 수를 남긴다. `--summary-only`의 `episodes.jsonl`에서도 `age_ms`, `dropped`, `gate_frames`를 확인할 수 있다. `drive_events.stale`은 전환 횟수, `gate_frames.stale`은 해당 상태에 머문 제어 주기 수다.

[공용 계획](../../ros2/src/ets2_autonomy/src/planning/planner_core.hpp)은 내비게이션 경로, 주변 차로, 교통, 근거리 격자를 별도 관측으로 받는다. 직접 제어의 차로 관측은 지도 제공기의 차로 파일과 교차로 곡선을 쓴다. 규칙 주행에서 수집하는 학습 표본은 그래프 차로를 쓴다. 도시 교통의 방향지시등은 AI의 진행 경로가 교차로에서 회전하는 방향과 진입 거리로 결정한다. 실제 게임의 관측값은 SDK가 제공한다. 근거리 점유 격자는 `--static-world`를 줄 때 가상 라이다로 만든다. 이때 닫힌 차단기 팔도 라이다에 보이고, 게임과 같은 장애물 우회 작업자가 돈다. 우회 계산은 다음 제어 주기 전에 끝난 것으로 치므로 게임의 계산 시간은 반영하지 않는다.

[공용 주행 제어](../../ros2/src/ets2_autonomy/src/control/drive_core.hpp)는 차량마다 하나씩 두고 `DriveInput`의 시각에 맞춰 실행한다. GPU에서 여러 장면을 병렬로 계산하더라도 세계·차량 상태 갱신과 정책 추론만 묶고, 차로 전환이나 페달 결정은 각 차량의 코어가 수행한다.

### 고정 물체와 가상 라이다

```powershell
apps\learn\.venv-cuda\Scripts\python apps/sim/python/city_strips.py objects --maps apps/sim/out/maps-s42 --strips s42-drive4-town
```

[지도 추출기](../../research/map_objects/README.md#경량-시뮬의-고정-물체)가 차로에서 40 m 안에 있는 건물, 벽, 울타리, 난간, 나무, 표지, 짐의 삼각형을 `<띠>.objects.bin`에 쓰고 띠 파일의 `static_world`에 적는다. `city_batch.py`는 이 항목이 있으면 `--static-world`를 붙인다.

[고정 물체](src/city/static_world.hpp)는 바닥에서 0.5~4 m 높이만 차체와 견준다. 연석은 넘어가고, 표지나 고깔처럼 밀리는 물체는 `metrics.json`의 `static_world.knocked`에 남기고 지나간다. 벽에 닿으면 `collision`에 물체의 종류, 이름, 지도 번호를 적는다. 미래를 갈라 보는 `run_branches`도 같은 판정을 쓴다.

[가상 라이다](src/city/near_sensor.hpp)는 게임의 라이다 3대와 같은 자리, 각도, 5 Hz로 광선을 쏘고, 게임과 같은 [점유 분석](../../ros2/src/ets2_autonomy/src/perception/occupancy.hpp)으로 격자를 만든다. 철망과 나뭇잎은 광선의 절반이 통과한다. 격자는 Python MPPI의 `near` 입력과 규칙 주행의 장애물 정지에 들어간다. V3 신경망의 입력에는 격자가 없으므로 `city_vec` 묶음 실행은 접촉만 판정한다.

## 녹화와 SIL 대조

저장소 루트에서 아래 명령을 실행한다. `--screen`은 녹화 궤적이 봉인 차로 중심선에서 150m 이내에 들어오면 즉시 제외한다. 100m 초과 위치 점프는 잇지 않는다. 좌표 접근 권한이 없으면 대신
`--index 파일.json`으로 외부 판정 `{"decisions":{"녹화 폴더명":"allow"}}`을 준다. 누락은 보류한다.

```powershell
apps/learn/.venv-cuda/Scripts/python.exe apps/sim/python/bag_parity.py --screen
```

- 설치 버전과 DLC별로 제공기의 구간 지도를 캐시한다. 차로가 끊기면 다음 정렬 지점에서 다시 시작한다.
- `--inventory`로 입력만 확인하거나 `--name 녹화폴더명`으로 한 편을 선택한다. 입력 표는 자차·제어·지도·계획 응답·교통과 신호 순이다.
- `--checkpoint 모델.pt --branches 1`은 뒤차가 관측된 방향지시 사건에서 두 차량을 차로에 투영한다. 뒤차의 목표 속도는 관측 초기 속도로 놓는다.
  첫 사건의 16후보를 두 교통 성향에서 38초씩 실행한다. 다른 차량, 신호 위상과 운전자 입력까지 복원하지는 않는다.
- `summary.json`의 연결률은 차로 폭 안 거리 대비 지도 검사에 통과한 구간 거리다. `--pre-546c216 녹화폴더명`은 해당 구버전 녹화에만 당시 차로 채택 규칙을 쓴다.
- 신경망이 운전한 녹화는 `bridge/recordings/logs/neural`의 gzip 로그와 원본 체크포인트를 함께 보관한다. 응답별 입력을 복원해 `local.policy_replay`에 선택 일치율을 남긴다.
- `--check-high-speed`는 8초 고속 속도와 관절각 RMSE가 각각 0.694 m/s, 0.0044 rad 이내인지 검사한다. 비교할 때 녹화 구성을 고정한다.
- 실주행 로그의 `wall_infer_ms`는 전송과 대기를 포함한다. `cuda_ms`는 그래프 실행 구간이며 `upload_ms`, `download_ms`는 별도다. `vram_alloc_mb`와 `vram_reserved_mb`는 PyTorch 할당기의 MiB 값이다. Windows 공유 메모리 사용량은 별도로 확인한다.
- 명령 만료 시 `/diagnostics`의 `drive_commands.trace_epoch_seq_sent_ns_at_ns_stage`에서 에포크, 명령 번호, 발행·사건 시각(steady ns), 처리 단계를 읽는다. 최근 최대 512개 사건을 발행 주기마다 비운다. 수신 전 유실과 진단 자체의 누락은 구분할 수 없다.
- 워크벤치 시뮬레이션에서 `plant.b3`를 열면 속도대·지평별 최대 오차 시점에 표시가 있다.

## 주행 기록 재생

`pixi run test-city`로 빌드한 뒤 저장소 루트에서 실행한다. [추출기](python/sil_replay.py)는 MCAP을 읽기만 하며, [차량 재생기](src/plant_replay.cpp)는 ROS나 게임을 실행하지 않는다. 매번 새 출력 경로를 쓴다.

```powershell
$py = 'apps/learn/.venv-cuda/Scripts/python.exe'
$cli = 'apps/sim/python/sil_replay.py'
$out = 'apps/sim/out/replay-' + (Get-Date -Format 'yyyyMMdd-HHmmss')
& $py $cli extract --drive bridge/recordings/20261217-023144-f3305dad/bag "$out/first"
& $py $cli extract --drive bridge/recordings/20261217-033429-7f617e6d/bag "$out/second"
& $py $cli plant "$out/first" "$out/second" --out "$out/plant"
& $py $cli drive "$out/first" "$out/second" --out "$out/control"
& $py $cli drive "$out/first" "$out/second" --clock delivered --out "$out/ready"
```

- SDK 프레임 번호로 차량 상태를, 헤더 시각으로 자세를, epoch와 sequence로 릴레이가 수신한 `drive/command`를 결합한다. 수신까지의 지연은 이미 반영돼 있다. 수신 후 한 물리 프레임을 더 거쳐 명령을 적용한다.
- `step`은 한 프레임, `roll`은 3초마다 관측 상태로 초기화한다. 무장 세션과 차량 구성이 바뀔 때도 다시 시작한다. 첫 상태는 채점하지 않으며 마지막 3초 미만 구간도 포함한다. `end`는 3초를 채운 마지막 프레임만 모은다. 구간 안에서 실측 속도, 기어, 토크나 가속도를 입력하지 않는다.
- 차량 질량은 작업 정보와 트레일러 연결 상태로 계산한다. 도로 경사는 GT 좌표 앞뒤 5 m의 높이 차로 추정한다. 첫 기록의 야드와 후진은 `yard`로 따로 보고하며 전체 수치에도 포함한다.
- `plant.json`에는 RMSE, 절대 오차 P95, MAE와 부호 있는 평균 오차가 남는다. `a`는 적분 가속도, `sdk`는 60 Hz 10프레임에 해당하는 속도 차분이다. 둘 다 기록의 `acceleration_base_mps2[0]`과 비교한다. `low`는 0~15 km/h, `mid`는 20~60 km/h다. 제동은 명령 0.001~0.05와 그 초과를 나누고 리타더 병행도 제동으로 집계한다. `road_`는 야드를 뺀 결과다.

차량 응답만 비교할 때는 `extract`에서 `--drive`를 빼고 `plant`까지만 실행한다. 보정 전 같은 명령을 넣은 기준은 커밋 `8362be9`의 차량 재생기다. 당시 전진 전용 모델에서는 후진 1단의 기어비 16.23을 가장 가까운 16.16으로 근사했다. 현재 재생기에서는 후진 버튼과 실제 R1 기어비를 사용한다.

[제어 재생](src/drive_replay.cpp)은 같은 두 기록의 자동 주행 설정으로 실행한다. 제한속도 가산 9%, 교차로 경로·충돌 예측과 실제 정책 응답을 사용한다. [관측 조립](python/replay_drive.py)에서 명령과 동시에 발행한 assist의 SDK 시각으로 차량·교통을 결합한다. 교통 신호 판단은 기록된 계획기의 정지점, 방향지시 요청, 운전자의 조작은 차량 입력을 통해 전달된다. 기록된 차로 파일의 생성·갱신·삭제를 임시 폴더에 재현하고, 근거리 격자로 우회 작업을 다시 계산한다. 작업자 완료 시각은 없어 다음 제어 주기에 결과를 받는다.

- 기본 `logged`는 진단에 기록된 응답 나이로 마지막으로 소비한 장면을 찾는다. 나머지 주기에는 주기 시작 전 완료된 응답을 넣는다. `delivered`는 모든 주기에서 송신 시각 이전에 추론을 끝낸 최신 응답을 사용한다. 두 경우 모두 주기 시작은 직전 계산 시간과 최소 간격 17 ms로 추정한다. 정확한 ROS 콜백 시각과 무장 전 차로 검색 시각은 남아 있지 않다.
- 재생 결과 각 행의 `zone`은 정지 거리다. `why=zone_detour`에는 정지 대기도 포함된다. 실제 우회 호출은 `detour.call`의 `hold`, `plan`, `handover`로 구분한다. 호출 없이 주행 궤적을 받은 주기는 `none`이고 호출과 궤적이 모두 없으면 `detour`가 null이다. `barrier_stop`은 차단기 정지 입력, `trajectory_ready`는 그 주기에 반환된 궤적 유무다. 기록된 장애물 정지점은 원래 계획기에서 왔으므로 이 재생으로 장애물 검출의 정확성을 판정할 수 없다.
- `comparison.json`의 `all`은 도로 주행 명령 전체다. 우선순위에 따라 파일이 아직 기록되지 않은 차로, 우회 정지, 정지 차량 보호, 차로 반폭 초과를 나눠 싣고 나머지를 `normal`로 구분한다. 파일은 있으나 진입할 차로가 없는 탐색 구간도 포함한다. 진단이 있는 주기에서 게이트를, 양쪽 모두 직접 제어인 경우에만 조향 목표와 가속 요청을 대조한다. 두 기록에는 조향 연결 후의 목표가 없어 `debug.neural.steer`와 최종 릴레이 명령 `steering`을 따로 비교한다.
- `CityRecordedDrive`는 두 원본이 있을 때 CTest에서 자동으로 다시 추출하고 `delivered` 조건으로 검사한다. 학습용 Python 환경에 설치된 NumPy, mcap, mcap-ros2-support를 사용한다. 원본이 없는 환경에서는 이 시험만 건너뛴다.

## 녹화한 구간을 정책으로 다시 달리기

[구간 추출기](python/bag_replay.py)는 녹화에서 자율주행으로 달린 구간을 잘라 도시 SIL의 실행 계획으로 만든다. 지도는 설치된 게임 파일에서 새로 뽑으므로 `test-city` 외에 [지도 제공기](../../bridge/map_lane_provider/), 빌드한 [지도 물체 추출기](../../research/map_objects/README.md), 게임이 필요하다. 그 길의 고정 물체도 함께 넣는다.

```powershell
$py = 'apps/learn/.venv-cuda/Scripts/python.exe'
$out = 'apps/sim/out/recorded-' + (Get-Date -Format 'yyyyMMdd-HHmmss')
& $py apps/sim/python/bag_replay.py bridge/recordings/20261222-182549-8518069d/bag $out --at 10 200 370 --seconds 60
& $py apps/sim/python/vec_eval.py --plan "$out/plan.json" --out "$out/drive" --model apps/learn/runs/v3-stage5/v3/r0_s5/best.pt --mode hybrid
```

- `--at`은 녹화 시작부터의 초다. 첫 자율주행 프레임의 위치, 방향, 속도, 기어, 조향, 질량, 트레일러 굴절각에서 출발하고 그 뒤는 정책이 폐루프로 운전한다.
- 주변 차량은 기록된 경로와 시각을 그대로 따른다. 트럭이나 그 때문에 늦어진 차가 앞을 막을 때만 SUMO Krauss 안전 속도로 줄인다. 깜빡이를 켜고 옮겨 갈 자리에 트럭이 있으면 트럭이 지나간 뒤에 들어가고, 길이 겹친 녹화 차끼리는 앞차가 먼저 간다. 늦어진 차는 기록된 정차 시간을 줄여 원래 시각으로 돌아오며 신호를 다시 판단하지 않는다.
- 신호는 게임이 준 주기와 위상으로, 제한 속도는 실제 트럭이 새 값을 받은 위치로 재현한다. 톨게이트는 `--closed-tolls`로 따로 모의한다.
- 구간 폴더의 `driven.json`은 실제 주행의 `[t, x, y, yaw, v, 자율주행]`이다. `metrics.json`의 `recorded_traffic`에는 늦어진 차량과 최대 지연이 남는다. 지연이 크면 그 뒤의 교통은 기록과 다르다.
- 녹화된 라이다와 점유 격자는 쓰지 않는다. `closed_loop.py run`은 고정 물체에 쏜 가상 라이다로 격자를 만들어 장애물 정지와 우회까지 돌리고, `vec_eval.py`는 고정 물체와의 접촉만 판정한다. 게임의 프레임 정지, GPS 재탐색, 벌금은 재생하지 않는다. 다른 트럭으로 녹화해도 동역학은 시뮬레이터의 스카니아를 쓴다.

## 동일 교통에서 판단 비교

[개발 계획](scenarios/)에 지정된 모델과 조건을 사용한다. 실행 중 가중치를 교체하지 않는다.

```powershell
$loop = 'apps/sim/python/closed_loop.py'
$plan = 'apps/sim/scenarios/stage5_demo.json'
$out = 'apps/sim/out/development/' + (Get-Date -Format 'yyyyMMdd-HHmmss')
pixi run python $loop run --plan $plan --out $out --jobs 1 --summary-only
pixi run python $loop summary --plan $plan --out $out --route-root .
```

`--resident-neural`는 정책 예열을 재사용한다. 원본이 필요한 경우 `--summary-only`를 빼고 새 경로를 쓴다. 화면 관찰은 [워크벤치](../../tools/catalog/README.md)를 사용한다.
통신·정책 오류는 실행 실패다. 충돌·교착·이탈은 주행 결과에 포함한다. 종료 사유와 [GPS 완주](../../docs/learning/README.md)를 구분하고, 시간은 공통 완주에서만 비교한다.

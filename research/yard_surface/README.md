# 야드 노면 종류 (포장·잔디·자갈·연석)

회사 야드·톨게이트·항만의 바닥이 무엇으로 덮였는지를 설치된 게임 자료에서 읽어, 야드 좌표의 다각형과 확인용 그림으로 냅니다. 게임은 켜지 않고, 아카이브는 읽기만 합니다. 2026-12-08, 게임 1.62.3.3, 지도 DLC 셋.

## 실행

```powershell
# 1) 원자료(C#, TruckLib). worktree에서는 -p:TruckLibDll=<본 트리>/research/sources/.../TruckLib.dll
research\tools\dotnet10\dotnet.exe build research/yard_surface/extract -c Release -m:1
research\tools\dotnet10\dotnet.exe research/yard_surface/build/extract/Release/net10.0/surface_extract.dll `
    --game "D:/SteamLibrary/steamapps/common/Euro Truck Simulator 2" --out research/yard_surface/out/raw `
    --yard bridge/recordings/yards/1.62.3.3/kaarfor_lyon_40c8c804fe4f1977.json[,<C6 파일>...]
#    회사가 아닌 prefab(톨게이트·페리): --prefab-uid <16진> [--near x,y]  (--near 없으면 지도 전체를 읽어 찾음, 약 2분)
# 2) 종류 판정·대조·그림(apps/learn/.venv: numpy, matplotlib, contourpy)
apps\learn\.venv\Scripts\python research/yard_surface/surface.py research/yard_surface/out/raw/<이름>.surface_raw.json `
    [--yard <C6 파일>] [--cell 0.25] [--blend alpha-second]
```

야드 하나에 추출 10–30 s(지도 sector 9개만 읽음), 판정 20–60 s입니다. 출력은 `out/`(Git 밖)입니다.

| 파일 | 내용 |
|---|---|
| `out/raw/<이름>.surface_raw.json` | 창(대상 prefab 모델 상자 + 25 m) 안의 prefab 모델 조각(재질 .mat, 텍스처, 셰이더, 수평에 가까운 삼각형, 꼭짓점 알파), 서술자 내비 곡선·UI 지도 점, prefab node·도로·terrain item의 지형 quad(행·열·재질 번호), `terrain_mat` 표 |
| `out/<이름>.surface.json` | `format` `ets2-yard-surface`, `version` 0, `frame_id` `world`(C6와 같은 ROS world: x = SCS X, y = −SCS Z), 종류별 다각형 `{kind, area_m2, outer, holes}`, 머리 위 면(`overhead`), 종류별 재질, 출처별 넓이 |
| `out/<이름>.check.json` | 아래 대조 결과(내비 곡선 표본, 자리 상자 표본, 입구 차로 끝, UI 지도 다각형 안의 종류) |
| `out/<이름>.png` | 종류 칠 + C6 윤곽(주황)·장애물(흰색, Green 색은 분홍)·자리 상자(내림 흰색, 싣기 초록)·입구 화살표(빨강)·내비 곡선(하늘색)·노면 밖 곡선 점(빨간 점)·머리 위 면(빗금) |

## 노면 정보가 있는 곳

| 후보 | 상태 | 근거 |
|---|---|---|
| prefab 모델(.pmd/.pmg)의 조각 재질 | **얻을 수 있음, 이번에 뽑음** | 조각마다 look의 .mat 경로 → .mat가 이름 붙인 텍스처(`/material/road/asphalt_*`, `/material/terrain/grass_*`, `/material/road/kerb_tile` 등)와 셰이더(`effect`). 야드 바닥·잔디 섬·연석·인도가 모두 이 모델 안에 있음. TruckLib.Models 0.4.2로 읽음 |
| 두 텍스처 혼합 재질(`…weight.weight…` 셰이더) | **얻을 수 있음, 이번에 뽑음(규칙은 추정)** | 꼭짓점 색 알파가 두 텍스처의 비율. 채석장·농장 바닥이 이 방식(풀/흙, 자갈/흙). 알파가 큰 쪽이 둘째 텍스처라고 봄: 채석장 자리 상자 표본이 둘째 텍스처로 보면 91 %가 흙·자갈·콘크리트, 첫째로 보면 44 % |
| 도로·terrain item·prefab node 옆 지형 quad | **얻을 수 있음, 이번에 뽑음(형상은 추정)** | quad마다 주 재질·혼합 재질 번호(`TerrainQuadData`), 재질 토큰 → `/def/world/terrain_material*.sii`의 `terrain_mat.<토큰>`(.mat, 이름 "grass city fr" 등). 행 너비는 편집기 수열(1,1,1,2,6,6,10,…) 또는 같은 너비(파일의 행 수로 고름), 행 0이 item 가장자리, 열은 중심선을 고르게 나눈다고 봄. 지형 높이 profile·잡음은 쓰지 않음 |
| 도로 노면 | **얻을 수 있음, 대략만** | 도로 look의 AI 차로 수 × 4.5 m + `road_offset`로 띠를 그림. 갓길·인도 모델은 넣지 않음 |
| 서술자 UI 지도 다각형 색(Light/Dark/Green) | **뽑았지만 종류로 연결 안 됨** | C6가 이미 `outlines`(Light)와 `obstacles`·`obstacle_colors`(Green 4 포함)로 냄. 계획은 Green을 그냥 장애물로 씀. 모델과 대조하면 Green 안은 잔디가 85–97 %(아래) |
| prefab 모델 locator·충돌 메시 | 노면 종류 없음 | `coll*` 조각은 자리표시 재질(`cargo_01`)이라 종류가 아님. 이번 판정에서 뺌 |
| 지도 `Terrain` item 높이·식생 구(sphere) | 이번 범위 밖 | 높이는 profile 계산이 필요하고, 식생은 노면이 아님 |
| 페리 터미널 안 바닥 | **이 방법으로는 못 얻음** | Porto-Vecchio의 페리 prefab(`ferry1_sc`)은 배 모델이고, 터미널 바닥은 보이지 않는 도로(look 폭 없음)와 그 옆 지형이라 prefab 모델 면이 없음 |

## 판정 규칙

- 재질 종류는 텍스처 파일 이름으로 정합니다(첫 텍스처부터, 맞는 규칙이 처음 나오는 것): `decal`·`lines`·`ter_trans` 등과 셰이더 `decal`·`shadowonly`·`none`·`lightmap`은 투명, `water`, `vegetation`, `grass`, `gravel`(자갈·돌), `dirt`(흙·모래), `curb`(`kerb`·`curb`), `asphalt`, `concrete`, `pavers`(타일·포석·인도), 나머지는 `other`.
- 칸(0.25 m)마다 그 칸의 가장 낮은 지면 재질 높이를 바닥으로 보고(건물 밑은 이웃에서 채움), 바닥 + 0.4 m 안의 면 가운데 가장 높은 것을 그 칸의 노면으로 봅니다. 바닥 + 0.4–3.5 m 면은 `structure`(도크, 낮은 벽, 화물), 3.5 m 위 면은 노면을 바꾸지 않고 `overhead`(지붕·캐노피)로만 적습니다.
- 포장면이 3 m 안 가장 낮은 면보다 0.08–0.4 m 높으면 `curb`(연석과 올린 인도·섬).
- prefab 면이 없는 칸은 도로 띠, 그다음 지형 quad로 채웁니다. 둘 다 없으면 `none`.
- 한 칸만 다르고 이웃 6칸 이상이 같은 종류면 그 종류로 바꿉니다(같은 높이의 두 재질이 칸마다 번갈아 나오는 것).

## 대조 결과

기준은 추출기와 다른 게임 자료입니다: 그 prefab 서술자(.ppd)의 내비 곡선(AI·플레이어 경로), C6 자리 상자(지도 회사 item의 자리 node, 뒤끝에서 13.6 m × ±1.2 m), C6 입구 차로 끝 8 m(C1 차로), 서술자 UI 지도 다각형 색. "길" = asphalt·concrete·pavers·gravel·dirt. 수치는 `out/summary.txt`(2026-12-08 실행)입니다.

| 곳(prefab 모델) | 자리 상자 표본 | 입구 차로 끝 | 내비 곡선(대상 / 이웃 prefab) | UI Green 안 잔디 | 판정 |
|---|---|---|---|---|---|
| kaarfor 리옹(`supermarket_01_fr`) | 아스팔트 100 % | 아스팔트 100 % | 없음 / 길 99.8 % | 91 % | 맞음. 윤곽 안 잔디 섬·띠(약 2,100 m²)를 새로 가름 |
| stokes 칼레(`tradeaux`) | 아스팔트 100 % | 100 % | 없음 / 100 % | 94 % | 맞음 |
| globeur 보르도(`262`) | 아스팔트 100 % | 100 % | 없음 / 99.7 % | 87 %(흙 10 %) | 맞음 |
| cont_port 함부르크(`container_plaza_01_de`, 항만) | 아스팔트 100 % | 100 % | 없음 / 없음 | (Green 없음) | 맞음. 윤곽 안 포장 99.7 % |
| eco 보르도(`gas_plaza_01_fr`, 주유소 광장) | 길 90 %(없음 10 %) | (입구 없음) | 길 99.6 % / 99.4 % | (Green 없음) | 대체로 맞음. 자리 뒤쪽 8표본은 prefab 면 밖 |
| ms_stein 오슬로(`quarry_sc_03`, 채석장) | 길 91 %(흙 72 %, 콘크리트 19 %), 잔디 8 % | 아스팔트 100 % | 없음 / 99.5 % | (Green 없음) | 대체로 맞음. 혼합 알파 규칙에 기댐. 쉬움 자리 하나는 38 %가 잔디 |
| agronord 에스비에르(`farm_family_01_at`, 농장) | 길 87 %, 없음 8 %, other 5 % | 길 90 % | 길 68 % / 92 % | (Green 없음) | 틀린 곳 있음. 곡선 20(모든 차)·23(플레이어)이 바닥 없는 섬과 둥근 물체를 지남 |
| 톨게이트(`tollgate_big_01_fr`, `04df141890370001`) | — | — | 아스팔트 99.9 %(prefab 끝 4표본만 없음) / 없음 | 32 %(Green 다각형이 광장 전체를 덮음) | 맞음. 부스 섬은 연석·구조물, 캐노피는 머리 위 면, 둘레는 잔디(node 지형 quad) |
| Porto-Vecchio 페리 입구(`ferry1_sc`, `2f99e8189c075e90`) | — | — | 없음 | — | 못 얻음. prefab 모델이 배이고 터미널 바닥은 prefab 면이 아님 |

## 한계

- 노면 종류는 텍스처 이름에서 나온 것입니다. 이름이 종류를 말하지 않는 재질(회사별 아틀라스 `stokes.tobj`, `iveco_facade` 등)은 `other`입니다.
- 혼합 재질의 알파 방향은 채석장·농장 자리와의 대조로 정한 것이고, 셰이더 코드로 확인하지 않았습니다(△).
- 지형 quad의 행 순서(행 0이 가장자리)와 열 나눔은 추정입니다(△). 도로 옆 지형은 야드 계획에 거의 쓰이지 않습니다.
- prefab variant의 부품 표시는 `visible` 속성 하나로만 봅니다. 농장(`farm_family_01_at`)에서 AI 곡선 둘이 바닥 없는 섬과 0.4–3.5 m 둥근 물체를 지나므로, 이 prefab에서는 표시 규칙이나 곡선 쓰임 중 하나가 맞지 않습니다(모름).
- 게임 화면이나 녹화와는 대조하지 않았습니다.

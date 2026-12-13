# 실제 배송 기록 분석

[실행](../../docs/README.md) · [회귀 사례](../../docs/learning/55_recorded_regression.md) · [재생](../replay/README.md)

`audit.py`는 MCAP, 세션 로그와 제어권 기록을 같은 시간축에 맞춘다. [CUDA용 Python 환경](../learn/README.md)의 MCAP·그림 패키지를 쓴다. 입력은 `bag`의 부모 폴더다.

```powershell
$py = 'apps/learn/.venv-cuda/Scripts/python.exe'
& $py apps/audit/audit.py bridge/recordings/20261213-014145-c8320b7b --out apps/audit/out/review-13
```

- `summary.md`와 `stats.json`에서 실제 커버리지, 주행 보조와 야드 구간, 운전자 입력과 축별 변동을 본다. `anomalies.csv`와 `figures`에서 시각을 찾아 `where` 및 녹화된 카메라 시트와 대조한다.
- 로그를 직접 지정하려면 `--logs`, 같은 기록을 재생한 판단과 비교하려면 `--replay`를 쓴다. 원본 추출 방식이 바뀌었다면 `--no-cache`로 다시 읽는다.
- 운전자 입력이 이어진 구간, 보조 해제, 충돌이나 손상은 서로 다른 관측이다. 보조가 실제 소유하고 수동 개입이 없는 연속 구간에서 축별 변화량 합을 시간으로 나눈다. 적용값과 요청을 따로 본다. 샘플이 없으면 원인을 단정하지 않는다.

이 PC의 13일 상세 분석은 `out/20261213-014145-c8320b7b/drive-analysis.html`에도 남아 있다. 위 명령의 기본 산출물은 Markdown·CSV·JSON과 그림이다.

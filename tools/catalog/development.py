"""Keep official evaluations out of development runs and automatic collection."""
from datetime import datetime
import json
from pathlib import Path
import sys

sys.path.append(str(Path(__file__).resolve().parents[1]))
import recorded_names  # noqa: E402

RESERVED = ('s56-lyon', 's57-reims', 's63-stuttgart', 's68-hamburg', 's68-leipzig',
            'game-13', 'maps-dec13', '-locked', 'locked-test')


def development(value):
    return not any(token in str(value).casefold() for token in RESERVED)


def new_observation(runs, folder=None):
    if folder is None:
        folder = Path(__file__).resolve().parents[2]/'apps/sim/out/observations'/datetime.now().strftime('%Y%m%d-%H%M%S-%f')
    folder.mkdir(parents=True, exist_ok=False)
    plan = folder/'plan.json'
    plan.write_text(json.dumps({'runs': runs}, ensure_ascii=False, indent=2), encoding='utf8')
    return recorded_names.plan(plan)


def read_plan(path):
    path = Path(path).resolve()
    if not development(path):
        raise ValueError(f'공식 평가 경로는 개발 실행에서 제외됩니다: {path.name}')
    plan = json.loads(path.read_text(encoding='utf-8'))
    runs = plan['runs']
    if not runs or not development(runs):
        raise ValueError(f'개발용 주행 조건이 없거나 공식 평가가 포함된 계획: {path.name}')
    return recorded_names.plan(plan)

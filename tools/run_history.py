"""Small per-invocation records. One writer per file, including parallel batches."""
from datetime import datetime
import json
from pathlib import Path
import subprocess
from uuid import uuid4

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / 'apps/sim/out/verification'


def revision():
    try:
        return subprocess.check_output(
            ['git', 'describe', '--always', '--exclude=*', '--dirty', '--abbrev=12'],
            cwd=ROOT, stderr=subprocess.DEVNULL, text=True).strip()
    except (OSError, subprocess.CalledProcessError):
        return ''


def filename(kind, suffix):
    OUT.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
    return OUT / f'{kind}_{stamp}_{uuid4().hex[:12]}_git-{revision()}{suffix}'


class Batch:
    def __init__(self, kind):
        self.path = filename(kind, '.jsonl')

    def record(self, **data):
        with self.path.open('a', encoding='utf8', newline='\n') as stream:
            stream.write(json.dumps(data, ensure_ascii=False, separators=(',', ':')) + '\n')

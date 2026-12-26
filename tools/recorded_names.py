"""예전 녹화와 결과 폴더에 남은 이름을 지금 이름으로 읽는다. 옛 이름은 여기에만 둔다.

신경망이 쓰는 토픽, 로그, 실행 계획 항목은 2026-12-24 전의 기록에 mppi라는 이름으로 남아 있다.
"""
from pathlib import Path

TOPICS = {"/ets2/planning/mppi": "/ets2/planning/neural",
          "/ets2/planning/mppi_samples": "/ets2/planning/neural_samples"}


def topics(names):
    """녹화에서 고를 토픽: 지금 이름과, 그 토픽이 예전에 기록된 이름."""
    names = list(names)
    return names + [old for old, new in TOPICS.items() if new in names]


def topic(name):
    return TOPICS.get(name, name)


def debug(row):
    """/ets2/drive/debug의 한 줄."""
    return {"neural" if k == "mppi" else k: v for k, v in row.items()}


def drive_line(line):
    """drive.log의 한 줄에서 신경망이 운전을 맡거나 넘긴 문장."""
    return line.replace("MPPI ", "Neural policy ", 1)


def branch(name):
    return {"v3-raw": "neural-only", "v3-hybrid": "neural-limited"}.get(name, name)


def run(row):
    """시뮬 실행 계획의 한 편."""
    result = {"neural_args" if k == "mppi_args" else k: v for k, v in row.items()}
    if result.get("policy") == "v3":
        result["policy"] = "neural"
        if result.get("neural_args"):
            result["neural_args"] = result["neural_args"].replace("--v3-hybrid", "--safety-limits").replace("--v3-value-weight", "--value-weight")
    elif "policy" in result:
        result["policy"] = branch(result["policy"])
    return result


def plan(data):
    return {**data, "runs": [run(row) for row in data["runs"]]}


def result(folder, name="neural.jsonl.gz"):
    """주행 결과 폴더에 있는 신경망 기록의 경로."""
    path = Path(folder)/name
    old = path.with_name(name.replace("neural", "mppi", 1))
    return old if old.exists() and not path.exists() else path


def decision_logs(folder):
    """재생 결과 폴더에 있는 신경망 자식 프로세스의 기록들."""
    return [path for name in ("neural", "mppi") for path in sorted(Path(folder).glob(name+"-*.jsonl.gz"))]


def decision_log(logs, name):
    """게임은 정책별 하위 폴더에, 녹화 재생은 출력 폴더에 바로 기록한다."""
    game = Path(logs)/name.partition("-")[0]/name
    replay = Path(logs)/name
    if game.is_file() and replay.is_file():
        raise ValueError(f"Ambiguous policy log: {name}")
    return replay if replay.is_file() else game

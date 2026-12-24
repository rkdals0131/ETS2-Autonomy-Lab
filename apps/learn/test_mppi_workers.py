"""상주 워커의 병렬 컴파일 [실행기](../sim/python/closed_loop.py)"""

import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile

import pytest


@pytest.mark.skipif(os.environ.get("ETS2_TEST_COLD_MPPI") != "1", reason="CUDA와 도시 지도 필요")
def test_cold_parallel_mppi():
    """캐시가 비어 있어도 세 워커가 동시에 제어 명령을 생성한다.
    [통합 시험](../../docs/requirements.md#req-ets-traffic)
    """
    from traj.v3_stage4_collect import check_split

    learn = Path(__file__).resolve().parent
    root = learn.parents[1]
    plans = json.loads((learn / "runs/v3-stage4-b/traffic-mppi.json").read_text())["runs"][:3]
    for r in plans:
        check_split("dev", r["strip"], *r["args"])
        args = r["args"]
        args[args.index("--seconds") + 1] = "2"
    output = learn / "runs/v3-stage5"
    output.mkdir(parents=True, exist_ok=True)
    out = Path(tempfile.mkdtemp(dir=output, prefix="mppi-"))
    plan = out / "plan.json"
    plan.write_text(json.dumps(dict(runs=plans)))
    cache = out / "cache"
    subprocess.run(
        [
            sys.executable,
            "-E",
            "apps/sim/python/closed_loop.py",
            "run",
            "--plan",
            plan,
            "--out",
            out,
            "--jobs",
            "3",
            "--resident-neural",
            "--python",
            sys.executable,
        ],
        cwd=root,
        env=dict(os.environ, ETS2_NEURAL_CACHE_ROOT=str(cache)),
        check=True,
    )
    for slot, r in enumerate(plans):
        metrics = json.loads((out / r["name"] / "metrics.json").read_text())
        assert metrics["policy"]["calls"] > 0 and metrics["sim_s"] >= 1.9
        for kind in ("inductor", "triton"):
            assert any(p.is_file() for p in (cache / f"slot-{slot}" / kind).rglob("*"))

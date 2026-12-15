"""Batch-one V3 latency from prepared host observations to CPU predictions."""
import os
from pathlib import Path
import time

import pytest


def test_v3_inference_latency(record_property, tmp_path):
    """주변 차량을 반영하는 신경망의 추론 시간과 GPU 메모리 사용량
    [구성요소 시험](../../docs/requirements.md#req-ets-infer-latency)
    """
    torch = pytest.importorskip("torch")
    if not torch.cuda.is_available():
        pytest.skip("CUDA is unavailable")

    checkpoint = Path(__file__).parent / "runs/v3-stage3-v3/r1_s3/best.pt"
    random_weights = not checkpoint.is_file()
    if random_weights and os.environ.get("ETS2_LATENCY_RANDOM") != "1":
        pytest.skip("Missing r1_s3/best.pt. Set ETS2_LATENCY_RANDOM=1 for a synthetic run.")

    import numpy as np
    from mppi.planner import warm_scenes
    from traj.v3_bench import used_mib
    from traj.v3_driver import V3Driver
    from traj.v3_obs import observe

    if random_weights:
        from traj.v3 import V3
        torch.manual_seed(0)
        checkpoint = tmp_path / "random.pt"
        torch.save({"model": V3().state_dict()}, checkpoint)
    record_property("random_weights", int(random_weights))

    scene = next(s for s in warm_scenes() if s["objects"])
    obs, _ = observe(scene)
    before = used_mib()
    driver = V3Driver(checkpoint)
    driver.capture()  # FP16, batch 1, empty=False
    for _ in range(20):
        driver.infer(obs)
    usage = [used_mib()]

    nonfinite = 0

    def measure(count, period=0.0):
        nonlocal nonfinite
        samples = []
        deadline = time.perf_counter()
        for _ in range(count):
            if period:
                deadline += period
                time.sleep(max(0., deadline - time.perf_counter()))
            start = time.perf_counter()
            try:
                # infer copies the GPU prediction back to the CPU and checks finiteness.
                driver.infer(obs)
            except ArithmeticError:
                nonfinite += 1
            samples.append(1000 * (time.perf_counter() - start))
        usage.append(used_mib())
        return samples

    continuous = measure(100)
    paced = measure(30, .1)
    metrics = {
        "continuous_p50_ms": float(np.percentile(continuous, 50)),
        "continuous_p99_ms": float(np.percentile(continuous, 99)),
        "continuous_max_ms": max(continuous),
        "paced_10hz_p99_ms": float(np.percentile(paced, 99)),
        "vram_delta_mib": max(usage) - before,
        "nonfinite_count": nonfinite,
    }
    for name, value in metrics.items():
        record_property(name, value)
    assert nonfinite == 0
    assert metrics["continuous_p99_ms"] <= 25.0
    assert metrics["paced_10hz_p99_ms"] <= 40.0
    assert metrics["vram_delta_mib"] <= 400

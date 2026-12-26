"""Batch-one TrajectoryModel and PolicyModel latency from prepared host observations to CPU predictions."""
import os
import subprocess
from pathlib import Path
import time

import pytest


def test_inference_latency(record_property, tmp_path):
    """주변 차량을 반영하는 신경망의 추론 시간과 GPU 메모리 사용량
    [구성요소 시험](../../docs/requirements.md#req-ets-infer-latency)
    """
    torch = pytest.importorskip("torch")
    if not torch.cuda.is_available():
        pytest.skip("CUDA is unavailable")

    checkpoint = Path(os.environ.get("ETS2_LATENCY_MODEL", Path(__file__).parent/"runs/checkpoints/0660b2690367.pt"))
    random_weights = not checkpoint.is_file()
    if random_weights and os.environ.get("ETS2_LATENCY_RANDOM") != "1":
        pytest.skip(f"Missing {checkpoint}. Set ETS2_LATENCY_RANDOM=1 for a synthetic run.")

    import numpy as np
    from sim_world.dynamics import warm_scenes

    def used_mib():
        return int(subprocess.check_output(["nvidia-smi", "-i", "0", "--query-gpu=memory.used",
                                            "--format=csv,noheader,nounits"], text=True).strip())
    from traj.policy_driver import PolicyDriver
    from traj.observation import observe

    if random_weights:
        from traj.motion_model import TrajectoryModel
        torch.manual_seed(0)
        checkpoint = tmp_path / "random.pt"
        torch.save({"model": TrajectoryModel().state_dict()}, checkpoint)
    record_property("random_weights", int(random_weights))
    record_property("checkpoint", str(checkpoint))

    scene = next(s for s in warm_scenes() if s["objects"])
    obs, _ = observe(scene)
    before = used_mib()
    safety_limits = os.environ.get("ETS2_LATENCY_SAFETY_LIMITS") == "1"
    record_property("safety_limits", int(safety_limits))
    driver = PolicyDriver(checkpoint, safety_limits=safety_limits)
    interactive = driver.architecture == "interactive"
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
                # GPU 결과 복사, 유한성 검사와 후보별 탈락 마스크 생성을 포함한다.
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
        "paced_10hz_max_ms": max(paced),
        "vram_delta_mib": max(usage) - before,
        "nonfinite_count": nonfinite,
    }
    for name, value in metrics.items():
        record_property(name, value)
    assert nonfinite == 0
    assert metrics["continuous_p99_ms"] <= (20.0 if interactive else 25.0)
    assert metrics["paced_10hz_p99_ms"] <= (35.0 if interactive else 40.0)
    assert metrics["vram_delta_mib"] <= (350 if interactive else 400)

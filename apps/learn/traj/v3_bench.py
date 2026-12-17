"""실제 체크포인트와 검증 녹화의 10 Hz 추론 비용을 측정한다."""
import argparse
import json
from pathlib import Path
import subprocess
import time

import numpy as np
import torch


def used_mib():
    return int(subprocess.check_output(["nvidia-smi", "-i", "0", "--query-gpu=memory.used",
                                        "--format=csv,noheader,nounits"], text=True).strip())


@torch.inference_mode()
def benchmark(steps, checkpoint, sample):
    torch.manual_seed(0)
    from .v3 import V3, load_stage12_r0
    from .v3_driver import V3Driver
    from .v3_recordings import split, ROOT
    from .v3_obs import P0_SHAPES, observe
    if sample is None or split(sample.stem) != "val":
        raise ValueError("Use a packed validation recording with --sample")
    with np.load(sample) as data:
        index = data["agents"][:, :, -1, 6].sum(1).argmax()
        stamp = data["arrival"][index]
        packed = {k: data[k][index].copy() for k in P0_SHAPES}
    with (ROOT/"game"/sample.stem/"samples.jsonl").open(encoding="utf8") as source:
        raw = next(row for row in map(json.loads, source) if row["log_time"] == stamp)
    obs, _ = observe(raw)
    obs.update(packed)
    model = V3()
    weights = torch.load(checkpoint, weights_only=True, map_location="cpu")
    if any(k.startswith("proposal.") for k in weights["model"]):
        load_stage12_r0(model, weights)
        scope = "V3"
    else:
        model.load_p0(weights)
        scope = "P0 인코더와 예측기, 초기 제안·채점 가중치"
    scope += f", {sample.stem} {index}번 장면, 준비한 CPU 입력부터 제어열 반환까지"
    before = used_mib()
    driver = V3Driver(model)
    driver.capture()

    def run():
        driver.infer(obs)
    run()
    usage = [used_mib()]
    ms = []
    for i in range(steps):
        start = time.perf_counter()
        run()
        ms.append(1000 * (time.perf_counter() - start))
        if (i+1) % 10 == 0:
            usage.append(used_mib())
        time.sleep(max(0., .1 - (time.perf_counter() - start)))
    return dict(scope=scope,
                gpu=torch.cuda.get_device_name(), params=sum(p.numel() for p in model.parameters()),
                steps=steps, device_before_mib=before, device_peak_sample_mib=max(usage),
                device_delta_mib=max(usage)-before, allocated_mib=torch.cuda.max_memory_allocated()/2**20,
                reserved_mib=torch.cuda.max_memory_reserved()/2**20,
                p99_ms=float(np.percentile(ms, 99)), max_ms=max(ms))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--steps", type=int, default=600, help="10 Hz calls after graph capture and warmup")
    parser.add_argument("--checkpoint", type=Path, required=True)
    parser.add_argument("--sample", type=Path, required=True)
    args = parser.parse_args()
    print(json.dumps(benchmark(args.steps, args.checkpoint, args.sample), indent=2))

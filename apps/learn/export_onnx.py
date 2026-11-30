"""ONNX export of a checkpoint and a parity check against PyTorch through onnxruntime.

    python export_onnx.py --checkpoint runs/ppo_bc/final.pt --out runs/ppo_bc/policy.onnx

Inputs obs float32 [N, 111] and mask float32 [N, 7] (1 = allowed), output logits float32 [N, 7]
with masked actions at contract.MASKED_LOGIT (names and shapes: contract.py, provisional until
contract C2). Parity: random observations in the observation's value range and random masks
with keep always allowed, at batch sizes 1, 7 and 256, plus observations from the simulator
when --sim-samples > 0; the largest absolute difference of the allowed logits and the argmax
agreement are printed, and the exit status is 1 when the check fails.
"""
import argparse
import pathlib
import sys
import warnings

import numpy as np
import torch

import contract as C
import model as M


def export(net, path):
    net.eval()
    wrapper = M.OnnxPolicy(net)
    obs = torch.zeros(2, C.OBS_SIZE)
    mask = torch.ones(2, C.ACTION_COUNT)
    path = pathlib.Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    # The TorchScript exporter (dynamo=False): one self-contained file, no onnxscript step. It is
    # deprecated in torch 2.9+ but present in the pinned 2.15. The dynamo exporter stopped here
    # on a cp949 console (UnicodeEncodeError in its progress print) and was not tried further.
    with warnings.catch_warnings():
        warnings.simplefilter("ignore", DeprecationWarning)
        torch.onnx.export(wrapper, (obs, mask), str(path), input_names=[C.ONNX_OBS, C.ONNX_MASK], output_names=[C.ONNX_LOGITS],
                          dynamic_axes={C.ONNX_OBS: {0: "N"}, C.ONNX_MASK: {0: "N"}, C.ONNX_LOGITS: {0: "N"}},
                          opset_version=C.ONNX_OPSET, dynamo=False)
    return path


def random_inputs(n, rng):
    obs = rng.uniform(-1.5, 1.5, size=(n, C.OBS_SIZE)).astype(np.float32)
    # Slot validity and one-hot style flags as 0/1 values.
    for lane in range(C.OBS_LANES * C.OBS_SLOTS_PER_LANE):
        at = C.OBS_VEHICLES_AT + lane * C.OBS_SLOT
        obs[:, at] = rng.integers(0, 2, n)
        obs[:, at + 4] = rng.integers(0, 2, n)
    mask = rng.integers(0, 2, size=(n, C.ACTION_COUNT)).astype(np.float32)
    mask[:, C.KEEP] = 1
    return obs, mask


def sim_inputs(count, seed):
    from vecenv import import_sim
    ets2sim = import_sim()
    env = ets2sim.Ets2SimEnv(scenario=4)
    rng = np.random.default_rng(seed)
    obs, info = env.reset(seed=seed)
    o, m = [], []
    for _ in range(count):
        o.append(obs)
        m.append(info["action_mask"].astype(np.float32))
        obs, _, term, trunc, info = env.step(int(rng.choice(np.flatnonzero(info["action_mask"]))))
        if term or trunc:
            obs, info = env.reset()
    env.close()
    return np.stack(o), np.stack(m)


def parity(net, path, sim_samples=0, seed=0, tolerance=1e-4):
    import onnxruntime as ort
    session = ort.InferenceSession(str(path), providers=["CPUExecutionProvider"])
    names = [i.name for i in session.get_inputs()], [o.name for o in session.get_outputs()]
    assert names == ([C.ONNX_OBS, C.ONNX_MASK], [C.ONNX_LOGITS]), names
    rng = np.random.default_rng(seed)
    batches = [random_inputs(n, rng) for n in (1, 7, 256)]
    if sim_samples:
        batches.append(sim_inputs(sim_samples, seed + 1))
    worst, agree, total, ok = 0.0, 0, 0, True
    for obs, mask in batches:
        (onnx_logits,) = session.run([C.ONNX_LOGITS], {C.ONNX_OBS: obs, C.ONNX_MASK: mask})
        with torch.no_grad():
            torch_logits = net.logits(torch.from_numpy(obs), torch.from_numpy(mask)).numpy()
        assert onnx_logits.shape == (len(obs), C.ACTION_COUNT) and onnx_logits.dtype == np.float32
        allowed = mask > 0.5
        ok &= bool(np.all(onnx_logits[~allowed] == C.MASKED_LOGIT))
        worst = max(worst, float(np.abs(onnx_logits[allowed] - torch_logits[allowed]).max()))
        agree += int((onnx_logits.argmax(1) == torch_logits.argmax(1)).sum())
        total += len(obs)
    ok &= worst <= tolerance and agree == total
    print(f"parity: {total} inputs, max |onnx - torch| over allowed logits {worst:.2e} (tolerance {tolerance:.0e}), "
          f"argmax agree {agree}/{total}, masked logits exact {C.MASKED_LOGIT:g}: {'PASS' if ok else 'FAIL'}")
    return ok


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--checkpoint", required=True)
    ap.add_argument("--out", default=None, help="default: next to the checkpoint, policy.onnx")
    ap.add_argument("--sim-samples", type=int, default=200)
    args = ap.parse_args()
    torch.set_num_threads(2)
    net, _ = M.load(args.checkpoint)
    out = args.out or str(pathlib.Path(args.checkpoint).with_name("policy.onnx"))
    path = export(net, out)
    print("exported", path, f"({path.stat().st_size / 1024:.0f} KiB, opset {C.ONNX_OPSET})")
    sys.exit(0 if parity(net, path, args.sim_samples) else 1)


if __name__ == "__main__":
    main()

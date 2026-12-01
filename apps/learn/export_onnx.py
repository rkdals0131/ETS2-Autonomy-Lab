"""ONNX export of a checkpoint (contract C2, docs/38) and a parity check against PyTorch through
onnxruntime.

    python export_onnx.py --checkpoint runs/ppo_bc/final.pt --out runs/ppo_bc/policy.onnx

Inputs obs float32 [N, 118] and mask float32 [N, 7] (1 = allowed), output logits float32 [N, 7]
with masked actions at contract.MASKED_LOGIT; opset 17; metadata_props contract, contract_version,
obs_size, actions, action_set (the checkpoint's: all or lane) and decision_period_s (all from
contract.py). The planner takes argmax(logits).

Parity: random observations in the observation's value range and random masks with keep always
allowed (with the action set applied), at batch sizes 1, 7 and 256, plus observations from the
simulator when --sim-samples > 0; the largest absolute difference of the allowed logits, the
argmax agreement and the metadata read back are printed, and the exit status is 1 when the
check fails. Export and parity run on the CPU (a network on the GPU is copied there), as the
planner runs the model: onnxruntime's CPU provider.
"""
import argparse
import copy
import pathlib
import sys
import warnings

import numpy as np
import torch

import contract as C
import model as M


def on_cpu(net):
    """The network itself when it is on the CPU, else a CPU copy (the export and parity run there)."""
    return net if next(net.parameters()).device.type == "cpu" else copy.deepcopy(net).cpu()


def export(net, path, action_set="all"):
    net = on_cpu(net)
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
    import onnx
    model = onnx.load(str(path))
    del model.metadata_props[:]
    for key, value in C.onnx_metadata(action_set).items():
        entry = model.metadata_props.add()
        entry.key, entry.value = key, value
    onnx.save(model, str(path))
    return path


def read_metadata(path):
    import onnxruntime as ort
    session = ort.InferenceSession(str(path), providers=["CPUExecutionProvider"])
    return dict(session.get_modelmeta().custom_metadata_map)


def random_inputs(n, rng, action_set="all"):
    obs = rng.uniform(-1.5, 1.5, size=(n, C.OBS_SIZE)).astype(np.float32)
    # Slot validity and one-hot style flags as 0/1 values.
    for lane in range(C.OBS_LANES * C.OBS_SLOTS_PER_LANE):
        at = C.OBS_VEHICLES_AT + lane * C.OBS_SLOT
        obs[:, at] = rng.integers(0, 2, n)
        obs[:, at + 4] = rng.integers(0, 2, n)
    mask = rng.integers(0, 2, size=(n, C.ACTION_COUNT)).astype(np.float32)
    mask[:, C.KEEP] = 1
    return obs, C.apply_action_set(mask, action_set)


def sim_inputs(count, seed, action_set="all"):
    from vecenv import import_sim
    ets2sim = import_sim()
    env = ets2sim.Ets2SimEnv(scenario=4, action_set=action_set)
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


def parity(net, path, sim_samples=0, seed=0, tolerance=1e-4, action_set="all", extra=()):
    """extra: more (obs, mask) batches to compare (float32 numpy), e.g. recorded observations."""
    import onnx
    import onnxruntime as ort
    net = on_cpu(net)
    session = ort.InferenceSession(str(path), providers=["CPUExecutionProvider"])
    names =[i.name for i in session.get_inputs()], [o.name for o in session.get_outputs()]
    assert names == ([C.ONNX_OBS, C.ONNX_MASK], [C.ONNX_LOGITS]), names
    shapes = [i.shape for i in session.get_inputs()], [o.shape for o in session.get_outputs()]
    ok = shapes == ([["N", C.OBS_SIZE], ["N", C.ACTION_COUNT]], [["N", C.ACTION_COUNT]])
    opset = max(o.version for o in onnx.load(str(path)).opset_import if o.domain in ("", "ai.onnx"))
    meta = dict(session.get_modelmeta().custom_metadata_map)
    ok &= opset == C.ONNX_OPSET and meta == C.onnx_metadata(action_set)
    rng = np.random.default_rng(seed)
    batches = [random_inputs(n, rng, action_set) for n in (1, 7, 256)]
    if sim_samples:
        batches.append(sim_inputs(sim_samples, seed + 1, action_set))
    batches += [(np.ascontiguousarray(o, dtype=np.float32), np.ascontiguousarray(m, dtype=np.float32)) for o, m in extra]
    worst, agree, total = 0.0, 0, 0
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
          f"argmax agree {agree}/{total}, masked logits exact {C.MASKED_LOGIT:g}, shapes {shapes}, opset {opset}, "
          f"metadata {meta}: {'PASS' if ok else 'FAIL'}")
    return ok


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--checkpoint", required=True)
    ap.add_argument("--out", default=None, help="default: next to the checkpoint, policy.onnx")
    ap.add_argument("--sim-samples", type=int, default=200)
    args = ap.parse_args()
    torch.set_num_threads(2)
    net, data = M.load(args.checkpoint)
    action_set = data["action_set"]
    out = args.out or str(pathlib.Path(args.checkpoint).with_name("policy.onnx"))
    path = export(net, out, action_set)
    arch = M.arch_of(net)
    print("exported", path.resolve(), f"({path.stat().st_size / 1024:.0f} KiB, opset {C.ONNX_OPSET}, action_set {action_set}, "
          f"structure {arch['structure']} {arch['kwargs']}, {M.actor_parameter_count(net)} actor parameters)")
    sys.exit(0 if parity(net, path, args.sim_samples, action_set=action_set) else 1)


if __name__ == "__main__":
    main()

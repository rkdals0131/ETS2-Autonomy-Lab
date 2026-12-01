"""Where PyTorch runs (bc.py, ppo.py, sweep.py, evaluate.py: --device auto|cuda|cpu).

- auto (the default): the GPU when torch.cuda.is_available() and a small product on it works;
  otherwise the CPU, and the log says why (a CPU-only torch build, no device, or the CUDA error).
- cuda: the GPU or an error (a forced device never changes silently). cpu: the CPU.
- A training under auto that hits a CUDA error part way (out of memory: another program such as
  the game took the GPU memory) starts again from its initial weights and random state on the CPU
  (bc.fit), and its log and result say so.
- Matrix products stay full fp32 (no TF32), so a GPU run differs from a CPU run by rounding only.
- What stays on the CPU on purpose: the ONNX export and the latency measurement (onnxruntime on
  the CPU, as the planner runs it), and the one-observation-at-a-time inference of the closed loop
  (evaluate.py, measured faster on the CPU: README).
"""
import torch

CHOICES = ("auto", "cuda", "cpu")


def add_argument(parser, default="auto", help=None):
    parser.add_argument("--device", default=default, choices=CHOICES,
                        help=help or "where PyTorch runs: auto (the GPU when CUDA works, else the CPU), cuda or cpu")


def short(exc, limit=200):
    text = " ".join(str(exc).split())
    return f"{type(exc).__name__}: {text[:limit]}"


def pick(requested="auto", log=print):
    """A torch.device for requested ("auto", "cuda" or "cpu"); under auto a CPU fallback is logged."""
    if requested not in CHOICES:
        raise ValueError(f"device must be one of {CHOICES}")
    if requested == "cpu":
        return torch.device("cpu")
    if not torch.cuda.is_available():
        build = "a CPU-only build" if torch.version.cuda is None else f"CUDA {torch.version.cuda}, no usable device"
        reason = f"CUDA is not available (torch {torch.__version__}, {build})"
    else:
        try:
            torch.backends.cuda.matmul.allow_tf32 = False   # full fp32 products (the default, made explicit)
            x = torch.ones(16, 16, device="cuda")
            float((x @ x).sum())
            reason = None
        except Exception as exc:  # a broken driver or a device another program holds
            reason = f"CUDA failed ({short(exc)})"
    if reason is None:
        return torch.device("cuda")
    if requested == "cuda":
        raise RuntimeError(f"--device cuda: {reason}")
    log(f"device: {reason}; using the CPU")
    return torch.device("cpu")


def describe(device):
    device = torch.device(device)
    if device.type == "cuda":
        return f"cuda ({torch.cuda.get_device_name(device)}, torch {torch.__version__})"
    return f"cpu (torch {torch.__version__}, {torch.get_num_threads()} threads)"


def name(device):
    device = torch.device(device)
    return torch.cuda.get_device_name(device) if device.type == "cuda" else "cpu"


def is_cuda_error(exc):
    """Out of GPU memory or another CUDA, cuBLAS or cuDNN failure."""
    if isinstance(exc, torch.OutOfMemoryError):
        return True
    accelerator = getattr(torch, "AcceleratorError", None)
    if accelerator is not None and isinstance(exc, accelerator):
        return True
    return isinstance(exc, RuntimeError) and any(k in str(exc) for k in ("CUDA", "cuBLAS", "CUBLAS", "cuDNN", "CUDNN"))


def release():
    """Give cached GPU memory back after a failure (no-op without CUDA)."""
    try:
        if torch.cuda.is_available():
            torch.cuda.empty_cache()
    except Exception:
        pass


def of(net):
    """The device of a network's parameters."""
    return next(net.parameters()).device

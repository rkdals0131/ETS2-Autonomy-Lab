"""Measure the road planner in shadow mode and report frame time, solve time and GPU memory by phase."""
from __future__ import annotations

import csv
import ctypes
import json
import os
import statistics
import subprocess
import threading
import time
from datetime import datetime
from pathlib import Path

LEARN = Path(__file__).resolve().parents[1]
ROOT = Path(__file__).resolve().parents[3]
SESSION = "ot_neural_budget"
COLUMNS = ("kind", "phase", "qpc", "wall", "cycle", "late_ms", "wall_ms", "sdf_gpu_ms", "solve_gpu_ms", "branch",
           "reserved_mib", "allocated_mib", "cuda_used_mib", "smi_used_mib", "smi_util_pct")

CRITERION = {
    "process_vram_mib_max": 1024,
    "device_used_mib_max": 7782,
    "wall_ms_p99_max": 50.0,
    "deadline_misses_max": 0,
    "fps_loss_pct_max": 5.0,
    "frame_p99_rise_pct_max": 10.0,
}


def qpc() -> int:
    if os.name != "nt":
        return time.perf_counter_ns()
    v = ctypes.c_int64()
    ctypes.windll.kernel32.QueryPerformanceCounter(ctypes.byref(v))
    return v.value


def qpc_frequency() -> int:
    if os.name != "nt":
        return 10 ** 9
    v = ctypes.c_int64()
    ctypes.windll.kernel32.QueryPerformanceFrequency(ctypes.byref(v))
    return v.value


class CsvLog:
    """budget.csv rows from the loop and the nvidia-smi reader thread."""

    def __init__(self, path: Path):
        self.f = open(path, "w", encoding="utf-8", newline="")
        self.w = csv.DictWriter(self.f, COLUMNS, lineterminator="\n")
        self.w.writeheader()
        self.lock = threading.Lock()
        self.phase = ""

    def row(self, kind: str, **values) -> None:
        r = {"kind": kind, "phase": self.phase, "qpc": qpc(), "wall": datetime.now().isoformat(timespec="milliseconds"), **values}
        with self.lock:
            self.w.writerow(r)
            self.f.flush()

    def start_phase(self, name: str) -> None:
        self.phase = name
        self.row("phase")

    def close(self) -> None:
        self.f.close()


class SmiReader:
    """nvidia-smi's own 1 s loop (-lms), one line per sample."""

    def __init__(self, log: CsvLog):
        self.log = log
        self.proc = subprocess.Popen(["nvidia-smi", "--query-gpu=memory.used,utilization.gpu", "--format=csv,noheader,nounits",
                                      "-lms", "1000"], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
        self.thread = threading.Thread(target=self._read, daemon=True)
        self.thread.start()

    def _read(self) -> None:
        for line in self.proc.stdout:
            parts = [p.strip() for p in line.split(",")]
            if len(parts) == 2 and all(p.isdigit() for p in parts):
                self.log.row("smi", smi_used_mib=int(parts[0]), smi_util_pct=int(parts[1]))

    def stop(self) -> None:
        self.proc.terminate()
        self.thread.join(timeout=5)


def find_presentmon() -> Path | None:
    found = sorted((ROOT / "research" / "tools").glob("PresentMon-*.exe"))
    return found[-1] if found else None


class PresentMon:
    """PresentMon 2.x with --qpc_time: TimeInQPC is the present's QueryPerformanceCounter tick."""

    def __init__(self, exe: Path, process: str, out: Path):
        self.exe = exe
        self.err = open(out.with_suffix(".log"), "w", encoding="utf-8", newline="\n")
        args = [str(exe), "--output_file", str(out), "--qpc_time", "--stop_existing_session", "--session_name", SESSION, "--no_console_stats"]
        if process:
            args[1:1] = ["--process_name", process]
        self.proc = subprocess.Popen(args, stdout=self.err, stderr=subprocess.STDOUT)

    def stop(self) -> None:
        subprocess.run([str(self.exe), "--terminate_existing_session", "--session_name", SESSION], capture_output=True)
        try:
            self.proc.wait(timeout=15)
        except subprocess.TimeoutExpired:
            self.proc.kill()
        self.err.close()


def pct(values: list, q: float) -> float:
    """Nearest-rank on the sorted values: index int(q (n - 1))."""
    v = sorted(values)
    return v[int(q * (len(v) - 1))]


def phases(rows: list) -> list:
    """[(name, start_qpc, end_qpc)] from the phase rows; a phase ends where the next one starts."""
    marks = [(r["phase"], int(r["qpc"])) for r in rows if r["kind"] == "phase"]
    return [(name, t, marks[i + 1][1]) for i, (name, t) in enumerate(marks[:-1])]


def frame_stats(ms: list, gpu_busy: list) -> dict:
    """fps = frames / summed frame time; 1 % low = 1000 / mean of the slowest max(1, n // 100) frame times."""
    if not ms:
        return {"frames": 0}
    slow = sorted(ms)[-max(1, len(ms) // 100):]
    return {"frames": len(ms), "fps": 1000 * len(ms) / sum(ms), "low1_fps": 1000 / statistics.fmean(slow),
            "frame_ms_p99": pct(ms, 0.99), "gpu_busy_ms_p50": statistics.median(gpu_busy) if gpu_busy else None}


def read_presentmon(path: Path, app: str) -> list:
    """[(TimeInQPC, MsBetweenPresents, MsGPUBusy or None)] of one application."""
    out = []
    with open(path, encoding="utf-8-sig", newline="") as f:
        for r in csv.DictReader(f):
            if app and r["Application"].lower() != app.lower():
                continue
            try:
                t, ms = int(r["TimeInQPC"]), float(r["MsBetweenPresents"])
            except (KeyError, ValueError):
                continue
            busy = r.get("MsGPUBusy")
            out.append((t, ms, float(busy) if busy not in (None, "", "NA") else None))
    return out


def split_frames(frames: list, spans: list, settle_ticks: int) -> dict:
    """Frame stats per phase, frames presented from settle_ticks after the phase start to its end."""
    out = {}
    for name, a, b in spans:
        sel = [f for f in frames if a + settle_ticks <= f[0] < b]
        out[name] = frame_stats([f[1] for f in sel], [f[2] for f in sel if f[2] is not None])
    return out


def _stats(values: list) -> dict | None:
    if not values:
        return None
    return {"n": len(values), "median": round(statistics.median(values), 3), "p99": round(pct(values, 0.99), 3), "max": round(max(values), 3)}


def report(out: Path, settle_s: float = 5.0, presentmon: Path | None = None, app: str | None = None) -> dict:
    meta = json.loads((out / "run.json").read_text(encoding="utf-8"))
    freq = meta["qpc_frequency"]
    with open(out / "budget.csv", encoding="utf-8", newline="") as f:
        rows = list(csv.DictReader(f))
    spans = phases(rows)
    cycles = [r for r in rows if r["kind"] == "cycle"]
    smi = [r for r in rows if r["kind"] == "smi"]

    def num(rs, key):
        return [float(r[key]) for r in rs if r.get(key) not in (None, "")]

    def smi_of(prefix):
        return [r for r in smi if r["phase"].startswith(prefix)]
    idle_used = num(smi_of("idle"), "smi_used_mib")
    on_used, off_used = num(smi_of("on"), "smi_used_mib"), num(smi_of("off"), "smi_used_mib")
    vram = {"smi_used_idle_mib": statistics.median(idle_used) if idle_used else None,
            "smi_used_off_mib": statistics.median(off_used) if off_used else None,
            "smi_used_on_max_mib": max(on_used) if on_used else None,
            "torch_reserved_max_mib": max(num(cycles, "reserved_mib"), default=None),
            "torch_allocated_max_mib": max(num(cycles, "allocated_mib"), default=None),
            "smi_util_idle_pct": statistics.median(num(smi_of("idle"), "smi_util_pct")) if idle_used else None,
            "smi_util_off_pct": statistics.median(num(smi_of("off"), "smi_util_pct")) if off_used else None,
            "smi_util_on_pct": statistics.median(num(smi_of("on"), "smi_util_pct")) if on_used else None}
    if vram["smi_used_idle_mib"] is not None and on_used:
        vram["process_mib"] = round(statistics.median(on_used) - vram["smi_used_idle_mib"], 1)
    late = num(cycles, "late_ms")
    wall = num(cycles, "wall_ms")
    solve = {"gpu_ms": _stats(num(cycles, "solve_gpu_ms")), "sdf_gpu_ms": _stats(num(cycles, "sdf_gpu_ms")), "wall_ms": _stats(wall),
             "late_ms": _stats(late),
             "deadline_misses": sum(1 for w, l in zip(wall, late) if w + l > 1000 * meta["config"]["dt"])}
    result = {"folder": str(out), "game_running": meta.get("game_running"), "setup_s": meta.get("setup_s"),
              "fused_vehicle_term": meta.get("fused_vehicle_term"), "solve": solve, "vram": vram,
              "max_reserved_mib": meta.get("max_reserved_mib"), "max_allocated_mib": meta.get("max_allocated_mib")}
    pm_path = presentmon or out / "presentmon.csv"
    if pm_path.exists():
        frames = read_presentmon(pm_path, meta.get("fps_process", "") if app is None else app)
        per = split_frames(frames, spans, int(settle_s * freq))
        result["fps"] = per
        pooled = {}
        for kind in ("off", "on"):
            sel = []
            for name, a, b in spans:
                if name.startswith(kind + "-"):
                    sel += [f for f in frames if a + int(settle_s * freq) <= f[0] < b]
            pooled[kind] = frame_stats([f[1] for f in sel], [f[2] for f in sel if f[2] is not None])
        result["fps_pooled"] = pooled
    result["verdict"] = verdict(result)
    return result


def verdict(r: dict) -> dict:
    c, out = CRITERION, {}
    v, s = r["vram"], r["solve"]
    if v.get("process_mib") is not None:
        out["process_vram"] = v["process_mib"] <= c["process_vram_mib_max"]
    if v.get("smi_used_on_max_mib") is not None:
        out["device_vram"] = v["smi_used_on_max_mib"] <= c["device_used_mib_max"]
    if s["wall_ms"]:
        out["wall_p99"] = s["wall_ms"]["p99"] <= c["wall_ms_p99_max"]
    out["deadlines"] = s["deadline_misses"] <= c["deadline_misses_max"]
    p = r.get("fps_pooled") or {}
    if p.get("off", {}).get("frames") and p.get("on", {}).get("frames"):
        out["fps_loss_pct"] = round(100 * (1 - p["on"]["fps"] / p["off"]["fps"]), 2)
        out["frame_p99_rise_pct"] = round(100 * (p["on"]["frame_ms_p99"] / p["off"]["frame_ms_p99"] - 1), 2)
        out["fps"] = out["fps_loss_pct"] <= c["fps_loss_pct_max"]
        out["frame_p99"] = out["frame_p99_rise_pct"] <= c["frame_p99_rise_pct_max"]
    checks = [k for k in ("process_vram", "device_vram", "wall_p99", "deadlines", "fps", "frame_p99") if k in out]
    out["pass"] = all(out[k] for k in checks) and len(checks) == 6
    out["missing"] = [k for k in ("process_vram", "device_vram", "wall_p99", "deadlines", "fps", "frame_p99") if k not in out]
    return out


def render(r: dict) -> str:
    def f(x, nd=1):
        return "n/a" if x is None else f"{x:.{nd}f}"
    lines = [f"folder {r['folder']}  game_running={r['game_running']}  setup {r['setup_s']} s"]
    s = r["solve"]
    for key in ("gpu_ms", "sdf_gpu_ms", "wall_ms", "late_ms"):
        st = s[key]
        if st:
            lines.append(f"{key:11} n {st['n']:5d}  median {st['median']:7.3f}  p99 {st['p99']:7.3f}  max {st['max']:7.3f}")
    lines.append(f"deadline misses (wall + late > dt): {s['deadline_misses']}")
    v = r["vram"]
    lines.append(f"VRAM (MiB): nvidia-smi idle {f(v['smi_used_idle_mib'])}, off {f(v['smi_used_off_mib'])}, on max {f(v['smi_used_on_max_mib'])}, "
                 f"process {f(v.get('process_mib'))}; torch reserved max {f(r['max_reserved_mib'])}, allocated max {f(r['max_allocated_mib'])}")
    lines.append(f"GPU utilisation (nvidia-smi median %): idle {f(v['smi_util_idle_pct'], 0)}, off {f(v['smi_util_off_pct'], 0)}, "
                 f"on {f(v['smi_util_on_pct'], 0)}; vehicle term fused: {r.get('fused_vehicle_term')}")
    if "fps" in r:
        lines.append(f"{'phase':8} {'frames':>7} {'fps':>7} {'1% low':>7} {'p99 ms':>7} {'GPU busy':>8}")
        for name, st in list(r["fps"].items()) + [("OFF all", r["fps_pooled"]["off"]), ("ON all", r["fps_pooled"]["on"])]:
            if st.get("frames"):
                lines.append(f"{name:8} {st['frames']:7d} {st['fps']:7.1f} {st['low1_fps']:7.1f} {st['frame_ms_p99']:7.2f} {f(st['gpu_busy_ms_p50'], 2):>8}")
            else:
                lines.append(f"{name:8} {0:7d}")
    else:
        lines.append("no presentmon.csv")
    lines.append(f"proposed criterion {json.dumps(CRITERION)}")
    lines.append(f"verdict {json.dumps(r['verdict'])}")
    return "\n".join(lines)


def write_report(out: Path, settle_s: float, presentmon: Path | None = None, app: str | None = None) -> dict:
    r = report(out, settle_s, presentmon, app)
    print(render(r))
    (out / "report.json").write_text(json.dumps(r, indent=1) + "\n", encoding="utf-8", newline="\n")
    return r


def report_main(a) -> int:
    write_report(Path(a.folder), a.settle_s, Path(a.presentmon_csv) if a.presentmon_csv else None, a.app)
    return 0


def add_parser(sub) -> None:
    r = sub.add_parser("budget-report", help="fps per phase from a budget folder's PresentMon log, solve times, VRAM")
    r.add_argument("folder")
    r.add_argument("--settle-s", type=float, default=5.0)
    r.add_argument("--presentmon-csv", help="a PresentMon CSV recorded separately with --qpc_time")
    r.add_argument("--app", help="application name in the PresentMon log; default the run's --fps-process")

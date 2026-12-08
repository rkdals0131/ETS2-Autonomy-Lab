"""GPU budget of the real road MPPI beside the game: the planner's MPPI child (launcher switch "mppi":
"shadow") answers at 10 Hz in ON phases and gets no scenes in OFF phases (the planner's mppi_pause,
ros2 param set), keeping its CUDA context and memory as budget.py's OFF phases do. PresentMon on the game
and nvidia-smi at 1 Hz as budget.py; the child's solve times from /ets2/planning/mppi (its answers, the
planner's sent-to-answered time) become budget.csv's cycle rows, so budget-report reads the folder as it
reads budget.py's.

python -m mppi shadow-budget [--phase-s 60] [--cycles 3]    (apps/learn, with the launcher running)
"""
from __future__ import annotations

import json
import subprocess
import threading
import time
from datetime import datetime
from pathlib import Path

from . import budget as B
from . import gpu_guard

TOPIC = "/ets2/planning/mppi"
DT_S = 0.1


def pixi(*args: str) -> list:
    """A command in the repository's pixi environment (ROS 2, ros2/install over it)."""
    return ["pixi", "run", "--manifest-path", str(B.ROOT / "pixi.toml"), *args]


def set_pause(on: bool) -> str:
    """ros2 param set /ets2_planner mppi_pause; "" when set, else what ros2 said."""
    done = subprocess.run(pixi("ros2", "param", "set", "--timeout", "10", "/ets2_planner", "mppi_pause", "true" if on else "false"),
                          capture_output=True, text=True, encoding="utf-8", errors="replace")
    said = (done.stdout + done.stderr).strip()
    return "" if done.returncode == 0 and "successful" in said.lower() else said or f"exit {done.returncode}"


class Answers:
    """The answers on /ets2/planning/mppi as cycle rows (ros2 topic echo in the pixi environment): wall_ms the
    planner's sent-to-answered time, late_ms the scene's wait before it was sent."""

    def __init__(self, log: B.CsvLog):
        self.log = log
        self.count = 0
        self.proc = subprocess.Popen(pixi("ros2", "topic", "echo", "--full-length", "--field", "data", TOPIC),
                                     stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, encoding="utf-8", errors="replace")
        self.thread = threading.Thread(target=self._read, daemon=True)
        self.thread.start()

    def _read(self) -> None:
        for line in self.proc.stdout:
            line = line.strip()
            if not line.startswith(("'{", '"{', "{")):
                continue
            try:
                m = json.loads(line.strip("'\""))
            except ValueError:
                continue
            if m.get("kind") != "answer" or "solve_ms" not in m:
                continue
            wall = float(m["solve_ms"])
            late = max(0.0, float(m.get("latency_ms", wall)) - wall)
            self.log.row("cycle", cycle=self.count, late_ms=round(late, 3), wall_ms=round(wall, 3), branch=m.get("branch", ""))
            self.count += 1

    def stop(self) -> None:
        self.proc.terminate()
        self.thread.join(timeout=5)


def run(a) -> int:
    running = gpu_guard.game_running()
    out = Path(a.out) if a.out else B.LEARN / "runs" / "mppi_budget" / (datetime.now().strftime("%Y%m%d-%H%M%S") + "-shadow")
    out.mkdir(parents=True, exist_ok=False)
    pm_exe = Path(a.presentmon) if a.presentmon else B.find_presentmon()
    if not a.no_presentmon and (pm_exe is None or not pm_exe.exists()):
        raise SystemExit("PresentMon not found in research/tools; pass --presentmon <exe> or --no-presentmon")
    why = set_pause(True)
    if why:
        raise SystemExit(f"the planner's mppi_pause could not be set (the launcher with the MPPI switch on shadow?): {why}")
    freq = B.qpc_frequency()
    meta = {"started": datetime.now().isoformat(timespec="seconds"), "qpc_frequency": freq, "game_running": running,
            "fps_process": a.fps_process, "phase_s": a.phase_s, "cycles": a.cycles, "source": "planner MPPI child (shadow)",
            "config": {"dt": DT_S}, "criterion": B.CRITERION, "setup_s": None, "fused_vehicle_term": None}
    (out / "run.json").write_text(json.dumps(meta, indent=1) + "\n", encoding="utf-8", newline="\n")
    print(f"shadow budget: {out}", flush=True)
    log = B.CsvLog(out / "budget.csv")
    smi = B.SmiReader(log)
    answers = Answers(log)
    pm = None if a.no_presentmon else B.PresentMon(pm_exe, a.fps_process, out / "presentmon.csv")
    try:
        # No idle phase: the child's CUDA context exists already (VRAM "process" is n/a; nvidia-smi
        # --query-compute-apps shows the child's own memory).
        for c in range(1, a.cycles + 1):
            for phase in ("off", "on"):
                why = set_pause(phase == "off")
                if why:
                    raise SystemExit(f"mppi_pause: {why}")
                name = f"{phase}-{c}"
                log.start_phase(name)
                print(f"{name} {a.phase_s:.0f} s", flush=True)
                time.sleep(a.phase_s)
        log.start_phase("end")
    finally:
        set_pause(False)
        answers.stop()
        if pm:
            pm.stop()
        smi.stop()
        log.close()
        meta["answers"] = answers.count
        (out / "run.json").write_text(json.dumps(meta, indent=1) + "\n", encoding="utf-8", newline="\n")
    B.write_report(out, a.settle_s)
    return 0


def add_parser(sub) -> None:
    s = sub.add_parser("shadow-budget", help="GPU budget of the planner's MPPI child in shadow beside the game (ON/OFF by mppi_pause)")
    s.add_argument("--phase-s", type=float, default=60.0)
    s.add_argument("--cycles", type=int, default=3)
    s.add_argument("--settle-s", type=float, default=5.0, help="frames this long after each phase start are left out")
    s.add_argument("--fps-process", default=gpu_guard.GAME_EXE)
    s.add_argument("--presentmon", help="PresentMon exe; default research/tools/PresentMon-*.exe")
    s.add_argument("--no-presentmon", action="store_true")
    s.add_argument("--out")

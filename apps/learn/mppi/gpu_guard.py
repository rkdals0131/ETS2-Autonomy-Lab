"""No GPU work while the game runs: the game owns the GPU budget."""
from __future__ import annotations

import os
import subprocess

GAME_EXE = "eurotrucks2.exe"


def game_running() -> bool:
    if os.name != "nt":
        return False
    out = subprocess.run(["tasklist", "/FI", f"IMAGENAME eq {GAME_EXE}"], capture_output=True, text=True).stdout
    return GAME_EXE in out


def refuse_while_game_runs(what: str) -> None:
    if game_running():
        raise SystemExit(f"{what}: {GAME_EXE} is running; GPU measurements are for a closed game")

"""Keep offline CUDA work separate from the game."""
from __future__ import annotations

import os
import subprocess

GAME_EXE = "eurotrucks2.exe"


def game_running() -> bool:
    if os.name != "nt":
        return False
    # tasklist writes the console code page even when Python runs in UTF-8 mode.
    out = subprocess.run(["tasklist", "/FI", f"IMAGENAME eq {GAME_EXE}"], capture_output=True, check=True).stdout
    return GAME_EXE.encode("ascii") in out.lower()


def refuse_while_game_runs(what: str) -> None:
    if game_running():
        raise SystemExit(f"{what}: {GAME_EXE} is running; GPU measurements are for a closed game")

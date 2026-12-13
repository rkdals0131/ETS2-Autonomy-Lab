"""No GPU work while the game runs: the game owns the GPU budget. Only the budget measurement opts in."""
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


def refuse_while_game_runs(what: str, next_to_game: bool = False) -> bool:
    """Whether the game runs; exits when it does unless next_to_game."""
    running = game_running()
    if running and not next_to_game:
        raise SystemExit(f"{what}: {GAME_EXE} is running; GPU measurements are for a closed game")
    return running

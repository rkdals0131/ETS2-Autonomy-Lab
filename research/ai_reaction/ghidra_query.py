"""Read-only Ghidra queries on the 1.62.3.3 project for the S56 AI-reaction study.

  py -3 research/ai_reaction/ghidra_query.py decompile 1268A10 ...        # <out>/decomp/<entry>.c
  py -3 research/ai_reaction/ghidra_query.py refs <name> 22AC1E0 ...       # <out>/refs-<name>.csv
  py -3 research/ai_reaction/ghidra_query.py floats <name> 0.25 18.0 ...   # <out>/floats-<name>.csv

Same rules as research/job_target/ghidra_query.py (S41): the project is opened
with -readOnly -noanalysis (nothing is saved, no import), below-normal priority,
one Ghidra at a time (lock file). Scripts are the shared ones in
research/ghidra/scripts or research/ai_reaction/ghidra_scripts. Output goes to
S56_OUT (default %TEMP%/s56/ghidra), not into the repository.
"""
import argparse
import os
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
GHIDRA = ROOT / "research" / "ghidra"
HERE = Path(__file__).resolve().parent
GAME = Path(os.environ.get("ETS2_DIR", r"D:\SteamLibrary\steamapps\common\Euro Truck Simulator 2")) / "bin" / "win_x64" / "eurotrucks2.exe"
OUT = Path(os.environ.get("S56_OUT", Path(os.environ.get("TEMP", ".")) / "s56" / "ghidra"))


def headless():
    def version(path):
        return tuple(int(part) for part in re.findall(r"\d+", path.name.split("_")[1]))
    found = sorted((ROOT / "research" / "tools").glob("ghidra_*_PUBLIC"), key=version)
    if not found:
        raise SystemExit("Ghidra not found in research/tools")
    return found[-1] / "support" / "analyzeHeadless.bat"


def main():
    sys.stdout.reconfigure(errors="replace")
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--version", default="1.62.3.3")
    parser.add_argument("--maxmem", default=os.environ.get("GHIDRA_HEADLESS_MAXMEM", "5G"))
    parser.add_argument("command", choices=["decompile", "refs", "floats", "script"])
    parser.add_argument("args", nargs="+", help="script: <Script.java> <out name> <args...>")
    a = parser.parse_args()
    out = OUT / a.version
    (out / "logs").mkdir(parents=True, exist_ok=True)
    lock = out / "ghidra.lock"
    try:
        fd = os.open(lock, os.O_CREAT | os.O_EXCL | os.O_WRONLY)
    except FileExistsError:
        raise SystemExit(f"another query holds {lock}; delete it if no Ghidra is running")
    os.close(fd)
    try:
        if a.command == "decompile":
            script, sargs = "DecompileFunctions.java", [str(out / "decomp"), *a.args]
        elif a.command == "refs":
            script, sargs = "ReferenceTree.java", [str(out / f"refs-{a.args[0]}.csv"), *a.args[1:]]
        elif a.command == "floats":
            script, sargs = "FloatRefs.java", [str(out / f"floats-{a.args[0]}.csv"), *a.args[1:]]
        else:
            script, sargs = a.args[0], [str(out / a.args[1]), *a.args[2:]]
        # One -scriptPath only (a ';' list does not survive analyzeHeadless.bat): S56's own
        # scripts live in research/ai_reaction/ghidra_scripts, the shared ones in research/ghidra/scripts.
        paths = str(HERE / "ghidra_scripts") if (HERE / "ghidra_scripts" / script).exists() else str(GHIDRA / "scripts")
        command = [str(headless()), str(GHIDRA / "projects"),
                   f"eurotrucks2_{a.version}", "-process", GAME.name, "-noanalysis", "-readOnly",
                   "-scriptPath", paths, "-postScript", script, *sargs,
                   "-log", str(out / "logs" / f"{Path(script).stem}.log")]
        env = dict(os.environ, GHIDRA_HEADLESS_MAXMEM=a.maxmem)
        result = subprocess.run(command, env=env, capture_output=True, text=True, errors="replace",
                                creationflags=subprocess.BELOW_NORMAL_PRIORITY_CLASS)
        for line in result.stdout.splitlines():
            if "(GhidraScript)" in line or "ERROR" in line:
                print(line.strip())
        if result.returncode:
            print(result.stdout[-4000:], result.stderr[-2000:], sep="\n", file=sys.stderr)
            raise SystemExit(result.returncode)
    finally:
        lock.unlink(missing_ok=True)


if __name__ == "__main__":
    main()

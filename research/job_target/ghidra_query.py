"""Read-only Ghidra queries on the 1.62.3.3 project for the S41 static analysis.

  py -3 research/job_target/ghidra_query.py decompile 5FE770 10A7D90 ...   # out/<ver>/s41/decomp/<entry>.c
  py -3 research/job_target/ghidra_query.py refs <name> 235E2D0 ...         # out/<ver>/s41/refs-<name>.csv
  py -3 research/job_target/ghidra_query.py floats <name> 0.55 1.44 ...     # out/<ver>/s41/floats-<name>.csv

The project is opened with -readOnly -noanalysis (nothing is saved), at idle
priority (below normal), one Ghidra at a time (a lock file in the output folder). Scripts are
research/ghidra/scripts/{DecompileFunctions,ReferenceTree,FloatRefs}.java.
Logs go to out/<ver>/s41/logs, not research/ghidra/logs.
"""
import argparse
import os
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
GHIDRA = ROOT / "research" / "ghidra"
GAME = Path(os.environ.get("ETS2_DIR", r"D:\SteamLibrary\steamapps\common\Euro Truck Simulator 2")) / "bin" / "win_x64" / "eurotrucks2.exe"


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
    parser.add_argument("command", choices=["decompile", "refs", "floats"])
    parser.add_argument("args", nargs="+")
    a = parser.parse_args()
    out = GHIDRA / "out" / a.version / "s41"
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
        else:
            script, sargs = "FloatRefs.java", [str(out / f"floats-{a.args[0]}.csv"), *a.args[1:]]
        command = [str(headless()), str(GHIDRA / "projects"),
                   f"eurotrucks2_{a.version}", "-process", GAME.name, "-noanalysis", "-readOnly",
                   "-scriptPath", str(GHIDRA / "scripts"), "-postScript", script, *sargs,
                   "-log", str(out / "logs" / f"{Path(script).stem}.log")]
        env = dict(os.environ, GHIDRA_HEADLESS_MAXMEM=a.maxmem)
        # Java inherits the below-normal class from the batch file's cmd.exe.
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

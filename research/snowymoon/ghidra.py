"""Separate Ghidra project of the snowymoon dxgi.dll proxy, queried headless (read-only analysis).

  py -3 -I research/snowymoon/ghidra.py import                 # copy the DLL to work/, import, full auto-analysis
  py -3 -I research/snowymoon/ghidra.py decompile 1A890 ...    # ghidra/out/decomp/<entry>.c
  py -3 -I research/snowymoon/ghidra.py refs 9850E0 ...        # ghidra/out/refs.csv
  py -3 -I research/snowymoon/ghidra.py --build 2.5.15 import  # the 2026-11-21 build, its own copy and project

--build (default legacy, or SNOWYMOON_BUILD) selects the proxy build, as research/ghidra/ghidra.py
--version does for the game: each build has its own copy work/<copy>, its own project and,
for builds other than legacy, outputs under ghidra/out/<build>/ and logs prefixed <build>-.
legacy is the 2026-10-22 build of README.md sections 1-10 and keeps the original layout.

It reuses the scripts of research/ghidra but never touches the eurotrucks2 projects.
The DLL is not loaded or run; the game folder copy is only read. The copy, the project
and the outputs stay out of Git (.gitignore).
"""
import argparse
import hashlib
import os
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
HERE = ROOT / "research" / "snowymoon"
GHIDRA = HERE / "ghidra"
SCRIPTS = ROOT / "research" / "ghidra" / "scripts"
GAME_BIN = Path(os.environ.get("ETS2_DIR", r"D:\SteamLibrary\steamapps\common\Euro Truck Simulator 2")) / "bin" / "win_x64"
LEGACY = "legacy"
# build -> (file name in the game bin folder when it was copied, copy in work/, sha256, Ghidra project)
BUILDS = {
    LEGACY: ("dxgi.dll.off", "snowymoon_dxgi.bin",
             "d819c16805a9a0ca17f34ef46cc445c5847f32308d10e69bf08f3c1b4779f4dc", "snowymoon_dxgi"),
    "2.5.15": ("dxgi.dll", "snowymoon_dxgi_2.5.15.bin",
               "eacf5af9c08d51281f3e0c5d86e6d2bbe021a066dc275d964e8c43c1a00a0372", "snowymoon_dxgi_2.5.15"),
}
BUILD = os.environ.get("SNOWYMOON_BUILD", LEGACY)  # replaced by --build in main()


def copy_path(build=None):
    return HERE / "work" / BUILDS[build or BUILD][1]


def out_dir():
    return GHIDRA / "out" if BUILD == LEGACY else GHIDRA / "out" / BUILD


def headless():
    found = sorted((ROOT / "research" / "tools").glob("ghidra_*_PUBLIC"))
    if not found:
        raise SystemExit("Ghidra not found in research/tools (see research/README.md)")
    return found[-1] / "support" / "analyzeHeadless.bat"


def run(arguments, log):
    (GHIDRA / "logs").mkdir(parents=True, exist_ok=True)
    env = dict(os.environ, GHIDRA_HEADLESS_MAXMEM=os.environ.get("GHIDRA_HEADLESS_MAXMEM", "12G"))
    log = log if BUILD == LEGACY else f"{BUILD}-{log}"
    command = [str(headless()), str(GHIDRA / "projects"), BUILDS[BUILD][3], *arguments, "-log", str(GHIDRA / "logs" / log)]
    result = subprocess.run(command, env=env, capture_output=True, text=True, errors="replace")
    for line in result.stdout.splitlines():
        if "(GhidraScript)" in line or "ERROR" in line:
            print(line.strip())
    if result.returncode:
        print(result.stdout[-4000:], result.stderr[-2000:], sep="\n", file=sys.stderr)
        raise SystemExit(result.returncode)


def query(script, *arguments):
    run(["-process", copy_path().name, "-noanalysis", "-readOnly", "-scriptPath", str(SCRIPTS),
         "-postScript", script, *arguments], f"{Path(script).stem}.log")


def main():
    global BUILD
    sys.stdout.reconfigure(errors="replace")
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--build", default=BUILD, choices=sorted(BUILDS), help="proxy build (copy, sha256, project)")
    sub = parser.add_subparsers(dest="command", required=True)
    sub.add_parser("import")
    decompile = sub.add_parser("decompile")
    decompile.add_argument("rvas", nargs="+")
    refs = sub.add_parser("refs")
    refs.add_argument("rvas", nargs="+")
    args = parser.parse_args()
    BUILD = args.build
    source_name, _, sha256, _ = BUILDS[BUILD]
    copy = copy_path()
    out = out_dir()
    if args.command == "import":
        if not copy.exists():
            copy.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(GAME_BIN / source_name, copy)
        if hashlib.sha256(copy.read_bytes()).hexdigest() != sha256:
            raise SystemExit(f"{copy} is not the {BUILD} build (sha256 {sha256[:16]}...)")
        (GHIDRA / "projects").mkdir(parents=True, exist_ok=True)
        run(["-import", str(copy), "-loader", "PeLoader", "-max-cpu", str(max(1, (os.cpu_count() or 2) - 2))], "import.log")
    elif args.command == "refs":
        query("ListReferences.java", str(out / "refs.csv"), *args.rvas)
        print((out / "refs.csv").read_text(encoding="utf-8"), end="")
    else:
        query("DecompileFunctions.java", str(out / "decomp"), *args.rvas)


if __name__ == "__main__":
    main()

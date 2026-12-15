"""Run an existing test tool and publish its native JUnit report for the workbench."""
from run_history import filename
from pathlib import Path
import os
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]


def main(tool, *args):
    if tool.startswith('REQ-'):
        from catalog.catalog import test_commands
        commands = list(test_commands(tool))
        if not commands or args:
            raise SystemExit(f'Expected one requirement ID with registered tests: {tool}')
        codes = [main(*cmd) for cmd in commands]
        return next((c for c in codes if c), 0)
    report = filename(tool, '.xml')
    pending = report.with_suffix(".pending")
    if tool in ("city", "portable"):
        build = "apps/sim/build" if tool == "city" else "tests/build"
        cmd = ["ctest", "--test-dir", build, "--no-tests=error", "--output-on-failure",
               *args, "--output-junit", str(pending)]
    elif tool == "gtest":
        if not args or not args[0].isidentifier():
            raise SystemExit("verify gtest <target> [--gtest_filter=Suite.Case]")
        exe = ROOT / "ros2/build/ets2_autonomy" / (args[0] + ".exe")
        cmd = [str(exe), "--gtest_fail_if_no_test_selected", *args[1:], f"--gtest_output=xml:{pending}"]
    elif tool in ("python", "learn"):
        python = sys.executable
        if tool == "learn":
            python = os.environ.get("ETS2_LEARN_PYTHON", ROOT / "apps/learn/.venv-cuda/Scripts/python.exe")
        targets = args or (["tests/python"] if tool == "python" else ["apps/learn/test_interaction.py", "apps/learn/test_traj.py"])
        env_args = ["-E"] if tool == "learn" else []
        cmd = [str(python), *env_args, "-m", "pytest", "-p", "no:cacheprovider", "-q",
               "-o", "junit_family=xunit1",  # pytest record_property
               f"--rootdir={ROOT}", *targets, f"--junitxml={pending}"]
    else:
        raise SystemExit("verify {city|portable|gtest|python|learn} [arguments]")
    code = subprocess.call(cmd, cwd=ROOT)
    if pending.is_file():
        os.replace(pending, report)
        print(report.relative_to(ROOT))
        return code
    print("No JUnit output from", tool, file=sys.stderr)
    return code or 1


if __name__ == "__main__":
    sys.exit(main(*sys.argv[1:]) if sys.argv[1:] else "Choose city, portable, gtest, python or learn")

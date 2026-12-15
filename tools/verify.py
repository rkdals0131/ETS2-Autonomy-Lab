"""Run an existing test tool and publish its native JUnit report for the workbench."""
from run_history import filename
from pathlib import Path
import os
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]


def main(tool, *args):
    if tool == 'ros':
        # Colcon replaces its fixed XML paths even when the next run fails.
        import shutil
        from run_history import OUT
        from xml.etree import ElementTree
        ros = ROOT/'ros2'
        for old in (ros/'build').glob('*/test_results/*/*.gtest.xml'):
            stamp = ElementTree.parse(old).getroot().get('timestamp')
            if stamp:
                dest = OUT/'ros'/old.parent.name/stamp.replace(':','-')/old.name
                if not dest.exists():
                    dest.parent.mkdir(parents=True, exist_ok=True)
                    shutil.copyfile(old, dest)
        result = subprocess.call(['colcon','test','--merge-install','--packages-select',
                                  'ets2_relay','ets2_sensor_degradation','ets2_autonomy'], cwd=ros)
        return result or subprocess.call(['colcon','test-result','--verbose'], cwd=ros)
    if tool=='inventory':
        from catalog.links import check
        if args and args not in (('cpu',),('learn',)):
            raise SystemExit('verify inventory [cpu|learn]')
        return check(native=args[0] if args else 'all')
    if tool in ('links','changed'):
        from catalog.links import check
        return check(tool=='changed')
    if tool.startswith('REQ-'):
        from catalog.catalog import test_commands
        commands = list(test_commands(tool))
        if not commands or args:
            raise SystemExit(f'Expected one requirement ID with registered tests: {tool}')
        codes = [main(*cmd) for cmd in commands]
        return next((c for c in codes if c), 0)
    env = os.environ.copy()
    report = filename(tool, '.xml')
    pending = report.with_suffix(".pending")
    if tool in ("city", "portable"):
        build = "apps/sim/build" if tool == "city" else "tests/build"
        cmd = ["ctest", "--test-dir", build, "--no-tests=error", "--output-on-failure",
               *args, "--output-junit", str(pending)]
    elif tool == "gtest":
        if not args or not args[0].isidentifier():
            raise SystemExit("verify gtest <target> [--gtest_filter=Suite.Case]")
        targets = list((ROOT / "ros2/build").glob("*/" + args[0] + ".exe"))
        if len(targets) != 1:
            raise SystemExit(f"Expected one built GoogleTest target: {args[0]}")
        exe = targets[0]
        # Match the ROS domain used by ament for the registered executable.
        import json
        listing = json.loads(subprocess.check_output(['ctest','--show-only=json-v1'], cwd=exe.parent))
        test = next(t for t in listing['tests'] if t['name'] == args[0])
        for arg in test['command']:
            if arg.startswith('ROS_DOMAIN_ID='):
                env['ROS_DOMAIN_ID'] = arg.split('=',1)[1]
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
    code = subprocess.call(cmd, cwd=ROOT, env=env)
    if pending.is_file():
        from xml.etree import ElementTree
        root = ElementTree.parse(pending)
        os.replace(pending, report)
        if not root.findall(".//testcase"):
            print("No test cases in", report, file=sys.stderr)
            return code or 1
        print(report.relative_to(ROOT))
        return code
    print("No JUnit output from", tool, file=sys.stderr)
    return code or 1


if __name__ == "__main__":
    sys.exit(main(*sys.argv[1:]) if sys.argv[1:] else "Choose city, portable, gtest, python or learn")

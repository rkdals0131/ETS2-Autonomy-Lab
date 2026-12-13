"""GT scene conversion and traffic prediction."""

import multiprocessing
import sys
import traceback


def _run_one(task):
    convert, args = task
    try:
        print(convert(*args), flush=True)
        return 0
    except Exception:
        print(f"{args[0]}: conversion failed", file=sys.stderr)
        traceback.print_exc()
        return 1


def run_recordings(convert, jobs, workers):
    tasks = [(convert, args) for args in jobs]
    if workers <= 1 or len(tasks) <= 1:
        failures = sum(map(_run_one, tasks))
    else:
        with multiprocessing.Pool(min(workers, len(tasks))) as pool:
            failures = sum(pool.imap_unordered(_run_one, tasks))
    return int(failures > 0)

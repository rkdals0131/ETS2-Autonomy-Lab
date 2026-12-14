"""Derive DAgger and Dev-Val plans from the previous two frozen run lists."""
import argparse
import json
from pathlib import Path

from .v3_collect import TRAIN, DEV, RIGS
from .v3_road_data import ROOT


def write_plan(name, runs, model):
    for row in runs:
        row.update(policy="v3", model=str(model.resolve()))
    (ROOT/f"{name}.json").write_text(json.dumps({"runs": runs}, indent=1))
    print(name, len(runs), model)


def visits(round_id, parent):
    train = json.loads(Path("runs/v3-collection-v2/train.json").read_text())["runs"]
    rows = {r["name"]: r for r in train}
    runs = []
    for i, strip in enumerate(TRAIN):
        # Rotate the start segment, speed and rig between rounds, covering each strip.
        rig = RIGS[(i//3+round_id-1) % len(RIGS)]
        r = rows[f"{strip}-{rig}"]
        args = r["args"]
        args[args.index("--seconds")+1] = "30"
        runs.append(r)
    write_plan(f"visited{round_id}", runs, ROOT/f"r{parent}/best.pt")


def evaluate(round_id):
    model = ROOT/f"r{round_id}/best.pt"
    source = json.loads(Path("runs/v3-step0/teacher.json").read_text())["runs"]
    for name in ("raw", "hybrid", "munich-fixed"):
        runs = []
        for row in source:
            if row["strip"] not in DEV or (name == "munich-fixed" and row["strip"] != "s57-munchen"):
                continue
            args = row["args"]+(["--traj-no-lever"] if name == "munich-fixed" else [])
            opts = "--v3-audit --dump-level 1"+(" --v3-hybrid" if name == "hybrid" else "")
            runs.append(dict(row, name=row["base"]+"__v3", args=args, mppi_args=opts))
        write_plan(f"r{round_id}/{name}", runs, model)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("task", choices=("visits", "eval"))
    parser.add_argument("round", type=int, choices=(0, 1, 2))
    parser.add_argument("--parent", type=int, choices=(0, 1), help="last promoted round for visits")
    args = parser.parse_args()
    if args.task == "visits" and not args.round:
        parser.error("visits start with round 1")
    if args.task == "visits":
        visits(args.round, args.round-1 if args.parent is None else args.parent)
    else:
        evaluate(args.round)

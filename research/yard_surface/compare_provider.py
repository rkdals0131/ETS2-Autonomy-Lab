"""Cell-by-cell agreement of the provider's surface fields (C6 yard file, or --export-surface file) with this
prototype's <name>.surface.json, and the prototype's cross-checks (surface.checks) run on both.

    python research/yard_surface/compare_provider.py --out research/yard_surface/out \
        --provider <C6 file or prefab_<uid>.surface.json> [...] [--json <summary.json>] [--rebuild]

Both polygon sets are painted on the prototype's grid (window, 0.25 m cell centres); a cell takes the kind of the last
polygon holding it (polygons in file order). The provider writes water as other.
"""
import argparse
import base64
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import surface as S  # noqa: E402

GROUPS = {"asphalt": "paved", "concrete": "paved", "pavers": "paved", "gravel": "track", "dirt": "track",
          "grass": "grass", "vegetation": "grass", "curb": "curb", "structure": "structure", "other": "other", "water": "other",
          "none": "none"}


def paint(g, polygons, with_kind=True):
    label = np.zeros((g.ny, g.nx), np.int8)
    for p in polygons:
        m = g.polygon_mask(p["outer"])
        if m is None:
            continue
        inside = np.zeros((g.ny, g.nx), bool)
        inside[m] = True
        for h in p["holes"]:
            hm = g.polygon_mask(h)
            if hm is not None:
                inside[hm] = False
        label[inside] = S.K[p["kind"]] if with_kind else 1
    return label


def name_of(path, doc):
    if "company" in doc:
        return os.path.splitext(os.path.basename(path))[0]
    return "prefab_" + doc["prefab_uid"]


def short(chk):
    out = {}
    for k, v in chk.items():
        if isinstance(v, dict) and "n" in v:
            out[k] = {"n": v["n"], "paved": v["paved"], "track": v["track"], "kinds": v["kinds"]}
    for c, v in chk.get("ui_map_polygons", {}).items():
        out["ui_" + c] = {"n": v["n"], "paved": v["paved"], "kinds": dict(list(v["kinds"].items())[:4])}
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "out"))
    ap.add_argument("--provider", nargs="+", required=True)
    ap.add_argument("--json")
    ap.add_argument("--rebuild", action="store_true", help="also run surface.build on the raw dump and compare with its cells")
    ap.add_argument("--cells", nargs="*", default=[], help="with --rebuild: the provider's --surface-cells files, in --provider order")
    a = ap.parse_args()
    summary = []
    for index, path in enumerate(a.provider):
        doc = json.load(open(path, encoding="utf-8"))
        name = name_of(path, doc)
        raw = json.load(open(os.path.join(a.out, "raw", name + ".surface_raw.json"), encoding="utf-8"))
        proto = json.load(open(os.path.join(a.out, name + ".surface.json"), encoding="utf-8"))
        g = S.Grid(proto["window"], proto["cell_m"])
        lp = paint(g, proto["polygons"])
        lc = paint(g, doc.get("surfaces", []))
        either = (lp > 0) | (lc > 0)
        n = int(either.sum())
        same = int(((lp == lc) & either).sum())
        gp = np.vectorize(lambda k: GROUPS[S.KINDS[k]])(lp)
        gc = np.vectorize(lambda k: GROUPS[S.KINDS[k]])(lc)
        same_group = int(((gp == gc) & either).sum())
        pairs = {}
        diff = either & (lp != lc)
        for p, c in zip(lp[diff].tolist(), lc[diff].tolist()):
            key = f"{S.KINDS[p]}->{S.KINDS[c]}"
            pairs[key] = pairs.get(key, 0) + 1
        op = paint(g, [dict(o, kind="structure") for o in proto["overhead"]], False)
        oc = paint(g, doc.get("surface_overhead", []), False)
        union = int(((op > 0) | (oc > 0)).sum())
        inter = int(((op > 0) & (oc > 0)).sum())
        yard = doc if "spots" in doc else None
        if a.rebuild:
            # The prototype's cell kinds before its polygons: how much each polygon set loses on its own.
            _, label, *_ = S.build(raw, proto["cell_m"])
            label = np.where(label == S.K["water"], S.K["other"], label)
            known = (label > 0) | either
            rebuilt = {"cells": int(known.sum()),
                       "prototype_polygons": round(int(((lp == label) & known).sum()) / max(int(known.sum()), 1), 4),
                       "provider_polygons": round(int(((lc == label) & known).sum()) / max(int(known.sum()), 1), 4)}
            d2 = known & (lc != label)
            p2 = {}
            for p, c in zip(label[d2].tolist(), lc[d2].tolist()):
                p2[f"{S.KINDS[p]}->{S.KINDS[c]}"] = p2.get(f"{S.KINDS[p]}->{S.KINDS[c]}", 0) + 1
            rebuilt["provider_differences"] = dict(sorted(p2.items(), key=lambda kv: -kv[1])[:8])
            if index < len(a.cells):
                # The provider's own cells (--export-surface --surface-cells) against the prototype's, cell by cell.
                c = json.load(open(a.cells[index], encoding="utf-8"))
                pc = np.frombuffer(base64.b64decode(c["label"]), np.uint8).reshape(c["ny"], c["nx"]).astype(np.int8)
                pc = np.where(pc == S.K["water"], S.K["other"], pc)
                if pc.shape == label.shape and abs(c["x0"] - g.x0) < 1e-3 and abs(c["y0"] - g.y0) < 1e-3:
                    known_c = (label > 0) | (pc > 0)
                    p3 = {}
                    for p, q in zip(label[known_c & (pc != label)].tolist(), pc[known_c & (pc != label)].tolist()):
                        p3[f"{S.KINDS[p]}->{S.KINDS[q]}"] = p3.get(f"{S.KINDS[p]}->{S.KINDS[q]}", 0) + 1
                    rebuilt["provider_cells"] = {"cells": int(known_c.sum()), "same": int((known_c & (pc == label)).sum()),
                                                 "agree": round(int((known_c & (pc == label)).sum()) / max(int(known_c.sum()), 1), 6),
                                                 "differences": dict(sorted(p3.items(), key=lambda kv: -kv[1])[:8])}
                else:
                    rebuilt["provider_cells"] = {"grid": f"{pc.shape} at {c['x0']},{c['y0']} != {label.shape} at {g.x0},{g.y0}"}
                print(f"  provider cells against prototype cells: {rebuilt['provider_cells']}")
            print(f"{name}: prototype cells before polygons: its polygons {rebuilt['prototype_polygons']}, provider polygons {rebuilt['provider_polygons']}, "
                  f"{rebuilt['provider_differences']}")
        row = {
            "name": name, "cells": n, "agree": round(same / max(n, 1), 4), "agree_group": round(same_group / max(n, 1), 4),
            "differences": dict(sorted(pairs.items(), key=lambda kv: -kv[1])[:8]),
            "overhead_iou": round(inter / union, 4) if union else None,
            "polygons": {"prototype": len(proto["polygons"]), "provider": len(doc.get("surfaces", []))},
            "checks_provider": short(S.checks(raw, yard, g, lc)),
            "checks_prototype_polygons": short(S.checks(raw, yard, g, lp)),
        }
        if a.rebuild:
            row["prototype_cells"] = rebuilt
        summary.append(row)
        print(f"{name}: cells {n}, same kind {row['agree']:.4f}, same group {row['agree_group']:.4f}, overhead IoU {row['overhead_iou']}, "
              f"polygons {row['polygons']}")
        print("  differences", row["differences"])
        for k, v in row["checks_provider"].items():
            p = row["checks_prototype_polygons"].get(k, {})
            print(f"  {k}: provider n={v['n']} paved={v['paved']} track={v.get('track')} {v['kinds']} | prototype paved={p.get('paved')} track={p.get('track')} {p.get('kinds')}")
    if a.json:
        with open(a.json, "w", encoding="utf-8", newline="\n") as f:
            json.dump(summary, f, indent=1)


if __name__ == "__main__":
    main()

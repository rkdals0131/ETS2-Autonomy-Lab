"""Static map objects a truck could hit near a recorded drive: 2D footprints with kind, height band and source.

    apps/learn/.venv-cuda/Scripts/python research/map_objects/map_objects.py <recording folder> [--whole]
        [--game <ETS2 folder>] [--margin-m 25] [--audit-out <dir>] [--raw <raw.json>]

The path is the recorded truck pose (/ets2/ground_truth/ego/pose, read through apps/audit's signals cache) around
each game damage event (20 s before to 5 s after), or the whole drive with --whole. extract/ (C#, TruckLib) reads the
map items near it from the game archives; this script turns them into footprints and writes
research/map_objects/out/<recording>/map_objects.json (format ets2-map-objects, frame_id world: x = SCS X, y = -SCS Z).

Footprint rules (README): faces of prefab models and of model and sign items are sampled every 0.2 m; a sample's
height is taken above the local floor (lowest ground face or road surface within 1.5 m, else the truck's height).
Samples 0.4-4 m above it are structure (prefab) or the item's kind (model, sign); raised paved faces 0.08-0.4 m and
kerb-textured faces 0.05-0.5 m are curb. Curve and building items are their spline widened by the repeated model's
half width. Road railings, sidewalk kerbs and side models are placed from the road look's sizes.
"""
import argparse
import json
import math
from pathlib import Path
import re
import subprocess
import sys

import numpy as np
import contourpy

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent
sys.path.insert(0, str(ROOT / "research" / "yard_surface"))
sys.path.insert(0, str(ROOT / "apps" / "audit"))

GAME = "D:/SteamLibrary/steamapps/common/Euro Truck Simulator 2"
CELL_M = 0.25
SAMPLE_M = 0.2
FLOOR_CELL_M = 1.0
CURB_M, RAISED_M, TOP_M = 0.08, 0.4, 4.0
KERB_LOW_M, KERB_HIGH_M = 0.05, 0.5
ITEM_LOW_M = 0.1

KIND_RULES = [
    ("overhead_line", r"\b(power ?lines?|powerline|trolley|cables?|wires?|catenary)\b"),
    ("vehicle", r"\b(parked|cars?|vehicles?|forklifts?|trucks?|trailers?|bus)\b"),
    ("vegetation", r"\b(trees?|bush\w*|hedge\w*|veget\w*|flowers?|plants?|grass|ivy|palms?|shrubs?)\b"),
    ("barrier", r"\b(barrier\w*|crash|guard ?rails?|jersey|bollards?|cones?|blocks?|bumpers?|stoppers?|boulders?)\b"),
    ("fence", r"\b(fences?|fencing|railings?|gates?|netting|palisade)\b"),
    ("wall", r"\b(walls?|noise|retaining|parapet)\b"),
    ("pole", r"\b(poles?|lamps?|lights?|pylons?|posts?|columns?|pillars?|masts?|semaphores?|hydrants?)\b"),
    ("sign", r"\b(signs?|boards?|billboards?|adverts?|banners?|totems?)\b"),
    ("curb", r"\b(kerbs?|curbs?)\b"),
    ("building", r"\b(buildings?|house|hall|warehouse|shop|factory|garage|shed|hut|tower|silo|tanks?|booth|kiosk|station|church|office|depot|store|barn|roof|canopy|shelter|structure)\b"),
    ("object", r"\b(bins?|containers?|trafo|boxes|pallets?|crates?|benches?|barrels?)\b"),
]


def item_kind(*texts):
    """Kind of a map item from its editor name and model path (first rule that matches)."""
    text = re.sub(r"[_/.\-]", " ", " ".join(t for t in texts if t).lower())
    for kind, pattern in KIND_RULES:
        if re.search(pattern, text):
            return kind
    return "object"


# ---- path --------------------------------------------------------------------------------------------

def recording_path(recording, audit_out, whole, before_s=20.0, after_s=5.0, step_m=2.0):
    """Pose points [[x, y, z], ...] around the damage events (or the whole drive), thinned to step_m, and the
    damage events."""
    import audit
    import audit_detect as dt
    import audit_link as lk
    rec = Path(recording).resolve()
    bag = audit.find_bag(rec)
    out = Path(audit_out) if audit_out else ROOT / "apps" / "audit" / "out" / rec.name
    out.mkdir(parents=True, exist_ok=True)
    sig = dt.Signals(audit.load_signals(bag, out))
    events = lk.damage_events(sig)
    t = sig.t("pose")
    keep = np.zeros(len(t), bool)
    if whole:
        keep[:] = True
    for e in events:
        keep |= (t >= e["t0"] - before_s) & (t <= e["t1"] + after_s)
    x, y, z = sig.f("pose", "x")[keep], sig.f("pose", "y")[keep], sig.f("pose", "z")[keep]
    pts, last = [], None
    for p in zip(x, y, z):
        if not all(map(math.isfinite, p)):
            continue
        if last is None or math.hypot(p[0] - last[0], p[1] - last[1]) >= step_m:
            pts.append([round(float(v), 3) for v in p])
            last = p
    return pts, events


# ---- floor -------------------------------------------------------------------------------------------

class Floor:
    """Lowest ground height per 1 m cell (min over the 3 x 3 cells around it), from ground samples; cells without
    ground take the height of the nearest path point (the truck's pose)."""

    def __init__(self, ground, path):
        g = np.asarray(ground, float).reshape(-1, 3)
        self.keys, self.z = self._reduce(g)
        p = np.asarray(path, float).reshape(-1, 3)
        self.path = p

    @staticmethod
    def _key(ix, iy):
        return (ix.astype(np.int64) + (1 << 30)) * (1 << 31) + (iy.astype(np.int64) + (1 << 30))

    def _reduce(self, g):
        if not len(g):
            return np.zeros(0, np.int64), np.zeros(0)
        ix = np.floor(g[:, 0] / FLOOR_CELL_M).astype(np.int64)
        iy = np.floor(g[:, 1] / FLOOR_CELL_M).astype(np.int64)
        keys, zs = [], []
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                keys.append(self._key(ix + dx, iy + dy))
                zs.append(g[:, 2])
        keys, zs = np.concatenate(keys), np.concatenate(zs)
        order = np.lexsort((zs, keys))
        keys, zs = keys[order], zs[order]
        first = np.r_[True, keys[1:] != keys[:-1]]
        return keys[first], zs[first]

    def at(self, x, y):
        x, y = np.asarray(x, float), np.asarray(y, float)
        out = np.full(len(x), np.nan)
        if len(self.keys):
            k = self._key(np.floor(x / FLOOR_CELL_M).astype(np.int64), np.floor(y / FLOOR_CELL_M).astype(np.int64))
            i = np.clip(np.searchsorted(self.keys, k), 0, len(self.keys) - 1)
            hit = self.keys[i] == k
            out[hit] = self.z[i[hit]]
        miss = np.isnan(out)
        if miss.any() and len(self.path):
            for start in range(0, int(miss.sum()), 4096):
                idx = np.nonzero(miss)[0][start:start + 4096]
                d2 = (x[idx, None] - self.path[None, :, 0]) ** 2 + (y[idx, None] - self.path[None, :, 1]) ** 2
                out[idx] = self.path[np.argmin(d2, axis=1), 2]
        return out


# ---- sampling and footprints ----------------------------------------------------------------------------

def triangles(flat):
    t = np.asarray(flat, float).reshape(-1, 3, 3)
    return t


def sample_triangles(tris, step=SAMPLE_M):
    """Points on triangles (N x 3 x 3) about `step` apart, with the index of the triangle and whether it is
    near-horizontal (|normal z| >= 0.6)."""
    if not len(tris):
        return np.zeros((0, 3)), np.zeros(0, int), np.zeros(0, bool)
    a, b, c = tris[:, 0], tris[:, 1], tris[:, 2]
    n = np.cross(b - a, c - a)
    norm = np.linalg.norm(n, axis=1)
    flat = np.abs(n[:, 2]) >= 0.6 * np.maximum(norm, 1e-12)
    edge = np.max(np.stack([np.linalg.norm(b - a, axis=1), np.linalg.norm(c - b, axis=1), np.linalg.norm(a - c, axis=1)]), axis=0)
    steps = np.clip(np.ceil(edge / step).astype(int), 1, 400)
    pts, idx = [], []
    for s in np.unique(steps):
        sel = np.nonzero(steps == s)[0]
        i, j = np.meshgrid(np.arange(s + 1), np.arange(s + 1))
        m = (i + j) <= s
        u, v = i[m] / s, j[m] / s
        w = 1 - u - v
        p = a[sel, None, :] * w[None, :, None] + b[sel, None, :] * u[None, :, None] + c[sel, None, :] * v[None, :, None]
        pts.append(p.reshape(-1, 3))
        idx.append(np.repeat(sel, len(u)))
    idx = np.concatenate(idx)
    return np.concatenate(pts), idx, flat[idx]


def cell_polygons(xy, cell=CELL_M, min_area=0.06):
    """Outlines of the cells the points fall in: [(outer ring, [holes])], rings N x 2."""
    if not len(xy):
        return []
    ij = np.floor(xy / cell).astype(np.int64)
    i0, j0 = ij.min(axis=0) - 1
    i1, j1 = ij.max(axis=0) + 2
    grid = np.zeros((j1 - j0 + 1, i1 - i0 + 1))
    grid[ij[:, 1] - j0, ij[:, 0] - i0] = 1.0
    xs = (np.arange(i0, i1 + 1) + 0.5) * cell
    ys = (np.arange(j0, j1 + 1) + 0.5) * cell
    gen = contourpy.contour_generator(xs, ys, grid, fill_type=contourpy.FillType.OuterOffset)
    polys, offsets = gen.filled(0.5, 1.5)
    out = []
    for pts, offs in zip(polys, offsets):
        rings = [pts[offs[k]:offs[k + 1]] for k in range(len(offs) - 1)]
        rings = [r[:-1] if len(r) > 1 and np.allclose(r[0], r[-1]) else r for r in rings]
        rings = [r for r in rings if len(r) >= 3]
        if not rings or abs(ring_area(rings[0])) < min_area:
            continue
        out.append((rings[0], [r for r in rings[1:] if abs(ring_area(r)) >= min_area]))
    return out


def ring_area(r):
    x, y = r[:, 0], r[:, 1]
    return 0.5 * float(np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1)))


def band(points, half_width, right=None):
    """Polygon of a polyline widened half_width to its left and `right` (default the same) to its right (ROS plane)."""
    pts = np.asarray([(p[0], p[1]) for p in points], float)
    keep = np.r_[True, np.hypot(*np.diff(pts, axis=0).T) > 1e-3]
    pts = pts[keep]
    if len(pts) < 2:
        return None
    d = np.gradient(pts, axis=0)
    d /= np.maximum(np.linalg.norm(d, axis=1, keepdims=True), 1e-9)
    normal = np.c_[-d[:, 1], d[:, 0]]
    return np.vstack([pts + normal * half_width, (pts - normal * (half_width if right is None else right))[::-1]])


def offset_line(points, lateral):
    """The polyline moved `lateral` m to its left (negative: right), ROS plane, with heights."""
    pts = np.asarray(points, float)
    if len(pts) < 2:
        return None
    d = np.gradient(pts[:, :2], axis=0)
    d /= np.maximum(np.linalg.norm(d, axis=1, keepdims=True), 1e-9)
    normal = np.c_[-d[:, 1], d[:, 0]]
    return np.c_[pts[:, :2] + normal * lateral, pts[:, 2]], d


def entry(kind, source, uid, name, rings, floor_z, h_lo, h_hi, collision=True, **extra):
    outer, holes = rings
    e = {"kind": kind, "source": source, "uid": uid, "name": name, "collision": bool(collision),
         "floor_z": round(float(floor_z), 2), "height_m": [round(float(h_lo), 2), round(float(h_hi), 2)],
         "outer": np.round(outer, 2).tolist(), "holes": [np.round(h, 2).tolist() for h in holes]}
    e.update(extra)
    return e


def footprints(raw, path):
    import surface
    out = []
    # Ground: prefab faces of ground materials, road centrelines widened by the look sizes.
    ground = []
    piece_kinds = []
    for p in raw["prefabs"]:
        for pc in p["pieces"]:
            coll = pc["part"].lower().startswith("coll")
            kind = "collision" if coll else surface.classify(pc["textures"], pc["material"])
            piece_kinds.append(kind)
            if kind in surface.GROUND and pc["visible"]:
                t = triangles(pc["tris"])
                pts, _, flat = sample_triangles(t, 0.5)
                ground.append(pts[flat])
    for r in raw["roads"]:
        hl, hr = road_sizes(r)
        for lat in np.linspace(-hr, hl, 5):
            line = offset_line(r["points"], lat)
            if line is not None:
                ground.append(line[0])
    floor = Floor(np.concatenate(ground) if ground else np.zeros((0, 3)), path)

    k = 0
    for p in raw["prefabs"]:
        cells = {}
        for pc in p["pieces"]:
            kind = piece_kinds[k]
            k += 1
            if kind == "transparent" or (not pc["visible"] and kind != "collision"):
                continue
            pts, _, flat = sample_triangles(triangles(pc["tris"]))
            if not len(pts):
                continue
            h = pts[:, 2] - floor.at(pts[:, 0], pts[:, 1])
            if kind == "collision":
                sel = {"structure": (h > RAISED_M) & (h <= TOP_M)}
            elif kind == "curb":
                sel = {"curb": (h > KERB_LOW_M) & (h <= KERB_HIGH_M), "structure": (h > KERB_HIGH_M) & (h <= TOP_M)}
            elif kind in surface.PAVED:
                sel = {"curb": flat & (h > CURB_M) & (h <= RAISED_M), "structure": (h > RAISED_M) & (h <= TOP_M)}
            elif kind == "vegetation":
                sel = {"vegetation": (h > RAISED_M) & (h <= TOP_M)}
            else:
                sel = {"structure": (h > RAISED_M) & (h <= TOP_M)}
            for what, m in sel.items():
                if m.any():
                    c = cells.setdefault(what, {"xy": [], "h": [], "parts": {}})
                    c["xy"].append(pts[m, :2])
                    c["h"].append(h[m])
                    label = f"{pc['part']}:{pc['material'].rsplit('/', 1)[-1]}" + (" (collision part)" if kind == "collision" else "")
                    c["parts"][label] = c["parts"].get(label, 0) + int(m.sum())
        for what, c in cells.items():
            xy, h = np.concatenate(c["xy"]), np.concatenate(c["h"])
            for rings in cell_polygons(xy):
                inside = points_in(xy, rings[0])
                hh = h[inside] if inside.any() else h
                fz = float(np.median(floor.at(rings[0][:, 0], rings[0][:, 1])))
                parts = sorted(c["parts"].items(), key=lambda kv: -kv[1])[:3]
                out.append(entry(what, "prefab_model", p["uid"], f"{p['unit']} {p['model']}", rings, fz, hh.min(), hh.max(),
                                 parts=[n for n, _ in parts]))
    for m in raw["models"]:
        xy, hs, veg = [], [], 0
        kind = item_kind(m["name"], m["model"])
        for pc in m["pieces"]:
            if not pc["visible"] or pc["part"].lower().startswith("coll"):
                continue
            tk = surface.classify(pc["textures"], pc["material"])
            if tk == "transparent":
                continue
            pts, _, _ = sample_triangles(triangles(pc["tris"]))
            if not len(pts):
                continue
            h = pts[:, 2] - floor.at(pts[:, 0], pts[:, 1])
            sel = (h > ITEM_LOW_M) & (h <= TOP_M)
            xy.append(pts[sel, :2])
            hs.append(h[sel])
            veg += int(sel.sum()) if tk == "vegetation" else 0
        if not xy or not sum(len(a) for a in xy):
            continue
        xy, hs = np.concatenate(xy), np.concatenate(hs)
        if kind == "object" and veg > 0.5 * len(hs):
            kind = "vegetation"
        for rings in cell_polygons(xy):
            fz = float(np.median(floor.at(rings[0][:, 0], rings[0][:, 1])))
            out.append(entry(kind, m["source"], m["uid"], f"{m['name']} {m['model']}", rings, fz, hs.min(), hs.max(), m["collision"],
                             pmc=m.get("pmc", ""), dynamic=bool(m.get("dynamic", False))))
    for ln in raw["lines"]:
        box = ln.get("box")
        if not box:
            continue
        lo, hi = box["min"], box["max"]
        height = hi[1] - max(lo[1], 0.0)
        kind = item_kind(ln["name"], ln["model"])
        if height < ITEM_LOW_M or kind == "overhead_line":
            continue
        # Model space x is to the right of the spline (the model's front is -z).
        poly = band(ln["points"], float(np.clip(-lo[0], 0.05, 4.0)), float(np.clip(hi[0], 0.05, 4.0)))
        if poly is None:
            continue
        fz = float(np.median([p[2] for p in ln["points"]]))
        out.append(entry(kind, ln["source"], ln["uid"], f"{ln['name']} {ln['model']}", (poly, []), fz, max(lo[1], 0.0), hi[1], ln["collision"],
                         note="spline widened by the repeated model's x extent"))
    for r in raw["roads"]:
        out += road_objects(r)
    return out


def points_in(xy, ring):
    from matplotlib.path import Path as MPath
    return MPath(ring).contains_points(xy)


def road_sizes(r):
    """Half widths (left, right) of a road: its template model's x extent (template looks), else the look's
    road_size_left/right around road_offset."""
    boxes = [r[side].get("template_box") for side in ("left", "right") if r[side].get("template_box")]
    if boxes:
        return max(-b["min"][0] for b in boxes), max(b["max"][0] for b in boxes)
    look = r.get("look") or {}

    def num(k, d=0.0):
        try:
            return float(look.get(k, d) or d)
        except ValueError:
            return d
    off = num("road_offset")
    return off / 2 + num("road_size_left", 4.5), off / 2 + num("road_size_right", 4.5)


SIDEWALK_EDGE = r"(^|_)(sw|sidewalk|curb|kerb)(_|$)"


def road_objects(r):
    """Sidewalk kerbs, railings and side models of a road, placed from its template or look sizes."""
    out = []
    look = r.get("look") or {}
    hl, hr = road_sizes(r)

    def num(k):
        try:
            return float(look.get(k, 0) or 0)
        except ValueError:
            return 0.0

    def kerb(lateral, sign, width, what, note):
        line = offset_line(r["points"], lateral + sign * width / 2)
        if line is not None:
            out.append(entry("curb", "road_edge", r["uid"], what, (band(line[0], width / 2), []), float(np.median(line[0][:, 2])), 0.1, 0.2,
                             note=note))
    templated = any(r[side].get("template_box") for side in ("left", "right"))
    for side, sign, half in (("left", 1, hl), ("right", -1, hr)):
        s = r[side]
        shoulder = num(f"shoulder_size_{side}")
        if templated:
            for edge, esign, ehalf in ((s.get("left_edge", ""), 1, hl), (s.get("right_edge", ""), -1, hr)):
                if edge and re.search(SIDEWALK_EDGE, edge):
                    m = re.search(r"(\d+)m", edge)
                    kerb(esign * ehalf, esign, float(m.group(1)) if m else 0.3, f"edge {edge} of {r['look_token']}",
                         "template edge, raised width from the edge name (sidewalk height not read)")
        elif s["sidewalk_material"] and s["sidewalk_size"] != "Meters0":
            kerb(sign * half, sign, 0.3, f"sidewalk kerb {s['sidewalk_material']} {s['sidewalk_size']}", "road edge from the look size")
        for rail in s["railings"]:
            box = rail.get("box")
            if not box:
                continue
            lo, hi = box["min"], box["max"]
            line = offset_line(r["points"], sign * (num("road_offset") + rail["offset"]))
            if line is None:
                continue
            poly = band(line[0], float(np.clip((hi[0] - lo[0]) / 2, 0.1, 1.0)))
            out.append(entry(item_kind(rail["pmd"]) if item_kind(rail["pmd"]) != "object" else "barrier", "road_railing", r["uid"],
                             f"railing {rail['model']} {rail['pmd']}", (poly, []), float(np.median(line[0][:, 2])), max(lo[1], 0.0), hi[1],
                             note="railing offset from road_offset beside the road reference line"))
        for mdl in s["models"]:
            box = mdl.get("box")
            if not box or mdl["distance"] <= 0:
                continue
            lo, hi = box["min"], box["max"]
            if hi[1] < ITEM_LOW_M:
                continue
            line = offset_line(r["points"], sign * (half + shoulder + mdl["offset"]))
            if line is None:
                continue
            pts, d = line
            s_along = np.r_[0, np.cumsum(np.hypot(*np.diff(pts[:, :2], axis=0).T))]
            for at in np.arange(0, s_along[-1] + 1e-6, mdl["distance"]):
                i = min(int(np.searchsorted(s_along, at)), len(pts) - 1)
                c, sn = d[i]
                corners = [(lo[0], lo[2]), (hi[0], lo[2]), (hi[0], hi[2]), (lo[0], hi[2])]
                # Model space: x right, y up, z back.
                ring = np.array([[pts[i, 0] - z * c + x * sn, pts[i, 1] - z * sn - x * c] for x, z in corners])
                out.append(entry(item_kind(mdl["title"], mdl["pmd"]), "road_model", r["uid"], f"{mdl['title']} {mdl['pmd']}", (ring, []),
                                 float(pts[i, 2]), max(lo[1], 0.0), hi[1], note="road edge + shoulder + model offset, every distance m"))
    return out


def run_extractor(game, path_file, raw_file, margin):
    exe = ROOT / "research" / "tools" / "dotnet10" / "dotnet.exe"
    if not exe.exists():
        exe = Path("C:/Users/kikiw/Desktop/ETS2-Autonomy-Lab/research/tools/dotnet10/dotnet.exe")
    dll = HERE / "build" / "extract" / "Release" / "net10.0" / "map_objects_extract.dll"
    cmd = [str(exe), str(dll), "--game", game, "--path", str(path_file), "--out", str(raw_file), "--margin-m", str(margin)]
    print(" ".join(cmd), flush=True)
    subprocess.run(cmd, check=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("recording")
    ap.add_argument("--whole", action="store_true", help="the whole drive, not only around the damage events")
    ap.add_argument("--game", default=GAME)
    ap.add_argument("--margin-m", type=float, default=25.0)
    ap.add_argument("--audit-out", help="apps/audit output folder holding signals.npz (default apps/audit/out/<recording>)")
    ap.add_argument("--raw", help="use this raw.json instead of running the extractor")
    a = ap.parse_args()
    name = Path(a.recording).resolve().name
    out = HERE / "out" / name
    out.mkdir(parents=True, exist_ok=True)
    path, events = recording_path(a.recording, a.audit_out, a.whole)
    if not path:
        print("no damage events and no --whole: nothing to extract")
        return
    path_file = out / "path.json"
    path_file.write_text(json.dumps({"points": path}), encoding="utf-8", newline="\n")
    raw_file = Path(a.raw) if a.raw else out / "raw.json"
    if not a.raw:
        run_extractor(a.game, path_file, raw_file, a.margin_m)
    raw = json.loads(raw_file.read_text(encoding="utf-8"))
    objs = footprints(raw, path)
    kinds = {}
    for o in objs:
        kinds[o["kind"]] = kinds.get(o["kind"], 0) + 1
    doc = {"format": "ets2-map-objects", "version": 0, "frame_id": "world", "recording": name, "margin_m": a.margin_m,
           "whole": a.whole, "damage_events": len(events), "path_points": len(path), "extract_counts": raw.get("counts", {}),
           "kinds": kinds, "objects": objs}
    (out / "map_objects.json").write_text(json.dumps(doc), encoding="utf-8", newline="\n")
    print(f"{len(objs)} footprints {kinds} -> {out / 'map_objects.json'}")


if __name__ == "__main__":
    main()

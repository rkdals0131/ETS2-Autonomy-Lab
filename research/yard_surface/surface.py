"""Surface kinds of a yard, toll plaza or port from the raw dump of extract/ (surface_extract).

    apps/learn/.venv/Scripts/python research/yard_surface/surface.py <name>.surface_raw.json [--yard <C6 file>]
        [--cell 0.25] [--out research/yard_surface/out]

Writes <out>/<name>.surface.json (kind polygons, world frame of C6), <out>/<name>.check.json (independent game
data checked against the kinds) and <out>/<name>.png (overlay).

Kinds come from the texture names of the materials (prefab model pieces, terrain_mat units). Per cell the visible
ground surface is the highest prefab face within RAISED_M of the lowest ground face there; decals and road markings
are transparent; a cell whose only faces are higher is "structure". Cells no prefab covers take the road band (look
lanes) and then the side terrain of roads, terrain items and prefab nodes.
"""
import argparse
import json
import math
import os
import re

import numpy as np
import contourpy
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap

KINDS = ["none", "asphalt", "concrete", "pavers", "curb", "grass", "gravel", "dirt", "vegetation", "water", "other", "structure"]
K = {k: i for i, k in enumerate(KINDS)}
PAVED = {"asphalt", "concrete", "pavers"}
TRACK = PAVED | {"gravel", "dirt"}
GROUND = PAVED | {"grass", "gravel", "dirt"}
COLORS = {"none": "#ffffff", "asphalt": "#4d4d4d", "concrete": "#a9a9a9", "pavers": "#b08968", "curb": "#e07a1f",
          "grass": "#5fae4a", "gravel": "#c9b98f", "dirt": "#8b5a2b", "vegetation": "#1f6b2a", "water": "#3b7dd8",
          "other": "#b05fc4", "structure": "#2b2240"}
RAISED_M = 0.4
BLEND_ALPHA_FIRST = False
OVERHEAD_M = 3.5
CURB_M = 0.08
CURB_WINDOW_M = 3.0

EFFECT_TRANSPARENT = r"decal|shadowonly|\.none\.|invis|lightmap"
RULES = [
    ("transparent", r"decal|/lines|lines_|marking|typo|stripes|shadow|none_umat|/invis|ter_trans"),
    ("water", r"water"),
    ("vegetation", r"vegetation|tree|bush|hedge|leaf|leaves|flower|ivy"),
    ("grass", r"grass|lawn|meadow|countryside|field|moss"),
    ("gravel", r"gravel|pebble|ballast|crushed|stone|rock"),
    ("dirt", r"dirt|soil|sand|mud|ground|earth|clay"),
    ("curb", r"kerb|curb"),
    ("asphalt", r"asphalt|tarmac|^asp_|_asp_"),
    ("concrete", r"concrete|conc_|_conc"),
    ("pavers", r"tile|cobble|paving|pavement|sidewalk|brick|hexagon|pavers|setts"),
]


def classify(textures, extra=""):
    """Kind of a material from the file names of its textures (first that names one wins), then the .mat path or
    editor name; a texture under /material/road/ that names nothing else is road asphalt."""
    effects = [t[7:].lower() for t in textures if t.startswith("effect:")]
    if any(re.search(EFFECT_TRANSPARENT, e) for e in effects):
        return "transparent"
    texts = [t.lower() for t in textures if not t.startswith("effect:")] + [t for t in extra.lower().split(" ") if t]
    for text in texts:
        name = text.rsplit("/", 1)[-1]
        for kind, pattern in RULES:
            if re.search(pattern, name):
                return kind
    if any("/material/road/" in t for t in texts):
        return "asphalt"
    return "other"


class Grid:
    def __init__(self, window, cell):
        self.x0, self.y0, x1, y1 = window
        self.cell = cell
        self.nx = int(math.ceil((x1 - self.x0) / cell))
        self.ny = int(math.ceil((y1 - self.y0) / cell))

    def centers(self, i0, i1, j0, j1):
        xs = self.x0 + (np.arange(i0, i1) + 0.5) * self.cell
        ys = self.y0 + (np.arange(j0, j1) + 0.5) * self.cell
        return np.meshgrid(xs, ys)

    def index(self, x, y):
        return int((x - self.x0) // self.cell), int((y - self.y0) // self.cell)

    def triangle(self, a, b, c):
        """Cells whose centre lies in triangle abc (x, y, z): (j, i) index arrays and z at the centres."""
        xs, ys = (a[0], b[0], c[0]), (a[1], b[1], c[1])
        i0 = max(0, int((min(xs) - self.x0) // self.cell))
        i1 = min(self.nx, int((max(xs) - self.x0) // self.cell) + 1)
        j0 = max(0, int((min(ys) - self.y0) // self.cell))
        j1 = min(self.ny, int((max(ys) - self.y0) // self.cell) + 1)
        if i0 >= i1 or j0 >= j1:
            return None
        X, Y = self.centers(i0, i1, j0, j1)
        det = (b[1] - c[1]) * (a[0] - c[0]) + (c[0] - b[0]) * (a[1] - c[1])
        if abs(det) < 1e-9:
            return None
        l1 = ((b[1] - c[1]) * (X - c[0]) + (c[0] - b[0]) * (Y - c[1])) / det
        l2 = ((c[1] - a[1]) * (X - c[0]) + (a[0] - c[0]) * (Y - c[1])) / det
        l3 = 1 - l1 - l2
        inside = (l1 >= -1e-6) & (l2 >= -1e-6) & (l3 >= -1e-6)
        if not inside.any():
            return None
        jj, ii = np.nonzero(inside)
        z = l1[inside] * a[2] + l2[inside] * b[2] + l3[inside] * c[2]
        self.bary = (l1[inside], l2[inside], l3[inside])
        return jj + j0, ii + i0, z

    def polygon_mask(self, pts):
        """Cells whose centre lies in a simple polygon [(x, y), ...] (even-odd)."""
        from matplotlib.path import Path
        pts = np.asarray(pts)
        if len(pts) < 3:
            return None
        i0 = max(0, int((pts[:, 0].min() - self.x0) // self.cell))
        i1 = min(self.nx, int((pts[:, 0].max() - self.x0) // self.cell) + 1)
        j0 = max(0, int((pts[:, 1].min() - self.y0) // self.cell))
        j1 = min(self.ny, int((pts[:, 1].max() - self.y0) // self.cell) + 1)
        if i0 >= i1 or j0 >= j1:
            return None
        X, Y = self.centers(i0, i1, j0, j1)
        inside = Path(pts).contains_points(np.c_[X.ravel(), Y.ravel()]).reshape(X.shape)
        jj, ii = np.nonzero(inside)
        return jj + j0, ii + i0


def triangles(piece):
    t = piece["tris"]
    for k in range(0, len(t), 9):
        yield t[k:k + 3], t[k + 3:k + 6], t[k + 6:k + 9]


def alphas(piece):
    """Vertex colour alpha of each triangle's three corners (0-255)."""
    c = piece.get("colors") or []
    for k in range(0, len(c), 12):
        yield c[k + 3], c[k + 7], c[k + 11]


def diffuse(textures):
    return [t for t in textures if not t.startswith("effect:") and not re.search(r"_nrm|_height|nrm\.tobj|/flat_|/blank_", t)]


def blend_kinds(pc):
    """Two-texture "weight.weight" shaders blend their first two diffuse textures by the vertex alpha. Returns the
    kinds of (first, second) texture, or None for other shaders."""
    effect = next((t[7:] for t in pc["textures"] if t.startswith("effect:")), "")
    tex = diffuse(pc["textures"])
    if "weight.weight" not in effect or len(tex) < 2:
        return None
    k0, k1 = classify([tex[0]]), classify([tex[1]])
    return None if k0 == k1 else (k0, k1)


def min_filter(a, radius):
    out = a.copy()
    for axis in (0, 1):
        src = out.copy()
        for s in range(1, radius + 1):
            for sh in (s, -s):
                rolled = np.roll(src, sh, axis=axis)
                if axis == 0:
                    if sh > 0: rolled[:sh, :] = np.inf
                    else: rolled[sh:, :] = np.inf
                else:
                    if sh > 0: rolled[:, :sh] = np.inf
                    else: rolled[:, sh:] = np.inf
                out = np.minimum(out, rolled)
    return out


def fill_nearest(a, iterations=400):
    """NaN cells take the mean of their filled 4-neighbours, repeated (ground height under buildings)."""
    a = a.copy()
    for _ in range(iterations):
        nan = np.isnan(a)
        if not nan.any():
            break
        acc = np.zeros_like(a); cnt = np.zeros_like(a)
        for sh, ax in ((1, 0), (-1, 0), (1, 1), (-1, 1)):
            r = np.roll(a, sh, axis=ax)
            ok = ~np.isnan(r)
            acc[ok] += r[ok]; cnt[ok] += 1
        upd = nan & (cnt > 0)
        if not upd.any():
            break
        a[upd] = acc[upd] / cnt[upd]
    return a


def offset_band(points, left, right):
    """Polygon of a centreline widened `left` m to its left and `right` m to its right (ROS plane)."""
    pts = np.asarray([(p[0], p[1]) for p in points], float)
    if len(pts) < 2:
        return None
    d = np.gradient(pts, axis=0)
    n = np.linalg.norm(d, axis=1, keepdims=True)
    n[n == 0] = 1
    d /= n
    normal = np.c_[-d[:, 1], d[:, 0]]
    return np.vstack([pts + normal * left, (pts - normal * right)[::-1]])


def road_half_widths(look):
    """Paved half widths (left, right) of a road look: AI lanes are 4.5 m apart on both sides of road_offset."""
    if not look:
        return 4.5, 4.5
    def count(name):
        v = look.get(name, "")
        return len([s for s in v.split(";") if s.strip()]) if v else 0
    off = float(look.get("road_offset", "0") or 0)
    nl, nr = count("lanes_left"), count("lanes_right")
    if nl and nr:
        return off + 4.5 * nl, off + 4.5 * nr
    n = nl or nr
    return 4.5 * n / 2 + max(off, 0), 4.5 * n / 2 - min(off, 0)


def douglas_peucker(pts, tol):
    if len(pts) < 4:
        return pts
    a, b = pts[0], pts[-1]
    ab = b - a
    L = np.hypot(*ab)
    if L < 1e-9:
        d = np.hypot(*(pts - a).T)
    else:
        d = np.abs(ab[0] * (pts[:, 1] - a[1]) - ab[1] * (pts[:, 0] - a[0])) / L
    k = int(np.argmax(d))
    if d[k] <= tol:
        return np.array([a, b])
    return np.vstack([douglas_peucker(pts[:k + 1], tol)[:-1], douglas_peucker(pts[k:], tol)])


def simplify_ring(ring, tol):
    ring = np.asarray(ring)
    if len(ring) > 1 and np.allclose(ring[0], ring[-1]):
        ring = ring[:-1]
    if len(ring) < 4:
        return ring
    k = len(ring) // 2
    out = np.vstack([douglas_peucker(np.vstack([ring[:k + 1]]), tol)[:-1], douglas_peucker(np.vstack([ring[k:], ring[:1]]), tol)[:-1]])
    return out


def ring_area(r):
    x, y = r[:, 0], r[:, 1]
    return 0.5 * float(np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1)))


def build(raw, cell):
    g = Grid(raw["window"], cell)
    terrain_kind = {k: classify(v["textures"], v["name"] + " " + v["path"]) for k, v in raw["terrain_materials"].items()}
    ground = np.full((g.ny, g.nx), np.nan)
    pieces = []
    for p in raw["prefabs"]:
        for pc in p["pieces"]:
            # Parts named coll* are collision meshes drawn with a placeholder material; they are not rendered.
            if not pc["visible"] or not pc["tris"] or pc["part"].lower().startswith("coll"):
                continue
            kind = classify(pc["textures"], pc["material"])
            pieces.append((p, pc, kind))
            pair = blend_kinds(pc)
            if kind in GROUND or (pair and (pair[0] in GROUND or pair[1] in GROUND)):
                for a, b, c in triangles(pc):
                    r = g.triangle(a, b, c)
                    if r is None: continue
                    jj, ii, z = r
                    cur = ground[jj, ii]
                    ground[jj, ii] = np.where(np.isnan(cur) | (z < cur), z, cur)
    floor = fill_nearest(ground)
    if np.isnan(floor).all():
        floor[:] = 0
    floor[np.isnan(floor)] = np.nanmedian(floor)

    top = np.full((g.ny, g.nx), -np.inf)
    label = np.zeros((g.ny, g.nx), np.int8)
    raised = np.zeros((g.ny, g.nx), bool)
    solid = np.zeros((g.ny, g.nx), bool)
    material_of = {}
    for p, pc, kind in pieces:
        if kind == "transparent":
            continue
        pair = blend_kinds(pc)
        for (a, b, c), al in zip(triangles(pc), alphas(pc) if pair else iter(lambda: None, 0)):
            r = g.triangle(a, b, c)
            if r is None: continue
            jj, ii, z = r
            cell_kind = np.full(len(jj), K[kind], np.int8)
            if pair:
                l1, l2, l3 = g.bary
                w = l1 * al[0] + l2 * al[1] + l3 * al[2]
                first = w >= 128 if BLEND_ALPHA_FIRST else w < 128
                cell_kind = np.where(first, K[pair[0]], K[pair[1]]).astype(np.int8)
            level = z - floor[jj, ii]
            low = level <= RAISED_M
            block = ~low & (level <= OVERHEAD_M)
            raised[jj[~low & ~block], ii[~low & ~block]] = True
            solid[jj[block], ii[block]] = True
            jj, ii, z, cell_kind = jj[low], ii[low], z[low], cell_kind[low]
            better = z > top[jj, ii]
            jj, ii, z, cell_kind = jj[better], ii[better], z[better], cell_kind[better]
            top[jj, ii] = z
            label[jj, ii] = cell_kind
            for k in (pair or (kind,)):
                material_of[k] = material_of.get(k, set()) | {pc["textures"][0] if pc["textures"] else pc["material"]}
    covered = label > 0
    label[solid | (~covered & raised)] = K["structure"]
    covered = label > 0

    # Raised paved faces next to a lower floor: curbs and kerbed islands.
    z = np.where(covered, top, np.inf)
    local_floor = min_filter(z, int(round(CURB_WINDOW_M / cell)))
    paved = np.isin(label, [K[k] for k in PAVED])
    with np.errstate(invalid="ignore"):
        rise = np.where(np.isfinite(top) & np.isfinite(local_floor), top - local_floor, 0.0)
    curb = paved & (rise > CURB_M) & (rise <= RAISED_M)
    label[curb] = K["curb"]

    # Overhead faces (roofs, canopies) do not change the ground kind; they are kept as a separate mask.
    overhead = raised & covered

    # Cells no prefab covers: road bands, then the terrain quads beside roads, terrain items and prefab nodes.
    free = label == 0
    fill = np.zeros_like(label)
    road_mask = np.zeros_like(free)
    for r in raw["roads"]:
        hl, hr = road_half_widths(r.get("look"))
        band = offset_band(r["points"], hl, hr)
        m = g.polygon_mask(band) if band is not None else None
        if m is not None:
            fill[m] = K["asphalt"]
            road_mask[m] = True
        terrain_quads(g, fill, r["points"], r["left"], hl, +1, terrain_kind)
        terrain_quads(g, fill, r["points"], r["right"], hr, -1, terrain_kind)
    for t in raw["terrains"]:
        terrain_quads(g, fill, t["points"], t["left"], 0, +1, terrain_kind)
        terrain_quads(g, fill, t["points"], t["right"], 0, -1, terrain_kind)
    for p in raw["prefabs"]:
        cx, cy = np.mean([n["position"][0] for n in p["nodes"]]), np.mean([n["position"][1] for n in p["nodes"]])
        for n in p["nodes"]:
            pts = n["terrain_points"]
            if len(pts) < 2:
                continue
            a, b = np.asarray(pts[0][:2]), np.asarray(pts[-1][:2])
            d = b - a
            left = np.array([-d[1], d[0]])
            mid = (a + b) / 2
            sign = +1 if np.dot(left, mid - np.array([cx, cy])) > 0 else -1
            terrain_quads(g, fill, pts, n["terrain"], 0, sign, terrain_kind)
    label[free] = fill[free]
    label = despeckle(label)
    origin =np.where(free, np.where(fill > 0, 2, 0), 1)  # 1 prefab model, 2 road/terrain band, 0 nothing
    return g, label, top, floor, origin, overhead, terrain_kind, {k: sorted(v) for k, v in material_of.items()}


def despeckle(label):
    """A cell that at most one of its 8 neighbours shares takes the kind 6 or more neighbours share (faces of
    two materials at nearly the same height alternate cell by cell)."""
    counts = np.zeros((len(KINDS),) + label.shape, np.int8)
    pad = np.pad(label, 1, mode="edge")
    h, w = label.shape
    for dj in (0, 1, 2):
        for di in (0, 1, 2):
            if dj == 1 and di == 1:
                continue
            nb = pad[dj:dj + h, di:di + w]
            for k in range(len(KINDS)):
                counts[k] += nb == k
    own = np.take_along_axis(counts, label[None].astype(np.int64), 0)[0]
    best = counts.argmax(0)
    swap = (own <= 1) & (counts.max(0) >= 6)
    out = label.copy()
    out[swap] = best[swap]
    return out


def row_edges(size, rows):
    """Outer distances of terrain quad rows: the editor's row width sequence when it gives `rows` rows for `size`,
    otherwise equal rows (both layouts occur in 1.62 map data)."""
    seq, edges, total = [1, 1, 1, 2, 6, 6, 10, 10, 10, 20, 40, 50, 50, 50, 100], [0.0], 0.0
    k = 0
    while total < size:
        total += seq[min(k, len(seq) - 1)]
        edges.append(min(total, size))
        k += 1
    if len(edges) - 1 == rows:
        return edges
    return [size * i / rows for i in range(rows + 1)]


def terrain_quads(g, fill, points, side, inner, sign, terrain_kind):
    """Paint the quads of one terrain side into `fill` where it is still empty. Row 0 touches the item edge `inner`
    m from the centreline; columns split the centreline evenly; sign +1 is the item's left."""
    rows, cols, size = side["rows"], side["cols"], side["size"]
    if rows == 0 or cols == 0 or size <= 0 or len(side["quads"]) != rows * cols:
        return
    pts = resample(points, 0.5)
    if len(pts) < 2:
        return
    edges = row_edges(size, rows)
    s = np.r_[0, np.cumsum(np.hypot(*np.diff(pts, axis=0).T))]
    d = np.gradient(pts, axis=0)
    d /= np.maximum(np.linalg.norm(d, axis=1, keepdims=True), 1e-9)
    normal = np.c_[-d[:, 1], d[:, 0]] * sign
    for r in range(rows):
        for c in range(cols):
            main, blend, opacity = side["quads"][r * cols + c]
            idx = blend if opacity >= 8 else main
            if idx >= len(side["materials"]):
                continue
            kind = terrain_kind.get(side["materials"][idx], "other")
            if kind == "transparent":
                continue
            sel = (s >= s[-1] * c / cols - 1e-6) & (s <= s[-1] * (c + 1) / cols + 1e-6)
            seg, nseg = pts[sel], normal[sel]
            if len(seg) < 2:
                continue
            poly = np.vstack([seg + nseg * (inner + edges[r]), (seg + nseg * (inner + edges[r + 1]))[::-1]])
            m = g.polygon_mask(poly)
            if m is None:
                continue
            jj, ii = m
            keep = fill[jj, ii] == 0
            fill[jj[keep], ii[keep]] = K[kind]


def polygons(g, label, tol):
    out = []
    x = g.x0 + (np.arange(g.nx) + 0.5) * g.cell
    y = g.y0 + (np.arange(g.ny) + 0.5) * g.cell
    for kind in KINDS[1:]:
        mask = (label == K[kind]).astype(float)
        if mask.sum() * g.cell ** 2 < 1.0:
            continue
        gen = contourpy.contour_generator(x, y, mask, fill_type=contourpy.FillType.OuterOffset)
        polys, offsets = gen.filled(0.5, 1.5)
        for pts, offs in zip(polys, offsets):
            rings = [simplify_ring(pts[offs[i]:offs[i + 1]], tol) for i in range(len(offs) - 1)]
            rings = [r for r in rings if len(r) >= 3]
            if not rings or abs(ring_area(rings[0])) < 1.0:
                continue
            rings = [rings[0]] + [r for r in rings[1:] if abs(ring_area(r)) >= 1.0]
            area = abs(ring_area(rings[0])) - sum(abs(ring_area(r)) for r in rings[1:])
            out.append({"kind": kind, "area_m2": round(area, 1),
                        "outer": np.round(rings[0], 2).tolist(), "holes": [np.round(r, 2).tolist() for r in rings[1:]]})
    return out


def sample(g, label, x, y):
    i, j = g.index(x, y)
    if 0 <= i < g.nx and 0 <= j < g.ny:
        return KINDS[label[j, i]]
    return "outside"


def resample(points, step):
    pts = np.asarray([(p[0], p[1]) for p in points], float)
    if len(pts) < 2:
        return pts
    seg = np.hypot(*np.diff(pts, axis=0).T)
    s = np.r_[0, np.cumsum(seg)]
    t = np.arange(0, s[-1] + 1e-9, step)
    return np.c_[np.interp(t, s, pts[:, 0]), np.interp(t, s, pts[:, 1])]


def tally(kinds):
    out = {}
    for k in kinds:
        out[k] = out.get(k, 0) + 1
    n = max(1, len(kinds))
    return {"n": len(kinds), "paved": round(sum(v for k, v in out.items() if k in PAVED) / n, 4),
            "track": round(sum(v for k, v in out.items() if k in TRACK) / n, 4),
            "kinds": dict(sorted(out.items(), key=lambda kv: -kv[1]))}


def checks(raw, yard, g, label):
    res = {}
    target = next(p for p in raw["prefabs"] if p["target"])
    pts = []
    for c in target["nav_curves"]:
        for x, y in resample(c["points"], 0.5):
            pts.append(sample(g, label, x, y))
    res["nav_curves_target"] = tally(pts)
    bad = []
    for c in target["nav_curves"]:
        for x, y in resample(c["points"], 0.5):
            k = sample(g, label, x, y)
            if k not in TRACK:
                bad.append([round(x, 2), round(y, 2), k, c["index"], c["allowed"]])
    res["nav_curves_off_track"] = bad
    others = []
    for p in raw["prefabs"]:
        if p["target"]: continue
        for c in p["nav_curves"]:
            for x, y in resample(c["points"], 0.5):
                k = sample(g, label, x, y)
                if k != "outside": others.append(k)
    res["nav_curves_other_prefabs"] = tally(others)
    # Descriptor UI map polygons (colour bits: Light 1, Dark 2, Green 4) against the kinds inside them.
    mps = target["map_points"]
    by_color = {}
    seen = set()
    for m in mps:
        if m["road_size"] != "Polygon" or m["index"] in seen:
            continue
        ring, cur = [], m["index"]
        while cur not in seen:
            seen.add(cur); ring.append(mps[cur]["position"][:2])
            nxt = [n for n in mps[cur]["neighbors"] if n not in seen and mps[n]["road_size"] == "Polygon"]
            if not nxt: break
            cur = nxt[0]
        mask = g.polygon_mask(ring)
        if mask is None: continue
        color = {1: "light", 2: "dark", 4: "green"}.get(m["color"] & 7, f"c{m['color'] & 7}")
        by_color.setdefault(color, []).extend(KINDS[v] for v in label[mask])
    res["ui_map_polygons"] = {c: tally(v) for c, v in by_color.items()}
    if yard:
        spot_kinds, per_spot = [], []
        for s in yard["spots"]:
            c, sn = math.cos(s["yaw"]), math.sin(s["yaw"])
            ks = []
            for a in np.arange(0.5, 13.6, 0.5):
                for b in (-1.2, 0, 1.2):
                    ks.append(sample(g, label, s["x"] + a * c - b * sn, s["y"] + a * sn + b * c))
            spot_kinds += ks
            t = tally(ks)
            per_spot.append({"index": s["index"], "depot": s["depot"], "difficulty": s["difficulty"], "paved": t["paved"], "track": t["track"], "kinds": t["kinds"]})
        res["spots"] = tally(spot_kinds)
        res["spots_each"] = per_spot
        lane_kinds = []
        for e in yard["entrances"]:
            for ln in e.get("lanes_in", []):
                p = ln["pts"][-5:]
                lane_kinds += [sample(g, label, x, y) for x, y in p]
        res["entrance_lanes_last_8m"] = tally(lane_kinds)
        inside = []
        for o in yard["outlines"]:
            m = g.polygon_mask(o)
            if m is not None: inside += [KINDS[v] for v in label[m]]
        res["c6_outline"] = tally(inside)
    return res


def draw(path, raw, yard, g, label, overhead, chk, title):
    fig, ax = plt.subplots(figsize=(14, 14 * g.ny / max(g.nx, 1) + 0.6), dpi=110)
    cmap = ListedColormap([COLORS[k] for k in KINDS])
    ax.imshow(label, origin="lower", cmap=cmap, vmin=-0.5, vmax=len(KINDS) - 0.5, interpolation="nearest",
              extent=(g.x0, g.x0 + g.nx * g.cell, g.y0, g.y0 + g.ny * g.cell))
    ext = (g.x0, g.x0 + g.nx * g.cell, g.y0, g.y0 + g.ny * g.cell)
    ax.contourf(np.linspace(ext[0], ext[1], g.nx), np.linspace(ext[2], ext[3], g.ny), overhead.astype(float), levels=[0.5, 1.5],
                colors="none", hatches=["////"])
    for p in raw["prefabs"]:
        for c in p["nav_curves"]:
            pts = np.asarray([q[:2] for q in c["points"]])
            ax.plot(pts[:, 0], pts[:, 1], color="#00e5ff" if p["target"] else "#7fd3e0", lw=0.6)
    bad = np.asarray([b[:2] for b in chk["nav_curves_off_track"]]) if chk["nav_curves_off_track"] else np.zeros((0, 2))
    extra = []
    if len(bad):
        extra.append(ax.scatter(bad[:, 0], bad[:, 1], s=6, color="red", zorder=5, label="nav curve off paved/gravel/dirt"))
    for r in raw["roads"]:
        pts = np.asarray([q[:2] for q in r["points"]])
        ax.plot(pts[:, 0], pts[:, 1], color="#ffd400", lw=0.6, ls="--")
    if yard:
        for o in yard["outlines"]:
            o = np.asarray(o + [o[0]])
            ax.plot(o[:, 0], o[:, 1], color="#ff8c00", lw=1.4)
        for o, col in zip(yard["obstacles"], yard["obstacle_colors"]):
            o = np.asarray(o + [o[0]])
            ax.plot(o[:, 0], o[:, 1], color="#ff3df5" if col & 7 == 4 else "#ffffff", lw=0.9)
        for s in yard["spots"]:
            c, sn = math.cos(s["yaw"]), math.sin(s["yaw"])
            box = [(0, 1.275), (13.6, 1.275), (13.6, -1.275), (0, -1.275), (0, 1.275)]
            bx = [(s["x"] + a * c - b * sn, s["y"] + a * sn + b * c) for a, b in box]
            bx = np.asarray(bx)
            ax.plot(bx[:, 0], bx[:, 1], color="#ffffff" if s["depot"] == "unload" else "#00ff6a", lw=1.0)
        for e in yard["entrances"]:
            ax.annotate("", xy=(e["x"] + 8 * math.cos(e["yaw_in"]), e["y"] + 8 * math.sin(e["yaw_in"])), xytext=(e["x"], e["y"]),
                        arrowprops=dict(arrowstyle="->", color="#ff2020", lw=2))
    from matplotlib.patches import Patch
    present = sorted(set(label.ravel().tolist()))
    handles = [Patch(color=COLORS[KINDS[k]], label=KINDS[k]) for k in present if k]
    handles.append(Patch(facecolor="none", hatch="////", label="overhead (> 3.5 m)"))
    ax.legend(handles=handles + extra, loc="upper right", fontsize=8, framealpha=0.85)
    ax.set_title(title, fontsize=9)
    ax.set_aspect("equal")
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("raw")
    ap.add_argument("--yard")
    ap.add_argument("--cell", type=float, default=0.25)
    ap.add_argument("--blend", choices=["alpha-first", "alpha-second"], default="alpha-second",
                    help="which texture of a two-texture weight shader a high vertex alpha shows")
    ap.add_argument("--out", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "out"))
    a = ap.parse_args()
    global BLEND_ALPHA_FIRST
    BLEND_ALPHA_FIRST = a.blend == "alpha-first"
    raw = json.load(open(a.raw, encoding="utf-8"))
    yard = json.load(open(a.yard, encoding="utf-8")) if a.yard else None
    g, label, top, floor, origin, overhead, terrain_kind, mats = build(raw, a.cell)
    polys = polygons(g, label, tol=a.cell * 0.6)
    over = polygons(g, np.where(overhead, K["structure"], 0).astype(np.int8), tol=a.cell * 0.6)
    chk = checks(raw, yard, g, label)
    name = raw["name"]
    os.makedirs(a.out, exist_ok=True)
    areas = {k: round(float((label == K[k]).sum()) * a.cell ** 2, 1) for k in KINDS[1:]}
    target = next(p for p in raw["prefabs"] if p["target"])
    surface = {"format": "ets2-yard-surface", "version": 0, "frame_id": "world", "name": name, "target_prefab": raw["target_prefab"],
               "model": target["model"], "cell_m": a.cell, "window": raw["window"], "kinds": KINDS[1:], "area_m2": areas,
               "materials_by_kind": mats, "polygons": polys,
               "overhead": [{"area_m2": o["area_m2"], "outer": o["outer"], "holes": o["holes"]} for o in over],
               "source_area_m2": {"prefab_model": round(float((origin == 1).sum()) * a.cell ** 2, 1),
                                  "road_or_terrain_quads": round(float((origin == 2).sum()) * a.cell ** 2, 1)}}
    with open(os.path.join(a.out, name + ".surface.json"), "w", encoding="utf-8", newline="\n") as f:
        json.dump(surface, f)
    with open(os.path.join(a.out, name + ".check.json"), "w", encoding="utf-8", newline="\n") as f:
        json.dump({"name": name, "areas_m2": areas, "checks": chk}, f, indent=1)
    title = f"{name}  model {target['model']}  cell {a.cell} m"
    draw(os.path.join(a.out, name + ".png"), raw, yard, g, label, overhead, chk, title)
    print(name, "areas_m2", {k: v for k, v in areas.items() if v})
    for k, v in chk.items():
        if isinstance(v, dict) and "n" in v:
            print(f"  {k}: n={v['n']} paved={v['paved']} track={v['track']} {v['kinds']}")
    for c, v in chk.get("ui_map_polygons", {}).items():
        print(f"  ui_map {c}: n={v['n']} paved={v['paved']} {v['kinds']}")
    for s in chk.get("spots_each", []):
        if s["track"] < 0.95:
            print(f"  spot {s['index']} {s['depot']} {s['difficulty']}: track={s['track']} {s['kinds']}")


if __name__ == "__main__":
    main()

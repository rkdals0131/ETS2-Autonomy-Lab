"""Offline decoding of a `world_probe.py --once --paths` dump: what the game keeps for each AI
vehicle about the way ahead (path items = lane objects, path rules = rule objects on them).

  py -3 research/ai_path_decode.py research/live/<day>-world-probe/paths-HHMMSS.json
        [--map <provider --dump-junction-near JSON>] [--quiet]

Writes <input stem>.decoded.json beside the input and prints a summary. No game, no memory reads.

What it does (every reading below is checked against the dump and the result is in "checks"):
  - Path items. One entry per item, in path order: kind by vtable (traffic_road_lane /
    traffic_prefab_part), length f32 +0x70, the traffic item it belongs to (+0x78), the two
    array_dyn headers (+0x18, +0x48; size/capacity), the start of the item along the path
    (sum of the lengths before it), the vehicles whose lists hold the same object, and the words
    not yet understood (+0x08..+0x17, +0x40, +0x74 bytes, and +0x80.. when the dump has them).
  - Path rules. The dumped window (0xA0 bytes) holds the rule object and its neighbour in the
    same pool. The object size per rule type is taken from the dump itself: (1) the smallest
    address step between two rule objects of the same type (they come from arrays of equal
    objects), confirmed by (2) the first 8-aligned offset >= 0x18 whose word is the primary vtable
    of a rule object (the neighbour starts there). The secondary vtable at +0x10 is not a
    boundary. The object is cut at that size; the rest of the window is ignored.
  - Field tables. Per rule type and per 4-byte offset: how the values are distributed over all
    objects of that type (zero / image pointer / pointer to one of the vehicle's own path items /
    other heap pointer / float / small integer / other bits), and the reading with its
    confidence: "certain" (holds for every object of the dump and, where a map is given, matches
    the map), "likely" (holds in the dump, map match partial or not possible), "unknown".
  - Relations: rule -> path item (+0x18), whether +0x20/+0x28 lie on that item, whether the
    item's +0x48 array size equals the number of rules that point to it, rule list order,
    priority reset spans, intersection slot pairs.
  - --map: the provider's `--dump-junction-near` JSON (prefabs, navigation curves with points,
    intersection records). Prefab curves are joined into chains (a curve joins its predecessor
    when that is its only predecessor and it is the predecessor's only successor); prefab path
    items are matched to chains by length and by the geometry of the path (adjacent prefab items
    touch, a road item between two prefab items is about as long as the gap, the first item lies
    under the vehicle in its direction), then again with the constraint that items sharing one
    +0x78 traffic item lie in one prefab or in prefabs joined node to node. Rules on matched
    items are compared with the curves: PriorityModifier, Blinker, intersection records,
    SemaphoreId, curvature from the curve points, TrafficRule tokens.
"""
import argparse
import collections
import json
import math
from pathlib import Path
import struct
import sys

USER_MIN, USER_MAX = 0x10000, 0x7FFFFFFF0000
FLT_MAX = struct.unpack("<f", b"\xff\xff\x7f\x7f")[0]

ITEM_KINDS = {"0x24141e0": "road_lane", "0x2414ca0": "prefab_part"}  # vtable RVA (1.62.3.3) -> kind; types 0x500000 / 0x600000
ITEM_LENGTH, ITEM_TRAFFIC_ITEM, ITEM_ARRAYS = 0x70, 0x78, (0x18, 0x48)

# Readings per rule type: offset -> (name, format, confidence, note). The confidence written here
# is the one the data supports; the checks in the output say on how many objects it holds.
COMMON = {
    0x00: ("vtable", "ptr", "certain", "primary vtable; its type getter gives the rule type"),
    0x08: ("flag_u8", "u8", "likely", "low byte is 0 in every object; bytes +0x09..+0x0F are leftover heap bytes"),
    0x10: ("vtable2", "ptr", "certain", "second vtable (one per type); not an object boundary"),
    0x18: ("path_item", "ptr", "certain", "the path item (lane object) the rule lies on; always one of the vehicle's own items"),
    0x20: ("start_m", "f32", "certain", "start of the rule span along that item, metres from the item start"),
    0x28: ("length_m", "f32", "certain", "length of the span along the item (FLT_MAX = open end)"),
}
READINGS = {
    "speed_limit": {
        0x30: ("source", "ptr", "likely", "shared object per limit value (same pointer, same limit)"),
        0x38: ("limit_mps", "f32", "likely", "speed limit m/s (36.11 = 130 km/h, 8.33 = 30 km/h, 0 = none)"),
        0x40: ("u32_40", "u32", "unknown", "0xFFFFFFFF in every object"),
        0x44: ("mask_44", "u32", "unknown", "255 or 511; 511 goes with limit 0"),
    },
    "priority_modifier": {
        0x30: ("source", "ptr", "unknown", "0, or one shared object when +0x38 is -1"),
        0x38: ("priority", "i32", "certain", "the curve's PriorityModifier (12/6/5/3); 0 = reset span after it; -1 with a source object"),
        0x3C: ("u32_3c", "u32", "unknown", "7 with a priority, 0 with the reset, 1 with -1"),
    },
    "vehicle_lights_modifier": {
        0x30: ("zero_30", "ptr", "unknown", "0 in every object"),
        0x38: ("blinker", "u32", "certain", "2 = left, 3 = right (map Blinker 4 = left, 2 = right)"),
    },
    "intersection_slot": {
        0x30: ("link_a", "ptr", "likely", "list node: points to +0x30 of the other slot of the same conflict"),
        0x38: ("link_b", "ptr", "likely", "list node: the other slot's +0x30"),
        0x40: ("intersection", "ptr", "likely", "shared traffic object of type 0x5000 intersection (one per conflict)"),
        0x48: ("curve", "u32", "certain", "navigation curve index of the intersection record in the prefab descriptor"),
        0x4C: ("curve_start_m", "f32", "certain", "start of the slot on that curve = max(0, record position - radius)"),
        0x50: ("curve_length_m", "f32", "certain", "same as +0x28"),
        0x58: ("ptr_58", "ptr", "unknown", "0 or a heap pointer"),
        0x60: ("ptr_60", "ptr", "unknown", "0 or a heap pointer (sometimes equal to +0x58)"),
        0x68: ("u32_68", "u32", "unknown", "small integer 0-4"),
        0x70: ("u32_70", "u32", "unknown", "0 or 1"),
    },
    "traffic_curvature": {
        0x30: ("curvature_a", "f32", "likely", "signed curvature 1/m (left +) at the span start"),
        0x34: ("curvature_b", "f32", "likely", "signed curvature 1/m at the span end or extreme"),
        0x38: ("d_38", "f32", "unknown", "a distance within the span (half or all of +0x28)"),
        0x3C: ("curvature_c", "f32", "unknown", "a curvature value"),
        0x40: ("f32_40", "f32", "unknown", "3.25, 2.25 or 2.025"),
    },
    "traffic_semaphore_stop_point": {
        0x30: ("semaphore_part", "ptr", "likely", "interior pointer (+0x18) of the semaphore rule object"),
        0x38: ("semaphore_rule", "ptr", "likely", "the semaphore rule object (e.g. 0x3000 automatic_barrier)"),
        0x40: ("ptr_40", "ptr", "unknown", "heap pointer self+0x80"),
    },
    "traffic_item_property": {
        0x30: ("source", "ptr", "unknown", "shared heap object"),
        0x38: ("vtable_38", "ptr", "unknown", "pointer into the image (a vtable)"),
        0x40: ("u32_40", "u32", "unknown", "16 or 17"),
    },
}


ITEM_READINGS = [
    ("+0x00", "vtable", "certain", "kind: rva 0x24141e0 = traffic_road_lane (type 0x500000), 0x2414ca0 = traffic_prefab_part (0x600000), by the type getter"),
    ("+0x08..+0x17", None, "unknown", "+0x10 u32 stays the same along runs of the path and changes where the road class changes; "
                                      "the other bytes look like leftover heap bytes (text fragments, floats of other objects)"),
    ("+0x18", "array_dyn", "likely", "array {vtable rva 0x2225d40, data, size, capacity} + allocator +0x38; size 0-3; "
                                     "the number of actors on the lane fits the 12 vehicles of the dump only in part (contents in the next dump)"),
    ("+0x40", "u64", "unknown", "0x00003b0000f7c17d in every item of the dump"),
    ("+0x48", "array_dyn", "likely", "the rules lying on this item: size >= rules seen on 64/64 items (equal where the vehicle lists cover the item)"),
    ("+0x70", "length_m", "certain", "f32 length; equals the joined navigation curves of the prefab (map) or the road gap"),
    ("+0x74", "u8", "unknown", "0 on prefab parts, 0/2/9 on roads"),
    ("+0x75", "u8 flags", "unknown", "0xC0-0xC8 on prefab parts, 0x04-0x24 on roads; bit 0 / bit 1 follow entry / exit node on 92 of 108"),
    ("+0x76", "u8 nibbles", "certain", "low nibble = map node index + 1 where the part enters the prefab (0 = inside), high nibble = the same for the exit; 108/108 with the map"),
    ("+0x77", "u8", "unknown", "0-2"),
    ("+0x78", "traffic_item", "certain", "the traffic_road (0x100000) / traffic_prefab (0x200000) object; one per map item (all parts of one prefab share it)"),
    ("+0x80..+0xF0", None, "unknown", "not in the 2026-12-01 dump; prefab part objects are 0xF0 apart in memory, road lanes 0x80"),
]


def u32(b, o):
    return struct.unpack_from("<I", b, o)[0]


def i32(b, o):
    return struct.unpack_from("<i", b, o)[0]


def f32(b, o):
    return struct.unpack_from("<f", b, o)[0]


def u64(b, o):
    return struct.unpack_from("<Q", b, o)[0]


def rnd(x, n=3):
    return round(x, n) if isinstance(x, float) and math.isfinite(x) else (repr(x) if isinstance(x, float) else x)


class Dump:
    def __init__(self, doc):
        meta = doc.get("metadata", {})
        self.base = int(meta.get("module_base", "0x0"), 16)
        self.image_size = int(meta.get("image_size", "0x0"), 16)
        self.vehicles, self.item_extra = [], {}
        self.traffic_items = doc.get("traffic_items", {})
        for v in doc.get("vehicles", []):
            name = v.get("vehicle_id_name") or v["address"]
            if any(x["name"] == name for x in self.vehicles) or sum(x.get("vehicle_id_name") == name for x in doc["vehicles"]) > 1:
                name = f"{name}@{v['address']}"  # two vehicles of one model: names stay unique
            self.vehicles.append(self._vehicle(v, name, v.get("placement"), v))
        for p in doc.get("player_objects", []):
            if "path_items" in p or "path_rules" in p:
                self.vehicles.append(self._vehicle(p, "player:" + p["role"], p.get("placement"), p))
        self.items, self.rules = {}, {}
        for v in self.vehicles:
            for a, b in v["items"]:
                self.items.setdefault(a, b)
            for a, t, b in v["rules"]:
                self.rules.setdefault(a, (t, b))
        self.rule_vtables = {u64(b, 0) for t, b in self.rules.values()}

    def _vehicle(self, v, name, placement, src):
        # Dumps from 2026-12-01 on carry bytes [0x80, 0x100) as "tail" and the array elements.
        items = [(int(e["address"], 16), bytes.fromhex(e["hex"]) + (bytes.fromhex(e["tail"]["hex"]) if "tail" in e and len(e["hex"]) == 0x100 else b""))
                 for e in src.get("path_items", {}).get("entries", []) if "hex" in e]
        for e in src.get("path_items", {}).get("entries", []):
            if "arrays" in e or "traffic_item" in e:
                self.item_extra.setdefault(int(e["address"], 16), {"arrays": e.get("arrays"), "traffic_item": e.get("traffic_item")})
        rules = [(int(r["object"]["address"], 16), r.get("rule_type_name"), bytes.fromhex(r["object"]["hex"]))
                 for r in src.get("path_rules", {}).get("entries", []) if r.get("object", {}).get("hex")]
        xyz = (placement or {}).get("world_xyz")
        return {"name": name, "address": src.get("address"), "speed_mps": src.get("speed_mps"),
                "ros": [xyz[0], -xyz[2]] if xyz else None, "heading_deg": heading(placement), "items": items,
                "rules": rules, "extended": {k: src[k] for k in ("path_items", "path_rules") if k in src}}

    def in_image(self, value):
        return self.base <= value < self.base + self.image_size

    def rva(self, value):
        return hex(value - self.base)


def heading(placement):
    """Heading on the ROS plane (degrees, +x = 0, counter-clockwise) from the SCS quaternion (forward -Z)."""
    if not placement or "quaternion_wxyz" not in placement:
        return None
    w, x, y, z = placement["quaternion_wxyz"]
    fx, fz = -2 * (x * z + w * y), -(1 - 2 * (x * x + y * y))
    return round(math.degrees(math.atan2(-fz, fx)), 1)


# -- object sizes -------------------------------------------------------------------------------
def rule_sizes(dump):
    """Per rule type: the address steps between objects of that type (< 0x200), the boundary found in
    the window (first word >= 0x18 that is a rule primary vtable), and the size used."""
    by_type = collections.defaultdict(list)
    for a, (t, b) in dump.rules.items():
        by_type[t].append((a, b))
    out = {}
    for t, objs in by_type.items():
        addrs = sorted(a for a, _ in objs)
        steps = collections.Counter(b - a for a, b in zip(addrs, addrs[1:]) if 0 < b - a < 0x200)
        bounds = collections.Counter()
        for _, b in objs:
            k = next((o for o in range(0x18, len(b) - 7, 8) if u64(b, o) in dump.rule_vtables), None)
            bounds[k] += 1
        window = min(len(b) for _, b in objs)
        step = min(steps) if steps else None
        bound = min((k for k in bounds if k is not None), default=None)
        # Weakest evidence: the first pointer into the image at >= 0x18 (some other class starts there).
        other = collections.Counter(next((o for o in range(0x18, len(b) - 7, 8) if dump.in_image(u64(b, o))), None)
                                    for _, b in objs)
        other_bound = min((k for k in other if k is not None), default=None)
        if step is not None and step <= window and (bound is None or bound == step):
            size, how = step, "address step between objects of this type" + (" = first rule vtable in the window" if bound else "")
        elif len(objs) < 3 and other_bound is not None:
            size, how = other_bound, (f"fewer than 3 objects: cut at the first image pointer at >= 0x18 (another class); "
                                      f"first rule vtable {hx(bound)}, smallest address step {hx(step)}: size not settled")
        elif bound is not None:
            size, how = bound, f"first rule vtable in the window (smallest address step {hx(step)})"
        elif other_bound is not None:
            size, how = other_bound, (f"first image pointer at >= 0x18 in the window (another class); smallest address step "
                                      f"{hx(step)} is larger than the window")
        else:
            size, how = window, "no boundary in the window; whole window kept"
        out[t] = {"objects": len(objs), "size": hx(size), "how": how,
                  "address_steps": {hx(k): n for k, n in sorted(steps.items())},
                  "window_boundaries": {hx(k) if k is not None else "none": n for k, n in sorted(bounds.items(), key=lambda x: (x[0] is None, x[0] or 0))}}
    return out


def hx(v):
    return None if v is None else hex(v)


# -- field tables -------------------------------------------------------------------------------
def classify4(dump, b, o, own_items):
    """Class of the 4 bytes at o: pointer halves are classed by their 8-byte word."""
    w = u64(b, o - o % 8)
    if w and (w in dump.items or w in dump.rules):
        return "ptr_hi" if o % 8 else ("own_path_item" if w in own_items else ("other_path_item" if w in dump.items else "rule_ptr"))
    if o % 8 == 0 or w > 0xFFFFFFFF:
        if w and dump.in_image(w):
            return "image_ptr" if o % 8 == 0 else "ptr_hi"
        if USER_MIN <= w < USER_MAX and w % 4 == 0 and (w >> 32) and 0x100 <= (w >> 32) < 0x8000:
            if o % 8:
                return "ptr_hi"
            return "own_path_item" if w in own_items else ("other_path_item" if w in dump.items else "heap_ptr")
    v, f = u32(b, o), f32(b, o)
    if v == 0:
        return "zero"
    if v == 0xFFFFFFFF:
        return "all_ones"
    if v == 0x7F7FFFFF:
        return "flt_max"
    if v < 0x10000:
        return "small_int"
    if math.isfinite(f) and 1e-3 <= abs(f) < 1e6:
        return "float"
    return "other_bits"


def field_tables(dump, sizes):
    by_type = collections.defaultdict(list)
    for v in dump.vehicles:
        own = {a for a, _ in v["items"]}
        seen = set()
        for a, t, b in v["rules"]:
            if a not in seen:
                seen.add(a)
                by_type[t].append((a, b, own))
    unique = {t: list({a: (a, b, own) for a, b, own in objs}.values()) for t, objs in by_type.items()}
    tables = {}
    for t, objs in unique.items():
        size = int(sizes[t]["size"], 16)
        readings = {**COMMON, **READINGS.get(t, {})}
        rows = []
        for o in range(0, size, 4):
            classes = collections.Counter(classify4(dump, b, o, own) for _, b, own in objs)
            values = collections.Counter()
            for _, b, own in objs:
                c = classify4(dump, b, o, own)
                if c == "float":
                    values[rnd(f32(b, o))] += 1
                elif c in ("small_int", "zero", "all_ones", "flt_max"):
                    values[i32(b, o) if c != "flt_max" else "FLT_MAX"] += 1
                elif c == "image_ptr":
                    values["rva " + dump.rva(u64(b, o))] += 1
            row = {"off": hx(o), "classes": dict(classes.most_common())}
            if values:
                row["values"] = {str(k): n for k, n in values.most_common(8)}
                row["distinct_values"] = len(values)
            floats = [f32(b, o) for _, b, own in objs if classify4(dump, b, o, own) == "float"]
            if floats:
                row["float_range"] = [rnd(min(floats)), rnd(max(floats))]
            if o in readings:
                name, fmt, conf, note = readings[o]
                row.update(name=name, format=fmt, confidence=conf, reading=note)
            elif o % 8 == 4 and (o - 4) in readings and readings[o - 4][1] == "ptr":
                row.update(name=readings[o - 4][0] + "_hi", confidence="certain", reading="upper half of the pointer")
            else:
                mixed = len(classes) >= 3 and classes.most_common(1)[0][1] < 0.8 * len(objs)
                row.update(name=None, confidence="unknown",
                           reading="leftover heap bytes (mixed classes, not set by the rule)" if mixed else "not read")
            rows.append(row)
        tables[t] = {"objects": len(objs), "size": sizes[t]["size"], "fields": rows}
    return tables


# -- per vehicle --------------------------------------------------------------------------------
def item_entry(dump, i, a, b, s0, holders):
    vt = dump.rva(u64(b, 0))
    kind = ITEM_KINDS.get(vt, "unknown")
    length = f32(b, ITEM_LENGTH)
    arrays = {}
    for at in ITEM_ARRAYS:
        arrays[hx(at)] = {"data": hx(u64(b, at + 8)), "size": u64(b, at + 0x10), "capacity": u64(b, at + 0x18),
                          "vtable_rva": dump.rva(u64(b, at)) if dump.in_image(u64(b, at)) else hx(u64(b, at))}
    raw = {"+0x08": [rnd(f32(b, 8), 6), rnd(f32(b, 12), 6)], "+0x08_u16": list(struct.unpack_from("<4H", b, 8)),
           "+0x10_u32": hx(u32(b, 0x10)), "+0x14": [hx(u32(b, 0x14)), rnd(f32(b, 0x14), 6)],
           "+0x14_u16": list(struct.unpack_from("<2H", b, 0x14)), "+0x40": hx(u64(b, 0x40)),
           "+0x74_bytes": list(b[0x74:0x78])}
    if len(b) > 0x80:
        raw["+0x80.."] = b[0x80:].hex()
    out = {"index": i, "address": hx(a), "kind": kind, "vtable_rva": vt, "length_m": rnd(length), "path_s": rnd(s0),
           "traffic_item": hx(u64(b, ITEM_TRAFFIC_ITEM)), "arrays": arrays,
           "shared_with": sorted(n for n in holders if n), "raw": raw}
    extra = dump.item_extra.get(a)
    if extra:  # what the extended probe saw behind the pointers
        for off, arr in (extra.get("arrays") or {}).items():
            if off in arrays and isinstance(arr, dict):
                arrays[off]["elements"] = [{k: e[k] for k in ("u64", "kind", "vtable_rva", "traffic_type", "rule_index",
                                                               "path_item_index", "into_rule", "actor") if k in e}
                                           for e in arr.get("elements", [])]
        ti = dump.traffic_items.get(extra.get("traffic_item") or "")
        if ti:
            out["traffic_item_type"] = ti.get("traffic_type")
            out["map_item"] = ti.get("map_item") or ti.get("self_kdop_like")
    return out


def rule_entry(dump, t, a, b, size, item_index, items):
    out = {"type": t, "address": hx(a)}
    item = u64(b, 0x18)
    idx = item_index.get(item)
    out["item_index"] = idx
    out["start_m"], out["length_m"] = rnd(f32(b, 0x20)), ("open" if u32(b, 0x28) == 0x7F7FFFFF else rnd(f32(b, 0x28)))
    if idx is not None and isinstance(out["start_m"], float):
        out["path_s"] = rnd(items[idx]["path_s"] + out["start_m"])
    vals = {}
    for o, (name, fmt, conf, _) in READINGS.get(t, {}).items():
        if o + 4 > size:
            continue
        if fmt == "ptr":
            w = u64(b, o)
            vals[name] = None if w == 0 else ("rva " + dump.rva(w) if dump.in_image(w) else hx(w))
        elif fmt == "f32":
            vals[name] = rnd(f32(b, o), 4)
        elif fmt == "i32":
            vals[name] = i32(b, o)
        else:
            vals[name] = u32(b, o)
    out["values"] = vals
    return out


def vehicles_out(dump, sizes):
    holders = collections.defaultdict(set)
    for v in dump.vehicles:
        for a, _ in v["items"]:
            holders[a].add(v["name"])
    result = []
    for v in dump.vehicles:
        s, items = 0.0, []
        for i, (a, b) in enumerate(v["items"]):
            items.append(item_entry(dump, i, a, b, s, holders[a] - {v["name"]}))
            length = f32(b, ITEM_LENGTH)
            s += length if math.isfinite(length) else 0
        item_index = {a: i for i, (a, _) in enumerate(v["items"])}
        rules = [rule_entry(dump, t, a, b, int(sizes[t]["size"], 16), item_index, items) for a, t, b in v["rules"]]
        result.append({"name": v["name"], "address": v["address"], "ros": v["ros"], "heading_deg": v["heading_deg"],
                       "speed_mps": v["speed_mps"], "path_length_m": rnd(s), "items": items, "rules": rules})
    return result


# -- relations ----------------------------------------------------------------------------------
def check(name, ok, total, note, examples=None):
    out = {"check": name, "holds": ok, "of": total, "note": note}
    if examples:
        out["exceptions"] = examples[:6]
    return out


def relations(dump, vehicles):
    checks = []
    n = ok = 0
    bad = []
    for v in dump.vehicles:
        own = {a for a, _ in v["items"]}
        for a, t, b in v["rules"]:
            n += 1
            if u64(b, 0x18) in own:
                ok += 1
            else:
                bad.append(f"{v['name']} {t} {hx(a)}")
    checks.append(check("rule +0x18 is one of the same vehicle's path items", ok, n,
                        "a rule lies on one path item; the rule carries the pointer, not an index", bad))
    n = ok = 0
    bad = []
    for v in vehicles:
        lengths = [it["length_m"] for it in v["items"]]
        for r in v["rules"]:
            if r["item_index"] is None or not isinstance(r["start_m"], float):
                continue
            n += 1
            L = lengths[r["item_index"]]
            end = r["start_m"] + (r["length_m"] if isinstance(r["length_m"], float) else 0)
            past_end_ok = (r["type"] == "priority_modifier" and r["values"].get("priority") in (0, -1)) or r["type"] == "traffic_item_property"
            within = -0.01 <= r["start_m"] <= L + 0.01 and (past_end_ok or end <= L + 0.02 or r["length_m"] == "open")
            if within:
                ok += 1
            else:
                bad.append(f"{v['name']} {r['type']} start {r['start_m']} len {r['length_m']} on item {r['item_index']} ({L} m)")
    checks.append(check("rule span [+0x20, +0x20 + +0x28] lies on its item (item-local metres, not path metres)", ok, n,
                        "priority resets (0 / -1, 50 m) and traffic_item_property (200 m) may run past the item end", bad))
    rules_on = collections.Counter(u64(b, 0x18) for _, (t, b) in dump.rules.items())
    n = ok = 0
    bad = []
    full = 0
    for a, b in dump.items.items():
        size = u64(b, 0x48 + 0x10)
        n += 1
        if rules_on[a] <= size:
            ok += 1
        else:
            bad.append(f"{hx(a)} array {size} rules {rules_on[a]}")
        full += rules_on[a] == size
    checks.append(check("item +0x48 array size >= rules seen on the item", ok, n,
                        f"equal on {full} of {n} items: the +0x48 array is likely the item's rule list "
                        "(rules of items whose vehicle list was cut are missing)", bad))
    n = ok = 0
    bad = []
    for v in vehicles:
        keys = [(r["item_index"], r["path_s"]) for r in v["rules"] if "path_s" in r]
        for k1, k2 in zip(keys, keys[1:]):
            n += 1
            if k1[1] <= k2[1] + 0.01 or k1[0] < k2[0]:
                ok += 1
            else:
                bad.append(f"{v['name']} (item, path_s) {k1} -> {k2}")
    checks.append(check("rule list is ordered by item, and by path position across items", ok, n,
                        "an open-ended rule at the very end of an item (path_s = next item start) is listed with the next item; "
                        "within an item the order is not by start", bad))
    n = ok = 0
    bad = []
    for v in vehicles:
        by_item = collections.defaultdict(list)
        for r in v["rules"]:
            if r["type"] == "priority_modifier" and r["item_index"] is not None:
                by_item[r["item_index"]].append(r)
        for i, rs in by_item.items():
            for r in rs:
                p = r["values"].get("priority")
                if p and p > 0 and isinstance(r["length_m"], float):
                    n += 1
                    want = r["start_m"] + 0.9 * r["length_m"]
                    reset = [q for q in rs if q["values"].get("priority") == 0 and abs(q["start_m"] - want) < 0.02]
                    if reset and reset[0]["length_m"] == 50.0:
                        ok += 1
                    else:
                        bad.append(f"{v['name']} item {i} priority {p} start {r['start_m']} len {r['length_m']}")
    checks.append(check("a priority span (value > 0) is followed by a 0 span of 50 m starting at start + 0.9 * length", ok, n,
                        "dedup per vehicle list", bad))
    slots = {a: b for a, (t, b) in dump.rules.items() if t == "intersection_slot"}
    n = ok = 0
    bad = []
    for a, b in slots.items():
        if not 1e-3 < abs(f32(b, 0x28)) < 1e4:
            continue
        n += 1
        if abs(f32(b, 0x28) - f32(b, 0x50)) < 1e-4 or (u32(b, 0x50) == 0 and u32(b, 0x4C) == 0):
            ok += 1
        else:
            bad.append(f"{hx(a)} +0x28 {f32(b, 0x28):.3f} +0x50 {f32(b, 0x50):.3f}")
    checks.append(check("intersection_slot +0x50 == +0x28, or +0x4C = +0x50 = 0", ok, n,
                        "+0x50 = 0 on split records (position 0 on the curve), where the item span runs forward from the curve start", bad))
    n = ok = 0
    bad = []
    groups = collections.defaultdict(list)
    for a, b in slots.items():
        groups[u64(b, 0x40)].append(a)
    for a, b in slots.items():
        mates = [m for m in groups[u64(b, 0x40)] if m != a]
        if not mates:
            continue
        n += 1
        if any(u64(b, 0x38) == m + 0x30 or u64(b, 0x30) == m + 0x30 for m in mates) or \
                any(u64(slots[m], 0x38) == a + 0x30 or u64(slots[m], 0x30) == a + 0x30 for m in mates):
            ok += 1
        else:
            bad.append(hx(a))
    checks.append(check("intersection slots sharing +0x40 link to each other through +0x30/+0x38", ok, n,
                        f"{sum(1 for g in groups.values() if len(g) > 1)} groups with 2+ slots in the dump", bad))
    zero8 = sum(b[8] == 0 for t, b in dump.rules.values())
    checks.append(check("rule byte +0x08 is 0", zero8, len(dump.rules), "a flag byte; +0x09..+0x0F are leftover heap bytes"))
    shared = collections.Counter(len({v['name'] for v in dump.vehicles if a in {x for x, _ in v['items']}}) for a in dump.items)
    checks.append(check("path item objects shared by several vehicles", sum(c for k, c in shared.items() if k > 1),
                        len(dump.items), "same address in several lists: items are the game's lane objects, not per-vehicle copies"))
    # Extended dumps: +0x48 elements are the rules on the item; +0x18 elements: which actors, and
    # where that item sits in the actor's own list.
    n48 = ok48 = 0
    occupants = collections.Counter()
    index_of = {v["name"]: {it["address"]: it["index"] for it in v["items"]} for v in vehicles}
    for v in vehicles:
        for it in v["items"]:
            for e in it["arrays"]["0x48"].get("elements", []):
                n48 += 1
                ok48 += "rule_index" in e or "into_rule" in e
            for e in it["arrays"]["0x18"].get("elements", []):
                actor = e.get("actor")
                where = index_of.get(actor, {}).get(it["address"]) if actor else None
                occupants[f"actor {actor is not None} / index in its list {where}"] += 1
    if n48:
        checks.append(check("item +0x48 elements are rules of the vehicle's list", ok48, n48,
                            "elements not in this vehicle's list are rules it already passed or rules of other lanes"))
    if occupants:
        checks.append(check("item +0x18 elements (per vehicle list, duplicates counted)", sum(v for k, v in occupants.items() if "True" in k),
                            sum(occupants.values()), json.dumps(dict(occupants))))
    return checks


# -- map ----------------------------------------------------------------------------------------
def record_groups(prefab):
    """Intersection records with their group: the first record of a group carries the group size
    in flag bits 4-7 and the kind in bits 16-18 (bridge/map_lane_provider/README.md)."""
    curves = {c["curve"]: c for c in prefab.get("curves", [])}
    out, records, k = [], prefab.get("intersections", []), 0
    kinds = {0: "cross", 1: "split", 2: "merge", 4: "cross_same_flow"}
    while k < len(records):
        flags = int(records[k]["flags"], 16)
        n = max(1, (flags >> 4) & 0xF)
        group = records[k:k + n]
        members = [{"curve": x["curve"], "priority": curves.get(x["curve"], {}).get("priority_modifier")} for x in group]
        for x in group:
            out.append(dict(x, group=k, kind=kinds.get((flags >> 16) & 7, (flags >> 16) & 7), members=members))
        k += n
    return out


def chains_of(prefab):
    curves = {c["curve"]: c for c in prefab.get("curves", [])}
    prefab = dict(prefab, intersections=record_groups(prefab))
    nxt = {i: [x for x in dict.fromkeys(c["next"]) if x in curves] for i, c in curves.items()}
    prv = {i: [x for x in dict.fromkeys(c["prev"]) if x in curves] for i, c in curves.items()}

    def joins(a, b):
        return nxt[a] == [b] and prv[b] == [a]

    out, used = [], set()
    starts = [i for i in curves if not (len(prv[i]) == 1 and joins(prv[i][0], i))]
    for s in starts:
        seq = [s]
        while len(nxt[seq[-1]]) == 1 and joins(seq[-1], nxt[seq[-1]][0]) and nxt[seq[-1]][0] not in seq:
            seq.append(nxt[seq[-1]][0])
        used.update(seq)
        out.append(make_chain(prefab, curves, seq))
    return out


def make_chain(prefab, curves, seq):
    pts, offsets, s = [], [], 0.0
    for c in seq:
        offsets.append(s)
        p = curves[c]["points"]
        pts.extend(p if not pts else p[1:])
        s += curves[c]["length_m"]
    return {"prefab": prefab["uid"], "descriptor": prefab.get("descriptor"), "curves": seq, "offsets": offsets,
            "length": s, "points": pts, "start": pts[0], "end": pts[-1], "curve_data": [curves[c] for c in seq],
            "records": [x for x in prefab.get("intersections", []) if x["curve"] in seq],
            "node_map_index": {n["node"]: n["map_index"] for n in prefab.get("nodes", [])}}


def dist(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def polyline_s(points, at):
    """(arc length of the projection of `at`, lateral distance) on a polyline."""
    best, s = (None, 1e18), 0.0
    for p, q in zip(points, points[1:]):
        seg = dist(p, q)
        if seg > 0:
            t = max(0.0, min(1.0, ((at[0] - p[0]) * (q[0] - p[0]) + (at[1] - p[1]) * (q[1] - p[1])) / seg ** 2))
            d = dist(at, (p[0] + t * (q[0] - p[0]), p[1] + t * (q[1] - p[1])))
            if d < best[1]:
                best = (s + t * seg, d)
        s += seg
    return best


def heading_at(points, s):
    """Direction (degrees, ROS plane) of a polyline around arc length s."""
    a, b = point_at(points, max(0.0, s - 1.0)), point_at(points, s + 1.0)
    return math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))


def match_vehicle(v, chains, allowed=None):
    """Prefab items -> chains by length and path geometry. allowed: {traffic item address: set of
    prefab uids} from the other vehicles (items with the same +0x78 object lie in the same prefab or
    in prefabs joined node to node). Returns {item index: chain} and notes."""
    items = v["items"]
    cand = {}
    for it in items:
        if it["kind"] == "prefab_part" and isinstance(it["length_m"], float):
            L = it["length_m"]
            ok_prefabs = (allowed or {}).get(it["traffic_item"])
            cand[it["index"]] = [c for c in chains if abs(c["length"] - L) <= max(0.03, 0.002 * L)
                                 and (not ok_prefabs or c["prefab"] in ok_prefabs)]
    order = sorted(cand)

    def ok_pair(i, ci, j, cj):
        between = [items[k] for k in range(i + 1, j)]
        if not between:
            return dist(ci["end"], cj["start"]) <= 1.0
        if any(b["kind"] != "road_lane" for b in between):
            return True  # an unmatched prefab item in between: no constraint
        road = sum(b["length_m"] for b in between)
        chord = dist(ci["end"], cj["start"])
        return chord <= road + 2.0 and road <= chord * 1.15 + 5.0

    def ok_first(i, c):
        if v["ros"] is None:
            return True
        before = items[:i]
        if not before:  # on the item, or past its end by up to a truck and trailer (the list keeps the item the tail is on)
            s, lat = polyline_s(c["points"], v["ros"])
            if v.get("heading_deg") is not None:
                d = (heading_at(c["points"], s) - v["heading_deg"] + 180) % 360 - 180
                if abs(d) > 60:
                    return False
            return lat <= 4.0 or dist(v["ros"], c["end"]) <= 25.0
        if all(b["kind"] == "road_lane" for b in before):
            return dist(v["ros"], c["start"]) <= sum(b["length_m"] for b in before) + 5.0
        return True

    best = [{}, -1]

    def search(k, chosen, last):
        if k == len(order):
            if len(chosen) > best[1]:
                best[0], best[1] = dict(chosen), len(chosen)
            return
        if len(chosen) + (len(order) - k) <= best[1]:
            return
        i = order[k]
        options = [c for c in cand[i] if (ok_pair(last[0], last[1], i, c) if last else ok_first(i, c))]
        if i == 0 and v["ros"] is not None:  # parallel lanes of equal length: the one the vehicle is on first
            options.sort(key=lambda c: polyline_s(c["points"], v["ros"])[1])
        for c in options:
            chosen[i] = c
            search(k + 1, chosen, (i, c))
            del chosen[i]
        search(k + 1, chosen, last if options or not cand[i] else last)

    search(0, {}, None)
    chosen = best[0]
    # Ambiguous: another chain of the same length also fits the chosen neighbours on both sides.
    ambiguous = {}
    keys = sorted(chosen)
    for n, i in enumerate(keys):
        before, after = (keys[n - 1] if n else None), (keys[n + 1] if n + 1 < len(keys) else None)
        fits = [x for x in cand[i] if (ok_pair(before, chosen[before], i, x) if before is not None else ok_first(i, x))
                and (after is None or ok_pair(i, x, after, chosen[after]))]
        if len(fits) > 1:
            ambiguous[i] = len(fits)
    return chosen, {"candidates": {i: len(c) for i, c in cand.items()}, "ambiguous": ambiguous}


def curve_at(chain, s_item):
    """(position in chain, curve dict, curve-local metres) for an item-local s."""
    for k, (c, off) in enumerate(zip(chain["curve_data"], chain["offsets"])):
        if s_item < off + c["length_m"] - 1e-3 or k == len(chain["curves"]) - 1:
            return k, c, s_item - off
    return None


def curvature_profile(points, a, b):
    """Signed curvature samples (1/m, left +) between arc lengths a and b of a polyline."""
    s, cum = 0.0, [0.0]
    for p, q in zip(points, points[1:]):
        s += dist(p, q)
        cum.append(s)
    ks = []
    for i in range(1, len(points) - 1):
        if a - 0.5 <= cum[i] <= b + 0.5:
            h1 = math.atan2(points[i][1] - points[i - 1][1], points[i][0] - points[i - 1][0])
            h2 = math.atan2(points[i + 1][1] - points[i][1], points[i + 1][0] - points[i][0])
            d = (h2 - h1 + math.pi) % (2 * math.pi) - math.pi
            seg = (cum[i + 1] - cum[i - 1]) / 2
            if seg > 0.05:
                ks.append(d / seg)
    return ks


def point_at(points, s):
    """Point at arc length s of a polyline (clamped)."""
    acc = 0.0
    for p, q in zip(points, points[1:]):
        seg = dist(p, q)
        if acc + seg >= s and seg > 0:
            t = (s - acc) / seg
            return [p[0] + t * (q[0] - p[0]), p[1] + t * (q[1] - p[1])]
        acc += seg
    return list(points[-1])


def item_geometry(v, matched):
    """{item index: polyline}: matched prefab items use their chain; a road item between two matched
    prefab items is the straight line from the previous chain end to the next chain start (road
    curves are not in the junction dump, so points on roads are approximate)."""
    geo = {i: c["points"] for i, c in matched.items()}
    idx = sorted(matched)
    for i, j in zip(idx, idx[1:]):
        if j == i + 2 and v["items"][i + 1]["kind"] == "road_lane":
            geo[i + 1] = [matched[i]["end"], matched[j]["start"]]
    if v["items"] and v["items"][0]["kind"] == "road_lane" and 1 in matched and v["ros"]:
        geo[0] = [v["ros"], matched[1]["start"]]  # from the vehicle only: s is offset below
    return geo


def traffic_item_prefabs(vehicles, chains, mapdoc):
    """First pass: every vehicle matched alone; then per traffic item (+0x78) the prefab with the most
    item votes and the prefabs joined to it node to node (within 0.5 m). The second pass matches
    with that as a constraint, which settles template prefabs with equal chains."""
    votes = collections.defaultdict(collections.Counter)
    for v in vehicles:
        matched, _ = match_vehicle(v, chains)
        for i, c in matched.items():
            votes[v["items"][i]["traffic_item"]][c["prefab"]] += 1
    nodes = {p["uid"]: [n["ros"] for n in p.get("nodes", []) if "ros" in n] for p in mapdoc.get("prefabs", [])}

    def joined(a, b):
        return any(dist(x, y) <= 0.5 for x in nodes.get(a, []) for y in nodes.get(b, []))

    allowed = {}
    for item, counter in votes.items():
        top = counter.most_common(1)[0][0]
        group, frontier = {top}, [top]
        while frontier:
            p = frontier.pop()
            for q in nodes:
                if q not in group and joined(p, q):
                    group.add(q)
                    frontier.append(q)
        allowed[item] = group
    return allowed


def map_crosscheck(vehicles, mapdoc):
    chains = [c for p in mapdoc.get("prefabs", []) for c in chains_of(p)]
    allowed = traffic_item_prefabs(vehicles, chains, mapdoc)
    rows = collections.defaultdict(list)
    per_vehicle = []
    for v in vehicles:
        matched, notes = match_vehicle(v, chains, allowed)
        geo = item_geometry(v, matched)
        entry = {"name": v["name"], "matched_prefab_items": len(matched),
                 "prefab_items": sum(1 for it in v["items"] if it["kind"] == "prefab_part"),
                 "unmatched_prefab_items": [it["index"] for it in v["items"] if it["kind"] == "prefab_part" and it["index"] not in matched],
                 "ambiguous": notes["ambiguous"]}
        for it in v["items"]:
            c = matched.get(it["index"])
            if c:
                it["map"] = {"prefab": c["prefab"], "descriptor": c["descriptor"].rsplit("/", 1)[-1] if c["descriptor"] else None,
                             "curves": c["curves"], "curve_lengths": [x["length_m"] for x in c["curve_data"]],
                             "chain_length_m": round(c["length"], 3), "length_diff_m": round(it["length_m"] - c["length"], 3)}
                rows["item_owner"].append({"prefab": c["prefab"], "traffic_item": it["traffic_item"], "length_diff_m": it["map"]["length_diff_m"],
                                           "map_item_uid": (it.get("map_item") or {}).get("uid")})
                tail = bytes.fromhex(it["raw"]["+0x80.."]) if "+0x80.." in it["raw"] else b""
                if tail:  # extended dumps: where in [0x80, 0x100) do the curve indexes sit?
                    for o in range(0, len(tail) - 1, 2):
                        v16 = struct.unpack_from("<H", tail, o)[0]
                        for what, want in (("first_curve", c["curves"][0]), ("last_curve", c["curves"][-1]), ("curve_count", len(c["curves"]))):
                            if want and v16 == want:  # 0 is everywhere; it says nothing
                                rows["tail_search"].append({"off": hx(0x80 + o), "what": what})
                f, t = c["curve_data"][0]["from_node"], c["curve_data"][-1]["to_node"]
                f, t = c["node_map_index"].get(f) if f is not None else None, c["node_map_index"].get(t) if t is not None else None
                it["map"].update(entry_map_node=f, exit_map_node=t)
                b76 = it["raw"]["+0x74_bytes"][2]
                b75 = it["raw"]["+0x74_bytes"][1]
                rows["item_nodes"].append({"vehicle": v["name"], "item": it["index"], "byte_76": hx(b76), "byte_75": hx(b75),
                                           "entry_map_node": f, "exit_map_node": t,
                                           "nibbles_match": (b76 & 15) == (f + 1 if f is not None else 0) and (b76 >> 4) == (t + 1 if t is not None else 0),
                                           "byte_75_bits01_match": (b75 & 1) == (f is not None) and ((b75 >> 1) & 1) == (t is not None)})
        # roads between matched prefab items: length against the gap
        idx = sorted(matched)
        for i, j in zip(idx, idx[1:]):
            between = v["items"][i + 1:j]
            if between and all(b["kind"] == "road_lane" for b in between):
                chord = dist(matched[i]["end"], matched[j]["start"])
                rows["road_length_vs_gap"].append({"vehicle": v["name"], "items": [b["index"] for b in between],
                                                   "road_m": round(sum(b["length_m"] for b in between), 2), "gap_chord_m": round(chord, 2)})
        # where the vehicle is
        first = v["items"][0] if v["items"] else None
        if first is not None and v["ros"]:
            if first["index"] in matched:
                s, lat = polyline_s(matched[first["index"]]["points"], v["ros"])
                entry["on_item_0"] = {"s_m": round(s, 2), "lateral_m": round(lat, 2)}
                if lat > 4.0:
                    entry["on_item_0"]["note"] = (f"vehicle origin {dist(v['ros'], matched[first['index']]['end']):.1f} m from the item end: "
                                                  "past it (the tail is still on it)")
            elif len(v["items"]) > 1 and 1 in matched and first["kind"] == "road_lane":
                d = dist(v["ros"], matched[1]["start"])
                entry["on_item_0"] = {"s_m_approx": round(first["length_m"] - d, 2), "to_next_prefab_m": round(d, 2),
                                      "note": "road item: straight-line estimate"}
        per_vehicle.append(entry)
        for r in v["rules"]:
            i = r["item_index"]
            if i in geo and isinstance(r["start_m"], float):
                s_on = r["start_m"]
                if i == 0 and v["items"][0]["kind"] == "road_lane" and i not in matched:
                    s_on -= max(0.0, v["items"][0]["length_m"] - dist(*geo[0]))
                if s_on >= 0:
                    r["ros_approx"] = [round(x, 2) for x in point_at(geo[i], s_on)]
            c = matched.get(i)
            if c is None and r["type"] == "speed_limit" and "ros_approx" in r:
                near = sorted(((dist(r["ros_approx"], sg["ros"]), sg) for sg in mapdoc.get("signs", [])), key=lambda x: x[0])
                rows["speed_limit"].append({"vehicle": v["name"], "item": i, "item_kind": "road_lane", "rule_start_m": r["start_m"],
                                            "memory_mps": r["values"].get("limit_mps"), "memory_kmh": rnd(r["values"].get("limit_mps", 0) * 3.6, 1),
                                            "memory_source": r["values"].get("source"), "ros_approx": r["ros_approx"],
                                            "signs_within_15_m": [{"d_m": round(d, 1), "model": sg["model"], "desc": sg.get("model_desc"),
                                                                   "uid": sg["uid"]} for d, sg in near if d <= 15][:4]})
            if c is None or not isinstance(r["start_m"], float):
                continue
            span_len = r["length_m"] if isinstance(r["length_m"], float) else 0.0
            pos = curve_at(c, r["start_m"] + min(0.05, span_len / 2))  # the curve the span starts in
            if pos is None:
                continue
            k, curve, local = pos
            base = {"vehicle": v["name"], "item": i, "prefab": c["prefab"], "curve": curve["curve"],
                    "rule_start_m": r["start_m"], "rule_length_m": r["length_m"], "curve_start_in_item_m": round(c["offsets"][k], 3),
                    "curve_length_m": curve["length_m"]}
            t, val = r["type"], r["values"]
            if t == "priority_modifier" and val.get("priority", 0) > 0:
                rows["priority"].append(dict(base, memory=val["priority"], map=curve["priority_modifier"],
                                             span_is_curve=abs(r["start_m"] - c["offsets"][k]) < 0.02 and abs(span_len - curve["length_m"]) < 0.02))
            elif t == "vehicle_lights_modifier":
                rows["blinker"].append(dict(base, memory=val.get("blinker"), map=curve["blinker"],
                                            span_is_curve=abs(r["start_m"] - c["offsets"][k]) < 0.02 and abs(span_len - curve["length_m"]) < 0.02))
            elif t == "intersection_slot":
                rec = [x for x in c["records"] if x["curve"] == val.get("curve")]
                best = None
                for x in rec:
                    off = c["offsets"][c["curves"].index(x["curve"])]
                    want_start = off + max(0.0, x["position"] - x["radius"])
                    want_len = min(x["radius"], x["position"]) if x["position"] > 0 else x["radius"]
                    err = abs(want_start - r["start_m"]) + abs(want_len - span_len)
                    if best is None or err < best[0]:
                        best = (err, x, want_start, want_len)
                row = dict(base, memory_curve=val.get("curve"), memory_curve_start=val.get("curve_start_m"),
                           memory_curve_length=val.get("curve_length_m"), memory_radius_like=span_len,
                           memory_u32_68=val.get("u32_68"), memory_u32_70=val.get("u32_70"),
                           memory_list_58_60=[val.get("ptr_58"), val.get("ptr_60")], record=None)
                if best:
                    err, x, ws, wl = best
                    own = next((m["priority"] for m in x["members"] if m["curve"] == x["curve"]), None)
                    others = [m["priority"] for m in x["members"] if m["curve"] != x["curve"]]
                    row.update(record={"index": x["index"], "curve": x["curve"], "position": x["position"], "radius": x["radius"],
                                       "group_kind": x["kind"], "members": x["members"]},
                               own_priority=own, others_priority=others,
                               lower_than_another=bool(others) and own is not None and own < max(others),
                               predicted_start_m=round(ws, 3), predicted_length_m=round(wl, 3), error_m=round(err, 3))
                rows["intersection_slot"].append(row)
            elif t == "traffic_semaphore_stop_point":
                rows["stop_point"].append(dict(base, map_semaphore=curve["semaphore_id"],
                                               span_is_curve=abs(r["start_m"] - c["offsets"][k]) < 0.02 and abs(span_len - curve["length_m"]) < 0.02))
            elif t == "traffic_curvature":
                ks = curvature_profile(c["points"], r["start_m"], r["start_m"] + span_len)
                rows["curvature"].append(dict(base, memory=[val.get("curvature_a"), val.get("curvature_b"), val.get("d_38"), val.get("curvature_c"), val.get("f32_40")],
                                              map_curvature_mean=rnd(sum(ks) / len(ks), 4) if ks else None,
                                              map_curvature_first=rnd(ks[0], 4) if ks else None, map_curvature_last=rnd(ks[-1], 4) if ks else None,
                                              map_curvature_min=rnd(min(ks), 4) if ks else None, map_curvature_max=rnd(max(ks), 4) if ks else None))
            elif t == "speed_limit":
                tokens = sorted({x["traffic_rule"] for x in c["curve_data"] if x["traffic_rule"]})
                rows["speed_limit"].append(dict(base, item_kind="prefab_part", memory_mps=val.get("limit_mps"),
                                                memory_kmh=rnd(val.get("limit_mps", 0) * 3.6, 1), memory_source=val.get("source"),
                                                at_item_end=abs(r["start_m"] - c["length"]) < 0.05, curve_traffic_rules=tokens))
    summary = {}
    for key, lst in rows.items():
        if key in ("priority", "blinker"):
            pairs = collections.Counter(f"memory {r['memory']} / map {r['map']}" for r in lst)
            summary[key] = {"rows": len(lst), "pairs": dict(pairs), "span_is_curve": sum(r["span_is_curve"] for r in lst)}
        elif key == "intersection_slot":
            withrec = [r for r in lst if r["record"]]
            summary[key] = {"rows": len(lst), "with_record_on_memory_curve": len(withrec),
                            "start_and_length_within_0.05_m": sum(r["error_m"] <= 0.05 for r in withrec),
                            "memory_curve_start_matches": sum(abs((r["memory_curve_start"] or 0) - max(0.0, r["record"]["position"] - r["record"]["radius"])) < 0.02 for r in withrec),
                            "group_kinds": dict(collections.Counter(r["record"]["group_kind"] for r in withrec)),
                            "u32_70_vs_lower_priority": dict(collections.Counter(f"u32_70 {r['memory_u32_70']} / lower {r['lower_than_another']}" for r in withrec))}
        elif key == "curvature":
            usable = [r for r in lst if r["map_curvature_mean"] is not None and abs(r["map_curvature_mean"]) > 0.005]
            opposite = sum((r["memory"][0] or 0) * r["map_curvature_mean"] < 0 for r in usable)
            ratios = sorted(abs(r["memory"][1] or 0) / max(abs(r["map_curvature_min"]), abs(r["map_curvature_max"])) for r in usable
                            if max(abs(r["map_curvature_min"]), abs(r["map_curvature_max"])) > 0.005)
            summary[key] = {"rows": len(lst), "with_map_curvature_over_0.005": len(usable),
                            "memory_a_sign_opposite_to_ros_left_positive": opposite,
                            "abs_b_over_map_extreme_median": rnd(ratios[len(ratios) // 2], 3) if ratios else None,
                            "abs_b_over_map_extreme_range": [rnd(ratios[0], 3), rnd(ratios[-1], 3)] if ratios else None}
        elif key == "speed_limit":
            summary[key] = {"rows": len(lst), "values_kmh": dict(collections.Counter(str(r["memory_kmh"]) for r in lst)),
                            "prefab_rows_at_item_end": sum(bool(r.get("at_item_end")) for r in lst),
                            "road_rows_with_a_sign_within_15_m": sum(bool(r.get("signs_within_15_m")) for r in lst),
                            "curve_limit_tokens": sorted({t for r in lst for t in r.get("curve_traffic_rules", [])})}
        elif key == "road_length_vs_gap":
            diffs = sorted(r["road_m"] - r["gap_chord_m"] for r in lst)
            summary[key] = {"rows": len(lst), "road_minus_chord_m_range": [rnd(diffs[0], 2), rnd(diffs[-1], 2)] if diffs else None,
                            "within_0.5_m": sum(abs(d) <= 0.5 for d in diffs)}
        elif key == "item_owner":
            by_prefab = collections.defaultdict(set)
            for r in lst:
                by_prefab[r["prefab"]].add(r["traffic_item"])
            by_owner = collections.defaultdict(set)
            for prefab, owners in by_prefab.items():
                for o in owners:
                    by_owner[o].add(prefab)
            nodes = {p["uid"]: [n["ros"] for n in p.get("nodes", []) if "ros" in n] for p in mapdoc.get("prefabs", [])}
            shared = [sorted(v) for v in by_owner.values() if len(v) > 1]
            uids = [r for r in lst if r.get("map_item_uid")]
            summary[key] = {"prefabs": len(by_prefab), "one_traffic_item_per_prefab": sum(len(v) == 1 for v in by_prefab.values()),
                            "map_item_uid_from_probe": len(uids),
                            "map_item_uid_equals_matched_prefab": sum(r["map_item_uid"].lstrip("0") == r["prefab"].lstrip("0") for r in uids),
                            "traffic_items_shared_by_several_prefabs": shared,
                            "shared_ones_joined_node_to_node": sum(all(any(dist(x, y) <= 0.5 for x in nodes.get(a, []) for y in nodes.get(b, []))
                                                                       for a, b in zip(g, g[1:])) for g in shared),
                            "chain_length_diff_m_max": rnd(max(abs(r["length_diff_m"]) for r in lst), 3) if lst else None}
        elif key == "tail_search":
            hits = collections.Counter(f"{r['off']} {r['what']}" for r in lst)
            n = len(rows.get("item_owner", []))
            summary[key] = {"matched_items": n, "u16_offsets_equal_to (hits of matched items)": dict(hits.most_common(12))}
        elif key == "item_nodes":
            summary[key] = {"rows": len(lst), "byte_76_nibbles_are_entry_exit_map_node_plus_1": sum(r["nibbles_match"] for r in lst),
                            "byte_75_bit0_entry_bit1_exit": sum(r["byte_75_bits01_match"] for r in lst)}
        elif key == "stop_point":
            summary[key] = {"rows": len(lst), "on_semaphore_curve": sum(r["map_semaphore"] >= 0 for r in lst),
                            "span_is_curve": sum(r["span_is_curve"] for r in lst)}
        else:
            summary[key] = {"rows": len(lst)}
    return {"chains": len(chains), "per_vehicle": per_vehicle, "summary": summary, "rows": rows}


# -- main ---------------------------------------------------------------------------------------
def decode(doc, mapdoc=None):
    dump = Dump(doc)
    sizes = rule_sizes(dump)
    vehicles = vehicles_out(dump, sizes)
    out = {"source": doc.get("metadata", {}).get("utc"), "module_base": hx(dump.base),
           "unique_path_items": len(dump.items), "unique_rules": len(dump.rules), "rule_sizes": sizes,
           "path_item_fields": [dict(zip(("offset", "name", "confidence", "reading"), r)) for r in ITEM_READINGS],
           "field_tables": field_tables(dump, sizes), "checks": relations(dump, vehicles)}
    if mapdoc is not None:
        out["map"] = map_crosscheck(vehicles, mapdoc)
    out["vehicles"] = vehicles
    return out


def summary_text(out):
    lines = [f"unique path items {out['unique_path_items']}, unique rules {out['unique_rules']}"]
    for t, s in out["rule_sizes"].items():
        lines.append(f"  {t:30s} objects {s['objects']:3d} size {s['size']:6s} ({s['how']})")
    for c in out["checks"]:
        lines.append(f"  check: {c['check']}: {c['holds']}/{c['of']}")
    if "map" in out:
        m = out["map"]
        lines.append(f"map: {m['chains']} curve chains")
        for v in m["per_vehicle"]:
            lines.append(f"  {v['name']:36s} prefab items matched {v['matched_prefab_items']}/{v['prefab_items']} "
                         f"on item 0: {v.get('on_item_0')}")
        for k, s in m["summary"].items():
            lines.append(f"  {k}: {s}")
    for v in out["vehicles"]:
        lines.append(f"{v['name']} ros {v['ros'] and [round(x, 1) for x in v['ros']]} heading {v['heading_deg']} "
                     f"path {v['path_length_m']} m, {len(v['items'])} items, {len(v['rules'])} rules")
        for it in v["items"]:
            mp = it.get("map")
            lines.append(f"   [{it['index']:2d}] s {it['path_s']:8.2f} {it['kind']:11s} {it['length_m']:8.2f} m"
                         f" rules {it['arrays']['0x48']['size']} occ {it['arrays']['0x18']['size']}"
                         + (f"  {mp['prefab']} {mp['descriptor']} curves {mp['curves']}" if mp else ""))
    return "\n".join(lines)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("dump", type=Path)
    parser.add_argument("--map", type=Path, help="provider --dump-junction-near JSON (ROS world)")
    parser.add_argument("--out", type=Path, help="default: <dump stem>.decoded.json beside the dump")
    parser.add_argument("--quiet", action="store_true")
    args = parser.parse_args(argv)
    doc = json.loads(args.dump.read_text(encoding="utf-8"))
    mapdoc = json.loads(args.map.read_text(encoding="utf-8")) if args.map else None
    out = decode(doc, mapdoc)
    path = args.out or args.dump.with_name(args.dump.stem + ".decoded.json")
    path.write_text(json.dumps(out, indent=1, allow_nan=False), encoding="utf-8")
    if not args.quiet:
        print(summary_text(out))
    print(f"wrote {path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())

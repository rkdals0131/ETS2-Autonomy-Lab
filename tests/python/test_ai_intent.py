"""research/world_probe.py --paths and --watch-raw, and research/ai_intent_analysis.py, on synthetic
memory and a synthetic recording (no game): the per-word classification of path items and rules,
the raw watch writer/reader round trip with a vehicle that disappears, the size cap, and the
analysis ranking a known turn-signal bit and a known brake-light bit first.

Run: py -3 -m unittest tests.python.test_ai_intent -v   (or pixi run test-python)
"""
import gzip
import json
import math
from pathlib import Path
import random
import struct
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "research"))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import world_probe as wp  # noqa: E402
import ai_intent_analysis as ai  # noqa: E402
from test_world_probe import BASE, build, hints  # noqa: E402

H = hints()


def path_item(m, words):
    item = m.alloc(0x80)
    for i, raw in enumerate(words):
        m.write(item + 8 * i, raw)
    return item


class PathsTest(unittest.TestCase):
    def setUp(self):
        self.m, self.at = build()
        m, at = self.m, self.at
        m.q(at["road"], at["vt_plain"])    # map items have a vtable
        m.q(at["prefab"], at["vt_plain"])
        self.item = path_item(m, [struct.pack("<Q", at["road"]), struct.pack("<2f", 12.5, 0.25),
                                  struct.pack("<2i", 3, 7), struct.pack("<Q", BASE + 0x1234),
                                  struct.pack("<Q", at["prefab"]), struct.pack("<d", 1234.5)])
        self.item2 = path_item(m, [struct.pack("<Q", at["prefab"])])
        m.listing(at["vehicle"] + H["active_actor_path_items"], [self.item, self.item2])
        # The player's traffic object carries lists at the same offsets.
        m.listing(at["player"] + H["active_actor_path_items"], [self.item2])
        m.listing(at["player"] + H["active_actor_path_rules"], [at["speed_limit"]])
        self.doc = wp.Probe(m, H).paths(12)

    def vehicle(self):
        return next(v for v in self.doc["vehicles"] if v["address"] == hex(self.at["vehicle"]))

    def test_path_item_words_are_classified(self):
        v = self.vehicle()
        self.assertEqual(v["vehicle_id_name"], "traffic.scania_r")
        self.assertAlmostEqual(v["speed_mps"], 13.9, places=5)
        items = v["path_items"]
        self.assertEqual((items["size"], items["walked"], items["offset"]), (2, 2, hex(0xF0)))
        first = items["entries"][0]
        self.assertEqual(len(first["hex"]), 0x80 * 2)
        w = first["words"]
        self.assertEqual(w[0]["kind"], "heap")
        self.assertTrue(w[0]["nearby_kdop_item"])
        self.assertEqual(w[0]["kdop_like"], {"item_type": 3, "item_type_name": "road", "uid": "000000001234abc1",
                                             "nearby": True})
        self.assertEqual((w[1]["kind"], w[1]["lo"], w[1]["hi"]), ("scalar", {"f32": 12.5}, {"f32": 0.25}))
        self.assertEqual((w[2]["lo"], w[2]["hi"]), ({"int": 3}, {"int": 7}))
        self.assertEqual((w[3]["kind"], w[3]["rva"]), ("image", hex(0x1234)))
        self.assertEqual(w[4]["kdop_like"]["item_type_name"], "prefab")
        self.assertEqual(w[5]["f64"], 1234.5)
        self.assertEqual(w[6]["kind"], "zero")

    def test_path_rules_with_type_and_holder(self):
        rules = self.vehicle()["path_rules"]["entries"]
        self.assertEqual([(r["rule_type_name"], r["via"]) for r in rules],
                         [("traffic_light", "+0x0"), ("speed_limit", "+0x8")])
        self.assertEqual(len(rules[0]["object"]["hex"]), 0xA0 * 2)
        self.assertNotIn("holder", rules[0])
        self.assertEqual(rules[1]["holder"]["words"][1]["traffic_type"], "0x1000 speed_limit")
        self.assertIn("readable", rules[1]["object"]["note"])  # a 0x40-byte object: what reads is kept

    def test_player_object_with_lists(self):
        own = self.doc["player_objects"]
        self.assertEqual([(p["role"], p["lists_plausible"]) for p in own],
                         [("player_traffic_object", {"path_items": True, "path_rules": True})])
        self.assertEqual(own[0]["path_items"]["walked"], 1)
        self.assertEqual(own[0]["path_rules"]["entries"][0]["rule_type_name"], "speed_limit")
        self.assertTrue(json.dumps(self.doc, allow_nan=False))

    def test_player_without_lists_is_a_note(self):
        m, at = build()
        doc = wp.Probe(m, H).paths(1)
        self.assertEqual(len(doc["vehicles"]), 1)
        own = doc["player_objects"][0]
        self.assertEqual(own["lists_plausible"], {"path_items": False, "path_rules": False})
        self.assertIn("no plausible list_dyn header", own["note"])
        self.assertNotIn("path_items", own)


class FakeClock:
    def __init__(self, mutate=None):
        self.now, self.step, self.mutate = 0.0, 0, mutate

    def clock(self):
        return self.now

    def sleep(self, seconds):
        if self.mutate:
            self.mutate(self.step)
        self.step += 1
        self.now += max(seconds, 1e-3)


class WatchRawTest(unittest.TestCase):
    def world(self):
        m, at = build(cars=2)
        at["items"] = [path_item(m, [struct.pack("<2f", float(i), 1.0)]) for i in range(5)]
        m.listing(at["vehicle"] + H["active_actor_path_items"], at["items"])
        return m, at

    def run_watch(self, m, folder, mutate=None, max_bytes=10 ** 7, seconds=0.5):
        clock = FakeClock(mutate)
        path = Path(folder) / "watch-raw.jsonl.gz"
        result = wp.watch_raw(wp.Probe(m, H), path, seconds, 10, 12, max_bytes, {"test": True},
                              clock=clock.clock, sleep=clock.sleep)
        return path, result

    def test_round_trip_with_changes_and_a_vehicle_that_leaves(self):
        m, at = self.world()
        vehicle, gone = at["vehicle"], at["extra"][0]

        def mutate(step):
            if step == 0:
                m.write(vehicle + 0x1D8, b"\x05")
                m.f(vehicle + H["actor_placement"], 4.0)
            elif step == 1:
                m.listing(vehicle + H["active_actor_path_items"], at["items"][1:])
                m.u32(at["light_rule"] + H["light_state"], 8)
            elif step == 2:
                survivors = [vehicle, at["bad_vehicle"], at["extra"][1]]
                m.array(at["manager"] + H["spawned_2"], [struct.pack("<QQ", v, 0) for v in survivors], stride=16,
                        first=m.alloc(8))

        with tempfile.TemporaryDirectory() as folder:
            path, result = self.run_watch(m, folder, mutate)
            self.assertEqual((result["samples"], result["capped"], result["stopped"]), (5, False, "time"))
            raw = wp.read_raw_watch(path)
            with gzip.open(path, "rt", encoding="utf-8") as stream:
                lines = [json.loads(line) for line in stream]
        self.assertEqual(raw["notes"], [])
        self.assertEqual(raw["metadata"]["format"], wp.RAW_FORMAT)
        keys = {int(t["address"], 16): t["key"] for t in raw["metadata"]["targets"]}
        self.assertEqual(len(keys), 4)  # three cars with lists + the bad vehicle; no player lists
        kv, kg = keys[vehicle], keys[gone]
        samples = [s["vehicles"] for s in raw["samples"]]
        self.assertEqual([s[kv]["obj"][0x1D8] for s in samples], [0, 5, 5, 5, 5])
        self.assertEqual(samples[0][kv]["obj"], bytes(samples[0][kv]["obj"]))  # bytes, rebuilt
        self.assertEqual(samples[-1][kv]["obj"], m.read(vehicle, 0x600))      # diffs rebuild the object
        self.assertEqual([s[kv]["pose"]["xyz"][0] for s in samples][:2], [3.0 + 512 * 10, 4.0 + 512 * 10])
        self.assertAlmostEqual(samples[0][kv]["speed"], 13.9, places=4)
        self.assertEqual([len(s[kv]["items"]) for s in samples], [5, 5, 4, 4, 4])
        light = at["light_rule"]
        self.assertEqual([struct.unpack_from("<I", s[kv]["rule_bytes"][light], 0x70)[0] for s in samples],
                         [2, 2, 8, 8, 8])
        self.assertEqual(raw["vehicles"][kv]["rule_types"][light], 0x2000)
        self.assertEqual(sorted(raw["vehicles"][kv]["item_bytes"]), sorted(at["items"]))
        self.assertEqual([s[kg].get("gone", False) for s in samples], [False, False, False, True, True])
        self.assertEqual(raw["end"]["gone"], [kg])
        # Only the first sample stores the object whole; later ones store changed ranges.
        stored = [line["vehicles"].get(kv, {}).get("obj") for line in lines if line["type"] == "sample"]
        self.assertIn("full", stored[0])
        self.assertIn("diff", stored[1])
        self.assertIn("diff", stored[2])  # the path item list header changed
        self.assertIsNone(stored[3])  # unchanged object: nothing stored
        self.assertIn("items", lines[3]["vehicles"][kv])
        self.assertNotIn("items", lines[4]["vehicles"][kv])  # unchanged list: not repeated

    def test_cap_stops_the_run_and_says_so(self):
        with tempfile.TemporaryDirectory() as folder:
            path, _ = self.run_watch(self.world()[0], folder)
            with gzip.open(path, "rt", encoding="utf-8") as stream:
                lines = stream.readlines()
            cap = len(lines[0]) + len(lines[1]) + 10  # metadata + the first sample
            capped = Path(folder) / "capped"
            capped.mkdir()
            path, result = self.run_watch(self.world()[0], capped, max_bytes=cap)
            raw = wp.read_raw_watch(path)
        self.assertEqual((result["samples"], result["capped"]), (1, True))
        self.assertTrue(result["stopped"].startswith("cap"))
        self.assertEqual(len(raw["samples"]), 1)
        self.assertTrue(raw["end"]["capped"])

    def test_cut_off_file_keeps_what_was_read(self):
        with tempfile.TemporaryDirectory() as folder:
            path, _ = self.run_watch(self.world()[0], folder)
            data = gzip.decompress(path.read_bytes())
            cut = Path(folder) / "cut.jsonl"
            lines = data.split(b"\n")  # metadata, 5 samples, end, ""
            cut.write_bytes(b"\n".join(lines[:-3]) + b"\n" + lines[-3][:40])  # the last sample half written
            raw = wp.read_raw_watch(cut)
        self.assertEqual(len(raw["samples"]), 4)
        self.assertIsNone(raw["end"])
        self.assertTrue(any("cut off" in n or "interrupted" in n for n in raw["notes"]), raw["notes"])


# -- synthetic recording for the analysis ------------------------------------------------------
LEFT_BIT, RIGHT_BIT, BRAKE_BIT = (0x1D8, 2), (0x1D8, 3), (0x1DA, 0)
DT, DURATION, SPEED = 0.1, 60.0, 12.0


def scenario(events):
    """Per-sample (yaw_rate, lateral_rate, accel, left_on, right_on, brake_on, turning) for 60 s.
    events: ("left"/"right", start, seconds, kind "turn"/"lane") and ("brake", start, seconds)."""
    n = int(DURATION / DT)
    rows = []
    for k in range(n):
        t = k * DT
        yaw_rate = lateral = 0.0
        accel = -0.3 if 30 <= t < 35 else 0.0  # coasting: a small deceleration, no brake light
        left = right = brake = turning = False
        for e in events:
            if e[0] == "brake":
                if e[1] <= t < e[1] + e[2]:
                    accel, brake = -3.0, True
                continue
            side, start, length, kind = e
            sign = 1 if side == "left" else -1
            active = start <= t < start + length
            if active:
                if kind == "turn":
                    yaw_rate, turning = sign * (math.pi / 2) / length, True
                else:
                    lateral = -sign * 3.5 / length  # toward the right, m/s
            if start - 3.5 <= t < start + length + 0.5:
                phase = (t - (start - 3.5)) * 1.5  # blinking at 1.5 Hz
                on = (phase % 1.0) < 0.5
                left, right = (on, right) if side == "left" else (left, on)
        rows.append((yaw_rate, lateral, accel, left, right, brake, turning))
    return rows


def synthetic_recording(path):
    rng = random.Random(7)
    plans = {"v0": [("left", 20, 5, "turn"), ("brake", 40, 4), ("right", 50, 5, "turn")],
             "v1": [("right", 10, 4, "lane"), ("brake", 25, 3), ("left", 35, 5, "turn")],
             "v2": [("brake", 15, 2), ("brake", 45, 3), ("left", 52, 4, "lane")]}
    with gzip.open(path, "wt", encoding="utf-8", newline="\n") as stream:
        writer = wp.RawWatchWriter(stream, 10 ** 8)
        writer.header({"targets": [{"key": k} for k in plans]})
        state = {k: {"yaw": 0.3 * i, "pos": [100.0 * i, 0.0, 0.0], "rows": scenario(plans[k])}
                 for i, k in enumerate(plans)}
        for step in range(int(DURATION / DT)):
            t = step * DT
            raws = {}
            for key, s in state.items():
                yaw_rate, lateral, accel, left, right, brake, turning = s["rows"][step]
                obj = bytearray(0x600)
                obj[LEFT_BIT[0]] |= left << LEFT_BIT[1]
                obj[RIGHT_BIT[0]] |= right << RIGHT_BIT[1]
                obj[BRAKE_BIT[0]] |= brake << BRAKE_BIT[1]
                obj[0x1E0] = step & 0xFF                      # a counter
                obj[0x1E4] = int(turning)                     # on during turns only (no lead, both sides)
                obj[0x1E5] = int(rng.random() < 0.3)          # noise
                obj[0x1E6] = int(accel < 0)                   # any deceleration, coasting included
                yaw = s["yaw"]
                q = [math.cos(yaw / 2), 0.0, math.sin(yaw / 2), 0.0]
                window = int(t // 2)  # one path item consumed every 2 s (24 m), one appended
                items = [0x50000000 + 0x100 * (j + int(key[1]) * 1000) for j in range(window, window + 10)]
                rule = 0x60000000 + 0x1000 * int(key[1])
                raws[key] = {"obj": bytes(obj), "pose": {"xyz": [round(v, 4) for v in s["pos"]], "q": q},
                             "speed": SPEED, "accel": accel, "items": items,
                             "item_bytes": {a: struct.pack("<Q", a) * 16 for a in items},
                             "rules": [(rule, 0x1000, bytes([rng.randrange(256)]) + bytes(0x9F))]}
                fx, fz = -math.sin(yaw), -math.cos(yaw)
                rx, rz = math.cos(yaw), -math.sin(yaw)
                s["pos"][0] += SPEED * DT * fx + lateral * DT * rx
                s["pos"][2] += SPEED * DT * fz + lateral * DT * rz
                s["yaw"] += yaw_rate * DT
            writer.sample(t, raws)
        writer.end({"stopped": "time"})


class AnalysisTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "watch-raw-synthetic.jsonl.gz"
            synthetic_recording(path)
            cls.result = ai.analyse(path, top=20)

    def test_yaw_sign(self):
        self.assertAlmostEqual(ai.yaw_of([math.cos(0.2), 0.0, math.sin(0.2), 0.0]), 0.4)

    def test_labels(self):
        labels = self.result["labels"]
        self.assertGreater(labels["left"], 50)
        self.assertGreater(labels["right"], 50)
        self.assertEqual(labels["brake"], 40 + 30 + 20 + 30)

    def test_turn_signal_bits_rank_first(self):
        turn = self.result["turn_signal_candidates"]
        top = turn[0]
        self.assertEqual((top["source"], top["offset"]), ("vehicle", "0x1d8"), [c["name"] for c in turn[:6]])

        def best(side):
            return next(c for c in turn if c["side"] == side)

        left, right = best("left"), best("right")
        self.assertEqual(left["offset"], "0x1d8")
        self.assertTrue(left.get("bit") == 2 or left.get("value") == "0x4", left["name"])
        self.assertEqual(right["offset"], "0x1d8")
        self.assertTrue(right.get("bit") == 3 or right.get("value") == "0x8", right["name"])
        distractors = [i for i, c in enumerate(turn) if c["offset"] in ("0x1e4", "0x1e5", "0x1e6")]
        signal = [i for i, c in enumerate(turn) if c["offset"] == "0x1d8"]
        self.assertTrue(not distractors or max(signal[:2]) < min(distractors), [c["name"] for c in turn[:8]])
        e = left["evidence"]
        self.assertGreater(e["lead_s_median"], 0.5)  # on before the label starts (itself up to 4 s before the motion)
        self.assertAlmostEqual(e["toggle_hz_while_on"], 1.5, delta=0.3)
        self.assertEqual(len(e["vehicles_with_left"]), 3)

    def test_brake_bit_ranks_first(self):
        brake = self.result["brake_light_candidates"]
        top = brake[0]
        self.assertEqual((top["source"], top["offset"], top.get("bit")), ("vehicle", "0x1da", 0),
                         [c["name"] for c in brake[:5]])
        self.assertAlmostEqual(top["score"], 1.0, places=3)
        self.assertLess(next(c["score"] for c in brake if c["offset"] == "0x1e6"), top["score"])

    def test_byte_statistics(self):
        stats = {s["offset"]: s for s in self.result["bytes"]["vehicle"]}
        self.assertEqual(set(stats), {"0x1d8", "0x1da", "0x1e0", "0x1e4", "0x1e5", "0x1e6"})
        self.assertEqual(stats["0x1e0"]["distinct"], 256)
        self.assertEqual(set(stats["0x1d8"]["values"]), {"0x0", "0x4", "0x8"})
        self.assertEqual(len(stats["0x1d8"]["vehicles"]), 3)

    def test_path_window_moves_with_the_vehicle(self):
        for key, s in self.result["path_items"].items():
            self.assertEqual((s["size_min"], s["size_max"]), (10, 10))
            self.assertEqual(s["changes"]["other"], 0)
            self.assertEqual(s["consumed_from_front"], 29)
            self.assertAlmostEqual(s["m_per_consumed_entry"], 24.0, delta=1.0)
            self.assertIn("moves with the vehicle", s["reading"])
            self.assertAlmostEqual(s["travel_from_added_to_consumed_m_median"], 240.0, delta=5.0)
        rules = self.result["path_rules"]["v0"]
        self.assertEqual(rules["consumed_from_front"], 0)
        self.assertEqual(self.result["rule_types_seen"], ["0x1000 speed_limit"])
        self.assertTrue(json.dumps(self.result, allow_nan=False))


# ---- AI intent decode (docs/34, core 0.69.0) -------------------------------------------------------
PREFAB_UID, NODE_UIDS = 0x0530B9F278C80001, (0x0530B9F221480000, 0x0521207FD3280002)
# build() places the vehicle at local (3, 1, 4) in cell (10, -20): SCS world (5123, 1, -10236),
# ROS (5123, 10236). The prefab part runs 5 m east from ROS (5121, 10236).
X0, Y0 = 5120.0, 10236.0


def intent_world():
    """build() plus one prefab part on the vehicle's path: its traffic prefab (kdop, +0x250 uid,
    +0x258 map item list), the map prefab item with a node pointer array, and a float at vehicle
    +0x1A0 equal to its distance along the part (2.0 m)."""
    m, at = build()
    vt_part, vt_tprefab = m.vtable(0x600000), m.vtable(0x200000)
    nodes = []
    for uid, x in zip(NODE_UIDS, (X0 + 6.0, X0 + 1.0)):
        node = m.alloc(0x38)
        m.write(node, struct.pack("<3i", int(x * 256), 256, int(-Y0 * 256)))
        m.q(node + wp.LAYOUT["node_back_item"], at["prefab"])
        m.q(node + wp.LAYOUT["node_uid"], uid)
        nodes.append(node)
    item = m.alloc(0x200)
    m.q(item, at["vt_plain"])
    m.write(item + wp.LAYOUT["kdop_item_type"], b"\x04")
    m.q(item + wp.LAYOUT["kdop_item_uid"], PREFAB_UID)
    pointers = m.alloc(16)
    m.write(pointers, struct.pack("<2Q", *nodes))
    m.write(item + 0x108, struct.pack("<3Q", pointers, 2, 4))  # an array {data, size, capacity} of node pointers
    tprefab = m.alloc(0x2E0)
    m.q(tprefab, vt_tprefab)
    m.f(tprefab + 0x38, X0, 0.0, -Y0 - 1, 0.0, 0.0, X0 + 7, 2.0, -Y0 + 1, 0.0, 0.0)  # kdop min x, y, z, .. / max
    entries = m.alloc(24)
    m.q(entries, item)
    m.write(tprefab + wp.LAYOUT["traffic_item_uid"], struct.pack("<5Q", PREFAB_UID, ARRAY_VT, entries, 1, 2))
    part = m.alloc(0x100)
    m.q(part, vt_part)
    m.f(part + 0x70, 5.0)
    m.u32(part + 0x74, 2 << 16 | 0xC000)  # enters at map node 1, stays inside, map item 0
    m.q(part + 0x78, tprefab)
    m.write(part + 0x80, struct.pack("<2I", 4, 4))
    m.listing(at["vehicle"] + H["active_actor_path_items"], [part])
    m.f(at["vehicle"] + 0x1A0, 2.0)
    at.update(part=part, tprefab=tprefab, map_item=item, nodes=nodes)
    return m, at


def intent_map():
    """A provider --dump-junction JSON for intent_world(): map node 1 at ROS (X0 + 1, Y0), map node 0
    at (X0 + 6, Y0); curve 4 runs from descriptor node 0 (map node 1) 5 m east."""
    curves = [{"curve": i, "from_node": None, "to_node": None, "length_m": 1.0, "next": [], "points": [[0, 0], [1, 0]]} for i in range(4)]
    curves.append({"curve": 4, "from_node": 0, "to_node": None, "length_m": 5.0, "next": [],
                   "points": [[X0 + 1.0 + k, Y0] for k in range(6)]})
    return {"prefabs": [{"uid": f"{PREFAB_UID:x}", "curves": curves,
                         "nodes": [{"node": 0, "map_index": 1, "uid": f"{NODE_UIDS[1]:x}", "ros": [X0 + 1.0, Y0]},
                                   {"node": 1, "map_index": 0, "uid": f"{NODE_UIDS[0]:x}", "ros": [X0 + 6.0, Y0]}]}]}


ARRAY_VT = BASE + 0x100  # test_world_probe's collection vtable


class IntentDecodeTest(unittest.TestCase):
    def test_decode_path_item(self):
        raw = bytearray(0x90)
        struct.pack_into("<fI", raw, 0x70, 21.159, 0x01_43_C1_00 | 0x200)
        struct.pack_into("<2I", raw, 0x80, 17, 19)
        d = wp.decode_path_item(bytes(raw), 0x600000)
        self.assertEqual((d["kind"], d["node_in"], d["node_out"], d["map_item_index"], d["curve_first"], d["curve_last"]),
                         ("prefab_part", 2, 3, 1, 17, 19))
        self.assertTrue(d["border_in"] and d["border_out"])
        struct.pack_into("<I", raw, 0x74, 0x1C00)
        d = wp.decode_path_item(bytes(raw[:0x80]), 0x500000)
        self.assertEqual((d["kind"], d["lane"], d["flag_400"], d["flag_800"]), ("road_lane", 2, True, True))
        self.assertIn("error", wp.decode_path_item(b"\0" * 0x20, 0x500000))

    def test_paths_dump_decodes_the_part_and_its_map_item(self):
        m, at = intent_world()
        doc = wp.Probe(m, H).paths(12)
        v = next(x for x in doc["vehicles"] if x["address"] == hex(at["vehicle"]))
        part = v["path_items"]["entries"][0]
        self.assertEqual({k: part["decoded"][k] for k in ("kind", "node_in", "node_out", "map_item_index", "curve_first", "curve_last")},
                         {"kind": "prefab_part", "node_in": 1, "node_out": -1, "map_item_index": 0, "curve_first": 4, "curve_last": 4})
        traffic = doc["traffic_items"][hex(at["tprefab"])]
        self.assertEqual(len(traffic["full_hex"]), 0x2E0 * 2)
        decoded = traffic["decoded"]
        self.assertEqual(decoded["uid"], f"{PREFAB_UID:016x}")
        self.assertEqual((decoded["map_items"][0]["uid"], decoded["map_items"][0]["item_type_name"]), (f"{PREFAB_UID:016x}", "prefab"))
        like = decoded["map_items"][0]["node_like"]
        self.assertEqual([(n["off"], n.get("array_index"), n["uid"]) for n in like],
                         [(hex(0x108), 0, f"{NODE_UIDS[0]:016x}"), (hex(0x108), 1, f"{NODE_UIDS[1]:016x}")])
        self.assertEqual(len(v["object_hex"]), 0x600 * 2)
        self.assertEqual(v["intent"], [["prefab_part", 5.0, f"{PREFAB_UID:016x}", 1, -1, 4, 4]])
        self.assertTrue(json.dumps(doc, allow_nan=False))

    def test_check_parts_against_the_map(self):
        m, at = intent_world()
        doc = json.loads(json.dumps(wp.Probe(m, H).paths(12)))
        doc["metadata"] = {"module_base": hex(BASE)}
        # check_parts tells kinds by the 1.62.3.3 vtable RVAs; the fake image puts vtables elsewhere.
        for v in doc["vehicles"]:
            for e in v["path_items"]["entries"]:
                if e["address"] == hex(at["part"]):
                    e["hex"] = struct.pack("<Q", BASE + ai.PREFAB_PART_RVA).hex() + e["hex"][16:]
        result = ai.check_parts(doc, intent_map())
        self.assertEqual({k: result["counts"][k] for k in ("prefab_parts", "matched", "no_match")}, {"prefab_parts": 1, "matched": 1, "no_match": 0})
        self.assertEqual({k: result["map_uid"][k] for k in ("parts_with_decoded_traffic_item", "core_uid_equals_map_prefab", "traffic_uid_is_first_map_item")},
                         {"parts_with_decoded_traffic_item": 1, "core_uid_equals_map_prefab": 1, "traffic_uid_is_first_map_item": 1})
        self.assertEqual(result["node_uid_words"]["0x108[0]"], {"node_of_prefab": 1, "same_map_index": 1, "seen": 1})
        self.assertEqual(result["node_uid_words"]["0x108[1]"]["same_map_index"], 1)
        progress = [c for c in result["progress"]["candidates"] if c["reading"] == "progress"]
        self.assertIn(hex(0x1A0), [c["offset"] for c in progress])
        self.assertEqual(result["progress"]["vehicles_on_a_matched_part"], 1)


class ExitCheckTest(unittest.TestCase):
    P = 0x0530B9F278C80001

    def seg(self, kind, node_in=-1, node_out=-1, last=-1, uid=None):
        return (kind, 10.0, self.P if uid is None else uid, node_in, node_out, last, last)

    def test_exit_prediction(self):
        lane, entry, out2 = self.seg(1, uid=5), self.seg(2, 0), self.seg(2, -1, 2, 9)
        self.assertEqual(ai.exit_prediction([lane, entry, out2, lane]), (2, self.P, 2, 9))
        self.assertIsNone(ai.exit_prediction([lane, entry]))
        # an exit into another map prefab of the same junction is not the exit from the junction
        self.assertEqual(ai.exit_prediction([entry, self.seg(2, -1, 1, 3), self.seg(2, 0, 2, 9, uid=7), lane])[1:], (7, 2, 9))

    def test_tracks_came_true_or_not(self):
        lane, entry, out2, out3 = self.seg(1, uid=5), self.seg(2, 0), self.seg(2, -1, 2, 9), self.seg(2, -1, 3, 11)
        frames = [(0.0, {7: (0.0, 0.0, [lane, entry, out2, lane]), 8: (0.0, 5.0, [lane, entry, out2, lane]), 9: (50, 50, [lane, entry, out2, lane])}),
                  (1.0, {7: (4.0, 0.0, [entry, out2, lane]), 8: (2.0, 6.0, [entry, out3, lane])}),
                  (2.0, {7: (9.0, 0.0, [out2, lane]), 8: (0.5, 9.0, [out3, lane])})]
        nodes = {(self.P, 2): (10.0, 0.0), (self.P, 3): (0.0, 10.0)}
        result = ai.check_exit_tracks(frames, nodes)
        self.assertEqual({k: result[k] for k in ("predictions", "came_true", "other_exit", "unknown", "reached", "other_node", "not_reached")},
                         {"predictions": 4, "came_true": 2, "other_exit": 1, "unknown": 1, "reached": 2, "other_node": 1, "not_reached": 1})
        # Vehicle 8 changed its plan at t=1: the t=0 prediction (node 2) missed, the new one (node 3)
        # came true; vehicle 9 left the published set.
        self.assertEqual(sorted((e["vehicle"], e["game_state"], e["position"]) for e in result["examples"]),
                         [(8, "other_exit", "other_node"), (9, "unknown", "not_reached")])


class YieldIntentCheckTest(unittest.TestCase):
    """--check-yield-intent (P1-17): the planner's verdicts in /ets2/planning/debug against the tracks."""
    # A flow along +x from (-80, 0) to the record point (0, 0); the conflict of prefab "abc" at s 115.
    APPROACH = [[-80.0 + 3 * k, 0.0] for k in range(27)] + [[0.0, 0.0]]
    LANE = {"path_id": 4, "revision": 2, "events": [
        {"type": "conflict", "s": 115.0, "prefab": "abc", "kind": "merge", "radius_m": 6.0, "own_priority": 6,
         "others": [{"priority": 12, "curve": 33, "approach": APPROACH}]}]}

    @staticmethod
    def record(t, vehicles):
        return (t, {"lane": {"path_id": 4, "revision": 2},
                    "junctions": [{"prefab": "abc", "conflicts": [{"s": 115.0, "kind": "merge", "radius_m": 6.0,
                                                                   "flows": [{"priority": 12, "curve": 33, "vehicles": vehicles}]}]}],
                    "yield_intent": {"mode": "shadow", "with_intent": {"stop": False}, "differs": True}})

    @staticmethod
    def vehicle(vid, exit_, verdict="overlaps, given way to", kept=False, uid=None, position="unknown"):
        intent = {"exit": exit_, "why": "", "uid": uid or exit_, "position": position, "by": "uid"}
        if kept:
            intent["kept"] = True
        return {"id": vid, "verdict": verdict, "intent": intent}

    def test_flow_outcome(self):
        through = [(t, -40 + 8 * t, 0.2) for t in range(8)]
        self.assertEqual(ai.flow_outcome(self.APPROACH, through), ("passed", 5))
        # off the line 20 m before the point: left
        exits = [(0, -40, 0), (1, -30, 0.5), (2, -22, 4), (3, -18, 9), (4, -15, 16)]
        self.assertEqual(ai.flow_outcome(self.APPROACH, exits), ("left", 3))
        # on the line, never at the point: unknown
        self.assertEqual(ai.flow_outcome(self.APPROACH, [(0, -40, 0), (1, -35, 0)]), ("unknown", None))
        self.assertEqual(ai.flow_outcome(self.APPROACH, []), ("unknown", None))

    def test_lane_file_doc(self):
        wrapped = json.dumps({"exists": True, "file": "f.json", "side": "main", "version": 3, "content": self.LANE})
        self.assertEqual(ai.lane_file_doc(wrapped)["revision"], 2)
        self.assertEqual(ai.lane_file_doc(json.dumps(self.LANE))["path_id"], 4)
        self.assertIsNone(ai.lane_file_doc(json.dumps({"exists": False, "content": None})))
        self.assertIsNone(ai.lane_file_doc("not json"))

    def test_lane_conflict_flow(self):
        self.assertEqual(ai.lane_conflict_flow(self.LANE, "ABC", 115.04, 33)[-1], [0.0, 0.0])
        self.assertIsNotNone(ai.lane_conflict_flow(self.LANE, "abc", 115.0, None, 0))   # by index
        self.assertIsNone(ai.lane_conflict_flow(self.LANE, "abc", 117.0, 33))
        self.assertIsNone(ai.lane_conflict_flow(self.LANE, "abd", 115.0, 33))

    def test_verdicts_against_the_tracks(self):
        # 1 leaves and left (right: on would drop it), 2 leaves and passed (wrong), 3 passes and passed,
        # 4 leaves but kept near the zone and passed (not dropped), 5 unknown and left.
        debug = [self.record(10.0, [self.vehicle(1, "leaves"), self.vehicle(2, "leaves", "overlaps"), self.vehicle(3, "passes", "clear"),
                                    self.vehicle(4, "leaves", "clear", kept=True), self.vehicle(5, "unknown", "clear")]),
                 self.record(10.1, [self.vehicle(1, "leaves")])]
        left = [(10 + k, -40 + 5 * k, 0 if k < 3 else 4 * (k - 2)) for k in range(8)]
        passed = [(10 + k, -40 + 8 * k, 0.0) for k in range(8)]
        tracks = {1: left, 2: passed, 3: passed, 4: passed, 5: left}
        result = ai.check_yield_intent(debug, {(4, 2): self.LANE}, tracks)
        self.assertEqual(result["keys"], 5)
        self.assertEqual(result["outcome"], {"passed": 3, "left": 2, "unknown": 0})
        self.assertEqual(result["said"]["leaves"], {"passed": 2, "left": 1, "unknown": 0})
        self.assertEqual(result["said"]["passes"], {"passed": 1, "left": 0, "unknown": 0})
        self.assertEqual(result["dropped_by_on"], {"passed": 1, "left": 1, "unknown": 0})
        self.assertEqual(result["given_way_to_and_dropped"], {"passed": 0, "left": 1, "unknown": 0})
        self.assertEqual(result["kept_near_zone"], {"passed": 1, "left": 0, "unknown": 0})
        self.assertEqual([(w["vehicle"], w["outcome"]) for w in result["wrong"]], [(2, "passed")])
        self.assertEqual(result["other_way"]["ticks"], 2)
        self.assertEqual(result["other_way"]["differs_ticks"], 2)
        self.assertAlmostEqual(result["other_way"]["differs_s"], 0.1, places=6)
        # A lane file version the record names but the recording lacks: a note, no key.
        result = ai.check_yield_intent(debug, {}, tracks)
        self.assertEqual(result["keys"], 0)
        self.assertTrue(any("lane file version" in n for n in result["notes"]))


if __name__ == "__main__":
    unittest.main()

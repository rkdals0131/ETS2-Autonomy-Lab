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


if __name__ == "__main__":
    unittest.main()

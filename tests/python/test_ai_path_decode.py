"""research/world_probe.py --paths additions (path item tail, arrays, traffic item, rule objects
alone, rule targets) on synthetic memory, and research/ai_path_decode.py on the probe's own output
with a synthetic junction map: rule sizes, rule -> item, the field tables, the chain match and the
priority / blinker / intersection record cross-check.

Run: py -3 -m unittest tests.python.test_ai_path_decode -v   (or pixi run test-python)
"""
import json
from pathlib import Path
import struct
import sys
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "research"))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import world_probe as wp  # noqa: E402
import ai_path_decode as apd  # noqa: E402
from test_world_probe import BASE, IMAGE_SIZE, build, hints  # noqa: E402

H = hints()
FLT_MAX_BITS = 0x7F7FFFFF


def lane(m, vtable, length, traffic_item, arr18=(), arr48=(), tail=b""):
    """A path item: vtable, array_dyn at +0x18 and +0x48, length +0x70, traffic item +0x78, tail bytes."""
    item = m.alloc(0x100)
    m.q(item, vtable)
    for at, entries in ((0x18, arr18), (0x48, arr48)):
        data = m.alloc(max(8, 16 * len(entries)))
        for i, e in enumerate(entries):
            m.q(data + 8 * i, e)
        m.write(item + at, struct.pack("<4Q", BASE + 0x100, data, len(entries), len(entries) + 1))
    m.f(item + 0x70, length)
    m.q(item + 0x78, traffic_item)
    if tail:
        m.write(item + 0x80, tail)
    return item


def rule(m, at, vtable, vtable2, item, start, length, payload):
    """A rule object at a fixed address: vtable, flag byte 0, second vtable, item, start, length, payload."""
    m.q(at, vtable)
    m.q(at + 0x10, vtable2)
    m.q(at + 0x18, item)
    m.f(at + 0x20, start)
    if length is None:
        m.u32(at + 0x28, FLT_MAX_BITS)
    else:
        m.f(at + 0x28, length)
    for off, raw in payload.items():
        m.write(at + off, raw)


class World:
    """One AI vehicle on a prefab part (curve 0 + curve 1, 17 m) and a road lane (40 m), with a
    speed limit pair, a priority rule, a lights rule and an intersection slot."""

    def __init__(self, extra_rules=0):
        m, at = build()
        self.m, self.at = m, at
        m.q(at["prefab"], at["vt_plain"])  # the kdop prefab item gets a vtable
        vt_part, vt_road_lane = m.vtable(0x600000, 0x2414CA0), m.vtable(0x500000, 0x24141E0)
        vt_tprefab = m.vtable(0x200000)
        vt_speed, vt_prio, vt_lights, vt_slot = m.vtable(0x1000), m.vtable(0xD000), m.vtable(0x6000), m.vtable(0x10000)
        vt_second, vt_isect = m.vtable(None), m.vtable(0x5000)
        traffic_prefab = m.alloc(0x100)
        m.q(traffic_prefab, vt_tprefab)
        m.q(traffic_prefab + 0x20, at["prefab"])
        self.traffic_prefab = traffic_prefab
        pool = m.alloc(0x400)      # rule objects of equal size side by side, as in the game's pools
        speed_a, speed_b = pool, pool + 0x48
        prio, lights, slot = pool + 0x100, pool + 0x180, pool + 0x200
        isect, source = m.alloc(0x80), m.alloc(0x80)
        m.q(isect, vt_isect)
        m.f(source + 8, 36.111)
        self.rules = [speed_a, prio, lights, slot, speed_b]
        many = [m.alloc(8) for _ in range(extra_rules)]
        self.part = lane(m, vt_part, 17.0, traffic_prefab, arr18=[at["vehicle"]], arr48=[speed_a, prio, lights, slot] + many,
                         tail=struct.pack("<Q", at["vehicle"]))
        m.write(self.part + 0x74, bytes([0, 0xC1, 0x01, 0]))  # entry at map node 0, no exit node
        self.road = lane(m, vt_road_lane, 40.0, m.alloc(0x40), arr48=[speed_b])
        rule(m, speed_a, vt_speed, vt_second, self.part, 17.0, None,
             {0x30: struct.pack("<Q", source), 0x38: struct.pack("<f", 36.111), 0x40: struct.pack("<II", 0xFFFFFFFF, 255)})
        rule(m, speed_b, vt_speed, vt_second, self.road, 5.0, None,
             {0x30: struct.pack("<Q", source), 0x38: struct.pack("<f", 36.111), 0x40: struct.pack("<II", 0xFFFFFFFF, 255)})
        rule(m, prio, vt_prio, vt_second, self.part, 10.0, 7.0, {0x38: struct.pack("<iI", 6, 7)})
        rule(m, lights, vt_lights, vt_second, self.part, 10.0, 7.0, {0x38: struct.pack("<I", 3)})
        rule(m, slot, vt_slot, vt_second, self.part, 12.0, 5.0,
             {0x30: struct.pack("<QQQ", slot + 0x30, slot + 0x30, isect), 0x48: struct.pack("<Iff", 1, 2.0, 5.0)})
        m.listing(at["vehicle"] + H["active_actor_path_items"], [self.part, self.road])
        m.listing(at["vehicle"] + H["active_actor_path_rules"], self.rules)
        self.doc = wp.Probe(m, H).paths(12)
        self.doc["metadata"] = {"module_base": hex(BASE), "image_size": hex(IMAGE_SIZE), "utc": "synthetic"}

    def vehicle(self):
        return next(v for v in self.doc["vehicles"] if v["address"] == hex(self.at["vehicle"]))


def junction_map():
    """Provider --dump-junction-near shape: one prefab, curves 0 -> 1 (one chain, 17 m) along the
    vehicle's line (ROS y = -4), curve 2 merging into the end of curve 1; a merge record group."""
    def pts(x0, x1, y0=-4.0, y1=-4.0, n=None):
        n = n or int(round(abs(x1 - x0)))
        # The synthetic vehicle sits at local (3, 4) in cell (10, -20): world (5123, -10236), ROS (5123, 10236),
        # heading +y (identity quaternion, SCS forward -Z). The curves run along +y from 3 m behind it.
        return [[5123 + (y0 + 4) + (y1 - y0) * k / n, 10233 + x0 + (x1 - x0) * k / n] for k in range(n + 1)]
    curve = lambda i, length, points, nxt, prv, prio, blink, from_node=None, to_node=None: {  # noqa: E731
        "curve": i, "length_m": length, "points": points, "next": nxt, "prev": prv, "priority_modifier": prio,
        "blinker": blink, "semaphore_id": -1, "traffic_rule": "", "from_node": from_node, "to_node": to_node}
    return {"prefabs": [{
        "uid": "abc1", "descriptor": "/prefab2/test/test_tmpl.ppd",
        "nodes": [{"node": 0, "map_index": 0}, {"node": 1, "map_index": 1}, {"node": 2, "map_index": 2}],
        "curves": [curve(0, 10.0, pts(0, 10), [1], [], 0, "NoBlinker", from_node=0),
                   curve(1, 7.0, pts(10, 17), [3], [0], 6, "RightBlinker"),
                   curve(2, 7.0, pts(10, 17, -12, -4), [3], [], 12, "NoBlinker", from_node=2),
                   curve(3, 3.0, pts(17, 20), [], [1, 2], 0, "NoBlinker", to_node=1)],
        "intersections": [{"index": 0, "curve": 1, "position": 7.0, "radius": 5.0, "flags": "0x00020020"},
                          {"index": 1, "curve": 2, "position": 7.0, "radius": 5.0, "flags": "0x00000000"}]}],
        "signs": []}


class ProbeAdditionsTest(unittest.TestCase):
    def setUp(self):
        self.w = World()

    def test_path_item_length_tail_arrays_and_traffic_item(self):
        items = self.w.vehicle()["path_items"]["entries"]
        part = items[0]
        self.assertEqual(part["length_m"], 17.0)
        self.assertEqual(len(part["hex"]), 0x80 * 2)  # the first 0x80 bytes stay as before
        self.assertEqual(part["tail"]["from"], "0x80")
        self.assertEqual(part["tail"]["words"][0]["actor"], "traffic.scania_r")
        rules48 = part["arrays"]["0x48"]
        self.assertEqual((rules48["size"], [e.get("rule_index") for e in rules48["elements"]]), (4, [0, 1, 2, 3]))
        occ = part["arrays"]["0x18"]["elements"]
        self.assertEqual(occ[0]["actor"], "traffic.scania_r")
        key = part["traffic_item"]
        self.assertEqual(key, hex(self.w.traffic_prefab))
        traffic = self.w.doc["traffic_items"][key]
        self.assertEqual(traffic["traffic_type"], "0x200000 traffic_prefab")
        self.assertEqual((traffic["map_item"]["uid"], traffic["map_item"]["item_type"], traffic["map_item"]["off"]),
                         ("000000001234abcd", 4, "0x20"))
        self.assertEqual(items[1]["arrays"]["0x48"]["elements"][0]["rule_index"], 4)
        self.assertTrue(json.dumps(self.w.doc, allow_nan=False))

    def test_rule_alone_cut_at_the_neighbour_or_the_size_hint(self):
        rules = self.w.vehicle()["path_rules"]["entries"]
        first, last = rules[0]["alone"], rules[4]["alone"]
        self.assertEqual(first["size"], "0x48")
        self.assertIn("typed object at +0x48 (0x1000 speed_limit", first["how"])
        self.assertEqual(len(first["hex"]), 0x48 * 2)
        self.assertEqual((last["size"], last["how"].split(" (")[0]), ("0x48", "size seen on 1.62.3.3"))
        ptrs = {p["off"]: p for p in first["pointers"]}
        self.assertEqual(ptrs["0x18"]["path_item_index"], 0)
        target = ptrs["0x30"]["target"]
        self.assertIn(target, self.w.doc["rule_targets"])
        slot = {p["off"]: p for p in rules[3]["alone"]["pointers"]}
        self.assertEqual(slot["0x30"]["into_rule"], {"index": 3, "offset": "0x30"})
        self.assertEqual(self.w.doc["rule_targets"][slot["0x40"]["target"]]["traffic_type"], "0x5000 intersection")
        self.assertEqual(rules[4]["alone"]["pointers"][0]["path_item_index"], 1)

    def test_bounded_array_elements(self):
        w = World(extra_rules=30)
        arr = w.vehicle()["path_items"]["entries"][0]["arrays"]["0x48"]
        self.assertEqual((arr["size"], len(arr["elements"])), (34, wp.LIMITS["path_array_elements"]))
        self.assertIn("first 16 of 34", arr["note"])


class DecodeTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.w = World()
        cls.out = apd.decode(cls.w.doc, junction_map())

    def test_rule_sizes_and_relations(self):
        sizes = self.out["rule_sizes"]
        self.assertEqual(sizes["speed_limit"]["size"], "0x48")
        checks = {c["check"].split(" (")[0]: c for c in self.out["checks"]}
        c = checks["rule +0x18 is one of the same vehicle's path items"]
        self.assertEqual((c["holds"], c["of"]), (5, 5))
        c = checks["rule span [+0x20, +0x20 + +0x28] lies on its item"]
        self.assertEqual(c["holds"], c["of"])
        c = checks["item +0x48 elements are rules of the vehicle's list"]
        self.assertEqual((c["holds"], c["of"]), (5, 5))
        self.assertIn("actor True / index in its list 0", checks["item +0x18 elements"]["note"])

    def test_vehicle_items_and_rules(self):
        v = next(v for v in self.out["vehicles"] if v["name"] == "traffic.scania_r")
        self.assertEqual([(i["kind"], i["length_m"], i["path_s"]) for i in v["items"]],
                         [("prefab_part", 17.0, 0.0), ("road_lane", 40.0, 17.0)])
        speed = [r for r in v["rules"] if r["type"] == "speed_limit"]
        self.assertEqual([(r["item_index"], r["length_m"], r["path_s"]) for r in speed], [(0, "open", 17.0), (1, "open", 22.0)])
        self.assertAlmostEqual(speed[0]["values"]["limit_mps"], 36.111, places=3)
        first = v["items"][0]
        self.assertEqual([e.get("rule_index") for e in first["arrays"]["0x48"]["elements"]], [0, 1, 2, 3])
        self.assertEqual((first["map_item"]["uid"], first["traffic_item_type"]), ("000000001234abcd", "0x200000 traffic_prefab"))
        self.assertIn("+0x80..", first["raw"])  # the tail joined the item bytes

    def test_field_table_readings(self):
        fields = {f["off"]: f for f in self.out["field_tables"]["priority_modifier"]["fields"]}
        self.assertEqual((fields["0x38"]["name"], fields["0x38"]["values"]), ("priority", {"6": 1}))
        self.assertEqual(fields["0x18"]["classes"], {"own_path_item": 1})

    def test_map_crosscheck(self):
        m = self.out["map"]
        pv = next(v for v in m["per_vehicle"] if v["name"] == "traffic.scania_r")
        self.assertEqual((pv["matched_prefab_items"], pv["prefab_items"]), (1, 1))
        self.assertAlmostEqual(pv["on_item_0"]["s_m"], 3.0, places=2)
        s = m["summary"]
        self.assertEqual(s["priority"]["pairs"], {"memory 6 / map 6": 1})
        self.assertEqual(s["blinker"]["pairs"], {"memory 3 / map RightBlinker": 1})
        self.assertEqual(s["intersection_slot"]["start_and_length_within_0.05_m"], 1)
        self.assertEqual(s["intersection_slot"]["group_kinds"], {"merge": 1})
        self.assertEqual(s["item_nodes"]["byte_76_nibbles_are_entry_exit_map_node_plus_1"], 1)
        self.assertTrue(json.dumps(self.out, allow_nan=False))


if __name__ == "__main__":
    unittest.main()

"""research/world_probe.py search and parsing over a synthetic memory image (no game): a traffic
light and a gate from a prefab segment, AI vehicles with a two-trailer chain, path rule kinds, the
player's truck, offsets shifted from their hints, a build that is not the verified one, pattern and
schema candidates that disagree, and an offset that cannot be found.

Run: py -3 -m unittest tests.python.test_world_probe -v   (or pixi run test-python)
"""
import contextlib
import io
import json
from pathlib import Path
import struct
import sys
import tempfile
import unittest
from unittest import mock

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "research"))
import world_probe as wp  # noqa: E402

BASE = 0x140000000
IMAGE_SIZE = 0x4000000


class FakeMemory:
    """Sparse memory: written ranges are readable, everything else raises OSError."""

    def __init__(self):
        self.base, self.image_size = BASE, IMAGE_SIZE
        self.segments = {}
        self.next_heap = 0x20000000
        self.next_code = BASE + 0x1000

    def write(self, address, data):
        for start, buf in self.segments.items():
            if start <= address and address + len(data) <= start + len(buf):
                buf[address - start:address - start + len(data)] = data
                return
        self.segments[address] = bytearray(data)

    def read(self, address, size):
        for start, buf in self.segments.items():
            if start <= address and address + size <= start + len(buf):
                return bytes(buf[address - start:address - start + size])
        raise OSError(f"unmapped {address:#x}+{size}")

    def alloc(self, size):
        address = self.next_heap
        self.next_heap += (size + 0xFFF) & ~0xFFF
        self.write(address, bytes(size))
        return address

    def q(self, address, value):
        self.write(address, struct.pack("<Q", value))

    def u32(self, address, value):
        self.write(address, struct.pack("<I", value))

    def f(self, address, *values):
        self.write(address, struct.pack(f"<{len(values)}f", *values))

    def vtable(self, kind=None, rva=None):
        """A vtable in the image whose slot 1 is `mov eax,kind; ret` (no getter when kind is None)."""
        getter = self.next_code
        self.next_code += 0x10
        self.write(getter, (b"\xB8" + struct.pack("<I", kind) + b"\xC3") if kind is not None else b"\xCC" * 6)
        address = BASE + rva if rva is not None else self.next_code
        if rva is None:
            self.next_code += 0x20
        self.write(address, struct.pack("<QQQQ", getter, getter, getter, getter))
        return address

    def array(self, at, entries, stride=8, first=None):
        data = self.alloc(max(len(entries) * stride, 8))
        for i, entry in enumerate(entries):
            self.write(data + i * stride, entry if isinstance(entry, bytes) else struct.pack("<Q", entry))
        self.write(at, struct.pack("<4Q", ARRAY_VT if first is None else first, data, len(entries), len(entries) + 2))

    def string(self, at, text):
        data = self.alloc(64)
        self.write(data, text.encode() + b"\0")
        self.write(at, struct.pack("<QQIIQ", STRING_VT, data, len(text), 32, 0))

    def listing(self, at, items):
        nodes = [self.alloc(0x18) for _ in items]
        empty = 0
        for i, (node, item) in enumerate(zip(nodes, items)):
            following = nodes[i + 1] if i + 1 < len(nodes) else nodes[0]
            self.write(node, struct.pack("<3Q", following, 0, item))
        head = struct.pack("<4Q", LIST_VT, len(items), nodes[0] if nodes else 0, nodes[-1] if nodes else 0)
        head += bytes(16) + struct.pack("<QQ", empty, 64)
        self.write(at, head)


ARRAY_VT, STRING_VT, LIST_VT = BASE + 0x100, BASE + 0x200, BASE + 0x300


def hints():
    fields, info = wp.load_schema(wp.VERIFIED_VERSION)
    return wp.schema_hints(fields, info["directory"])[0]


def build(shift=None, cars=0, player_in_array=True):
    """The synthetic world. shift: {field: delta} writes that field delta bytes after its hint
    (and leaves something that fails the field's validator at the hint, as a moved member does);
    cars: extra AI vehicles without trailers (so a search has a clear majority)."""
    shift = shift or {}
    H = hints()
    O = lambda field: H[field] + shift.get(field, 0)  # noqa: E731
    m = FakeMemory()
    m.write(BASE, bytes(0x400))  # the image header page also holds the collection vtables
    vt_light = m.vtable(0x2000, wp.VTABLE_HINTS[0x2000])
    vt_semaphore = m.vtable(7, wp.VTABLE_HINTS[7])
    vt_vehicle = m.vtable(1, wp.VTABLE_HINTS[1])
    vt_trailer = m.vtable(3, wp.VTABLE_HINTS[3])
    vt_player = m.vtable(2)
    vt_speed_limit = m.vtable(0x1000)
    vt_plain = m.vtable(None)  # controller / manager / physics objects: a vtable without a type getter

    ctrl, manager = m.alloc(0x4000), m.alloc(0x800)
    m.q(ctrl, vt_plain)
    m.q(manager, vt_plain)
    m.q(BASE + H["controller_rva"], ctrl)
    m.q(BASE + H["traffic_rva"], manager)

    def placement(obj, xyz, cell=(10, -20), quat=(1.0, 0.0, 0.0, 0.0)):
        m.write(obj + O("actor_placement"), struct.pack("<3f2h4f", *xyz, *cell, *quat))

    def aabb(obj, lo, hi):
        m.f(obj + O("actor_aabb"), *lo, *hi)

    # Nearby items: a road (type 3) and a prefab (type 4) whose segment holds two semaphores.
    road, prefab, segment = m.alloc(0x50), m.alloc(0x50), m.alloc(0x100)
    m.write(road + O("kdop_item_type"), b"\x03")
    m.q(road + O("kdop_item_uid"), 0x1234ABC1)
    m.write(prefab + O("kdop_item_type"), b"\x04")
    m.q(prefab + O("kdop_item_uid"), 0x1234ABCD)
    m.q(prefab + O("prefab_segment"), segment)
    m.array(ctrl + O("nearby_items"), [road, prefab])
    light_actor, gate_actor, light_rule = m.alloc(0x200), m.alloc(0x200), m.alloc(0xC0)
    m.array(segment + O("segment_semaphores"),
            [struct.pack("<IIQ", 5, 0, light_actor), struct.pack("<IIQ", 6, 0, gate_actor)], stride=16)
    for actor, x in ((light_actor, 30.0), (gate_actor, 80.0)):
        m.q(actor, vt_semaphore)
        placement(actor, (x, 1.0, 0.0))
    m.u32(light_actor + wp.LAYOUT["semaphore_lamp_mask"], 0x200210)
    m.u32(light_actor + O("gate_state"), 4)
    m.q(light_rule, vt_light)
    m.q(light_actor + O("semaphore_actor_rule"), light_rule)
    if "light_state" in shift:
        m.u32(light_rule + H["light_state"], 0x12345)  # what now sits at the old place
    m.u32(light_rule + O("light_state"), 2)
    m.f(light_rule + O("light_time_remaining"), 12.5)
    m.write(light_rule + wp.LAYOUT["light_plan"], struct.pack("<6Q2I", 16_000_000, 3_000_000, 24_000_000, 0,
                                                              43_000_000, 22_000_000, 1410, 270))
    m.u32(gate_actor + O("gate_state"), 0xABCD0003)  # one byte is the state; the rest is other data
    m.f(gate_actor + O("gate_time_to_open"), 3.0, 1.5)
    m.f(gate_actor + O("gate_time_to_close"), 4.0, 0.0)
    m.write(gate_actor + O("gate_animation_mode"), b"\x02\x01")
    m.f(gate_actor + O("gate_animation_time_elapsed"), 0.75)

    # Traffic manager: object array (the light again + a speed limit), the player, the vehicles.
    # The object array's first qword is a heap pointer, not a vtable (seen live on 1.62.3.3).
    speed_limit = m.alloc(0x40)
    m.q(speed_limit, vt_speed_limit)
    m.array(manager + O("traffic_objects"), [light_actor, speed_limit, 0], first=m.alloc(8))
    player = m.alloc(0x100)
    m.q(player, vt_player)
    placement(player, (0.0, 1.0, 0.0))
    m.array(manager + O("manager_player_vehicles"), [player] if player_in_array else [])

    vehicle, bad_vehicle, physics = m.alloc(0x600), m.alloc(0x600), m.alloc(0x100)
    trailer1, trailer2 = m.alloc(0x320), m.alloc(0x320)
    extra = [m.alloc(0x600) for _ in range(cars)]
    m.array(manager + O("spawned_1"), [struct.pack("<QQ", vehicle, 0)], stride=16)
    m.array(manager + O("spawned_2"), [struct.pack("<QQ", v, 0) for v in [vehicle, bad_vehicle] + extra], stride=16,
            first=m.alloc(8))
    for v in [vehicle, bad_vehicle] + extra:
        m.q(v, vt_vehicle)
        aabb(v, (-1.25, 0.0, -6.0), (1.25, 3.5, 6.0))
    placement(vehicle, (3.0, 1.0, 4.0))
    placement(bad_vehicle, (3.0, 1.0, 4.0), quat=(0.5, 0.0, 0.0, 0.0))  # what a shifted offset looks like
    m.q(physics, vt_plain)
    m.q(vehicle + O("physics"), physics)
    m.f(physics + O("speed"), 13.9, -0.5)
    for i, v in enumerate([vehicle] + extra):
        m.string(v + O("ai_vehicle_id_name"), "traffic.scania_r" if v == vehicle else f"traffic.car_{i}")
        m.string(v + O("ai_vehicle_type_name"), "truck" if v == vehicle else "car")
    for i, v in enumerate(extra):
        placement(v, (40.0 + i, 1.0, 4.0))
        car_physics = m.alloc(0x100)
        m.q(car_physics, vt_plain)
        m.q(v + O("physics"), car_physics)
        m.f(car_physics + O("speed"), 20.0 + i, 0.25)
        m.array(v + O("ai_vehicle_tasks"), [m.alloc(8)])
        m.listing(v + O("active_actor_path_items"), [m.alloc(8)])
        m.listing(v + O("active_actor_path_rules"), [speed_limit])
    m.q(vehicle + O("ai_vehicle_navigation"), m.alloc(0x40))
    m.q(vehicle + O("actor_slave"), trailer1)
    m.q(vehicle + O("ai_vehicle_trailer"), trailer1)
    m.array(vehicle + O("ai_vehicle_tasks"), [m.alloc(8), m.alloc(8), m.alloc(8)])
    m.listing(vehicle + O("active_actor_path_items"), [m.alloc(8) for _ in range(5)])
    holder = m.alloc(0x20)
    m.q(holder + 8, speed_limit)
    m.listing(vehicle + O("active_actor_path_rules"), [light_rule, holder])
    for t, owner, slave, z in ((trailer1, vehicle, trailer2, 12.0), (trailer2, trailer1, 0, 26.0)):
        m.q(t, vt_trailer)
        placement(t, (3.0, 1.0, z))
        aabb(t, (-1.3, 0.0, -6.8), (1.3, 4.0, 6.8))
        m.q(t + O("actor_owner"), owner)
        m.q(t + O("actor_slave"), slave)
        m.q(t + O("ai_trailer_slave"), slave)
    return m, dict(ctrl=ctrl, manager=manager, light_actor=light_actor, gate_actor=gate_actor, light_rule=light_rule,
                   vehicle=vehicle, bad_vehicle=bad_vehicle, trailer1=trailer1, trailer2=trailer2, physics=physics,
                   vt_plain=vt_plain, extra=extra, road=road, prefab=prefab, speed_limit=speed_limit, player=player,
                   holder=holder)


def by_address(items, address):
    return {item["address"]: item for item in items}[hex(address)]


class WorldProbeTest(unittest.TestCase):
    def setUp(self):
        self.memory, self.at = build()
        self.doc = wp.Probe(self.memory, hints()).dump()

    def test_roots_and_hints_hold(self):
        search = self.doc["search"]
        self.assertEqual(search["roots"]["controller"]["chosen"], hex(0x3714FB0))
        self.assertEqual(search["roots"]["traffic_manager"]["chosen"], hex(0x3715000))
        self.assertEqual(search["discovered"], [])
        self.assertEqual(search["not_found"], [])
        statuses = {c["field"]: c["status"] for c in search["checked"]}
        self.assertEqual(statuses["traffic_objects"], "hint holds")  # first qword not a vtable: still accepted
        self.assertEqual(statuses["spawned_2"], "hint holds")
        seen = search["vtables_seen"]["0x1 traffic_ai_vehicle"]
        self.assertEqual(seen, [{"vtable_rva": hex(0x2410AD8), "getter_slot": 1, "hint": hex(0x2410AD8),
                                 "matches_hint": True}])

    def test_traffic_light(self):
        light = by_address(self.doc["semaphores"], self.at["light_actor"])
        self.assertEqual(light["kind"], "traffic_light")
        self.assertEqual(light["light"], {"state_raw": 2, "state": "RED", "time_remaining_s": 12.5})
        self.assertEqual(light["rule_type_name"], "traffic_light")
        self.assertEqual(light["raw_lamp_mask"], hex(0x200210))
        self.assertEqual(light["raw_actor_state_u32"], hex(4))
        self.assertEqual(light["light_raw_unverified"], {
            "raw_plan_us": [16_000_000, 3_000_000, 24_000_000, 0], "raw_cycle_us": 43_000_000,
            "raw_offset_us": 22_000_000, "raw_sleep_from_min": 1410, "raw_sleep_to_min": 270})
        sources = sorted(o["source"] for o in light["origins"])
        self.assertEqual(sources, ["prefab", "traffic_objects"])
        prefab = next(o for o in light["origins"] if o["source"] == "prefab")
        self.assertEqual((prefab["semaphore_id"], prefab["prefab_uid"]), (5, "000000001234abcd"))
        self.assertEqual(light["distance_m"], 30.0)
        self.assertEqual(self.doc["player"]["source"], "traffic_object")
        self.assertEqual(self.doc["semaphores"][0]["address"], hex(self.at["light_actor"]))  # nearest first

    def test_gate(self):
        gate = by_address(self.doc["semaphores"], self.at["gate_actor"])["gate"]
        self.assertEqual((gate["state_raw"], gate["state"]), (3, "open"))
        self.assertEqual((gate["animation_mode"], gate["coll_mode"]), (2, 1))
        self.assertEqual((gate["time_to_open"], gate["open_time_remaining"]), (3.0, 1.5))
        self.assertEqual((gate["time_to_close"], gate["animation_time_elapsed"]), (4.0, 0.75))
        self.assertEqual(gate["reported_time"], 1.5)  # animation mode 2 reports open_time_remaining

    def test_vehicle_and_trailer_chain(self):
        vehicles = self.doc["vehicles"]
        self.assertEqual(len(vehicles), 2)  # the vehicle in both spawned arrays is listed once
        v = by_address(vehicles, self.at["vehicle"])
        self.assertEqual(v["lists"], ["spawned_1", "spawned_2"])
        self.assertEqual((v["traffic_type_name"], v["vtable_rva"]), ("traffic_ai_vehicle", hex(0x2410AD8)))
        self.assertAlmostEqual(v["speed_mps"], 13.9, places=5)
        self.assertEqual(v["acceleration_mps2"], -0.5)
        self.assertEqual(v["aabb"]["size_xyz"], [2.5, 3.5, 12.0])
        self.assertEqual((v["vehicle_id_name"], v["vehicle_type_name"]), ("traffic.scania_r", "truck"))
        self.assertEqual((v["ai_tasks_size"], v["path_items_size"], v["path_rules_size"]), (3, 5, 2))
        chain = v["trailers"]
        self.assertEqual([t["address"] for t in chain], [hex(self.at["trailer1"]), hex(self.at["trailer2"])])
        self.assertEqual([t["owner"] for t in chain], [hex(self.at["vehicle"]), hex(self.at["trailer1"])])
        self.assertEqual(chain[1]["aabb"]["size_xyz"], [2.6, 4.0, 13.6])
        self.assertEqual(chain[1]["placement"]["world_xyz"][2], 26.0 + 512 * -20)

    def test_rule_types(self):
        rules = self.doc["rule_types"]
        self.assertEqual(rules["traffic_objects"], {"0x7 traffic_semaphore_actor": 1, "0x1000 speed_limit": 1})
        self.assertEqual(rules["path_rules"], {"0x2000 traffic_light": 1, "0x1000 speed_limit": 1})
        self.assertEqual(rules["path_rules_resolved_via"], {"+0x0": 1, "+0x8": 1})

    def test_wrong_values_are_flagged(self):
        reasons = [(e["address"], e["reason"]) for e in self.doc["errors"]]
        bad = self.at["bad_vehicle"]
        self.assertTrue(any(a == hex(bad) and "quaternion norm 0.5000" in r for a, r in reasons), reasons)
        # The bad vehicle's other members are empty memory (flagged too); everything else is consistent.
        self.assertEqual([r for a, r in reasons if a is None or not bad <= int(a, 16) < bad + 0x600], [])

        self.memory.q(self.at["vehicle"] + wp.LAYOUT["actor_slave"], self.at["gate_actor"])
        doc = wp.Probe(self.memory, hints()).dump()
        text = " | ".join(e["what"] + ": " + e["reason"] for e in doc["errors"])
        self.assertIn("actor slave", text)            # slave != ai_vehicle trailer
        self.assertIn("is not traffic_ai_trailer", text)
        self.assertTrue(json.dumps(doc, allow_nan=False))  # still valid JSON

    def test_unreadable_pointer_is_an_error_not_an_exception(self):
        self.memory.q(self.at["vehicle"] + 0x238, 0x7FFE00001230)  # plausible but unmapped physics
        doc = wp.Probe(self.memory, hints()).dump()
        v = by_address(doc["vehicles"], self.at["vehicle"])
        self.assertNotIn("speed_mps", v)
        self.assertTrue(any("unreadable" in e["reason"] for e in doc["errors"]))


class SearchTest(unittest.TestCase):
    def test_shifted_offsets_are_found(self):
        shift = {"ai_vehicle_id_name": 8, "ai_vehicle_type_name": 8, "light_state": 8, "ai_vehicle_trailer": 8}
        memory, at = build(shift=shift, cars=2)
        doc = wp.Probe(memory, hints()).dump()
        found = {d["field"]: (d["hint"], d["found"]) for d in doc["search"]["discovered"]}
        H = hints()
        for field, delta in shift.items():
            self.assertEqual(found.get(field), (hex(H[field]), hex(H[field] + delta)), (field, found))
        self.assertEqual(doc["search"]["not_found"], [])
        v = by_address(doc["vehicles"], at["vehicle"])
        self.assertEqual((v["vehicle_id_name"], v["vehicle_type_name"]), ("traffic.scania_r", "truck"))
        self.assertEqual([t["address"] for t in v["trailers"]], [hex(at["trailer1"]), hex(at["trailer2"])])
        self.assertFalse(any("cross-check" in e["what"] for e in doc["errors"]), doc["errors"])
        car = by_address(doc["vehicles"], at["extra"][1])
        self.assertEqual((car["vehicle_id_name"], car["vehicle_type_name"]), ("traffic.car_2", "car"))
        light = by_address(doc["semaphores"], at["light_actor"])["light"]
        self.assertEqual(light, {"state_raw": 2, "state": "RED", "time_remaining_s": 12.5})
        self.assertEqual(doc["layout_used"]["light_state"], hex(H["light_state"] + 8))

    def test_gate_timers_move_with_the_gate_state(self):
        shift = {f: 8 for f in ("gate_state", "gate_time_to_open", "gate_time_to_close", "gate_animation_mode",
                                "gate_animation_time_elapsed")}
        memory, at = build(shift=shift)
        memory.u32(at["gate_actor"] + hints()["gate_state"], 0xFF)  # the old place: not a gate state
        doc = wp.Probe(memory, hints()).dump()
        gate = by_address(doc["semaphores"], at["gate_actor"])["gate"]
        self.assertEqual((gate["state"], gate["time_to_open"], gate["animation_time_elapsed"]), ("open", 3.0, 0.75))
        self.assertIn({"field": "gate_time_to_open", "hint": hex(0x118), "used": hex(0x120), "moved_with": "gate_state"},
                      doc["search"]["moved_with_leader"])

    def test_offset_not_found_is_recorded_and_skipped(self):
        memory, at = build()
        memory.f(at["light_rule"] + hints()["light_time_remaining"], float("nan"))
        doc = wp.Probe(memory, hints()).dump()
        missing = {e["field"]: e for e in doc["search"]["not_found"]}
        self.assertEqual(list(missing), ["light_time_remaining"])
        self.assertEqual(missing["light_time_remaining"]["hint"], hex(0xB8))
        light = by_address(doc["semaphores"], at["light_actor"])
        self.assertEqual(light["light"], {"state_raw": 2, "state": "RED", "time_remaining_s": None})
        self.assertEqual(light["skipped"], ["light_time_remaining not found"])
        self.assertIsNone(doc["layout_used"]["light_time_remaining"])
        self.assertTrue(json.dumps(doc, allow_nan=False))

    def test_pattern_and_schema_disagree(self):
        memory, at = build()
        H = hints()
        decoy = memory.alloc(0x100)  # a pointer the wrong candidate leads to: no vtable
        memory.q(BASE + 0x3700000, decoy)
        memory.q(BASE + 0x3716000, at["manager"])  # the manager moved: only the pattern knows
        memory.q(BASE + H["traffic_rva"], 0)
        scans = {"base_ctrl": {"matches": 2, "values": [0x3700000], "count": {0x3700000: 2}},
                 "game_traffic": {"matches": 1, "values": [0x3716000], "count": {0x3716000: 1}},
                 "nearby_kdop_items": {"matches": 1, "values": [0x650], "count": {0x650: 1}}}
        static = wp.static_candidates(scans, H)
        self.assertIn("disagree", static["controller"]["note"])
        doc = wp.Probe(memory, H, static).dump()
        roots = doc["search"]["roots"]
        self.assertEqual(roots["controller"]["chosen"], hex(0x3714FB0))
        self.assertEqual([(r["rva"], r["valid"]) for r in roots["controller"]["tried"]],
                         [(hex(0x3700000), False), (hex(0x3714FB0), True)])
        self.assertIn("vtable", roots["controller"]["tried"][0]["reason"])
        self.assertEqual(roots["traffic_manager"]["chosen"], hex(0x3716000))
        self.assertEqual([(r["rva"], r["valid"]) for r in roots["traffic_manager"]["tried"]],
                         [(hex(0x3716000), True), (hex(0x3715000), False)])
        self.assertEqual(len(doc["vehicles"]), 2)

    def test_roots_fail_only_when_nothing_validates(self):
        memory, at = build()
        H = hints()
        memory.q(BASE + H["controller_rva"], 0)
        memory.q(BASE + H["traffic_rva"], 0)
        probe = wp.Probe(memory, H)
        probe.prepare()
        self.assertFalse(probe.roots_found())
        message = probe.root_failure_message()
        self.assertIn("controller: tried 0x3714fb0", message)
        self.assertIn("null pointer", message)
        self.assertTrue(json.dumps(probe.dump(), allow_nan=False))  # parsing with no roots does not raise

    def test_build_mismatch_warns_and_continues(self):
        with tempfile.TemporaryDirectory() as folder:
            exe = Path(folder) / "eurotrucks2.exe"
            exe.write_bytes(b"MZ" + bytes(126))
            stderr = io.StringIO()
            with mock.patch.object(wp, "file_version", return_value="1.63.0.1"), contextlib.redirect_stderr(stderr):
                ctx = wp.startup(exe)
        build_report = ctx["build"]
        self.assertEqual((build_report["product_version"], build_report["verified_on"],
                          build_report["matches_verified_build"]), ("1.63.0.1", "1.62.3.3", False))
        self.assertEqual(len(stderr.getvalue().strip().splitlines()), 1)
        self.assertIn("warning", stderr.getvalue())
        self.assertFalse(ctx["schema"]["matches_running_version"])
        self.assertIn("newest schema directory", ctx["schema"]["note"])
        self.assertIn("pattern scan failed", ctx["scan_error"])
        self.assertIn("hints only", ctx["static"]["controller"]["note"])
        memory, at = build()
        doc = wp.Probe(memory, ctx["hints"], ctx["static"], ctx["vehicle_physics"]).dump()
        self.assertEqual(len(doc["semaphores"]), 2)
        self.assertEqual(len(doc["vehicles"]), 2)


class PlayerTest(unittest.TestCase):
    def ego_chain(self, memory, at):
        """The core's ego chain: ctrl+player_offset -> actor -> vehicle -> body -> PhysX backend."""
        H = hints()
        vp = wp.VEHICLE_PHYSICS_DEFAULTS
        actor, vehicle, body, backend, member = (memory.alloc(0x600) for _ in range(5))
        memory.q(at["ctrl"] + H["player_offset"], actor)
        memory.q(actor, at["vt_plain"])
        memory.q(actor + vp["actor_vehicle_offset"], vehicle)
        memory.q(vehicle + vp["vehicle_body_offset"], body)
        memory.q(body + vp["body_backend_offset"], backend)
        memory.q(body + vp["body_member_offset"], member)
        memory.q(backend, at["vt_plain"])
        memory.u32(backend + vp["backend_flags_offset"], 0)
        memory.f(backend + vp["backend_mass_pose_offset"], 0.0, 0.0, 0.0, 1.0, 0.0, 0.5, 0.0)
        memory.f(backend + vp["backend_world_pose_offset"], 0.0, 0.0, 0.0, 1.0, 5.0, 1.0, 0.0)
        memory.f(vehicle + vp["vehicle_origin_shift_offset"], 0.0, 0.0, 1.0)
        memory.write(member + vp["member_origin_offset"], struct.pack("<3f2h", 0.0, 0.0, 0.0, 10, -20))

    def test_physics_chain_when_the_player_array_is_empty(self):
        memory, at = build(player_in_array=False)
        self.ego_chain(memory, at)
        doc = wp.Probe(memory, hints()).dump()
        player = doc["player"]
        self.assertEqual(player["source"], "physics_chain")
        self.assertEqual(player["world_xyz"], [5125.0, 0.5, -10241.0])
        light = by_address(doc["semaphores"], at["light_actor"])
        self.assertAlmostEqual(light["distance_m"], round(((25 ** 2) + 0.5 ** 2 + 1) ** 0.5, 2))

    def test_both_sources_are_compared(self):
        memory, at = build()
        self.ego_chain(memory, at)
        player = wp.Probe(memory, hints()).dump()["player"]
        self.assertEqual(player["source"], "traffic_object")
        self.assertIsNotNone(player["physics_chain"]["world_xyz"])
        self.assertGreater(player["sources_disagree_m"], 0)

    def test_centroid_fallback(self):
        memory, at = build(player_in_array=False)
        doc = wp.Probe(memory, hints()).dump()
        self.assertTrue(doc["player"]["source"].startswith("centroid"))
        self.assertEqual(doc["player"]["world_xyz"], [5175.0, 1.0, -10240.0])


class WatchAndPatternTest(unittest.TestCase):
    def test_summary_counts_down_and_records_transitions(self):
        samples = []
        for i in range(11):
            t = i * 0.5
            state, raw, left = ("RED", 2, 5.0 - t) if t < 5 else ("GREEN", 8, 20.0)
            entry = {"address": "0x1", "kind": "traffic_light", "state": state, "state_raw": raw, "time_s": left,
                     "raw_lamp_mask": "0x200210" if i % 2 else "0x202210"}
            if i:
                entry["changed"] = {"actor": ["0xcc"] if i % 2 else [], "rule": ["0xb8"]}
            samples.append((t, [entry]))
        s = wp.summarize_watch(samples)["0x1"]
        self.assertEqual(s["transitions"], [{"t": 5.0, "from": "RED", "to": "GREEN"}])
        self.assertEqual(s["time_rate_median"], -1.0)
        self.assertTrue(s["counts_down_1s_per_s"])
        self.assertEqual(s["states_seen"], ["GREEN", "RED"])
        self.assertEqual(s["lamp_mask_transition_count"], 10)
        self.assertEqual(s["changed_words"], {"actor": {"0xcc": 5}, "rule": {"0xb8": 10}})

    def test_changed_words(self):
        first = bytes(16)
        self.assertEqual(wp.changed_words(first, bytes(4) + b"\x01" + bytes(11)), ["0x4"])
        self.assertEqual(wp.changed_words(first, None), [])

    def test_pattern_wildcards_and_overlaps(self):
        code = bytes.fromhex("90 48 8b 05 11 22 33 44 48 8b c8 48 8b 01 48 8b 80 90".replace(" ", ""))
        self.assertEqual(wp.find_all(code, "48 8b ? ? ? ? ? 48 8b ? 48 8b ? 48 8b 80"), [1])
        self.assertEqual(wp.find_all(b"\xAA\xAA\xAA", "aa aa"), [0, 1])


if __name__ == "__main__":
    unittest.main()

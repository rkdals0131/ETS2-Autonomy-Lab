"""Fake game memory for the core's job target reader (ot/native/job_target.hpp), read here by
research/job_target/job_probe.py (imported, unchanged), so ot_job_target_test can check that the core
and the probe give the same spots, selection and trailer values on the same bytes.

Writes ot/test/job_target_fixture.json:
  scenarios   memory images (the executable's pieces the readers touch, and the heap objects) of
              no economy, economy without a job, a job just taken (trailer not coupled, nothing
              selected), coupled before the selection, easy selected, a double trailer with medium
              selected, and a trailer pointer whose unit is not a trailer; each with job_probe's
              reading() of it. Core 0.71.0: each scene also holds the runtime state job_probe's
              delivery_state reads (the local gameplay mode's HUD values, the marker colour, the
              truck's coupling state and legs, the actor's two flags, the trailer's attachment, the
              job's flags); the values vary between scenes so that every one is compared, they do not
              claim what the game shows in that scene.
  executables three small synthetic PE files for the economy global's two code sites (both agree,
              they disagree, only the first), each with job_probe's resolve_economy() of it.
  real_exe    job_probe's resolve_economy() of the installed eurotrucks2.exe (when found; its size,
              TimeDateStamp and SizeOfImage let the test skip another build).
  yaw_cases   quaternions and the yaw research/yard_parking/extract's Yaw() gives them
              (System.Numerics Vector3.Transform(-UnitZ, q), then atan2(-f.Z, f.X)).

  py -3 ot/test/job_target_fixture.py            write the fixture
  py -3 ot/test/job_target_fixture.py --check    rebuild it in memory and compare with the file

Nothing here touches a running game: the probe's Process is replaced by one over these bytes.
"""
import argparse
import json
import math
import os
import struct
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "research" / "job_target"))
import job_probe as probe  # noqa: E402

FIXTURE = Path(__file__).with_name("job_target_fixture.json")
SCHEMA = ROOT / "ot" / "schema" / "1.62.3.3" / "fields.json"
BASE = 0x140000000
IMAGE_SIZE = 0x4000000
ECONOMY_RVA = 0x30AA900
BASE_CTRL_RVA = 0x3714FB0
ALIVE = 0x80000000
CLASSES = ["economy", "player", "player_job", "company", "game_trailer_actor"]
GAME_MODE_VTABLE_RVA = 0x2317BE0   # the local gameplay mode's vtable (README 9.2); the core checks it, the probe does not

# Field offsets and kinds as job_probe.py --static-only resolved them from the 1.62.3.3 executable's
# unit descriptors (2026-12-04, no warnings); the probe reads each field with its kind's size.
FIELDS = {
    "economy": {"player": (0x18, 0x3D), "game_time": (0x19C, 0x27)},
    "player": {"current_job": (0x28, 0x3D), "selected_job": (0x40, 0x3D), "assigned_vehicles_mode": (0x98, 0x3B),
               "assigned_vehicles": (0xA0, 0x3D), "assigned_trailer": (0x360, 0x3F), "trailer_placement": (0x368, 0x19),
               "assigned_trailer_connected": (0x3B0, 0x39)},
    "player_vehicles": {"vehicle": (0x10, 0x3F), "trailer": (0x48, 0x3F), "stored_trailer_attached": (0x78, 0x39)},
    "player_job": {"company_truck": (0x58, 0x3D), "company_trailer": (0x60, 0x3D), "target_placement": (0x68, 0x19),
                   "target_placement_medium": (0x88, 0x19), "target_placement_hard": (0xA8, 0x19),
                   "target_placement_rigid": (0xC8, 0x19), "source_placement": (0xF0, 0x19), "selected_target": (0xEC, 0x27),
                   "time_lower_limit": (0x110, 0x27), "time_upper_limit": (0x114, 0x27), "job_distance": (0x118, 0x05),
                   "fuel_consumed": (0x11C, 0x05), "total_fines": (0x128, 0x31), "is_trailer_loaded": (0x13C, 0x39),
                   "autoload_used": (0x130, 0x39), "online_job_id": (0x1A0, 0x33)},
    "job_info": {"cargo": (0x10, 0x41), "cargo_model_index": (0x20, 0x27), "source_company": (0x28, 0x41),
                 "target_company": (0x30, 0x41), "is_articulated": (0x38, 0x39), "is_cargo_market_job": (0x39, 0x39),
                 "start_time": (0x3C, 0x27), "planned_distance_km": (0x40, 0x2B), "urgency": (0x46, 0x2B)},
    "company": {"permanent_data": (0x68, 0x41), "state": (0x70, 0x27), "reserved_trailer_slot": (0xFC, 0x27)},
    "company_permanent": {"name": (0x10, 0x01), "sort_name": (0x30, 0x01)},
}


# -- memory ---------------------------------------------------------------------------------------
class Memory:
    """Sparse regions; a read must lie inside one region (as the C++ test's FakeMemory)."""

    def __init__(self):
        self.regions = {}

    def alloc(self, address, size):
        assert all(address + size <= a or a + len(r) <= address for a, r in self.regions.items()), hex(address)
        self.regions[address] = bytearray(size)
        return address

    def region(self, address, size):
        for a, r in self.regions.items():
            if a <= address and address + size <= a + len(r):
                return a, r
        raise OSError(f"unmapped {address:#x}+{size}")

    def write(self, address, data):
        a, r = self.region(address, len(data))
        r[address - a:address - a + len(data)] = data

    def put(self, address, fmt, *values):
        self.write(address, struct.pack(fmt, *values))

    def read(self, address, size):
        a, r = self.region(address, size)
        return bytes(r[address - a:address - a + size])

    def encode(self):
        return [{"address": hex(a), "size": len(r), "data": runs(r)} for a, r in sorted(self.regions.items())]

    @classmethod
    def decode(cls, items):
        m = cls()
        for item in items:
            a = int(item["address"], 16)
            m.alloc(a, item["size"])
            for offset, text in item["data"]:
                m.write(a + offset, bytes.fromhex(text))
        return m


def runs(data, gap=8):
    """Non-zero runs as [offset, hex], joined across fewer than gap zero bytes."""
    out, i, n = [], 0, len(data)
    while i < n:
        if data[i] == 0:
            i += 1
            continue
        start, end, zeros = i, i, 0
        while i < n and zeros < gap:
            if data[i]:
                end, zeros = i + 1, 0
            else:
                zeros += 1
            i += 1
        out.append([start, bytes(data[start:end]).hex()])
        i = end
    return out


class FakeProcess(probe.Process):
    """job_probe's Process over a Memory: its unit(), string() and ptr() run unchanged."""

    def __init__(self, memory):
        self.memory, self.base, self.names, self.handle = memory, BASE, {}, None

    def read(self, address, size):
        if not address:
            raise ValueError("null pointer")
        return self.memory.read(address, size)


# -- geometry -------------------------------------------------------------------------------------
def f32(v):
    return struct.unpack("<f", struct.pack("<f", v))[0]


def yaw_pitch(yaw_scs, pitch=0.0):
    """Unit quaternion (w, x, y, z): heading about SCS +Y by yaw_scs, then pitch about local X."""
    a = (math.cos(yaw_scs / 2), 0.0, math.sin(yaw_scs / 2), 0.0)
    b = (math.cos(pitch / 2), math.sin(pitch / 2), 0.0, 0.0)
    return probe.normalized(probe.qmul(a, b))


def placement_bytes(world, q):
    """placement_t for a world position: the cell is the 512 m square holding it."""
    cx, cz = math.floor(world[0] / 512.0), math.floor(world[2] / 512.0)
    return struct.pack("<3f2h4f", world[0] - 512.0 * cx, world[1], world[2] - 512.0 * cz, cx, cz, *q)


def numerics_yaw(q):
    """research/yard_parking/extract Yaw(): System.Numerics Vector3.Transform(-UnitZ, q) in single
    precision (no normalisation), then atan2(-f.Z, f.X)."""
    w, x, y, z = (f32(v) for v in q)
    x2, y2, z2 = f32(x + x), f32(y + y), f32(z + z)
    wx2, wy2 = f32(w * x2), f32(w * y2)
    xx2, xz2, yy2, yz2 = f32(x * x2), f32(x * z2), f32(y * y2), f32(y * z2)
    fx = f32(-(f32(xz2 + wy2)))
    fz = f32(-(f32(1.0 - f32(xx2 + yy2))))
    _ = f32(-(f32(yz2 - wx2)))
    return math.atan2(-fz, fx)


# -- the game's objects ---------------------------------------------------------------------------
class World:
    """One memory image: the executable's pieces and a bump allocator for heap objects."""

    def __init__(self, vp):
        self.m, self.vp, self.next = Memory(), vp, 0x20000000
        m = self.m
        # Class getters (lea rax,[descriptor]; ret), vtables (slot 5 = getter), descriptors, names.
        m.alloc(BASE + 0x1000, 0x100)
        m.alloc(BASE + 0x2000, 0x40 * len(CLASSES) + 0x40)
        m.alloc(BASE + 0x3000, 0x800)
        self.vtables = {}
        for i, name in enumerate(CLASSES + ["broken"]):
            getter, vtable = BASE + 0x1000 + 0x10 * i, BASE + 0x2000 + 0x40 * i
            descriptor, slot, text = BASE + 0x3000 + 0x10 * i, BASE + 0x3200 + 8 * i, BASE + 0x3400 + 0x40 * i
            if name == "broken":
                m.write(getter, bytes.fromhex("b8 00 00 00 00 c3 00 00"))  # mov eax,0; ret: not a class getter
            else:
                m.write(getter, b"\x48\x8d\x05" + struct.pack("<i", descriptor - (getter + 7)) + b"\xc3")
            m.put(vtable + 0x28, "<Q", getter)
            m.put(descriptor, "<Q", slot)
            m.put(slot, "<Q", text)
            m.write(text, name.encode() + b"\0")
            self.vtables[name] = vtable
        m.alloc(BASE + ECONOMY_RVA, 8)
        m.alloc(BASE + BASE_CTRL_RVA, 8)

    def heap(self, size):
        address = self.next
        self.m.alloc(address, size)
        self.next += (size + 0xFFF) // 0x1000 * 0x1000 + 0x1000
        return address

    def unit(self, cls, size):
        address = self.heap(size)
        self.m.put(address, "<Q", self.vtables[cls])
        self.m.put(address + 8, "<I", ALIVE)
        return address

    def company(self, sort_name, state):
        c = self.unit("company", 0x100)
        perm = self.heap(0x48)
        text = self.heap(0x80)
        self.m.write(text, sort_name.encode() + b"\0")
        self.m.put(perm + 0x30, "<QQII", 0, text, len(sort_name), 16)
        self.m.put(c + 0x68, "<Q", perm)
        self.m.put(c + 0x70, "<I", state)
        self.m.put(c + 0xFC, "<I", 2)
        return c

    def vehicle_physics(self, vehicle, position, q, shift=(0.0, 0.0, 0.0), buffered=False,
                        local_q=(1.0, 0.0, 0.0, 0.0), local_p=(0.0, 0.0, 0.0), origin=None):
        """PhysX body of a vehicle object so that the core's / probe's formula gives (position, q):
        mass_world = (q * local_q, p + rotate(q, local_p) - origin + rotate(q, shift))."""
        vp, m = self.vp, self.m
        body, backend, member = self.heap(0x100), self.heap(0x200), self.heap(0x120)
        m.put(vehicle + vp["vehicle_body_offset"], "<Q", body)
        m.put(body + vp["body_backend_offset"], "<Q", backend)
        m.put(body + vp["body_member_offset"], "<Q", member)
        m.put(backend, "<Q", BASE + vp["backend_vtable_rva"])
        m.put(backend + vp["backend_flags_offset"], "<I", vp["buffered_mass_flag"] | 0x4 if buffered else 0x4)
        cx, cz = (math.floor(position[0] / 512.0), math.floor(position[2] / 512.0)) if origin is None else origin
        ox, oy, oz = 3.5, 0.25, -2.0
        m.put(member + vp["member_origin_offset"], "<3f2h", ox, oy, oz, cx, cz)
        m.put(vehicle + vp["vehicle_origin_shift_offset"], "<3f", *shift)
        qw = probe.normalized(probe.qmul(q, local_q))
        lp = probe.rotate(q, local_p)
        sp = probe.rotate(q, shift)
        pw = [position[i] + lp[i] + sp[i] for i in range(3)]
        pw = [pw[0] - ox - 512.0 * cx, pw[1] - oy, pw[2] - oz - 512.0 * cz]
        local = struct.pack("<7f", local_q[1], local_q[2], local_q[3], local_q[0], *local_p)
        if buffered:
            buffer = self.heap(0x100)
            m.put(backend + vp["backend_buffer_offset"], "<Q", buffer)
            m.write(buffer + vp["buffer_mass_pose_offset"], local)
        else:
            m.write(backend + vp["backend_mass_pose_offset"], local)
        m.write(backend + vp["backend_world_pose_offset"], struct.pack("<7f", qw[1], qw[2], qw[3], qw[0], *pw))

    def trailer(self, position, q, reference_z, cls="game_trailer_actor", **physics):
        t = self.unit(cls, 0x1100)
        self.m.put(t + probe.HINTS["trailer_ref_offset"], "<f", reference_z)
        self.vehicle_physics(t, position, q, **physics)
        return t


# A company yard near (-17800, 41, 9400) (SCS world); spots face about 0.7 rad (heading about +Y).
EASY = ((-17819.75, 41.37, 9416.5), yaw_pitch(0.7, 0.01))
MEDIUM = ((-17840.125, 41.5, 9431.25), yaw_pitch(0.7 + math.pi, -0.012))
SOURCE = ((-9020.5, 12.0, 3010.25), yaw_pitch(-2.4))
REFERENCE_Z = 7.05


GREEN, WHITE = (0.0, 1.0, 0.0, 1.0), (1.0, 1.0, 1.0, 1.0)


def scenario(vp, name, economy=True, job=True, selected=0xFFFFFFFF, trailer=None, coupled=False, runtime=None):
    """trailer: None, "uncoupled_far", "near_easy", "double_medium" or "not_a_trailer". runtime: the
    0.71.0 runtime values (S41 offsets in job_probe.py), see RUNTIME_DEFAULT."""
    rt = dict(RUNTIME_DEFAULT, **(runtime or {}))
    w = World(vp)
    m = w.m
    if not economy:
        return w
    eco = w.unit("economy", 0x200)
    m.put(BASE + ECONOMY_RVA, "<Q", eco)
    m.put(eco + 0x19C, "<I", 4_861_230)
    player = w.unit("player", 0x440)
    m.put(eco + 0x18, "<Q", player)
    m.put(player + 0x98, "<I", 1)
    m.put(player + probe.S41["player_marker_rgba"], "<4f", *rt["marker"])
    if job:
        j = w.unit("player_job", 0x1F0)
        m.put(player + 0x28, "<Q", j)
        m.put(j + 0x28, "<Q", w.company("tradeaux", 0))
        m.put(j + 0x30, "<Q", w.company("kaarfor", 1))
        m.put(j + 0x38, "<BB", 1, 1)
        m.put(j + 0x3C, "<I", 4_860_900)
        m.put(j + 0x40, "<H", 512)
        m.put(j + 0x46, "<H", 1)
        m.write(j + 0x68, placement_bytes(*EASY))
        m.write(j + 0x88, placement_bytes(*MEDIUM))
        # hard: a spot the job lacks (y = 1e20 as 0x787130 writes); rigid: the empty placement.
        m.put(j + 0xA8, "<3f2h4f", 0.0, 1e20, 0.0, 0, 0, 1.0, 0.0, 0.0, 0.0)
        m.put(j + 0xC8, "<3f2h4f", 0.0, 0.0, 0.0, 0, 0, 1.0, 0.0, 0.0, 0.0)
        m.put(j + 0xE8, "<B", 1)
        m.put(j + 0xEC, "<I", selected)
        m.write(j + 0xF0, placement_bytes(SOURCE[0], SOURCE[1]))
        m.put(j + 0x110, "<II", 4_861_400, 4_862_300)
        m.put(j + 0x118, "<ff", 3.25, 1.5)
        m.put(j + 0x13C, "<B", 1)
        m.put(j + 0x130, "<B", rt["autoload"])
        m.put(j + probe.S41["job_auto_park_used"], "<B", rt["auto_park"])
        m.put(j + probe.S41["job_autopark_not_placed"], "<B", rt["not_placed"])
        m.put(j + probe.S41["job_delivered_spot"], "<I", rt["delivered"])
    ctrl = w.heap(0x3200)
    m.put(BASE + BASE_CTRL_RVA, "<Q", ctrl)
    mode = w.heap(0x200)
    m.put(ctrl + probe.S41["game_mode_offset"], "<Q", mode)
    m.put(mode, "<Q", BASE + GAME_MODE_VTABLE_RVA)
    m.put(mode + probe.S41["mode_activation"], "<I", rt["activation"])
    m.put(mode + probe.S41["mode_job_state"], "<I", rt["job_state"])
    m.put(mode + probe.S41["mode_parked_spot"], "<q", rt["parked"])
    actor = w.heap(0x200)
    m.put(ctrl + 0x31B0, "<Q", actor)
    m.put(actor + probe.S41["actor_connect_disabled"], "<B", rt["attach_disabled"])
    m.put(actor + probe.S41["actor_disconnect_disabled"], "<B", rt["detach_disabled"])
    truck = w.heap(0x1600)
    m.put(actor + vp["actor_vehicle_offset"], "<Q", truck)
    m.put(truck + probe.S41["truck_coupling_state"], "<I", rt["coupling"])
    m.put(truck + probe.S41["truck_legs_fraction"], "<f", rt["legs"])
    t = 0
    if trailer == "uncoupled_far":
        t = w.trailer((-9015.0, 12.4, 3004.0), yaw_pitch(-2.4, 0.003), REFERENCE_Z, shift=(0.0, 0.1, 0.35),
                      local_q=yaw_pitch(0.02), local_p=(0.1, 1.2, -3.4))
    elif trailer == "coupled_moving":
        t = w.trailer((-12000.25, 30.0, 5000.5), yaw_pitch(1.1, -0.02), REFERENCE_Z, shift=(0.0, 0.1, 0.35),
                      buffered=True, local_q=yaw_pitch(-0.01, 0.004), local_p=(0.05, 1.15, -3.3))
    elif trailer == "near_easy":
        # The check point 0.4 m beside the easy spot, the nose 3 degrees off: inside the game's 1.2 m / 10 degrees.
        q = yaw_pitch(0.7 + math.radians(3), 0.01)
        ref = probe.rotate(q, (0.0, 0.0, REFERENCE_Z))
        point = (EASY[0][0] + 0.4, EASY[0][1] + 0.05, EASY[0][2] - 0.1)
        t = w.trailer(tuple(point[i] - ref[i] for i in range(3)), q, REFERENCE_Z, shift=(0.0, 0.1, 0.35),
                      buffered=True, local_q=yaw_pitch(0.02), local_p=(0.1, 1.2, -3.4))
    elif trailer == "double_medium":
        q = yaw_pitch(0.7 + math.pi + 0.05)
        rear_ref = 6.2
        ref = probe.rotate(q, (0.0, 0.0, rear_ref))
        point = (MEDIUM[0][0] - 0.6, MEDIUM[0][1], MEDIUM[0][2] + 0.3)
        rear = w.trailer(tuple(point[i] - ref[i] for i in range(3)), q, rear_ref, shift=(0.0, 0.05, 0.2),
                         local_p=(0.0, 1.0, -2.0))
        front_at = probe.rotate(q, (0.0, 0.0, -9.5))
        t = w.trailer(tuple(point[i] - ref[i] + front_at[i] for i in range(3)), q, 3.9, shift=(0.0, 0.05, 0.2),
                      local_p=(0.0, 1.0, -2.5))
        m.put(t + probe.HINTS["slave_trailer_offset"], "<Q", rear)
    elif trailer == "not_a_trailer":
        t = w.trailer((-9015.0, 12.4, 3004.0), yaw_pitch(-2.4), REFERENCE_Z, cls="company")
    m.put(actor + probe.HINTS["actor_trailer_offset"], "<Q", t)
    m.put(truck + 5504, "<Q", t if coupled else 0)
    if t and rt["attached"]:
        m.put(t + probe.S41["trailer_attached_truck"], "<Q", truck)
    return w


# Runtime values (0.71.0) of a scene unless it says otherwise.
RUNTIME_DEFAULT = {"activation": 0, "job_state": 0, "parked": -1, "marker": WHITE, "coupling": 0, "legs": 0.0,
                   "attach_disabled": 0, "detach_disabled": 0, "attached": False,
                   "autoload": 0, "auto_park": 0, "not_placed": 0, "delivered": 0}
SCENARIOS = [
    # name, arguments, what the test compares
    ("no_economy", {"economy": False}),
    ("economy_without_job", {"job": False}),
    ("job_taken_uncoupled", {"trailer": "uncoupled_far"}),
    ("coupled_before_selection", {"trailer": "coupled_moving", "coupled": True,
                                  "runtime": {"activation": 0xE, "coupling": 5, "legs": 1.0, "attached": True}}),
    ("easy_selected", {"trailer": "near_easy", "coupled": True, "selected": 0,
                       "runtime": {"marker": GREEN, "coupling": 5, "legs": 1.0, "attached": True}}),
    ("double_medium_selected", {"trailer": "double_medium", "coupled": True, "selected": 1,
                                "runtime": {"activation": 0xD, "job_state": 1, "coupling": 4, "legs": 0.375, "attached": True,
                                            "attach_disabled": 1, "autoload": 1, "delivered": 2}}),
    ("trailer_pointer_not_a_trailer", {"trailer": "not_a_trailer", "coupled": True,
                                       "runtime": {"activation": 0x14, "job_state": 5, "parked": 0, "marker": (0.5, 0.25, 0.0, 1.0),
                                                   "coupling": 1, "legs": 0.625, "attached": True, "detach_disabled": 1,
                                                   "auto_park": 1, "not_placed": 1}}),
]


def info(vp):
    return {"layout": {"fields": FIELDS}, "economy_global_rva": ECONOMY_RVA, "base_ctrl_rva": BASE_CTRL_RVA,
            "vehicle_physics": vp, "trailer_vehicle_offset": 5504}


def probe_reading(memory, vp):
    out = probe.reading(FakeProcess(memory), info(vp))
    out.pop("time", None)
    return json.loads(json.dumps(out))  # tuples -> lists, as the file holds them


# -- the economy global's code sites --------------------------------------------------------------
def synthetic_exe(variant):
    """A PE file whose raw layout equals its mapped layout (.text 0x1000, .rdata 0x2000, .data 0x3000)."""
    data = bytearray(0x4000)
    data[0:2] = b"MZ"
    struct.pack_into("<I", data, 0x3C, 0x80)
    data[0x80:0x84] = b"PE\0\0"
    struct.pack_into("<HHIIIHH", data, 0x84, 0x8664, 3, 0, 0, 0, 0xF0, 0x22)
    opt = 0x98
    struct.pack_into("<H", data, opt, 0x20B)
    struct.pack_into("<Q", data, opt + 24, BASE)
    struct.pack_into("<II", data, opt + 32, 0x1000, 0x200)
    struct.pack_into("<II", data, opt + 56, 0x4000, 0x400)
    table = opt + 0xF0
    for i, (name, va) in enumerate([(b".text", 0x1000), (b".rdata", 0x2000), (b".data", 0x3000)]):
        e = table + 40 * i
        data[e:e + 8] = name.ljust(8, b"\0")
        struct.pack_into("<IIII", data, e + 8, 0x1000, va, 0x1000, va)
    data[0x2100:0x2100 + 22] = b"\0Economy not present.\0"
    data[0x2200:0x2200 + 11] = b"\0game.time\0"
    data[0x2300:0x2300 + 12] = b"Xgame.time\0\0"   # not a C string start: no site
    a_global, b_global = 0x3100, 0x3100 if variant == "agree" else 0x3200

    def code(at, raw):
        data[at:at + len(raw)] = raw

    # A: cmp qword [rip+X],0; je; lea rcx,[rip+"Economy not present."]
    code(0x1100, b"\x48\x83\x3d" + struct.pack("<i", a_global - (0x1100 + 8)) + b"\x00")
    code(0x1108, b"\x74\x0c\x90\x90\x90\x90\x90\x90")
    code(0x1110, b"\x48\x8d\x0d" + struct.pack("<i", 0x2101 - (0x1110 + 7)))
    # The same string again without a check before it (a log call): names nothing.
    code(0x1180, b"\x4c\x8d\x05" + struct.pack("<i", 0x2101 - (0x1180 + 7)))
    # B: mov [rip+X],rcx; lea rax,[rip+"game.time"]
    if variant != "a_only":
        code(0x1200, b"\x48\x89\x0d" + struct.pack("<i", b_global - 0x1207))
    else:
        code(0x1200, b"\x90" * 7)
    code(0x1207, b"\x48\x8d\x05" + struct.pack("<i", 0x2201 - (0x1207 + 7)))
    # A lea of the "Xgame.time" text, behind a mov: not a C string start, so no site.
    code(0x1280, b"\x48\x89\x0d" + struct.pack("<i", 0x3300 - 0x1287))
    code(0x1287, b"\x48\x8d\x05" + struct.pack("<i", 0x2301 - (0x1287 + 7)))
    return bytes(data)


def economy_sites(path):
    value, sites = probe.resolve_economy(probe.Image(path))
    return {"economy": None if value is None else hex(value), "sites": {k: [hex(v) for v in vs] for k, vs in sorted(sites.items())}}


def pe_identity(path):
    """File size, the linker's TimeDateStamp and SizeOfImage: another game build differs in these."""
    with open(path, "rb") as f:
        head = f.read(0x400)
    pe = struct.unpack_from("<I", head, 0x3C)[0]
    return {"size": path.stat().st_size, "timestamp": struct.unpack_from("<I", head, pe + 8)[0],
            "size_of_image": struct.unpack_from("<I", head, pe + 24 + 56)[0]}


def build(exe):
    schema = json.loads(SCHEMA.read_text(encoding="utf-8"))
    vp = {k: v for k, v in schema["vehicle_physics"].items() if k != "evidence"}
    out = {"format": "ot-job-target-fixture", "version": 2,
           "image": {"base": hex(BASE), "size": hex(IMAGE_SIZE), "economy_rva": hex(ECONOMY_RVA),
                     "game_mode_vtable_rva": hex(GAME_MODE_VTABLE_RVA)},
           "scenarios": [], "executables": [], "real_exe": None, "yaw_cases": []}
    for name, args in SCENARIOS:
        w = scenario(vp, name, **args)
        regions = w.m.encode()
        out["scenarios"].append({"name": name, "regions": regions,
                                 "probe": probe_reading(Memory.decode(regions), vp)})
    with tempfile.TemporaryDirectory() as directory:
        for variant in ("agree", "disagree", "a_only"):
            data = synthetic_exe(variant)
            path = Path(directory) / f"{variant}.exe"
            path.write_bytes(data)
            out["executables"].append({"name": variant, "size": len(data), "data": runs(data), "probe": economy_sites(path)})
    if exe and exe.exists():
        out["real_exe"] = {"path_hint": exe.name, "identity": pe_identity(exe), "probe": economy_sites(exe)}
    for yaw_scs, pitch, roll in [(0.0, 0, 0), (0.7, 0.01, 0), (-2.4, 0, 0), (math.pi - 1e-3, 0.02, 0.01),
                                 (1.5, -0.05, 0.03), (-math.pi / 2, 0, 0), (3.0, 0.3, -0.2)]:
        q = probe.normalized(probe.qmul(yaw_pitch(yaw_scs, pitch), (math.cos(roll / 2), 0.0, 0.0, math.sin(roll / 2))))
        q = [f32(v) for v in q]
        out["yaw_cases"].append({"q_wxyz": q, "yaw": numerics_yaw(q)})
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--check", action="store_true", help="compare a fresh build with the file (exit 1 when they differ)")
    parser.add_argument("--exe", type=Path, default=probe.DEFAULT_EXE, help="the installed game's executable (optional)")
    parser.add_argument("--no-exe", action="store_true", help="leave real_exe out")
    args = parser.parse_args()
    built = build(None if args.no_exe else args.exe)
    text = json.dumps(built, indent=1) + "\n"
    if args.check:
        stored = json.loads(FIXTURE.read_text(encoding="utf-8"))
        if args.no_exe or built["real_exe"] is None:
            stored["real_exe"] = built["real_exe"] = None
        same = stored == json.loads(text)
        print("fixture up to date" if same else "fixture differs from a fresh build", file=sys.stderr)
        sys.exit(0 if same else 1)
    FIXTURE.write_bytes(text.encode("utf-8"))
    print(f"wrote {FIXTURE} ({len(text)} bytes; {len(built['scenarios'])} scenarios, real exe "
          f"{'included' if built['real_exe'] else 'not found'})", file=sys.stderr)


if __name__ == "__main__":
    main()

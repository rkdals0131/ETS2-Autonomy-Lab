"""Read-only probe of the current job's parking spots and job trailer (ETS2 1.62.3.3 analysis).

The chain and the field meanings are in research/job_target/README.md:

  [exe + economy global] -> economy unit             ("Economy not present." check, set in 0x4A2E10)
  economy + player (0x18) -> player unit
  player + current_job (0x28) -> player_job unit     (set when a job is taken, 0x5FF430; null without a job)
  player_job + target_placement (0x68), _medium (0x88), _hard (0xA8), _rigid (0xC8): placement_t
  player_job + selected_target (0xEC): u32, 0xFFFFFFFF none, 0 easy, 1 medium, 2 hard (3 rigid)
  [exe + base_ctrl 0x3714FB0] + 0x31B0 -> player actor; + 0xC8 -> job trailer (game_trailer_actor)

Addresses come from the executable on disk: the economy global from two code patterns, the field
offsets from the game's own unit descriptors (class name -> field table), so a game update needs no
new numbers when the names stay. The 1.62.3.3 values are hints: a different value is reported as a
warning and the resolved one is used. base_ctrl comes from the same pattern as the map provider.

Modes:
  --static-only          resolve addresses and offsets from the executable; the game is not needed
  --once                 one reading, JSON to stdout (and --out)
  --watch SECONDS        readings at --hz to a JSON-lines file (--out, default job-watch-HHMMSS.jsonl)
  --places FILE          with --once: the job's valid spots as places for company_spots (map match)

Access: PROCESS_VM_READ | PROCESS_QUERY_INFORMATION only (as research/world_probe.py). No injection, no writes, no calls
into the game (unit class names are read by decoding the descriptor getter, never by calling it).
Reads are not frame-coherent: a value can change between two reads of one sample.
"""
import argparse
import ctypes as C
import hashlib
import json
import math
import os
import re
import struct
import sys
import time
from ctypes import wintypes as W
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
DEFAULT_EXE = Path(os.environ.get("ETS2_DIR", r"D:\SteamLibrary\steamapps\common\Euro Truck Simulator 2")) / "bin" / "win_x64" / "eurotrucks2.exe"

# 1.62.3.3 values found statically (README). Hints only: the probe resolves its own.
HINTS = {
    "economy_global_rva": 0x30AA900,
    "base_ctrl_rva": 0x3714FB0,
    "player_actor_offset": 0x31B0,     # base_ctrl -> player actor (ot schema player_offset)
    "actor_trailer_offset": 0xC8,      # player actor -> job trailer actor (0x5F7850 assigns it)
    "trailer_ref_offset": 0x2C,        # trailer actor float: local z of the parking reference point (0x776D50)
    "slave_trailer_offset": 0x1058,    # trailer actor -> next trailer of a double (0x776D50, 0x5FE770)
    "fields": {
        "economy": {"player": 0x18, "game_time": 0x19C},
        "player": {"current_job": 0x28, "selected_job": 0x40, "assigned_vehicles_mode": 0x98, "assigned_vehicles": 0xA0,
                   "assigned_trailer": 0x360, "trailer_placement": 0x368, "assigned_trailer_connected": 0x3B0},
        "player_vehicles": {"vehicle": 0x10, "trailer": 0x48, "stored_trailer_attached": 0x78},
        "player_job": {"company_truck": 0x58, "company_trailer": 0x60, "target_placement": 0x68,
                       "target_placement_medium": 0x88, "target_placement_hard": 0xA8, "target_placement_rigid": 0xC8,
                       "source_placement": 0xF0, "selected_target": 0xEC, "time_lower_limit": 0x110,
                       "time_upper_limit": 0x114, "job_distance": 0x118, "fuel_consumed": 0x11C, "total_fines": 0x128,
                       "is_trailer_loaded": 0x13C, "autoload_used": 0x130, "online_job_id": 0x1A0},
        "job_info": {"cargo": 0x10, "cargo_model_index": 0x20, "source_company": 0x28, "target_company": 0x30,
                     "is_articulated": 0x38, "is_cargo_market_job": 0x39, "start_time": 0x3C,
                     "planned_distance_km": 0x40, "urgency": 0x46},
        "company": {"permanent_data": 0x68, "state": 0x70, "reserved_trailer_slot": 0xFC},
        "company_permanent": {"name": 0x10, "sort_name": 0x30},
    },
}
# Not serialized, so not in the field tables: player_job + 0xE8 (byte) is 1 when the job has an easy
# spot and a medium or hard one (0x5A5590), which picks the selection function (0x5A5610 / 0x5A56E0).
JOB_CHOICE_FLAG_OFFSET = 0xE8
# Unit field kinds (property table) -> (struct format, size). 0x19 placement is decoded separately.
KINDS = {0x27: ("<I", 4), 0x25: ("<i", 4), 0x05: ("<f", 4), 0x39: ("<B", 1), 0x31: ("<q", 8), 0x33: ("<Q", 8),
         0x2B: ("<H", 2), 0x3D: ("<Q", 8), 0x3F: ("<Q", 8), 0x41: ("<Q", 8), 0x3B: ("<I", 4)}
TARGETS = ["target_placement", "target_placement_medium", "target_placement_hard", "target_placement_rigid"]
TARGET_NAMES = {0xFFFFFFFF: "none", 0: "easy", 1: "medium", 2: "hard", 3: "rigid"}
# Runtime-only state found in S41 (README section 9). Not serialized, so these 1.62.3.3 offsets are hints
# that are not resolved by name; a wrong value after a game update shows up as nonsense, not as an error.
S41 = {
    "game_mode_offset": 0x2B30,          # base_ctrl -> local_gameplay_mode (vtable 0x2317BE0, ctor 0x877930)
    "mode_activation": 0x14,             # u32 HUD activation (0x9307E0): 0xD autopark offer, 0x17 autoload offer, 0xE job_delivery, 0x13 load, 0x14 unload
    "mode_job_state": 0x198,             # u32 (0x92F740, own-trailer path only): see JOB_STATE_NAMES
    "mode_parked_spot": 0x1A0,           # s64 0-based spot 0x5FE770 accepts (own-trailer path only), -1 none
    "player_marker_rgba": 0xC4,          # player unit, 4 floats: (0,1,0,1) when 0x5FE770 accepts, else (1,1,1,1); both paths (0x92C160, 0x92CCB0)
    "truck_coupling_state": 0x14B8,      # truck vehicle u32: see COUPLING_NAMES
    "truck_legs_fraction": 0x4C4,        # truck vehicle float 0..1, moves 1/3 per second (0x5D7F80)
    "truck_speed_mps": 0x2F0,            # truck vehicle float, m/s (attach needs |v|*3.6 < 1, 0x967A90)
    "actor_engine_state": 0x1B8,         # player actor u32: 0 off, 2 running, 3 turning off (0x92F740, 0x92B2A0)
    "actor_parking_brake": 0x1C4,        # player actor byte: 0 released (0x92F740)
    "actor_connect_disabled": 0x52,      # player actor byte: "Trailer connection disabled" (0x967A90)
    "actor_disconnect_disabled": 0x53,   # player actor byte: "Trailer disconnection disabled"
    "trailer_attached_truck": 0xFB0,     # trailer actor pointer, 0 when not attached (0x10A6FC0 autopark button)
    "job_auto_park_used": 0x131,         # player_job byte, set by autopark 0x9302C0; job.delivered auto.park.used (0x1096A40)
    "job_autopark_not_placed": 0x132,    # player_job byte, autopark delivered although the teleport failed (0x9302C0)
    "job_delivered_spot": 0x134,         # player_job u32, 1-based spot index written at delivery (0x92FDC0)
}
JOB_STATE_NAMES = {0: "none", 1: "autopark offer (adviser)", 2: "parked: stop engine", 3: "parked: engine turning off",
                   4: "parked: engage parking brake", 5: "parked: ready",
                   6: "0x92CE20 branch, moving (meaning unknown)",
                   7: "0x92CE20 branch, stopped below 0.4 m/s (meaning unknown)",
                   8: "within 200 m of the spot (preset difficulty)"}
COUPLING_NAMES = {0: "none", 1: "decoupling (legs going down, 3 s)", 2: "decouple requested",
                  3: "coupled, legs down", 4: "coupling (legs going up, 3 s)", 5: "coupled"}
INVALID_Y = 1e20                    # spots the job lacks hold y = 1e20 (0x787130); valid means y < 1e20
PARK_DISTANCE_M = 1.2               # 0x5FE770: horizontal distance^2 < 1.44
PARK_COS = 0.9848077                # 0x5FE770: forward vectors within 10 degrees
NEAR_SPOT_M = 35.0                  # 0x5FE770 (mode 1): truck within 35 m of the selected spot


# -- executable on disk ---------------------------------------------------------------------------
class Image:
    def __init__(self, path):
        data = Path(path).read_bytes()
        self.path, self.sha256 = Path(path), hashlib.sha256(data).hexdigest()
        pe = struct.unpack_from("<I", data, 0x3C)[0]
        count = struct.unpack_from("<H", data, pe + 6)[0]
        table = pe + 24 + struct.unpack_from("<H", data, pe + 20)[0]
        self.base = struct.unpack_from("<Q", data, pe + 24 + 24)[0]
        self.sections, size = [], 0
        for i in range(count):
            at = table + 40 * i
            name = data[at:at + 8].rstrip(b"\0").decode()
            vsize, va, rawsize, rawptr = struct.unpack_from("<IIII", data, at + 8)
            self.sections.append((name, va, max(vsize, rawsize)))
            size = max(size, va + max(vsize, rawsize))
        image = bytearray(size)
        for i in range(count):
            at = table + 40 * i
            vsize, va, rawsize, rawptr = struct.unpack_from("<IIII", data, at + 8)
            n = min(rawsize, vsize) if vsize else rawsize
            image[va:va + n] = data[rawptr:rawptr + n]
        self.img = bytes(image)
        self.text = next((va, va + n) for name, va, n in self.sections if name == ".text")

    def section(self, rva):
        return next((name for name, va, n in self.sections if va <= rva < va + n), None)

    def q(self, rva):
        return struct.unpack_from("<Q", self.img, rva)[0]

    def cstr(self, rva, limit=96):
        end = self.img.find(b"\0", rva, rva + limit)
        raw = self.img[rva:end if end >= 0 else rva + limit]
        return raw.decode("latin1") if raw and all(32 <= c < 127 for c in raw) else None

    def find_cstr(self, text):
        needle, found, start = text.encode() + b"\0", [], 0
        while (i := self.img.find(needle, start)) >= 0:
            if self.img[i - 1] == 0:
                found.append(i)
            start = i + 1
        return found

    def qword_refs(self, value):
        needle, found, start = struct.pack("<Q", value), [], 0
        while (i := self.img.find(needle, start)) >= 0:
            if i % 8 == 0:
                found.append(i)
            start = i + 1
        return found

    def lea_refs(self, targets):
        """{target: RVAs of `lea r64,[rip+disp32]` (REX.W 8D, modrm mod=00 rm=101) pointing at it}."""
        lo, hi = self.text
        found = {t: [] for t in targets}
        for m in re.finditer(rb"[\x48\x4c]\x8d[\x05\x0d\x15\x1d\x25\x2d\x35\x3d]", self.img[lo:hi]):
            at = lo + m.start()
            target = at + 7 + struct.unpack_from("<i", self.img, at + 3)[0]
            if target in found:
                found[target].append(at)
        return found


def resolve_economy(image):
    """The economy instance pointer from two independent code sites; both must agree."""
    found = {}
    anchors = image.find_cstr("Economy not present."), image.find_cstr("game.time")
    refs = image.lea_refs(set(anchors[0]) | set(anchors[1]))
    # A: `cmp qword [rip+X],0` just before `lea rcx,"Economy not present."` (0x3FDE45 in 1.62.3.3;
    #    the same anchor as the SPF framework's EconomyManager finder).
    for s in anchors[0]:
        for at in refs[s]:
            window = image.img[at - 32:at]
            for m in re.finditer(rb"\x48\x83\x3d(....)\x00", window, re.S):
                rva = at - 32 + m.start() + 8 + struct.unpack("<i", m.group(1))[0]
                found.setdefault("economy_not_present_check", set()).add(rva)
    # B: `mov [rip+X],rcx` right before `lea rax,"game.time"` in the economy method that registers
    #    the SDK channels game.time, multiplayer.time.offset, rest.stop, mandatory.break (0x4A2E2C).
    for s in anchors[1]:
        for at in refs[s]:
            if image.img[at - 7:at - 4] == b"\x48\x89\x0d":
                found.setdefault("game_time_registration", set()).add(at + 0 + struct.unpack_from("<i", image.img, at - 4)[0])
    values = {k: sorted(v) for k, v in found.items()}
    union = set().union(*found.values()) if found else set()
    return (union.pop() if len(union) == 1 else None), values


def resolve_base_ctrl(image):
    """base_ctrl pointer: ETS2LA's pattern as in bridge/map_lane_provider GameRoute.cs."""
    lo, hi = image.text
    values = set()
    for m in re.finditer(rb"\x48\x8b.....\x48\x8b.\x48\x8b.\x48\x8b\x80", image.img[lo:hi], re.S):
        at = lo + m.start()
        values.add(at + 7 + struct.unpack_from("<i", image.img, at + 3)[0])
    return (min(values) if len(values) == 1 else None), sorted(values)


def descriptors(image, class_name):
    """Unit descriptors (.rdata) of a class: {name slot, create, ?, parent, field table, ?, size, align}."""
    out = []
    for s in image.find_cstr(class_name):
        for slot in image.qword_refs(image.base + s):
            if image.section(slot) != ".data":
                continue
            for d in image.qword_refs(image.base + slot):
                table, size = image.q(d + 0x20) - image.base, image.q(d + 0x30)
                if image.section(d) == ".rdata" and image.section(table) == ".data" and 0 < size < 0x100000:
                    out.append(d)
    return out


def field_table(image, descriptor):
    """{name: (offset, kind)} of a descriptor's own serialized fields (records of 0x28 bytes)."""
    fields, rec = {}, image.q(descriptor + 0x20) - image.base
    for _ in range(512):
        offset, kind, name = image.q(rec + 8), image.q(rec + 16), image.q(rec + 32)
        text = image.cstr(name - image.base) if image.base <= name < image.base + len(image.img) else None
        if not text:
            break
        fields[text] = (offset & 0xFFFFFFFF, kind)
        rec += 0x28
    return fields


def resolve_layout(image):
    """Class descriptors and the field offsets the probe reads, resolved by name."""
    layout, warnings = {"classes": {}, "fields": {}}, []
    for cls, wanted in HINTS["fields"].items():
        candidates = [d for d in descriptors(image, cls) if set(wanted) <= set(field_table(image, d))]
        if len(candidates) != 1:
            warnings.append(f"class {cls}: {len(candidates)} descriptors carry all wanted fields; 1.62.3.3 offsets used")
            layout["fields"][cls] = {n: (o, None) for n, o in wanted.items()}
            continue
        d = candidates[0]
        table = field_table(image, d)
        layout["classes"][cls] = {"descriptor_rva": d, "size": image.q(d + 0x30)}
        layout["fields"][cls] = {}
        for name, hint in wanted.items():
            offset, kind = table[name]
            if offset != hint:
                warnings.append(f"{cls}.{name}: resolved {offset:#x}, 1.62.3.3 hint {hint:#x}; resolved value used")
            layout["fields"][cls][name] = (offset, kind)
    return layout, warnings


def static_info(exe):
    image = Image(exe)
    economy, economy_sites = resolve_economy(image)
    base_ctrl, base_ctrl_values = resolve_base_ctrl(image)
    layout, warnings = resolve_layout(image)
    if economy is None:
        warnings.append(f"economy global not resolved (sites {economy_sites}); hint {HINTS['economy_global_rva']:#x} used")
        economy = HINTS["economy_global_rva"]
    elif economy != HINTS["economy_global_rva"]:
        warnings.append(f"economy global {economy:#x} differs from the 1.62.3.3 hint {HINTS['economy_global_rva']:#x}")
    if base_ctrl is None:
        warnings.append(f"base_ctrl not unique ({[hex(v) for v in base_ctrl_values]}); hint {HINTS['base_ctrl_rva']:#x} used")
        base_ctrl = HINTS["base_ctrl_rva"]
    schema = vehicle_schema(image.sha256)
    return image, {"exe": str(exe), "exe_sha256": image.sha256, "schema": schema["source"],
                   "economy_global_rva": economy, "economy_sites": {k: [hex(v) for v in vs] for k, vs in economy_sites.items()},
                   "base_ctrl_rva": base_ctrl, "layout": layout, "vehicle_physics": schema["vehicle_physics"],
                   "trailer_vehicle_offset": schema["trailer_vehicle_offset"], "warnings": warnings}


def vehicle_schema(sha):
    """Vehicle pose offsets (ot core's vehicle_physics) from the schema whose exe hash matches, else
    the newest schema with a warning in 'source'."""
    schemas = sorted((ROOT / "ot" / "schema").glob("*/game.json"))
    chosen, source = None, None
    for game in schemas:
        if json.loads(game.read_text(encoding="utf-8")).get("exe_sha256") == sha:
            chosen, source = game.parent, f"{game.parent.name} (exe hash matches)"
    if chosen is None and schemas:
        chosen = schemas[-1].parent
        source = f"{chosen.name} (no schema matches this exe; newest used, pose may be wrong)"
    fields = json.loads((chosen / "fields.json").read_text(encoding="utf-8")) if chosen else {}
    return {"source": source, "vehicle_physics": fields.get("vehicle_physics"),
            "trailer_vehicle_offset": (fields.get("vehicle_drivetrain") or {}).get("trailer_vehicle_offset")}


# -- running game ---------------------------------------------------------------------------------
class Process:
    ACCESS = 0x0410  # PROCESS_VM_READ | PROCESS_QUERY_INFORMATION (module list), as research/world_probe.py

    def __init__(self, pid):
        k = C.WinDLL("kernel32", use_last_error=True)
        k.OpenProcess.argtypes = [W.DWORD, W.BOOL, W.DWORD]
        k.OpenProcess.restype = W.HANDLE
        k.ReadProcessMemory.argtypes = [W.HANDLE, C.c_void_p, C.c_void_p, C.c_size_t, C.POINTER(C.c_size_t)]
        k.ReadProcessMemory.restype = W.BOOL
        k.QueryFullProcessImageNameW.argtypes = [W.HANDLE, W.DWORD, W.LPWSTR, C.POINTER(W.DWORD)]
        k.CloseHandle.argtypes = [W.HANDLE]
        psapi = C.WinDLL("psapi", use_last_error=True)
        psapi.EnumProcessModulesEx.argtypes = [W.HANDLE, C.POINTER(W.HMODULE), W.DWORD, C.POINTER(W.DWORD), W.DWORD]
        self.k, self.handle = k, k.OpenProcess(self.ACCESS, False, pid)
        if not self.handle:
            raise C.WinError(C.get_last_error())
        mods, need = (W.HMODULE * 1)(), W.DWORD()
        if not psapi.EnumProcessModulesEx(self.handle, mods, C.sizeof(mods), C.byref(need), 0x02):
            # PROCESS_QUERY_LIMITED_INFORMATION may not list modules on some systems: say so.
            raise C.WinError(C.get_last_error())
        self.base = mods[0]
        size, name = W.DWORD(1024), C.create_unicode_buffer(1024)
        if not k.QueryFullProcessImageNameW(self.handle, 0, name, C.byref(size)):
            raise C.WinError(C.get_last_error())
        self.exe = Path(name.value)
        self.names = {}

    def read(self, address, size):
        if not address:
            raise ValueError("null pointer")
        buf, done = C.create_string_buffer(size), C.c_size_t()
        if not self.k.ReadProcessMemory(self.handle, C.c_void_p(address), buf, size, C.byref(done)) or done.value != size:
            raise OSError(C.get_last_error(), f"ReadProcessMemory at {address:#x}, {size} bytes")
        return buf.raw

    def ptr(self, address):
        return struct.unpack("<Q", self.read(address, 8))[0]

    def unit(self, address):
        """(class name, descriptor RVA, alive) of a unit: vtable slot 5 is `lea rax,[descriptor]; ret`
        (decoded, never called); a live unit has the top bit of the dword at +8 set (0x41F3E0 checks it)."""
        vtable = self.ptr(address)
        if vtable not in self.names:
            getter = self.ptr(vtable + 5 * 8)
            code = self.read(getter, 8)
            if code[:3] != b"\x48\x8d\x05" or code[7] != 0xC3:
                raise ValueError(f"unexpected unit descriptor getter at {getter:#x}")
            descriptor = getter + 7 + struct.unpack_from("<i", code, 3)[0]
            name = self.read(self.ptr(self.ptr(descriptor)), 64).split(b"\0", 1)[0].decode("ascii", "replace")
            self.names[vtable] = (name, descriptor - self.base)
        name, descriptor = self.names[vtable]
        alive = struct.unpack("<i", self.read(address + 8, 4))[0] < 0
        return name, descriptor, alive

    def string(self, address):
        """prism string at address: {vtable, char*, u32 size, u32 capacity} (0x10A6FC0 reads +8)."""
        data = self.ptr(address + 8)
        raw = self.read(data, 96).split(b"\0", 1)[0]
        return raw.decode("utf-8", "replace") if all(32 <= c < 127 for c in raw) else None

    def close(self):
        if self.handle:
            self.k.CloseHandle(self.handle)
            self.handle = None


def find_pid():
    class Entry(C.Structure):
        _fields_ = [("dwSize", W.DWORD), ("cntUsage", W.DWORD), ("th32ProcessID", W.DWORD),
                    ("th32DefaultHeapID", C.c_size_t), ("th32ModuleID", W.DWORD), ("cntThreads", W.DWORD),
                    ("th32ParentProcessID", W.DWORD), ("pcPriClassBase", C.c_long), ("dwFlags", W.DWORD),
                    ("szExeFile", W.WCHAR * 260)]
    k = C.WinDLL("kernel32", use_last_error=True)
    k.CreateToolhelp32Snapshot.argtypes = [W.DWORD, W.DWORD]
    k.CreateToolhelp32Snapshot.restype = W.HANDLE
    k.Process32FirstW.argtypes = k.Process32NextW.argtypes = [W.HANDLE, C.POINTER(Entry)]
    k.CloseHandle.argtypes = [W.HANDLE]
    snap = k.CreateToolhelp32Snapshot(0x2, 0)
    entry, found = Entry(), []
    entry.dwSize = C.sizeof(Entry)
    ok = k.Process32FirstW(snap, C.byref(entry))
    while ok:
        if entry.szExeFile.lower() == "eurotrucks2.exe":
            found.append(entry.th32ProcessID)
        ok = k.Process32NextW(snap, C.byref(entry))
    k.CloseHandle(snap)
    if len(found) != 1:
        raise SystemExit(f"expected one eurotrucks2.exe process, found {found}; pass --pid")
    return found[0]


# -- geometry -------------------------------------------------------------------------------------
def qmul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return (w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2)


def conj(q):
    return (q[0], -q[1], -q[2], -q[3])


def rotate(q, v):
    return qmul(qmul(q, (0.0, *v)), conj(q))[1:]


def normalized(q):
    n = math.sqrt(sum(x * x for x in q)) or 1.0
    return tuple(x / n for x in q)


def forward(q):
    """SCS forward is local -Z (0x5FE770 compares rotate(q, (0, 0, -1)) of trailer and spot)."""
    return rotate(normalized(q), (0.0, 0.0, -1.0))


def placement(raw, offset=0):
    """placement_t (0x20 bytes): float x, y, z within a 512 m cell, int16 cell x, z, quaternion w, x, y, z.
    World = (x + 512 cell_x, y, z + 512 cell_z) (0x5A7340, 0x5FCD20)."""
    x, y, z, cx, cz, qw, qx, qy, qz = struct.unpack_from("<3f2h4f", raw, offset)
    world = (x + 512.0 * cx, y, z + 512.0 * cz)
    empty = world == (0.0, 0.0, 0.0) and qw == 1.0          # 0x5A7340: nothing stored
    unit_quaternion = abs(math.sqrt(qw * qw + qx * qx + qy * qy + qz * qz) - 1.0) < 1e-3  # zeroed memory is not a spot
    fwd = forward((qw, qx, qy, qz))
    return {"world_xyz": [round(v, 4) for v in world], "quaternion_wxyz": [qw, qx, qy, qz],
            "forward_xz": [round(fwd[0], 5), round(fwd[2], 5)], "local_xyz": [x, y, z], "cell_xz": [cx, cz],
            "valid": (not empty) and y < INVALID_Y and unit_quaternion, "empty": empty, "raw": raw[offset:offset + 0x20].hex()}


def vehicle_pose(proc, vehicle, vp):
    """World pose of a vehicle object (truck vehicle or trailer actor) from its PhysX body, as ot core's
    read_vehicle_physics (ot/native/vehicle.cpp). vp: the schema's vehicle_physics offsets."""
    if not vp:
        return {"available": False, "reason": "no vehicle_physics schema"}
    try:
        body = proc.ptr(vehicle + vp["vehicle_body_offset"])
        backend = proc.ptr(body + vp["body_backend_offset"])
        if proc.ptr(backend) != proc.base + vp["backend_vtable_rva"]:
            return {"available": False, "reason": "physics backend type not supported"}
        flags = struct.unpack("<I", proc.read(backend + vp["backend_flags_offset"], 4))[0]
        local_at = backend + vp["backend_mass_pose_offset"]
        if flags & vp["buffered_mass_flag"]:
            local_at = proc.ptr(backend + vp["backend_buffer_offset"]) + vp["buffer_mass_pose_offset"]
        lx, ly, lz, lw, lpx, lpy, lpz = struct.unpack("<7f", proc.read(local_at, 28))
        wx, wy, wz, ww, wpx, wpy, wpz = struct.unpack("<7f", proc.read(backend + vp["backend_world_pose_offset"], 28))
        shift = struct.unpack("<3f", proc.read(vehicle + vp["vehicle_origin_shift_offset"], 12))
        member = proc.ptr(body + vp["body_member_offset"])
        ox = oy = oz = 0.0
        ocx = ocz = 0
        if member:
            ox, oy, oz, ocx, ocz = struct.unpack("<3f2h", proc.read(member + vp["member_origin_offset"], 16))
    except (OSError, ValueError) as exc:
        return {"available": False, "reason": str(exc)}
    q = normalized(qmul(normalized((ww, wx, wy, wz)), conj(normalized((lw, lx, ly, lz)))))
    p = [a + b for a, b in zip((wpx, wpy, wpz), rotate(q, (-lpx, -lpy, -lpz)))]
    p = [p[0] + ox + 512.0 * ocx, p[1] + oy, p[2] + oz + 512.0 * ocz]
    p = [a + b for a, b in zip(p, rotate(q, tuple(-s for s in shift)))]
    fwd = forward(q)
    return {"available": True, "world_xyz": [round(v, 4) for v in p], "quaternion_wxyz": list(q),
            "forward_xz": [round(fwd[0], 5), round(fwd[2], 5)], "origin_shift": list(shift)}


def spot_check(point, q, spot):
    """Distance and heading between a point/rotation and a spot, with the game's parking thresholds."""
    dx, dz = point[0] - spot["world_xyz"][0], point[2] - spot["world_xyz"][2]
    a, b = forward(q), forward(tuple(spot["quaternion_wxyz"]))
    cos = max(-1.0, min(1.0, a[0] * b[0] + a[1] * b[1] + a[2] * b[2]))
    distance = math.hypot(dx, dz)
    return {"horizontal_m": round(distance, 3), "heading_deg": round(math.degrees(math.acos(cos)), 2),
            "within_game_thresholds": distance < PARK_DISTANCE_M and cos >= PARK_COS}


# -- one reading ----------------------------------------------------------------------------------
def read_field(proc, unit, layout, cls, name):
    offset, kind = layout["fields"][cls][name]
    if kind == 0x19:
        return placement(proc.read(unit + offset, 0x20))
    fmt, size = KINDS.get(kind, ("<Q", 8))
    return struct.unpack(fmt, proc.read(unit + offset, size))[0]


def describe_unit(proc, address):
    if not address:
        return None
    try:
        name, descriptor, alive = proc.unit(address)
        return {"address": hex(address), "class": name, "descriptor_rva": hex(descriptor), "alive": alive}
    except (OSError, ValueError) as exc:
        return {"address": hex(address), "error": str(exc)}


def delivery_state(proc, ctrl, actor, truck, trailer, player, job):
    """S41 runtime state: HUD job state, coupling state, engine and brake, autopark flags (hint offsets)."""
    S = {}
    try:
        u32 = lambda a: struct.unpack("<I", proc.read(a, 4))[0]
        f32 = lambda a: struct.unpack("<f", proc.read(a, 4))[0]
        mode = proc.ptr(ctrl + S41["game_mode_offset"]) if ctrl else 0
        if mode:
            state = u32(mode + S41["mode_job_state"])
            S["hud_activation"] = u32(mode + S41["mode_activation"])
            S["hud_job_state"] = state
            S["hud_job_state_name"] = JOB_STATE_NAMES.get(state, f"unknown {state}")
            S["hud_parked_spot"] = struct.unpack("<q", proc.read(mode + S41["mode_parked_spot"], 8))[0]
        if player:
            S["parking_marker_rgba"] = list(struct.unpack("<4f", proc.read(player + S41["player_marker_rgba"], 16)))
        if truck:
            coupling = u32(truck + S41["truck_coupling_state"])
            S["coupling_state"] = coupling
            S["coupling_state_name"] = COUPLING_NAMES.get(coupling, f"unknown {coupling}")
            S["legs_fraction"] = round(f32(truck + S41["truck_legs_fraction"]), 4)
            S["truck_speed_kmh"] = round(f32(truck + S41["truck_speed_mps"]) * 3.6, 3)
        if actor:
            S["engine_state"] = u32(actor + S41["actor_engine_state"])
            S["parking_brake"] = proc.read(actor + S41["actor_parking_brake"], 1)[0]
            S["connect_disabled"] = proc.read(actor + S41["actor_connect_disabled"], 1)[0]
            S["disconnect_disabled"] = proc.read(actor + S41["actor_disconnect_disabled"], 1)[0]
        if trailer:
            S["trailer_attached_truck"] = hex(proc.ptr(trailer + S41["trailer_attached_truck"]))
        if job:
            S["job_auto_park_used"] = proc.read(job + S41["job_auto_park_used"], 1)[0]
            S["job_autopark_not_placed"] = proc.read(job + S41["job_autopark_not_placed"], 1)[0]
            S["job_delivered_spot"] = u32(job + S41["job_delivered_spot"])
    except (OSError, ValueError) as exc:
        S["error"] = str(exc)
    return S


def reading(proc, info):
    L = info["layout"]
    out = {"time": datetime.now().isoformat(timespec="milliseconds")}
    economy = proc.ptr(proc.base + info["economy_global_rva"])
    out["economy"] = describe_unit(proc, economy)
    if not economy:
        out["state"] = "no economy (main menu or loading)"
        return out
    out["economy"]["game_time_min"] = read_field(proc, economy, L, "economy", "game_time")
    player = proc.ptr(economy + L["fields"]["economy"]["player"][0])
    out["player"] = describe_unit(proc, player)
    if not player:
        out["state"] = "economy without player"
        return out
    pl = out["player"]
    pl["assigned_vehicles_mode"] = read_field(proc, player, L, "player", "assigned_vehicles_mode")
    vehicles = read_field(proc, player, L, "player", "assigned_vehicles")
    pl["assigned_vehicles"] = describe_unit(proc, vehicles)
    if vehicles:
        pl["assigned_vehicles"]["trailer"] = describe_unit(proc, read_field(proc, vehicles, L, "player_vehicles", "trailer"))
        pl["assigned_vehicles"]["stored_trailer_attached"] = read_field(proc, vehicles, L, "player_vehicles", "stored_trailer_attached")
    # Legacy fields (README): moved into player_vehicles when an older save loads (0x5F61A0); expected empty.
    pl["legacy_assigned_trailer"] = hex(read_field(proc, player, L, "player", "assigned_trailer"))
    pl["legacy_trailer_placement"] = read_field(proc, player, L, "player", "trailer_placement")
    pl["legacy_assigned_trailer_connected"] = read_field(proc, player, L, "player", "assigned_trailer_connected")
    pl["selected_job"] = describe_unit(proc, read_field(proc, player, L, "player", "selected_job"))

    job = read_field(proc, player, L, "player", "current_job")
    out["job"] = describe_unit(proc, job)
    spots = {}
    if job:
        J = out["job"]
        for name in L["fields"]["job_info"]:
            value = read_field(proc, job, L, "job_info", name)
            # Links (0x3D, 0x3F) and named links (0x41: cargo, companies) point at units.
            J[name] = describe_unit(proc, value) if L["fields"]["job_info"][name][1] in (0x3D, 0x3F, 0x41) else value
        for side in ("source_company", "target_company"):
            company = read_field(proc, job, L, "job_info", side)
            if company and J.get(side) and J[side].get("class") == "company":
                try:
                    perm = read_field(proc, company, L, "company", "permanent_data")
                    J[side]["sort_name"] = proc.string(perm + L["fields"]["company_permanent"]["sort_name"][0]) if perm else None
                    J[side]["state"] = read_field(proc, company, L, "company", "state")
                    J[side]["reserved_trailer_slot"] = read_field(proc, company, L, "company", "reserved_trailer_slot")
                except (OSError, ValueError) as exc:
                    J[side]["name_error"] = str(exc)
        for name in L["fields"]["player_job"]:
            value = read_field(proc, job, L, "player_job", name)
            J[name] = describe_unit(proc, value) if name in ("company_truck", "company_trailer") else value
        selected = J["selected_target"]
        J["selected_target_name"] = TARGET_NAMES.get(selected, f"unknown {selected}")
        J["choice_flag_0xE8"] = proc.read(job + JOB_CHOICE_FLAG_OFFSET, 1)[0]
        spots = {TARGET_NAMES[i]: J[TARGETS[i]] for i in range(4)}
        # 0x5A5810 returns the spot for 0..2 only; 0x5FE770 also indexes rigid with 3.
        J["selected_spot"] = TARGETS[selected] if selected in (0, 1, 2, 3) else None
    else:
        out["state"] = "no current job"

    # Job trailer: player actor + 0xC8 (assigned on taking the job, before coupling: 0x5F7850).
    ctrl = proc.ptr(proc.base + info["base_ctrl_rva"])
    actor = proc.ptr(ctrl + HINTS["player_actor_offset"]) if ctrl else 0
    out["base_ctrl"] = describe_unit(proc, ctrl)
    out["truck"], out["trailer"] = None, None
    if actor:
        vp = info["vehicle_physics"]
        truck = proc.ptr(actor + vp["actor_vehicle_offset"]) if vp else 0
        out["truck"] = {"vehicle": hex(truck), "pose": vehicle_pose(proc, truck, vp) if truck else None}
        coupled = proc.ptr(truck + info["trailer_vehicle_offset"]) if truck and info["trailer_vehicle_offset"] else 0
        out["truck"]["coupled_trailer"] = hex(coupled)
        trailer = proc.ptr(actor + HINTS["actor_trailer_offset"])
        out["trailer"] = describe_unit(proc, trailer)
        if trailer:
            T = out["trailer"]
            T["is_coupled_trailer"] = trailer == coupled
            T["pose"] = vehicle_pose(proc, trailer, vp)
            T["parking_reference_local_z"] = struct.unpack("<f", proc.read(trailer + HINTS["trailer_ref_offset"], 4))[0]
            # 0x776D50 measures the last trailer of the chain (a double's rear trailer).
            chain = [trailer]
            try:
                while True:
                    last = chain[-1]
                    nxt = proc.ptr(last + HINTS["slave_trailer_offset"])
                    if last == trailer:
                        T["slave_trailer"] = hex(nxt)
                    if not nxt:
                        break
                    if nxt in chain or len(chain) >= 4:
                        raise ValueError("trailer chain loops or exceeds the four-trailer limit")
                    chain.append(nxt)
                pose, ref = T["pose"], T["parking_reference_local_z"]
                if last != trailer:
                    pose = vehicle_pose(proc, last, vp)
                    ref = struct.unpack("<f", proc.read(last + HINTS["trailer_ref_offset"], 4))[0]
                    T["last_trailer"] = {"address": hex(last), "pose": pose, "parking_reference_local_z": ref}
                if pose.get("available"):
                    q = tuple(pose["quaternion_wxyz"])
                    point = [a + b for a, b in zip(pose["world_xyz"], rotate(q, (0.0, 0.0, ref)))]
                    T["parking_reference_xyz"] = [round(v, 4) for v in point]
                    T["to_spots"] = {k: spot_check(point, q, s) for k, s in spots.items() if s["valid"]}
            except (OSError, ValueError) as exc:
                T["parking_reference_error"] = str(exc)
        out["delivery_state"] = delivery_state(proc, ctrl, actor, truck, trailer, player, job)
        if out["truck"]["pose"] and out["truck"]["pose"].get("available") and out.get("job") and spots:
            sel = out["job"].get("selected_spot")
            if sel:
                p, s = out["truck"]["pose"]["world_xyz"], out["job"][sel]["world_xyz"]
                d = math.dist((p[0], p[2]), (s[0], s[2]))
                out["truck"]["to_selected_spot_m"] = round(d, 2)
                out["truck"]["within_near_spot_radius"] = d < NEAR_SPOT_M
    return out


def places(out):
    """The job's valid spots as company_spots input (README: map match)."""
    job, result = out.get("job") or {}, []
    company = (job.get("target_company") or {}).get("sort_name")
    for key in TARGETS + ["source_placement"]:
        spot = job.get(key)
        if isinstance(spot, dict) and spot.get("valid"):
            result.append({"company": None, "company_sort_name": company if key != "source_placement" else None,
                           "kind": key, "pos": spot["world_xyz"], "quat_wxyz": spot["quaternion_wxyz"]})
    return result


def hexify(info):
    def fix(o):
        if isinstance(o, dict):
            return {k: fix(v) for k, v in o.items()}
        if isinstance(o, (list, tuple)):
            return [fix(v) for v in o]
        return o
    data = dict(info)
    data["economy_global_rva"] = hex(info["economy_global_rva"])
    data["base_ctrl_rva"] = hex(info["base_ctrl_rva"])
    data["layout"] = {"classes": {c: {"descriptor_rva": hex(v["descriptor_rva"]), "size": hex(v["size"])}
                                  for c, v in info["layout"]["classes"].items()},
                      "fields": {c: {n: [hex(o), None if k is None else hex(k)] for n, (o, k) in f.items()}
                                 for c, f in info["layout"]["fields"].items()}}
    return fix(data)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--static-only", action="store_true")
    mode.add_argument("--once", action="store_true")
    mode.add_argument("--watch", type=float, metavar="SECONDS")
    parser.add_argument("--hz", type=float, default=2.0)
    parser.add_argument("--pid", type=int)
    parser.add_argument("--exe", type=Path, help="executable to analyse (default: the running game's, else ETS2_DIR)")
    parser.add_argument("--out", type=Path)
    parser.add_argument("--places", type=Path, help="with --once: write the job's valid spots for company_spots")
    parser.add_argument("--label", default="", help="free text stored with each reading (the game state you are in)")
    args = parser.parse_args()

    proc = None
    if not args.static_only:
        proc = Process(args.pid or find_pid())
    exe = args.exe or (proc.exe if proc else DEFAULT_EXE)
    image, info = static_info(exe)
    for w in info["warnings"]:
        print(f"warning: {w}", file=sys.stderr)
    if args.static_only:
        text = json.dumps(hexify(info), indent=1)
        print(text)
        if args.out:
            args.out.write_text(text, encoding="utf-8")
        return
    try:
        if args.once:
            out = reading(proc, info)
            out["label"] = args.label
            out["static"] = {"economy_global_rva": hex(info["economy_global_rva"]), "base_ctrl_rva": hex(info["base_ctrl_rva"]),
                             "exe_sha256": info["exe_sha256"], "schema": info["schema"], "warnings": info["warnings"]}
            text = json.dumps(out, indent=1)
            print(text)
            if args.out:
                args.out.write_text(text, encoding="utf-8")
            if args.places:
                args.places.write_text(json.dumps(places(out), indent=1), encoding="utf-8")
            return
        path = args.out or Path(f"job-watch-{datetime.now():%H%M%S}.jsonl")
        end, period = time.monotonic() + args.watch, 1.0 / max(args.hz, 0.1)
        with path.open("w", encoding="utf-8") as f:
            f.write(json.dumps({"static": hexify(info), "label": args.label}) + "\n")
            while time.monotonic() < end:
                start = time.monotonic()
                try:
                    out = reading(proc, info)
                except (OSError, ValueError) as exc:
                    out = {"time": datetime.now().isoformat(timespec="milliseconds"), "error": str(exc)}
                f.write(json.dumps(out) + "\n")
                f.flush()
                time.sleep(max(0.0, period - (time.monotonic() - start)))
        print(f"wrote {path}", file=sys.stderr)
    finally:
        proc.close()


if __name__ == "__main__":
    main()

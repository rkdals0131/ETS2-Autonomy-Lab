"""Read-only dump of the world state ETS2 keeps in memory: traffic lights, barriers/toll gates,
AI vehicles with their trailers, the player's truck, and the traffic rule kinds near the truck.

Opens the game with PROCESS_QUERY_INFORMATION | PROCESS_VM_READ (0x0410) only: no writes,
no injection, no remote threads, no debug attach. Reads are asynchronous observations, not a
coherent game-frame snapshot.

Version policy. The values below were verified on 1.62.3.3 (sha256 in VERIFIED_SHA256). The
recorded version is a hint, never a gate: on any build the script runs, reports
build.matches_verified_build, and on a different build prints one warning line and searches:
  - static pointers: every value the ETS2LA patterns decode from the running executable, plus the
    schema hint, is a candidate; each is validated in the running game (pointer -> object whose
    first qword is a vtable in the image, expected arrays plausible) and the one that validates is
    used. All candidates and the reason for the choice are in the output ("search.roots").
  - structure offsets: every offset is a hint with a validator. Objects of the class are sampled
    (bounded); when the hint fails on most samples, a window of +-0x80 around it is scanned and an
    offset that passes on all samples or a clear majority is used for the rest of the run
    ("search.discovered"). Nothing found -> "search.not_found", dependent fields are skipped.
  - ot/schema/<running version>/fields.json is used when it exists, else the newest schema
    directory, as hints (named in "schema").
The script stops only when the process cannot be opened, or when neither the controller nor
the traffic manager is found by any candidate.

  py -3 research/world_probe.py --static-only          # game-free: build + pattern candidates of the exe on disk
  py -3 research/world_probe.py --once                 # one JSON document
  py -3 research/world_probe.py --watch 60 --hz 10     # semaphores only, JSONL + transition summary
  py -3 research/world_probe.py --once --paths [--vehicles 12]
        # path items and path rules of the nearest AI vehicles (and of the player's objects when
        # they hold plausible lists at the same offsets): raw bytes and a per-word classification;
        # per item also bytes [0x80, 0x100), the +0x18 / +0x48 array elements and the traffic item
        # behind +0x78 (with the kdop map item it leads to); per rule the object alone (cut at the
        # next typed object) and the objects it points to. research/ai_path_decode.py reads it.
        # From 2026-12-02: per item "decoded" (kind, length, map node in / out, map item index,
        # curves); per traffic item its bytes through +0x2E0 with the decoded +0x250 uid, its map
        # items (+0x258: type, uid, 0x200 bytes, node-like words) and traffic segments (+0x60); per
        # vehicle its object bytes [0, 0x600) and "intent" (what core 0.69.0 publishes). Checked
        # offline by research/ai_intent_analysis.py --check-parts
  py -3 research/world_probe.py --watch-raw 60 --hz 10 [--vehicles 12] [--max-mb 64]
        # the same vehicles every sample: object bytes [0, 0x600), rule objects' first 0xA0 bytes,
        # pose, speed, acceleration; gzip JSONL, first sample whole then changed ranges only.
        # research/ai_intent_analysis.py reads it (turn signal / brake light candidates, path window)
  [--pid N] [--out DIR]   (default DIR research/live/<YYYY-MM-DD>-world-probe/, git-ignored)

Paths walked (ETS2LA plugin @3b01d90b5be2, src/processing/traffic.cpp, layouts for 1.60):
  [base+controller_rva] -> base_ctrl; +nearby_items: array_dyn<kdop_item*>; item_type 4 = prefab
  -> +0x48 segment -> +0x80 array_dyn<semaphore_instance {u32 id, u32 ?, actor*}> -> actor (type 7)
  -> +0x100 rule; rule type 0x2000 = traffic light (state +0x70, remaining +0xB8), else gate
  (state actor+0x108, timings +0x118..+0x13C). The traffic manager's object array also holds
  semaphore actors. AI vehicles come from the manager's two spawned arrays (16-byte entries).
  Player truck: the manager's player vehicle array (type 2), else the core's ego chain
  [base_ctrl+player_offset] -> actor -> vehicle -> body -> PhysX backend pose (ot/native/vehicle.cpp),
  else the centroid of the semaphore actors on nearby prefabs (approximate).

Offset hints. Every entry is a hint; "search" says whether it has a validator and a search
window, and the output records what was used. Classes say where the hint came from:
(a) = established for 1.62.3.3 by an existing source of truth (schema); (s) = static disassembly
of the 1.62.3.3 exe on 2026-11-30; (b) = carried over from ETS2LA 1.60 / read_live_memory.py
1.61.1.1; (l) = seen in the running 1.62.3.3 game on 2026-11-30, meaning not established.

  what                                   hint       class  search  source
  base_ctrl pointer RVA                  0x3714FB0  (a)    cands   schema controller_pointer_rva; ETS2LA base_ctrl pattern
  traffic manager pointer RVA            0x3715000  (a)    cands   schema traffic_pointer_rva; ETS2LA game_traffic pattern
  base_ctrl nearby kdop item array       0x650      (a/b)  cands+w ETS2LA nearby_kdop_items pattern; contents from ETS2LA
  manager spawned arrays 1/2             0xF0/0x118 (a)    window  schema spawned_array_*_offset (core GT)
  manager traffic object array           0x1E0      (a)    window  schema traffic_objects_offset (live: header implausible)
  manager player vehicle array           0x208      (b)    window  traffic.hpp traffic_player_vehicles_1 (live: implausible)
  actor placement / AABB                 0x28/0x48  (a)    window  schema actor_placement/aabb_offset
  AI vehicle physics ptr / speed         0x238/0x70 (a)    window  schema traffic_physics
  physics acceleration                   0x74       (b)    window  speed + 4 (moves with speed)
  vtable get_type slot                   1 (+0x8)   (s)    slots 0..3 when slot 1 does not decode `mov eax,imm32; ret`
  traffic light state u32 / remaining    0x70/0xB8  (s)    window  light vtable 0x2418760 slot 14 0x1301910
  traffic light plan u64 us x4 / cycle / offset, sleep window u32 minutes
                                         0x80..0x98/0xA0/0xA8, 0xB0/0xB4 (l) none: raw, meaning unverified
  semaphore actor rule ptr               0x100      (s)    window  semaphore actor vtable 0x2411A10 slot 4 0x12A09C0
  semaphore actor lamp mask u32          0xCC       (l)    none: raw (toggles 0x200210/0x202210 in sleep mode)
  gate state                             0x108 u8   (s)    window  same function: movzx byte, cases 0..4 (lights: 4)
  gate time_to_open / time_to_close      0x118/0x128 (s)   moves with gate state
  gate animation_mode / elapsed          0x136 u8 / 0x13C f32 (s) moves with gate state
  gate open/close_time_remaining, coll_mode 0x11C/0x12C/0x137 (b) moves with gate state
  active actor path_items / path_rules   0xF0/0x198 (s)    window  list destructors in 0x128EB80
  path item length / traffic item / arrays 0x70/0x78/0x18,0x48 (l) none: raw, decoded offline (ai_path_decode.py)
  path rule -> path item / object sizes  0x18 / 0x40-0x78 (l) none: raw; the rule boundary is searched per object
  AI vehicle trailer ptr                 0x418      (s)    window  AI vehicle vtable 0x2410AD8, released in 0x128ED56
  AI vehicle ai_tasks / id name / type name 0x4C8/0x518/0x538 (s) window  dtor 0x128E9D0
  AI vehicle navigation                  0x4F8      (s)    none: opaque pointer, no validator
  AI trailer physics ptr / slave_trailer 0x120/0x2F8 (s)   window  AI trailer vtable 0x2413818 slot 5 0x12C1C90
  kdop item type / uid / prefab segment  0xA/0x40/0x48 (b) window  kdop_item.hpp, kdop_segment_item.hpp
  segment semaphore instance array       0x80       (b)    window  segment.hpp; entries 16 bytes (fixed)
  actor owner / slave                    0x60/0x68  (b)    window  traffic_actor.hpp
  player_offset in base_ctrl             0x31B0     (a)    window  schema player_offset (core ego pose)
  ego chain vehicle/body/backend/poses   schema vehicle_physics (a) none: validated as one chain via player_offset
  array_dyn {?, data, size, cap} (the first qword is not always a vtable: live 2026-11-30);
  string_dyn {vt, char*, u32, u32, alloc}; list_dyn {vt, size, begin, end, .., empty +0x30, cap +0x38}
  The vtable RVAs are hints: the RVAs seen per type are reported ("search.vtables_seen"); a
  different vtable is never counted as an error.

A wrong value that slips past the validators shows up as entries in "errors" (pointer outside
user space, state outside its enum, AABB extents outside 0.2-40 m, quaternion norm not 1, string
not printable), never as silently printed values.
"""
import argparse
import ctypes as C
from datetime import datetime, timezone
import gzip
import hashlib
import json
import math
import os
from pathlib import Path
import re
import struct
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(Path(__file__).resolve().parent))
from read_live_memory import placement as decode_placement  # noqa: E402

VERIFIED_VERSION = "1.62.3.3"
VERIFIED_SHA256 = "055ec5343d53bd427de54b06eca74937f0d348dbb0c5d71862edddcf45e2db66"  # ot/schema/1.62.3.3/game.json
GAME_EXE = Path(os.environ.get("ETS2_DIR", r"D:\SteamLibrary\steamapps\common\Euro Truck Simulator 2")) / "bin" / "win_x64" / "eurotrucks2.exe"
DOCUMENTED_CONTROLLER_RVA = 0x3714FB0  # bridge/map_lane_provider/README.md, "게임 GPS 경로" (1.62.3.3)

# Hints taken from the schema; these are the 1.62.3.3 values, used when a schema lacks a key.
SCHEMA_HINT_DEFAULTS = {"controller_rva": 0x3714FB0, "traffic_rva": 0x3715000, "spawned_1": 0xF0, "spawned_2": 0x118,
                        "traffic_objects": 0x1E0, "actor_placement": 0x28, "actor_aabb": 0x48, "physics": 0x238,
                        "speed": 0x70, "player_offset": 0x31B0}
VEHICLE_PHYSICS_DEFAULTS = {"actor_vehicle_offset": 0x18, "vehicle_body_offset": 0x30, "vehicle_origin_shift_offset": 0x464,
                            "body_backend_offset": 0xF8, "body_member_offset": 0x58, "member_origin_offset": 0x110,
                            "backend_vtable_rva": 0x255C400, "backend_flags_offset": 0x17C, "buffered_mass_flag": 0x200,
                            "backend_buffer_offset": 0x70, "buffer_mass_pose_offset": 0xE0,
                            "backend_mass_pose_offset": 0xB0, "backend_world_pose_offset": 0x140}

# Hints not taken from the schema. (s) = static disassembly of the 1.62.3.3 exe, (b) = carried over
# from ETS2LA 1.60 / read_live_memory.py 1.61.1.1, (l) = seen live on 1.62.3.3, meaning unverified.
LAYOUT = {
    "nearby_items": 0x650,                 # (a/b) pattern value on 1.62.3.3
    "vtable_get_type": 0x8,                # (s) slot 1
    "kdop_item_type": 0x0A,                # (b)
    "kdop_item_uid": 0x40,                 # (b)
    "prefab_segment": 0x48,                # (b)
    "segment_semaphores": 0x80,            # (b)
    "semaphore_instance_stride": 0x10,     # (b)
    "semaphore_actor_rule": 0x100,         # (s)
    "semaphore_lamp_mask": 0xCC,           # (l) raw
    "gate_state": 0x108,                   # (s) u8
    "gate_time_to_open": 0x118,            # (s)
    "gate_open_time_remaining": 0x11C,     # (b)
    "gate_time_to_close": 0x128,           # (s)
    "gate_close_time_remaining": 0x12C,    # (b)
    "gate_animation_mode": 0x136,          # (s) u8
    "gate_coll_mode": 0x137,               # (b) u8
    "gate_animation_time_elapsed": 0x13C,  # (s)
    "light_state": 0x70,                   # (s)
    "light_plan": 0x80,                    # (l) 4 x u64 microseconds
    "light_cycle": 0xA0,                   # (l) u64 microseconds (sum of the plan)
    "light_offset": 0xA8,                  # (l) u64 microseconds
    "light_sleep_from": 0xB0,              # (l) u32 minute of the day?
    "light_sleep_to": 0xB4,                # (l) u32 minute of the day?
    "light_time_remaining": 0xB8,          # (s)
    "actor_owner": 0x60,                   # (b)
    "actor_slave": 0x68,                   # (b)
    "physics_acceleration": 0x74,          # (b)
    "ai_current_item": 0x88,              # (s) 0x129B900, followed by f32 distance on this item
    "ai_speed_limit": 0x438,              # (s) 0x1299E90, followed by f32 target (0x12951D0)
    "ai_leader": 0x478,                   # (s) 0x1307CF0
    "ai_obstacle": 0x498,                 # (s) obstacle interface, not an actor id
    "active_actor_path_items": 0xF0,       # (s)
    "active_actor_path_rules": 0x198,      # (s)
    "ai_vehicle_trailer": 0x418,           # (s)
    "ai_vehicle_tasks": 0x4C8,             # (s) ETS2LA 1.60: 0x4C0
    "ai_vehicle_navigation": 0x4F8,        # (s) ETS2LA 1.60: 0x4F0
    "ai_vehicle_id_name": 0x518,           # (s) ETS2LA 1.60: 0x510
    "ai_vehicle_type_name": 0x538,         # (s) ETS2LA 1.60: 0x530
    "ai_trailer_physics": 0x120,           # (s)
    "ai_trailer_slave": 0x2F8,             # (s)
    "manager_player_vehicles": 0x208,      # (b)
    # (b) path_rule_t is not laid out in ETS2LA; a list item that is not itself a traffic object
    # is tried as a holder of one at these member offsets (the first that classifies wins).
    "path_rule_object_candidates": (0x0, 0x8, 0x10, 0x18),
    # (l) path items are the game's lane objects (traffic_road_lane 0x500000 / traffic_prefab_part
    # 0x600000), shared by every vehicle on that lane (paths-022246.json, research/ai_path_decode.py).
    "path_item_length": 0x70,              # (l) f32 metres; equals the map curve chain length
    "path_item_traffic_item": 0x78,        # (l) the traffic_road / traffic_prefab object
    "path_item_arrays": (0x18, 0x48),      # (l) array_dyn; +0x48 size = rules lying on the item, +0x18 unknown
    "path_rule_item": 0x18,                # (l) every rule: the path item it lies on
    # Decoded 2026-12-02 (docs/34 AI intent; the core reads the same: ot schema traffic_intent).
    # (l) = 99 of 99 prefab parts of paths-002428.json against the provider's map; (s) = Ghidra
    # 1.62.3.3 (0x12C6F50 traffic road init, 0x12CCED0 / 0x12CB2C0 traffic prefab and parts).
    "path_item_flags": 0x74,               # (l+s) u32: prefab part bits 16-19 / 20-23 = entry / exit map node + 1, 24-31 = map prefab index;
                                           #       road lane bits 12-15 = lane - 1, 0x400 first side, 0x800 direction (s)
    "part_curves": 0x80,                   # (l+s) prefab part u32 first / last descriptor navigation curve
    "traffic_item_segments": 0x60,         # (s) array_t<traffic_segment_t*>: one per map node of the item (size live: 2 road, 3-4 prefab)
    "traffic_item_uid": 0x250,             # (s) road: smallest uid of the joined map roads; prefab: uid of map item 0
    "traffic_item_map_items": 0x258,       # (s) array_t of {map item*, ..}: road 16-byte entries, prefab 24 (sorted by uid)
    "road_map_item_stride": 0x10,
    "prefab_map_item_stride": 0x18,
    "node_uid": 0x30,                      # node_item_t uid (ETS2LA; provider GameRoute live on 1.62.3.3)
    "node_back_item": 0x20,                # node_item_t backward / forward kdop item
    "node_forward_item": 0x28,
    # (l) rule object sizes seen on 1.62.3.3 (address step between objects of a type); hints for
    # the boundary search when no neighbour vtable is found in the scanned bytes.
    "path_rule_sizes": {0x1000: 0x48, 0x6000: 0x40, 0x9000: 0x48, 0xD000: 0x48, 0x10000: 0x78, 0x13000: 0x48},
}

# Searched offsets: field -> (claim group, step, validator, search even when the hint is merely
# consistent without positive evidence). The claim group keeps two fields of one object apart.
SEARCHED = {
    "spawned_1": ("manager", 8, "v_spawned", False),
    "spawned_2": ("manager", 8, "v_spawned", False),
    "traffic_objects": ("manager", 8, "v_traffic_objects", False),
    "manager_player_vehicles": ("manager", 8, "v_player_vehicles", False),
    "nearby_items": ("controller", 8, "v_nearby", False),
    "player_offset": ("controller", 8, "v_player_chain", True),
    "ai_vehicle_trailer": ("vehicle", 8, "v_trailer_pointer", True),
    "actor_slave": ("actor", 8, "v_trailer_pointer", True),
    "ai_vehicle_id_name": ("vehicle", 8, "v_string", False),
    "ai_vehicle_type_name": ("vehicle", 8, "v_string", False),
    "ai_vehicle_tasks": ("vehicle", 8, "v_array_header", False),
    "active_actor_path_items": ("vehicle", 8, "v_list", False),
    "active_actor_path_rules": ("vehicle", 8, "v_list", False),
    "physics": ("vehicle", 8, "v_physics", False),
    "actor_owner": ("actor", 8, "v_owner", False),
    "ai_trailer_slave": ("trailer", 8, "v_trailer_pointer", True),
    "ai_trailer_physics": ("trailer", 8, "v_physics", False),
    "speed": ("physics", 4, "v_speed", False),
    "physics_acceleration": ("physics", 4, "v_acceleration", False),
    "kdop_item_type": ("kdop_item", 1, "v_item_type", False),
    "kdop_item_uid": ("kdop_item", 8, "v_uid", False),
    "prefab_segment": ("kdop_item", 8, "v_prefab_segment", False),
    "segment_semaphores": ("segment", 8, "v_semaphore_array", False),
    "semaphore_actor_rule": ("semaphore_actor", 8, "v_rule_pointer", True),
    "light_state": ("light_rule", 4, "v_light_state", False),
    "light_time_remaining": ("light_rule", 4, "v_light_time", False),
    "gate_state": ("semaphore_actor", 1, "v_gate_state", False),
    "actor_placement": ("actor", 4, "v_placement", False),
    "actor_aabb": ("actor", 4, "v_aabb", False),
}
ACTOR_GROUPS = {"vehicle", "trailer", "semaphore_actor"}  # subclasses of traffic_actor ("actor")
# Hints without their own validator that move by the same delta as a searched field.
FOLLOWS = {"physics_acceleration": "speed", "gate_time_to_open": "gate_state", "gate_open_time_remaining": "gate_state",
           "gate_time_to_close": "gate_state", "gate_close_time_remaining": "gate_state",
           "gate_animation_mode": "gate_state", "gate_coll_mode": "gate_state", "gate_animation_time_elapsed": "gate_state"}
NOT_SEARCHED = {
    "ai_vehicle_navigation": "opaque pointer; no property to validate",
    "vtable_get_type": "replaced by trying vtable slots 0..3 per vtable",
    "semaphore_instance_stride": "fixed 16-byte entries; validated as part of segment_semaphores",
    "path_rule_object_candidates": "already a list of tried member offsets",
    "path item / path rule layout": "raw dump fields, meaning from offline decoding (research/ai_path_decode.py)",
    "gate timers/modes": "zero and any small float pass; they move with gate_state",
    "light plan/cycle/offset/sleep": "raw, meaning unverified (live 2026-11-30)",
    "semaphore_lamp_mask": "raw, meaning unverified (live 2026-11-30)",
    "vehicle_physics chain": "validated as one chain through player_offset; a nested search per member would be combinatorial",
}

# Vtable RVAs found by static disassembly of 1.62.3.3 (s): hints only, reported next to what is seen.
VTABLE_HINTS = {0x1: 0x2410AD8, 0x3: 0x2413818, 0x7: 0x2411A10, 0x2000: 0x2418760}

LIGHT_STATES = {0: "OFF", 1: "ORANGE_TO_RED", 2: "RED", 4: "ORANGE_TO_GREEN", 8: "GREEN", 32: "SLEEP"}
# 4 is handled by the game's switch (0x12A0B2F) and stored by the constructor; its meaning is unknown.
GATE_STATES = {0: "closing", 1: "closed", 2: "opening", 3: "open", 4: "unknown_4"}
TRAFFIC_TYPES = {  # ETrafficObjectType, traffic/traffic_object.hpp
    0x01: "traffic_ai_vehicle", 0x02: "traffic_player_vehicle", 0x03: "traffic_ai_trailer",
    0x04: "traffic_player_trailer", 0x05: "traffic_parked_vehicle", 0x06: "traffic_parked_trailer",
    0x07: "traffic_semaphore_actor",
    0x1000: "speed_limit", 0x2000: "traffic_light", 0x3000: "automatic_barrier",
    0x4000: "crossing_object_barrier", 0x5000: "intersection", 0x6000: "vehicle_lights_modifier",
    0x7000: "stopper", 0x8000: "dangerous_actor", 0x9000: "traffic_item_property",
    0xA000: "country_border", 0xB000: "traffic_environment", 0xC000: "actor_block",
    0xD000: "priority_modifier", 0xE000: "actor_priority_modifier", 0xF000: "road_block",
    0x10000: "intersection_slot", 0x11000: "traffic_spawn_point", 0x12000: "traffic_light_blockable",
    0x13000: "traffic_curvature", 0x14000: "traffic_semaphore_stop_point", 0x15000: "traffic_access_modifier",
    0x16000: "traffic_spawn_density", 0x17000: "traffic_light_stopper", 0x18000: "trajectory_order_rule",
    0x19000: "traffic_light_roadwork", 0x20000: "traffic_lane_modifier", 0x21000: "vehicle_horn_control",
    0x100000: "traffic_road", 0x200000: "traffic_prefab", 0x300000: "wrong_way_item",
    0x400000: "traffic_segment_dynamic_item", 0x500000: "traffic_road_lane", 0x600000: "traffic_prefab_part",
    0x900000: "traffic_trajectory_item", 0xA00000: "traffic_trajectory", 0xB00000: "traffic_gate",
}

# Read budget: every array, list, string, chain, sample set and search is cut at these lengths.
LIMITS = {"nearby_items": 2048, "semaphores_per_prefab": 64, "spawned": 256, "traffic_objects": 512,
          "player_vehicles": 8, "trailers": 4, "string": 128, "list_walk": 256, "path_rule_vehicles": 8,
          "errors": 1000, "array_capacity": 1 << 20, "list_size": 1 << 20, "samples": 16, "item_samples": 64,
          "array_check": 16, "search_window": 0x80, "watch_semaphores": 64, "watch_actor_bytes": 0x1F0,
          "watch_rule_bytes": 0xC0, "paths_vehicles": 12, "paths_list": 256, "path_item_bytes": 0x80,
          "path_rule_bytes": 0xA0, "rule_holder_bytes": 0x40, "raw_object_bytes": 0x600, "raw_max_mb": 64,
          # --paths additions: path item bytes [0x80, 0x100) ("tail"), array elements, the traffic item
          # behind +0x78 (once per document), the rule object alone, the objects rules point to.
          "path_item_tail_bytes": 0x80, "path_array_elements": 16, "traffic_item_bytes": 0x100, "traffic_items": 256,
          "rule_scan_bytes": 0x100, "rule_targets": 192, "rule_target_bytes": 0x80,
          # 2026-12-02 additions: the traffic item up to past its map item array, its map items and node
          # objects (for the map uid and node uid paths), the vehicle object (for the progress offset).
          "traffic_item_full_bytes": 0x2E0, "traffic_map_items": 8, "map_item_bytes": 0x200, "node_like": 16,
          "segment_elements": 8, "segment_bytes": 0x80, "vehicle_object_bytes": 0x600}
KDOP_ITEM_TYPES = {3: "road", 4: "prefab"}

# ETS2LA patterns (src/patterns.win32.hpp). Every decoded value is a candidate.
PATTERNS = {
    "base_ctrl": ("48 8b ? ? ? ? ? 48 8b ? 48 8b ? 48 8b 80", "rip", 3, 7),
    "game_traffic": ("48 8b d9 48 8b 0d ? ? ? ? 48 85 c9 74 ? 48 8b 83 ? ? ? ? 48 85 c0", "rip", 6, 10),
    "nearby_kdop_items": ("4c 8d 81 ? ? ? ? 0f 29 ? ? 48 8d 91", "u32", 3, None),
}
# role -> (pattern, hint key)
ROOTS = {"controller": ("base_ctrl", "controller_rva"), "traffic_manager": ("game_traffic", "traffic_rva"),
         "nearby_items": ("nearby_kdop_items", "nearby_items")}

USER_MIN, USER_MAX = 0x10000, 0x7FFFFFFF0000


def hx(value):
    return None if value is None else hex(value)


def num(value):
    """JSON-safe float: non-finite values become strings (and are flagged by the caller)."""
    return round(value, 6) if math.isfinite(value) else repr(value)


def type_name(kind):
    return None if kind is None else TRAFFIC_TYPES.get(kind, f"unknown_{kind:#x}")


PATH_ITEM_KINDS = {0x500000: "road_lane", 0x600000: "prefab_part"}


def decode_path_item(raw, kind):
    """The decoded fields of a path item (docs/34 AI intent) from its bytes: at least through
    +0x80; a prefab part's curves need the bytes through +0x88. kind: its traffic type."""
    out = {"kind": PATH_ITEM_KINDS.get(kind, type_name(kind))}
    if len(raw) < LAYOUT["path_item_traffic_item"] + 8:
        out["error"] = f"{len(raw):#x} bytes"
        return out
    length = struct.unpack_from("<f", raw, LAYOUT["path_item_length"])[0]
    flags = struct.unpack_from("<I", raw, LAYOUT["path_item_flags"])[0]
    out.update(length_m=num(length), flags=hx(flags), traffic_item=hx(struct.unpack_from("<Q", raw, LAYOUT["path_item_traffic_item"])[0]))
    if kind == 0x600000:
        out.update(node_in=((flags >> 16) & 15) - 1, node_out=((flags >> 20) & 15) - 1, map_item_index=flags >> 24,
                   border_in=bool(flags & 0x100), border_out=bool(flags & 0x200))
        if len(raw) >= LAYOUT["part_curves"] + 8:
            out["curve_first"], out["curve_last"] = struct.unpack_from("<2I", raw, LAYOUT["part_curves"])
    elif kind == 0x500000:
        # Static 0x12C6F50: (lane in its side - 1) << 12, 0x400 for the first side's lanes, 0x800 by the
        # lane direction; the meaning of the two bits is not checked live.
        out.update(lane=((flags >> 12) & 15) + 1, flag_400=bool(flags & 0x400), flag_800=bool(flags & 0x800))
    return out


def plausible_float(value, limit, minimum=1e-4):
    """True for a finite value with minimum < |v| < limit, None for exactly 0, else False
    (denormals and huge values are what an integer or pointer read as a float looks like)."""
    if value is None:
        return False
    if value == 0:
        return None
    return math.isfinite(value) and minimum < abs(value) < limit


def quat_mul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return (w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2)


def quat_rotate(q, v):
    r = quat_mul(quat_mul(q, (0.0, *v)), (q[0], -q[1], -q[2], -q[3]))
    return r[1:]


class Probe:
    """Search and parsing over a memory reader: read(address, size) -> bytes (raises OSError when
    unreadable), plus .base and .image_size of the game module. No Windows calls; the tests feed a fake.

    hints: offsets by name (LAYOUT + schema values); static: candidates per root role from
    static_candidates(); vehicle_physics: the schema's ego chain hints."""

    def __init__(self, memory, hints, static=None, vehicle_physics=None):
        self.m = memory
        self.hints = dict(SCHEMA_HINT_DEFAULTS, **hints)
        self.offsets = dict(self.hints)
        self.static = static or static_candidates(None, self.hints)
        self.vp = dict(VEHICLE_PHYSICS_DEFAULTS, **(vehicle_physics or {}))
        self.errors = []
        self.dropped_errors = 0
        self.type_cache = {}
        self.getter_slot = LAYOUT["vtable_get_type"] // 8
        self.getter_slots_used = {}
        self.vtables_seen = {}
        self.resolved = set()
        self.checks, self.discovered, self.not_found, self.moved = [], [], [], []
        self.roots = {}
        self.root_rva = {}
        self.prepared = False

    def sample_copy(self):
        """A probe for one more sample of the same run: shares the search results and type cache,
        starts with an empty error list."""
        other = Probe.__new__(Probe)
        other.__dict__.update(self.__dict__)
        other.errors, other.dropped_errors = [], 0
        return other

    # -- primitives ---------------------------------------------------------------------
    def error(self, address, what, reason):
        if len(self.errors) < LIMITS["errors"]:
            self.errors.append({"address": hx(address), "what": what, "reason": reason})
        else:
            self.dropped_errors += 1

    def read(self, address, size, what):
        if not USER_MIN <= address < USER_MAX:
            self.error(address, what, "address outside user space")
            return None
        try:
            data = self.m.read(address, size)
        except (OSError, ValueError) as exc:
            self.error(address, what, f"unreadable ({exc})")
            return None
        if len(data) != size:
            self.error(address, what, f"short read {len(data)}/{size}")
            return None
        return data

    def _quiet(self, address, size):
        if address is None or not USER_MIN <= address < USER_MAX:
            return None
        try:
            data = self.m.read(address, size)
        except (OSError, ValueError):
            return None
        return data if len(data) == size else None

    def _quiet_ptr(self, address):
        data = self._quiet(address, 8)
        return struct.unpack("<Q", data)[0] if data else None

    def _quiet_obj(self, address):
        """Pointer stored at address if it is a valid object address, 0 for null, None otherwise."""
        value = self._quiet_ptr(address)
        if value is None:
            return None
        if value == 0:
            return 0
        return value if self.valid_object(value) else None

    def _quiet_u32(self, address):
        data = self._quiet(address, 4)
        return struct.unpack("<I", data)[0] if data else None

    def _quiet_f32(self, address):
        data = self._quiet(address, 4)
        return struct.unpack("<f", data)[0] if data else None

    def u32(self, address, what):
        data = self.read(address, 4, what)
        return None if data is None else struct.unpack("<I", data)[0]

    def f32(self, address, what):
        data = self.read(address, 4, what)
        return None if data is None else struct.unpack("<f", data)[0]

    def valid_object(self, pointer):
        return USER_MIN <= pointer < USER_MAX and pointer % 8 == 0

    def in_image(self, pointer):
        return self.m.base <= pointer < self.m.base + self.m.image_size

    def off(self, name):
        """Offset in use for a field, None when the search did not find it."""
        return self.offsets.get(name)

    def ptr(self, address, what, allow_null=True):
        """Pointer stored at address: 0 (if allowed), or a valid 8-aligned user-space address."""
        data = self.read(address, 8, what)
        if data is None:
            return None
        value = struct.unpack("<Q", data)[0]
        if value == 0:
            if not allow_null:
                self.error(address, what, "null pointer")
                return None
            return 0
        if not self.valid_object(value):
            self.error(address, what, f"implausible pointer {value:#x}")
            return None
        return value

    def _array_header(self, address):
        """array_dyn_t {first qword, data, size, capacity}: (data, size, capacity) when size <= capacity
        <= limit and a non-empty array has a readable data pointer; None otherwise. The first qword
        is not checked (it is not an in-image vtable for every array; live 2026-11-30)."""
        head = self._quiet(address, 32)
        if head is None:
            return None
        _, data, size, capacity = struct.unpack("<4Q", head)
        if size > capacity or capacity > LIMITS["array_capacity"]:
            return None
        if size and not (self.valid_object(data) and self._quiet(data, 8) is not None):
            return None
        if not size and data and not self.valid_object(data):
            return None
        return data, size, capacity

    def array(self, address, stride, limit, what):
        """array_dyn_t. Returns (info, [entry bytes])."""
        head = self.read(address, 32, what)
        if head is None:
            return None, []
        first, data, size, capacity = struct.unpack("<4Q", head)
        info = {"address": hx(address), "data": hx(data), "size": size, "capacity": capacity}
        if size > capacity or capacity > LIMITS["array_capacity"] or (size and not self.valid_object(data)):
            self.error(address, what, f"inconsistent array (first {first:#x}, size {size}, capacity {capacity}, data {data:#x})")
            return info, []
        count = min(size, limit)
        info["truncated"] = size > count
        raw = self.read(data, count * stride, what + " data") if count else b""
        if raw is None:
            return info, []
        return info, [raw[i:i + stride] for i in range(0, len(raw), stride)]

    def _list_header(self, address):
        head = self._quiet(address, 0x40)
        if head is None:
            return None
        vtable, size, begin, end = struct.unpack_from("<4Q", head)
        if not self.in_image(vtable) or size > LIMITS["list_size"]:
            return None
        if size and not (self.valid_object(begin) and self.valid_object(end)):
            return None
        return head

    def list_size(self, address, what):
        """list_dyn_t header only: (size, capacity) after sanity checks, or None."""
        head = self.read(address, 0x40, what)
        if head is None:
            return None
        vtable, size, begin, end = struct.unpack_from("<4Q", head)
        capacity = struct.unpack_from("<Q", head, 0x38)[0]
        if not self.in_image(vtable):
            self.error(address, what, f"list vtable {vtable:#x} outside the image")
            return None
        if size > LIMITS["list_size"] or (size and not (self.valid_object(begin) and self.valid_object(end))):
            self.error(address, what, f"inconsistent list (size {size}, begin {begin:#x}, end {end:#x})")
            return None
        return {"size": size, "capacity": capacity}

    def list_items(self, address, limit, what):
        """Walk list_dyn_t as ETS2LA does: node = begin; i < size and node.item != empty; node = next."""
        header = self.list_size(address, what)
        if header is None:
            return []
        head = self.read(address, 0x40, what)
        begin, empty = struct.unpack_from("<Q", head, 0x10)[0], struct.unpack_from("<Q", head, 0x30)[0]
        items, node, seen = [], begin, set()
        for _ in range(min(header["size"], limit)):
            if node in seen or not self.valid_object(node):
                self.error(node, what, "list node loops or is invalid")
                break
            seen.add(node)
            raw = self.read(node, 0x18, what + " node")
            if raw is None:
                break
            following, _, item = struct.unpack("<3Q", raw)
            if item == empty:
                break
            items.append(item)
            node = following
        return items

    def _string_quiet(self, address):
        """(text, None) or (None, reason)."""
        head = self._quiet(address, 0x18)
        if head is None:
            return None, "unreadable"
        vtable, text, size, capacity = struct.unpack("<QQII", head)
        if not self.in_image(vtable):
            return None, f"string vtable {vtable:#x} outside the image"
        if size > capacity or size > LIMITS["string"] or (size and not USER_MIN <= text < USER_MAX):
            return None, f"inconsistent string (size {size}, capacity {capacity}, data {text:#x})"
        if not size:
            return "", None
        raw = self._quiet(text, size)
        if raw is None:
            return None, "string text unreadable"
        if not all(0x20 <= b < 0x7F for b in raw):
            return None, f"string not printable: {raw[:32].hex()}"
        return raw.decode("ascii"), None

    def string(self, address, what):
        text, reason = self._string_quiet(address)
        if reason:
            self.error(address, what, reason)
        return text

    def traffic_type(self, obj, what, report=True):
        """get_type() decoded from its body (`mov eax,imm32; ret`), never called. The vtable slot
        is a hint: when it does not decode, slots 0..3 are tried (a value from another slot counts
        only when it is a known traffic type)."""
        fail = (lambda reason: self.error(obj, what, reason)) if report else (lambda reason: None)
        vtable = self._quiet_ptr(obj)
        if vtable is None:
            fail("object unreadable")
            return None
        if vtable in self.type_cache:  # a vtable whose getter did not decode is reported once
            return self.type_cache[vtable]
        if not self.in_image(vtable):
            fail(f"vtable {vtable:#x} outside the image")
            return None
        hinted = self.getter_slot
        tried = []
        for slot in [hinted] + [s for s in range(4) if s != hinted]:
            getter = self._quiet_ptr(vtable + 8 * slot) or 0
            code = self._quiet(getter, 6) if self.in_image(getter) else None
            if code is not None and code[0] == 0xB8 and code[5] == 0xC3:
                kind = struct.unpack_from("<I", code, 1)[0]
                if slot == hinted or kind in TRAFFIC_TYPES:
                    self.type_cache[vtable] = kind
                    self.getter_slots_used[slot] = self.getter_slots_used.get(slot, 0) + 1
                    self.vtables_seen.setdefault(kind, {})[vtable - self.m.base] = slot
                    return kind
            tried.append(f"slot {slot} {getter:#x}" + (f" ({code.hex()})" if code else ""))
        fail(f"no get_type getter (`mov eax,imm32; ret`) in vtable rva {vtable - self.m.base:#x}: {', '.join(tried)}")
        if report:
            self.type_cache[vtable] = None
        return None

    def typed(self, pointer):
        """Known traffic type of the object at pointer, else None (quiet)."""
        if not pointer or not self.valid_object(pointer):
            return None
        kind = self.traffic_type(pointer, "", report=False)
        return kind if kind in TRAFFIC_TYPES else None

    def classify(self, obj, what, out):
        """traffic_type plus the vtable RVA, written into out."""
        kind = self.traffic_type(obj, what)
        out["traffic_type"], out["traffic_type_name"] = kind, type_name(kind)
        if kind is None:
            return None
        vtable = self._quiet_ptr(obj)
        out["vtable_rva"] = hx(vtable - self.m.base)
        return kind

    def placement(self, obj, what):
        at = self.off("actor_placement")
        if at is None:
            return None
        raw = self.read(obj + at, 0x20, what + " placement")
        if raw is None:
            return None
        p = decode_placement(raw, 0)
        values = p["local_xyz"] + p["quaternion_wxyz"]
        if not all(math.isfinite(v) for v in values):
            self.error(obj, what, "placement not finite")
        else:
            norm = math.sqrt(sum(v * v for v in p["quaternion_wxyz"]))
            p["quaternion_norm"] = round(norm, 6)
            if abs(norm - 1) > 0.01:
                self.error(obj, what, f"placement quaternion norm {norm:.4f}")
            if max(abs(v) for v in p["local_xyz"]) > 4096 or max(abs(c) for c in p["cell_xz"]) > 1024:
                self.error(obj, what, f"placement out of map range {p['local_xyz']} cell {p['cell_xz']}")
        p["local_xyz"] = [num(v) for v in p["local_xyz"]]
        p["world_xyz"] = [num(v) for v in p["world_xyz"]]
        p["quaternion_wxyz"] = [num(v) for v in p["quaternion_wxyz"]]
        return p

    def aabb(self, obj, what, check=True):
        at = self.off("actor_aabb")
        if at is None:
            return None
        raw = self.read(obj + at, 24, what + " aabb")
        if raw is None:
            return None
        v = struct.unpack("<6f", raw)
        result = {"min": [num(x) for x in v[:3]], "max": [num(x) for x in v[3:]]}
        if not all(math.isfinite(x) for x in v):
            self.error(obj, what, "AABB not finite")
            return result
        size = [v[i + 3] - v[i] for i in range(3)]
        result["size_xyz"] = [num(x) for x in size]
        if check and not all(0.2 <= s <= 40 for s in size):
            self.error(obj, what, f"AABB extents {[round(s, 3) for s in size]} outside 0.2-40 m")
        return result

    def timer(self, base, field, what, owner):
        at = self.off(field)
        if at is None:
            return None
        value = self.f32(base + at, what)
        if value is None:
            return None
        if not math.isfinite(value) or abs(value) > 3600:
            self.error(owner, what, f"implausible time {value!r}")
        return num(value)

    # -- validators: (object, offset, context) -> True (evidence) / None (consistent, no evidence) / False
    def _typed_array(self, address, stride, allowed):
        header = self._array_header(address)
        if header is None:
            return False
        data, size, _ = header
        if not size:
            return None
        count = min(size, LIMITS["array_check"])
        raw = self._quiet(data, count * stride)
        if raw is None:
            return False
        good = total = 0
        for i in range(count):
            pointer = struct.unpack_from("<Q", raw, i * stride)[0]
            if not pointer:
                continue
            total += 1
            good += self.typed(pointer) in allowed
        if not total:
            return None
        return good * 4 >= total * 3

    def v_spawned(self, obj, at, ctx):
        return self._typed_array(obj + at, 16, range(1, 8))

    def v_traffic_objects(self, obj, at, ctx):
        return self._typed_array(obj + at, 8, TRAFFIC_TYPES)

    def v_player_vehicles(self, obj, at, ctx):
        return self._typed_array(obj + at, 8, (2,))

    def v_nearby(self, obj, at, ctx):
        """Pointers to kdop items with a small item-kind byte and a nonzero uid, at least one prefab."""
        header = self._array_header(obj + at)
        if header is None:
            return False
        data, size, _ = header
        if not size:
            return None
        count = min(size, LIMITS["item_samples"])
        raw = self._quiet(data, count * 8)
        kind_at, uid_at = self.off("kdop_item_type"), self.off("kdop_item_uid")
        if raw is None or kind_at is None or uid_at is None:
            return False
        good = total = prefabs = 0
        for i in range(count):
            item = struct.unpack_from("<Q", raw, i * 8)[0]
            if not item:
                continue
            total += 1
            if not self.valid_object(item):
                continue
            kind = self._quiet(item + kind_at, 1)
            uid = self._quiet_ptr(item + uid_at)
            if kind is None or uid is None or kind[0] >= 64 or not uid:
                continue
            good += 1
            prefabs += kind[0] == 4
        if not total:
            return None
        return good * 4 >= total * 3 and prefabs > 0

    def _pose(self, address):
        """PhysX transform {qx, qy, qz, qw, px, py, pz}: (q_wxyz, p) when finite with a unit quaternion."""
        raw = self._quiet(address, 28)
        if raw is None:
            return None
        x, y, z, w, px, py, pz = struct.unpack("<7f", raw)
        q, p = (w, x, y, z), (px, py, pz)
        if not all(math.isfinite(v) for v in q + p) or max(abs(v) for v in p) > 1e7:
            return None
        norm = math.sqrt(sum(v * v for v in q))
        if abs(norm - 1) > 0.01:
            return None
        return tuple(v / norm for v in q), p

    def ego_physics(self, actor):
        """The core's ego pose (ot/native/vehicle.cpp read_vehicle_physics): (pose, None) or (None, reason)."""
        P = self.vp
        vehicle = self._quiet_obj(actor + P["actor_vehicle_offset"])
        body = self._quiet_obj(vehicle + P["vehicle_body_offset"]) if vehicle else None
        backend = self._quiet_obj(body + P["body_backend_offset"]) if body else None
        if not backend:
            return None, "vehicle/body/backend pointer chain broken"
        vtable = self._quiet_ptr(backend)
        if vtable is None or not self.in_image(vtable):
            return None, "physics backend first qword is not a vtable in the image"
        flags = self._quiet_u32(backend + P["backend_flags_offset"])
        if flags is None:
            return None, "backend flags unreadable"
        local_at = backend + P["backend_mass_pose_offset"]
        if flags & P["buffered_mass_flag"]:
            buffer = self._quiet_obj(backend + P["backend_buffer_offset"])
            if not buffer:
                return None, "backend buffer pointer unusable"
            local_at = buffer + P["buffer_mass_pose_offset"]
        local, world = self._pose(local_at), self._pose(backend + P["backend_world_pose_offset"])
        shift_raw = self._quiet(vehicle + P["vehicle_origin_shift_offset"], 12)
        member = self._quiet_obj(body + P["body_member_offset"])
        if local is None or world is None or shift_raw is None or member is None:
            return None, "pose, origin shift or member unreadable or not a unit transform"
        shift = struct.unpack("<3f", shift_raw)
        origin = (0.0, 0.0, 0.0, 0, 0)
        if member:
            raw = self._quiet(member + P["member_origin_offset"], 16)
            if raw is None:
                return None, "member origin unreadable"
            origin = struct.unpack("<3f2h", raw)
        if not all(math.isfinite(v) for v in shift + origin[:3]) or max(abs(v) for v in shift) > 100:
            return None, "origin shift or origin not plausible"
        (q_local, p_local), (q_world, p_world) = local, world
        rotation = quat_mul(q_world, (q_local[0], -q_local[1], -q_local[2], -q_local[3]))
        back = quat_rotate(rotation, tuple(-v for v in p_local))
        unshift = quat_rotate(rotation, tuple(-v for v in shift))
        cell = (origin[0] + 512.0 * origin[3], origin[1], origin[2] + 512.0 * origin[4])
        position = [p_world[i] + back[i] + cell[i] + unshift[i] for i in range(3)]
        rva = vtable - self.m.base
        return {"world_xyz": [num(v) for v in position], "quaternion_wxyz": [num(v) for v in rotation],
                "backend_vtable_rva": hx(rva), "backend_vtable_matches_hint": rva == P["backend_vtable_rva"]}, None

    def v_player_chain(self, ctrl, at, ctx):
        actor = self._quiet_obj(ctrl + at)
        if actor == 0:
            return None
        if not actor:
            return False
        vtable = self._quiet_ptr(actor)
        if vtable is None or not self.in_image(vtable):
            return False
        return self.ego_physics(actor)[0] is not None

    def v_trailer_pointer(self, obj, at, ctx):
        value = self._quiet_obj(obj + at)
        if value == 0:
            return None
        return bool(value) and self.typed(value) == 3

    def v_owner(self, obj, at, parent):
        return self._quiet_ptr(obj + at) == parent

    def v_string(self, obj, at, ctx):
        text, reason = self._string_quiet(obj + at)
        if reason:
            return False
        return True if text else None

    def v_array_header(self, obj, at, ctx):
        header = self._array_header(obj + at)
        if header is None:
            return False
        data, size, capacity = header
        if not data and not size and not capacity:
            return None
        return bool(capacity)

    def v_list(self, obj, at, ctx):
        return self._list_header(obj + at) is not None

    def v_physics(self, obj, at, ctx):
        physics = self._quiet_obj(obj + at)
        if physics == 0:
            return None
        if not physics or self._quiet(physics, 0x80) is None:
            return False
        vtable = self._quiet_ptr(physics)
        speed_at = self.off("speed") if self.off("speed") is not None else self.hints["speed"]
        speed = plausible_float(self._quiet_f32(physics + speed_at), 80, 1e-3)
        if speed is False:
            return False
        return True if (self.in_image(vtable) or speed) else None

    def v_speed(self, obj, at, ctx):
        result = plausible_float(self._quiet_f32(obj + at), 80, 1e-3)
        return False if result and self._inside_pointer(obj + at) else result

    def v_acceleration(self, obj, at, ctx):
        result = plausible_float(self._quiet_f32(obj + at), 30)
        return False if result and self._inside_pointer(obj + at) else result

    def v_item_type(self, obj, at, ctx):
        data = self._quiet(obj + at, 1)
        if data is None or data[0] >= 64 or (data[0] and self._inside_pointer(obj + at)):
            return False
        return True if data[0] == 4 else None

    def v_uid(self, obj, at, ctx):
        value = self._quiet_ptr(obj + at)
        return bool(value) and not self.valid_object(value)

    def _semaphore_array(self, address):
        header = self._array_header(address)
        if header is None:
            return False
        data, size, _ = header
        if not size:
            return None
        count = min(size, LIMITS["semaphores_per_prefab"])
        raw = self._quiet(data, count * 16)
        if raw is None:
            return False
        actors = [struct.unpack_from("<Q", raw, i * 16 + 8)[0] for i in range(count)]
        actors = [a for a in actors if a]
        if not actors:
            return None
        good = sum(self.typed(a) == 7 for a in actors)
        return good * 4 >= len(actors) * 3

    def v_semaphore_array(self, obj, at, ctx):
        return self._semaphore_array(obj + at)

    def v_prefab_segment(self, obj, at, ctx):
        segment = self._quiet_obj(obj + at)
        if segment == 0:
            return None
        if not segment:
            return False
        inner = self.off("segment_semaphores")
        return self._semaphore_array(segment + (inner if inner is not None else self.hints["segment_semaphores"]))

    def v_rule_pointer(self, obj, at, ctx):
        rule = self._quiet_obj(obj + at)
        if rule == 0:
            return None
        kind = self.typed(rule) if rule else None
        return kind is not None and kind >= 0x1000

    def _inside_pointer(self, address):
        """True when the aligned qword holding address is a pointer (into the image, or a readable
        heap object): a small integer read there is a piece of that pointer, not a field."""
        value = self._quiet_ptr(address & ~7)
        if not value:
            return False
        return self.in_image(value) or (self.valid_object(value) and self._quiet(value, 8) is not None)

    def v_light_state(self, obj, at, ctx):
        value = self._quiet_u32(obj + at)
        if value is None or value not in LIGHT_STATES or (value and self._inside_pointer(obj + at)):
            return False
        return True if value else None

    def v_light_time(self, obj, at, ctx):
        value = self._quiet_f32(obj + at)
        if value is None or not math.isfinite(value) or not 0 <= value < 600 or (value and self._inside_pointer(obj + at)):
            return False
        return plausible_float(value, 600)

    def v_gate_state(self, obj, at, ctx):
        data = self._quiet(obj + at, 1)
        if data is None or data[0] > 4 or (data[0] and self._inside_pointer(obj + at)):
            return False
        return True if data[0] else None

    def v_placement(self, obj, at, ctx):
        raw = self._quiet(obj + at, 0x20)
        if raw is None:
            return False
        p = decode_placement(raw, 0)
        values = p["local_xyz"] + p["quaternion_wxyz"]
        if not all(math.isfinite(v) for v in values):
            return False
        norm = math.sqrt(sum(v * v for v in p["quaternion_wxyz"]))
        return (abs(norm - 1) <= 0.01 and max(abs(v) for v in p["local_xyz"]) <= 4096
                and max(abs(c) for c in p["cell_xz"]) <= 1024)

    def v_aabb(self, obj, at, ctx):
        raw = self._quiet(obj + at, 24)
        if raw is None:
            return False
        v = struct.unpack("<6f", raw)
        return all(math.isfinite(x) for x in v) and all(0.2 <= v[i + 3] - v[i] <= 40 for i in range(3))

    # -- search -------------------------------------------------------------------------
    def _claimed(self, field):
        group = SEARCHED[field][0]
        related = {group}
        if group in ACTOR_GROUPS:
            related.add("actor")
        if group == "actor":
            related |= ACTOR_GROUPS
        return {self.offsets[f] for f in self.resolved
                if f in SEARCHED and f != field and SEARCHED[f][0] in related and self.offsets.get(f) is not None}

    def _forget(self, field):
        self.resolved.discard(field)
        self.offsets[field] = self.hints[field]
        for table in (self.checks, self.discovered, self.not_found):
            table[:] = [e for e in table if e["field"] != field]

    def resolve(self, field, samples, candidates=None):
        """Check a field's hint (or candidates, in order) on the samples [(object, context)], search a
        window around them when the hint fails on most samples, and fix the offset for the run."""
        if field in self.resolved:
            return self.offsets.get(field)
        self.resolved.add(field)
        _, step, validator, needs_evidence = SEARCHED[field]
        check = getattr(self, validator)
        samples = samples[:LIMITS["samples"] if field not in ("kdop_item_type",) else LIMITS["item_samples"]]
        hint = self.offsets[field]
        candidates = list(dict.fromkeys(c for c in (candidates or [hint]) if c is not None))
        n = len(samples)
        entry = {"field": field, "hint": hx(hint), "samples": n}
        if len(candidates) > 1:
            entry["candidates"] = [hx(c) for c in candidates]

        def score(at):
            results = [check(obj, at, ctx) for obj, ctx in samples]
            return (sum(r is not False for r in results), sum(r is True for r in results),
                    sum(r is False for r in results))

        if not n:
            entry.update(status="unchecked: no objects of this class to sample", used=hx(hint))
            self.checks.append(entry)
            return hint
        consistent = None
        for c in candidates:
            passes, evidence, fails = score(c)
            if fails * 2 <= n:
                if evidence or not needs_evidence:
                    self._use(field, c, entry, "hint holds" if c == hint else "candidate holds", passes, evidence)
                    return c
                consistent = consistent or (c, passes, evidence)
        claimed = self._claimed(field)
        window = LIMITS["search_window"]
        found = {}
        for c in candidates:
            for at in range(max(0, c - window), c + window + 1, step):
                if at in candidates or at in claimed or at in found:
                    continue
                passes, evidence, fails = score(at)
                if evidence and (fails == 0 or (passes >= 2 and passes * 4 >= 3 * n)):
                    found[at] = (passes, evidence, fails, min(abs(at - x) for x in candidates))
        if found:
            ranked = sorted(found, key=lambda at: (found[at][2] != 0, found[at][3], -found[at][1]))
            best = ranked[0]
            passes, evidence, _, _ = found[best]
            record = {"field": field, "hint": hx(hint), "found": hx(best), "support": passes, "evidence": evidence,
                      "samples": n}
            if len(ranked) > 1:
                record["ambiguous"] = [{"offset": hx(at), "support": found[at][0]} for at in ranked[1:9]]
            self.discovered.append(record)
            self._use(field, best, entry, "discovered by search", passes, evidence)
            delta = best - hint
            for follower, leader in FOLLOWS.items():
                if leader == field and follower not in self.resolved and delta:
                    self.offsets[follower] = self.hints[follower] + delta
                    self.moved.append({"field": follower, "hint": hx(self.hints[follower]),
                                       "used": hx(self.offsets[follower]), "moved_with": field})
            return best
        if consistent:
            c, passes, evidence = consistent
            self._use(field, c, entry, "hint consistent but without positive evidence; search found nothing better",
                      passes, evidence)
            return c
        self.offsets[field] = None
        values = []
        for obj, _ in samples[:4]:
            raw = self._quiet(obj + hint, 8)
            values.append(raw.hex() if raw else None)
        self.not_found.append({"field": field, "hint": hx(hint), "samples": n, "window": hx(window),
                               "values_at_hint": values})
        entry.update(status="not found", used=None)
        self.checks.append(entry)
        return None

    def _use(self, field, at, entry, status, support, evidence):
        self.offsets[field] = at
        entry.update(status=status, used=hx(at), support=support, evidence=evidence)
        self.checks.append(entry)

    # -- roots -------------------------------------------------------------------------
    def _arrays_near(self, obj, fields, check):
        """(field, offset) of the first expected array with positive evidence near its hints."""
        window = LIMITS["search_window"]
        weak = None
        for field, hints in fields:
            for hint in hints:
                for at in [hint] + [a for a in range(max(0, hint - window), hint + window + 1, 8) if a != hint]:
                    result = check(obj, at, None)
                    if result is True:
                        return (field, at), None
                    if result is None and weak is None and at == hint:
                        weak = (field, at)
        return None, weak

    def _root_check(self, role, obj):
        if role == "controller":
            nearby = [c["value"] for c in self.static["nearby_items"]["candidates"]]
            strong, weak = None, None
            for field, hints, validator in (("nearby_items", nearby, self.v_nearby),
                                            ("player_offset", [self.hints["player_offset"]], self.v_player_chain)):
                strong, w = self._arrays_near(obj, [(field, hints)], validator)
                weak = weak or w
                if strong:
                    break
        else:
            fields = [("spawned_1", [self.hints["spawned_1"]]), ("spawned_2", [self.hints["spawned_2"]])]
            strong, weak = self._arrays_near(obj, fields, self.v_spawned)
            if not strong:
                strong, w = self._arrays_near(obj, [("traffic_objects", [self.hints["traffic_objects"]])],
                                              self.v_traffic_objects)
                weak = weak or w
        return strong, weak

    def find_roots(self):
        """Validate every static candidate of the controller and the traffic manager in the running game."""
        for role, (_, key) in (("controller", ROOTS["controller"]), ("traffic_manager", ROOTS["traffic_manager"])):
            tried, chosen, chosen_rank = [], None, None
            for cand in self.static[role]["candidates"]:
                rva = cand["value"]
                row = {"rva": hx(rva), "sources": cand["sources"]}
                tried.append(row)
                if not 0 <= rva <= self.m.image_size - 8:
                    row.update(valid=False, reason="RVA outside the image")
                    continue
                obj = self._quiet_ptr(self.m.base + rva)
                row["pointer"] = hx(obj)
                if obj is None:
                    row.update(valid=False, reason="pointer slot unreadable")
                    continue
                if obj == 0:
                    row.update(valid=False, reason="null pointer (no game loaded, or not this pointer)")
                    continue
                if not self.valid_object(obj) or self._quiet(obj, 8) is None:
                    row.update(valid=False, reason=f"implausible or unreadable pointer {obj:#x}")
                    continue
                vtable = self._quiet_ptr(obj)
                has_vtable = vtable is not None and self.in_image(vtable)
                strong, weak = self._root_check(role, obj)
                if has_vtable and strong:
                    rank, reason = 0, f"vtable rva {vtable - self.m.base:#x}; {strong[0]} contents at +{strong[1]:#x}"
                elif strong:
                    rank, reason = 1, f"first qword {vtable:#x} not a vtable in the image, but {strong[0]} contents at +{strong[1]:#x}"
                elif has_vtable and weak:
                    rank, reason = 2, f"vtable rva {vtable - self.m.base:#x}; {weak[0]} header plausible but empty"
                else:
                    row.update(valid=False, reason=("first qword not a vtable in the image" if not has_vtable else
                                                    "no expected array or chain validates near its hints"))
                    continue
                row.update(valid=True, reason=reason, rank=rank)
                if chosen is None or rank < chosen_rank:
                    chosen, chosen_rank = (rva, obj, row), rank
            report = {"tried": tried, "note": self.static[role].get("note")}
            if chosen:
                rva, obj, row = chosen
                self.offsets[key] = rva
                self.root_rva[role] = rva
                valid = [r for r in tried if r.get("valid")]
                report["chosen"] = hx(rva)
                report["why"] = (f"validates ({row['reason']})" +
                                 (f"; {len(valid)} candidates validate, the best-ranked first listed is used"
                                  if len(valid) > 1 else ""))
                if len({r["pointer"] for r in valid}) > 1:
                    report["ambiguous"] = True
            else:
                self.offsets[key] = None
                report["chosen"] = None
                report["why"] = "no candidate validates"
            self.roots[role] = report

    def root(self, role):
        """Object pointer of a root, re-read each time (it changes when a game is loaded)."""
        rva = self.root_rva.get(role)
        if rva is None:
            return None
        obj = self._quiet_obj(self.m.base + rva)
        return obj or None

    def roots_found(self):
        return bool(self.root_rva)

    def root_failure_message(self):
        lines = ["neither the traffic controller (base_ctrl) nor the traffic manager could be found:"]
        for role in ("controller", "traffic_manager"):
            report = self.roots.get(role, {})
            tried = "; ".join(f"{r['rva']} [{', '.join(r['sources'])}] -> {r.get('reason')}" for r in report.get("tried", []))
            lines.append(f"  {role}: tried {tried or 'no candidates'}" + (f" ({report['note']})" if report.get("note") else ""))
        lines.append("  (both pointers are null until a game is loaded; load a save and run again)")
        return "\n".join(lines)

    # -- sampling + resolution ---------------------------------------------------------
    def _field_obj(self, obj, field):
        at = self.off(field)
        return self._quiet_obj(obj + at) if at is not None else None

    def _typed_entries(self, obj, field, stride, allowed, limit):
        at = self.off(field)
        header = self._array_header(obj + at) if at is not None else None
        if not header or not header[1]:
            return []
        data, size, _ = header
        count = min(size, LIMITS["spawned"])
        raw = self._quiet(data, count * stride) or b""
        found = []
        for i in range(0, len(raw), stride):
            pointer = struct.unpack_from("<Q", raw, i)[0]
            if pointer and pointer not in found and self.typed(pointer) in allowed:
                found.append(pointer)
                if len(found) >= limit:
                    break
        return found

    def prepare(self):
        """Find the roots, sample objects of each class and resolve every searched offset."""
        if self.prepared:
            return
        self.prepared = True
        self.find_roots()
        S = LIMITS["samples"]
        manager, ctrl = self.root("traffic_manager"), self.root("controller")
        vehicles, trailers, players = [], [], []
        if manager:
            for f in ("spawned_1", "spawned_2", "traffic_objects", "manager_player_vehicles"):
                self.resolve(f, [(manager, None)])
            for f in ("spawned_1", "spawned_2"):
                vehicles += [v for v in self._typed_entries(manager, f, 16, (1,), S) if v not in vehicles]
            vehicles = vehicles[:S]
            players = self._typed_entries(manager, "manager_player_vehicles", 8, (2,), 4)
        vs = [(v, None) for v in vehicles]
        for f in ("ai_vehicle_trailer", "actor_slave", "ai_vehicle_id_name", "ai_vehicle_type_name", "ai_vehicle_tasks",
                  "active_actor_path_items", "active_actor_path_rules", "physics"):
            self.resolve(f, vs)
        for v in vehicles:
            for f in ("ai_vehicle_trailer", "actor_slave"):
                t = self._field_obj(v, f)
                if t and self.typed(t) == 3 and t not in [x for x, _ in trailers]:
                    trailers.append((t, v))
                    break
        for t, _ in list(trailers):
            s = self._field_obj(t, "actor_slave")
            if s and self.typed(s) == 3 and s not in [x for x, _ in trailers]:
                trailers.append((s, t))
        trailers = trailers[:S]
        for f in ("actor_owner", "ai_trailer_slave", "ai_trailer_physics"):
            self.resolve(f, trailers)
        physics = []
        for objects, f in ((vehicles, "physics"), ([t for t, _ in trailers], "ai_trailer_physics")):
            for o in objects:
                p = self._field_obj(o, f)
                if p and p not in physics and self._quiet(p, 8) is not None:
                    physics.append(p)
        for f in ("speed", "physics_acceleration"):
            self.resolve(f, [(p, None) for p in physics[:S]])

        actors = []
        if ctrl:
            nearby = [c["value"] for c in self.static["nearby_items"]["candidates"]]
            self.resolve("nearby_items", [(ctrl, None)], candidates=nearby)
            self.resolve("player_offset", [(ctrl, None)])
            items = []
            if self.off("nearby_items") is not None:
                header = self._array_header(ctrl + self.off("nearby_items"))
                if header and header[1]:
                    raw = self._quiet(header[0], min(header[1], LIMITS["item_samples"]) * 8) or b""
                    items = [p for p in struct.unpack(f"<{len(raw) // 8}Q", raw) if p and self.valid_object(p)]
            self.resolve("kdop_item_type", [(i, None) for i in items])
            kind_at = self.off("kdop_item_type")
            prefabs = [(i, None) for i in items if kind_at is not None and (self._quiet(i + kind_at, 1) or b"\xff")[0] == 4][:S]
            self.resolve("kdop_item_uid", prefabs)

            def segments():
                at = self.off("prefab_segment") if self.off("prefab_segment") is not None else self.hints["prefab_segment"]
                found = [self._quiet_obj(p + at) for p, _ in prefabs]
                return [(s, None) for s in dict.fromkeys(found) if s]

            self.resolve("segment_semaphores", segments())
            self.resolve("prefab_segment", prefabs)
            if self.off("segment_semaphores") is None and self.off("prefab_segment") is not None \
                    and self.off("prefab_segment") != self.hints["prefab_segment"]:
                self._forget("segment_semaphores")
                self.resolve("segment_semaphores", segments())
            if self.off("segment_semaphores") is not None:
                for s, _ in segments():
                    header = self._array_header(s + self.off("segment_semaphores"))
                    if header and header[1]:
                        raw = self._quiet(header[0], min(header[1], LIMITS["semaphores_per_prefab"]) * 16) or b""
                        for i in range(0, len(raw), 16):
                            a = struct.unpack_from("<Q", raw, i + 8)[0]
                            if a and a not in actors and self.typed(a) == 7:
                                actors.append(a)
        if manager:
            for a in self._typed_entries(manager, "traffic_objects", 8, (7,), LIMITS["item_samples"]):
                if a not in actors:
                    actors.append(a)
        actors = actors[:LIMITS["item_samples"]]
        self.resolve("semaphore_actor_rule", [(a, None) for a in actors])
        rules, gates = [], []
        for a in actors:  # lights and gates are sampled separately (each set is cut at LIMITS["samples"])
            rule = self._field_obj(a, "semaphore_actor_rule")
            if rule and self.typed(rule) == 0x2000:
                rules.append((rule, None))
            elif self.off("semaphore_actor_rule") is not None:
                gates.append((a, None))
        for f in ("light_state", "light_time_remaining"):
            self.resolve(f, rules)
        self.resolve("gate_state", gates)
        everything = vehicles + [t for t, _ in trailers] + actors + players
        self.resolve("actor_placement", [(a, None) for a in everything])
        self.resolve("actor_aabb", [(a, None) for a in vehicles + [t for t, _ in trailers]])

    def search_report(self):
        vtables = {}
        for kind, seen in sorted(self.vtables_seen.items()):
            vtables[f"{kind:#x} {type_name(kind)}"] = [
                {"vtable_rva": hx(rva), "getter_slot": slot, "hint": hx(VTABLE_HINTS.get(kind)),
                 "matches_hint": VTABLE_HINTS.get(kind) == rva} for rva, slot in sorted(seen.items())]
        return {"roots": self.roots, "checked": self.checks, "discovered": self.discovered, "not_found": self.not_found,
                "moved_with_leader": self.moved, "not_searched": NOT_SEARCHED,
                "type_getter": {"slot_hint": self.getter_slot,
                                "slots_used": {str(k): v for k, v in sorted(self.getter_slots_used.items())}},
                "vtables_seen": vtables}

    def layout_used(self):
        return {k: (hx(v) if isinstance(v, int) else (None if v is None else [hx(x) for x in v]))
                for k, v in self.offsets.items()}

    # -- semaphores ---------------------------------------------------------------------
    def semaphore_candidates(self):
        """{actor: [origin, ...]} from nearby prefabs and the traffic manager's object array."""
        candidates = {}
        stats = {"nearby_items": None, "item_type_counts": {}, "prefabs": 0, "prefabs_with_semaphores": 0}
        ctrl = self.root("controller")
        kind_at, uid_at, seg_at, sem_at = (self.off(f) for f in ("kdop_item_type", "kdop_item_uid", "prefab_segment",
                                                                  "segment_semaphores"))
        if ctrl and self.off("nearby_items") is not None:
            info, entries = self.array(ctrl + self.off("nearby_items"), 8, LIMITS["nearby_items"], "nearby kdop items")
            stats["nearby_items"] = info
            for entry in entries if kind_at is not None else []:
                item = struct.unpack("<Q", entry)[0]
                if not item:
                    continue
                if not self.valid_object(item):
                    self.error(item, "nearby kdop item", "implausible pointer")
                    continue
                head = self.read(item + kind_at, 1, "kdop item")
                if head is None:
                    continue
                kind = head[0]
                stats["item_type_counts"][str(kind)] = stats["item_type_counts"].get(str(kind), 0) + 1
                if kind > 64:
                    self.error(item, "kdop item", f"item type {kind} implausible")
                if kind != 4 or seg_at is None:
                    continue
                stats["prefabs"] += 1
                uid = self._quiet_ptr(item + uid_at) if uid_at is not None else None
                segment = self.ptr(item + seg_at, "prefab segment")
                if uid_at is not None and not uid:
                    self.error(item, "prefab item", "uid 0")
                if not segment or sem_at is None:
                    continue
                stride = LAYOUT["semaphore_instance_stride"]
                _, instances = self.array(segment + sem_at, stride, LIMITS["semaphores_per_prefab"],
                                          "segment semaphore instances")
                if instances:
                    stats["prefabs_with_semaphores"] += 1
                for raw in instances:
                    identifier, unknown, actor = struct.unpack("<IIQ", raw)
                    if not actor:
                        continue
                    if not self.valid_object(actor):
                        self.error(segment, "semaphore instance", f"implausible actor pointer {actor:#x}")
                        continue
                    candidates.setdefault(actor, []).append({"source": "prefab", "prefab": hx(item),
                        "prefab_uid": None if uid is None else f"{uid:016x}", "semaphore_id": identifier,
                        "instance_unknown": unknown})
        manager = self.root("traffic_manager")
        objects = []
        if manager and self.off("traffic_objects") is not None:
            _, entries = self.array(manager + self.off("traffic_objects"), 8, LIMITS["traffic_objects"], "traffic objects")
            objects = [struct.unpack("<Q", e)[0] for e in entries]
            for obj in objects:
                if obj and self.valid_object(obj) and self.traffic_type(obj, "traffic object") == 7:
                    candidates.setdefault(obj, []).append({"source": "traffic_objects"})
        return candidates, stats, manager, objects

    def _raw_u64(self, address, count=1):
        data = self._quiet(address, 8 * count)
        return list(struct.unpack(f"<{count}Q", data)) if data else None

    def semaphore(self, actor, origins):
        out = {"address": hx(actor), "origins": origins}
        kind = self.classify(actor, "semaphore actor", out)
        if kind is None:
            return out
        if kind != 7:
            self.error(actor, "semaphore actor", f"type {kind:#x} is not traffic_semaphore_actor")
            return out
        out["placement"] = self.placement(actor, "semaphore actor")
        out["raw_lamp_mask"] = hx(self._quiet_u32(actor + LAYOUT["semaphore_lamp_mask"]))  # (l) unverified
        if self.off("gate_state") is not None:
            out["raw_actor_state_u32"] = hx(self._quiet_u32(actor + self.off("gate_state")))  # gate state on barriers, 4 on lights
        if self.off("semaphore_actor_rule") is None:
            out["kind"] = None
            out["skipped"] = ["kind, light, gate (semaphore_actor_rule not found)"]
            return out
        rule = self.ptr(actor + self.off("semaphore_actor_rule"), "semaphore rule pointer")
        out["rule"] = hx(rule)
        rule_info = {}
        rule_type = self.classify(rule, "semaphore rule", rule_info) if rule else None
        out["rule_type"], out["rule_type_name"] = rule_type, type_name(rule_type)
        out["rule_vtable_rva"] = rule_info.get("vtable_rva")
        if rule and rule_type is not None and rule_type < 0x1000:
            self.error(rule, "semaphore rule", f"rule type {rule_type:#x} is an actor type")
        if rule_type == 0x2000:
            out["kind"] = "traffic_light"
            state = self.u32(rule + self.off("light_state"), "traffic light state") if self.off("light_state") is not None else None
            remaining = self.timer(rule, "light_time_remaining", "traffic light remaining", rule)
            name = LIGHT_STATES.get(state) if state is not None else None
            if state is not None and name is None:
                self.error(rule, "traffic light state", f"state {state:#x} outside OFF/ORANGE_TO_RED/RED/ORANGE_TO_GREEN/GREEN/SLEEP")
            out["light"] = {"state_raw": state, "state": name, "time_remaining_s": remaining}
            skipped = [f for f in ("light_state", "light_time_remaining") if self.off(f) is None]
            if skipped:
                out["skipped"] = [f + " not found" for f in skipped]
            # (l) raw words seen live on 1.62.3.3, meaning unverified.
            sleep = self._quiet(rule + LAYOUT["light_sleep_from"], 8)
            out["light_raw_unverified"] = {
                "raw_plan_us": self._raw_u64(rule + LAYOUT["light_plan"], 4),
                "raw_cycle_us": (self._raw_u64(rule + LAYOUT["light_cycle"]) or [None])[0],
                "raw_offset_us": (self._raw_u64(rule + LAYOUT["light_offset"]) or [None])[0],
                "raw_sleep_from_min": struct.unpack_from("<I", sleep, 0)[0] if sleep else None,
                "raw_sleep_to_min": struct.unpack_from("<I", sleep, 4)[0] if sleep else None}
        else:
            out["kind"] = "gate"
            if self.off("gate_state") is None:
                out["skipped"] = ["gate state (gate_state not found)"]
                state = word = None
            else:
                word = self.u32(actor + self.off("gate_state"), "gate state")
                state = None if word is None else word & 0xFF  # the game reads one byte (movzx)
            name = GATE_STATES.get(state) if state is not None else None
            if state is not None and name is None:
                self.error(actor, "gate state", f"state {state} outside 0..4 (closing/closed/opening/open/4)")
            modes = self.read(actor + self.off("gate_animation_mode"), 2, "gate modes")
            gate = {"state_raw": state, "state": name, "state_word_raw": hx(word),
                    "animation_mode": modes[0] if modes else None, "coll_mode": modes[1] if modes else None}
            if modes and modes[0] > 8:
                self.error(actor, "gate animation mode", f"mode {modes[0]} implausible")
            for key in ("time_to_open", "open_time_remaining", "time_to_close", "close_time_remaining",
                        "animation_time_elapsed"):
                gate[key] = self.timer(actor, "gate_" + key, "gate " + key, actor)
            # ETS2LA reports open_time_remaining for animation mode 2, else animation_time_elapsed.
            gate["reported_time"] = gate["open_time_remaining"] if gate["animation_mode"] == 2 else gate["animation_time_elapsed"]
            out["gate"] = gate
        return out

    # -- player ------------------------------------------------------------------------
    def player_position(self, manager, semaphores):
        """Player truck: the manager's player vehicle (type 2) placement, else the core's ego chain,
        else the centroid of the semaphore actors on nearby prefabs. Both measured sources are
        reported when available."""
        out = {"source": None, "world_xyz": None, "traffic_object": None, "physics_chain": None}
        if manager and self.off("manager_player_vehicles") is not None:
            _, entries = self.array(manager + self.off("manager_player_vehicles"), 8, LIMITS["player_vehicles"],
                                    "player vehicle array")
            for entry in entries:
                vehicle = struct.unpack("<Q", entry)[0]
                if vehicle and self.valid_object(vehicle):
                    kind = self.traffic_type(vehicle, "player vehicle")
                    if kind != 2:
                        self.error(vehicle, "player vehicle", f"type {kind} is not traffic_player_vehicle")
                        continue
                    p = self.placement(vehicle, "player vehicle")
                    if p and all(isinstance(v, (int, float)) for v in p["world_xyz"]):
                        out["traffic_object"] = dict(p, address=hx(vehicle))
                    break
        ctrl = self.root("controller")
        if ctrl and self.off("player_offset") is not None:
            actor = self._quiet_obj(ctrl + self.off("player_offset"))
            if actor:
                pose, reason = self.ego_physics(actor)
                out["physics_chain"] = dict(pose, actor=hx(actor)) if pose else {"error": reason, "actor": hx(actor)}
                if not pose:
                    self.error(actor, "player physics chain", reason)
        for key in ("traffic_object", "physics_chain"):
            source = out[key]
            if source and source.get("world_xyz") and all(isinstance(v, (int, float)) for v in source["world_xyz"]):
                out["source"], out["world_xyz"] = key, source["world_xyz"]
                break
        a, b = out["traffic_object"], out["physics_chain"]
        if a and b and b.get("world_xyz") and all(isinstance(v, (int, float)) for v in b["world_xyz"]):
            out["sources_disagree_m"] = round(math.dist(a["world_xyz"], b["world_xyz"]), 2)
        if out["world_xyz"] is None:
            points = [s["placement"]["world_xyz"] for s in semaphores
                      if s.get("placement") and any(o["source"] == "prefab" for o in s["origins"])
                      and all(isinstance(v, (int, float)) for v in s["placement"]["world_xyz"])]
            if points:
                out["source"] = "centroid_of_nearby_prefab_semaphores (approximate)"
                out["world_xyz"] = [round(sum(p[i] for p in points) / len(points), 3) for i in range(3)]
        return out

    # -- vehicles -----------------------------------------------------------------------
    def physics(self, physics, what, owner):
        if not physics:
            return {}
        out = {}
        if self.off("speed") is not None:
            speed = self.f32(physics + self.off("speed"), what + " speed")
            if speed is not None:
                out["speed_mps"] = num(speed)
                if not math.isfinite(speed) or abs(speed) > 80:
                    self.error(owner, what + " speed", f"implausible speed {speed!r}")
        if self.off("physics_acceleration") is not None:
            a = self.f32(physics + self.off("physics_acceleration"), what + " acceleration")
            if a is not None:
                out["acceleration_mps2"] = num(a)
                if not math.isfinite(a) or abs(a) > 30:
                    self.error(owner, what + " acceleration", f"implausible acceleration {a!r}")
        return out

    def _opt_ptr(self, obj, field, what):
        at = self.off(field)
        return None if at is None else self.ptr(obj + at, what)

    def trailer_chain(self, vehicle):
        first = self._opt_ptr(vehicle, "actor_slave", "vehicle slave")
        declared = self._opt_ptr(vehicle, "ai_vehicle_trailer", "vehicle trailer pointer")
        if first is not None and declared is not None and first != declared:
            self.error(vehicle, "trailer cross-check", f"actor slave {first:#x} != ai_vehicle trailer {declared:#x}")
        if first is None:
            first = declared
        chain, previous, current, seen = [], vehicle, first, {vehicle}
        while current and len(chain) < LIMITS["trailers"]:
            if current in seen:
                self.error(current, "trailer chain", "loop")
                break
            seen.add(current)
            entry = {"address": hx(current)}
            kind = self.classify(current, "trailer", entry)
            if kind != 3:
                self.error(current, "trailer", f"type {kind} is not traffic_ai_trailer")
                chain.append(entry)
                break
            entry["placement"] = self.placement(current, "trailer")
            entry["aabb"] = self.aabb(current, "trailer")
            owner = self._opt_ptr(current, "actor_owner", "trailer owner")
            entry["owner"] = hx(owner)
            if owner is not None and owner != previous:
                self.error(current, "trailer owner cross-check", f"owner {owner:#x} != towing actor {previous:#x}")
            physics = self._opt_ptr(current, "ai_trailer_physics", "trailer physics")
            entry["physics"] = hx(physics)
            entry.update(self.physics(physics, "trailer physics", current) if physics else {})
            slave = self._opt_ptr(current, "actor_slave", "trailer slave")
            slave_trailer = self._opt_ptr(current, "ai_trailer_slave", "trailer slave_trailer")
            if slave is not None and slave_trailer is not None and slave != slave_trailer:
                self.error(current, "trailer slave cross-check", f"actor slave {slave:#x} != slave_trailer {slave_trailer:#x}")
            chain.append(entry)
            previous, current = current, (slave if slave is not None else slave_trailer)
        if current and len(chain) >= LIMITS["trailers"]:
            self.error(vehicle, "trailer chain", f"longer than {LIMITS['trailers']} (cut)")
        return chain

    def vehicle(self, address, lists):
        out = {"address": hx(address), "lists": lists}
        kind = self.classify(address, "AI vehicle", out)
        if kind != 1:
            if kind is not None:
                self.error(address, "AI vehicle", f"type {kind:#x} is not traffic_ai_vehicle")
            return out
        out["placement"] = self.placement(address, "AI vehicle")
        out["aabb"] = self.aabb(address, "AI vehicle")
        physics = self._opt_ptr(address, "physics", "AI vehicle physics")
        out["physics"] = hx(physics)
        out.update(self.physics(physics, "AI vehicle physics", address) if physics else {})
        for key, field in (("vehicle_id_name", "ai_vehicle_id_name"), ("vehicle_type_name", "ai_vehicle_type_name")):
            out[key] = self.string(address + self.off(field), key) if self.off(field) is not None else None
        out["traffic_navigation"] = hx(self._opt_ptr(address, "ai_vehicle_navigation", "traffic_navigation"))
        out["trailers"] = self.trailer_chain(address)
        tasks = None
        if self.off("ai_vehicle_tasks") is not None:
            tasks, _ = self.array(address + self.off("ai_vehicle_tasks"), 8, 0, "ai_tasks")
        out["ai_tasks_size"] = tasks["size"] if tasks else None
        for key, field in (("path_items", "active_actor_path_items"), ("path_rules", "active_actor_path_rules")):
            header = self.list_size(address + self.off(field), key) if self.off(field) is not None else None
            out[key + "_size"] = header["size"] if header else None
        skipped = [f for f in ("physics", "speed", "ai_vehicle_id_name", "ai_vehicle_type_name", "ai_vehicle_trailer",
                               "ai_vehicle_tasks", "active_actor_path_items", "active_actor_path_rules",
                               "actor_placement", "actor_aabb") if self.off(f) is None]
        if skipped:
            out["skipped"] = [f + " not found" for f in skipped]
        return out

    def vehicles(self, manager):
        found = {}
        for name in ("spawned_1", "spawned_2"):
            if self.off(name) is None:
                continue
            _, entries = self.array(manager + self.off(name), 16, LIMITS["spawned"], name + " array")
            for raw in entries:
                vehicle = struct.unpack_from("<Q", raw)[0]
                if not vehicle:
                    continue
                if not self.valid_object(vehicle):
                    self.error(vehicle, name + " entry", "implausible pointer")
                    continue
                found.setdefault(vehicle, []).append(name)
        return [self.vehicle(v, lists) for v, lists in found.items()]

    # -- rule kinds -----------------------------------------------------------------------
    def rule_types(self, objects, vehicles):
        histogram = {"traffic_objects": {}, "path_rules": {}, "path_rules_resolved_via": {},
                     "path_rules_unclassified": 0, "vehicles_sampled": 0}

        def count(table, kind):
            key = f"{kind:#x} {type_name(kind)}"
            table[key] = table.get(key, 0) + 1

        for obj in objects:
            if obj and self.valid_object(obj):
                kind = self.traffic_type(obj, "traffic object")
                if kind is not None:
                    count(histogram["traffic_objects"], kind)
        if self.off("active_actor_path_rules") is None:
            return histogram
        for vehicle in vehicles[:LIMITS["path_rule_vehicles"]]:
            if vehicle.get("traffic_type") != 1:
                continue
            histogram["vehicles_sampled"] += 1
            address = int(vehicle["address"], 16)
            for item in self.list_items(address + self.off("active_actor_path_rules"), LIMITS["list_walk"], "path_rules"):
                _, kind, via = self.rule_target(item)
                if kind is None:
                    histogram["path_rules_unclassified"] += 1
                    continue
                count(histogram["path_rules"], kind)
                histogram["path_rules_resolved_via"][via] = histogram["path_rules_resolved_via"].get(via, 0) + 1
        if histogram["path_rules_unclassified"]:
            self.error(None, "path_rules", f"{histogram['path_rules_unclassified']} list items not classified "
                       "(path_rule_t layout unknown; see path_rule_object_candidates)")
        return histogram

    def rule_target(self, item):
        """(object, traffic type, via) of one path_rules list item: the item itself when it is a
        traffic object, else the first member at path_rule_object_candidates that is one;
        (None, None, None) when nothing classifies."""
        if self.valid_object(item):
            for offset in LAYOUT["path_rule_object_candidates"]:
                target = item if offset == 0 else self._quiet_ptr(item + offset)
                if target and self.valid_object(target):
                    kind = self.traffic_type(target, "path rule", report=False)
                    if kind is not None:
                        return target, kind, f"+{offset:#x}"
        return None, None, None

    # -- path items and path rules (--paths) ------------------------------------------------
    def _half(self, raw):
        """One 4-byte half of a scalar word: float when plausible, small integer, else hex."""
        f = struct.unpack("<f", raw)[0]
        i = struct.unpack("<i", raw)[0]
        if plausible_float(f, 1e7, 1e-3):
            return {"f32": num(f)}
        if -0x10000 <= i <= 0x10000:
            return {"int": i}
        return {"hex": hx(struct.unpack("<I", raw)[0])}

    def describe_word(self, offset, raw, nearby=frozenset()):
        """Classification of one 8-byte word: zero; pointer into the image (RVA); pointer to a
        readable heap object (its vtable RVA, traffic type, and kdop map item fields when it looks
        like one: item type byte and uid, "nearby" when the controller's nearby item array holds
        it); else two 4-byte halves (float / small integer / hex) and a plausible double."""
        value = struct.unpack("<Q", raw)[0]
        word = {"off": hx(offset), "u64": f"{value:#018x}"}
        if value == 0:
            word["kind"] = "zero"
            return word
        if self.in_image(value):
            word["kind"], word["rva"] = "image", hx(value - self.m.base)
            return word
        if USER_MIN <= value < USER_MAX and value % 4 == 0 and self._quiet(value, 8) is not None:
            word["kind"] = "heap" if value % 8 == 0 else "heap_unaligned"
            vtable = self._quiet_ptr(value)
            if vtable is not None and self.in_image(vtable):
                word["vtable_rva"] = hx(vtable - self.m.base)
                kind = self.typed(value)
                if kind is not None:
                    word["traffic_type"] = f"{kind:#x} {type_name(kind)}"
                kind_at, uid_at = self.off("kdop_item_type"), self.off("kdop_item_uid")
                item_type = self._quiet(value + kind_at, 1) if kind_at is not None else None
                uid = self._quiet_ptr(value + uid_at) if uid_at is not None else None
                if item_type is not None and 0 < item_type[0] < 64 and uid:
                    word["kdop_like"] = {"item_type": item_type[0], "item_type_name": KDOP_ITEM_TYPES.get(item_type[0]),
                                         "uid": f"{uid:016x}", "nearby": value in nearby}
            if value in nearby:
                word["nearby_kdop_item"] = True
            return word
        word["kind"] = "scalar"
        word["lo"], word["hi"] = self._half(raw[:4]), self._half(raw[4:])
        d = struct.unpack("<d", raw)[0]
        if plausible_float(d, 1e9, 1e-3):
            word["f64"] = num(d)
        return word

    def describe_block(self, address, size, what, nearby=frozenset()):
        """First size bytes of an object as hex plus describe_word for every 8-byte word."""
        out = {"address": hx(address)}
        if not address or not self.valid_object(address):
            out["error"] = "not a valid object address"
            return out
        raw = self._quiet(address, size)
        if raw is None:
            raw = self._quiet(address, 0x20)  # a short object: keep what reads
            if raw is None:
                out["error"] = f"{what}: {size:#x} bytes unreadable"
                return out
            out["note"] = f"only {len(raw):#x} of {size:#x} bytes readable"
        out["hex"] = raw.hex()
        out["words"] = [self.describe_word(i, raw[i:i + 8], nearby) for i in range(0, len(raw) - 7, 8)]
        return out

    def nearby_item_set(self):
        """Addresses in the controller's nearby kdop item array (quiet; empty when unknown)."""
        ctrl, at = self.root("controller"), self.off("nearby_items")
        header = self._array_header(ctrl + at) if ctrl and at is not None else None
        if not header or not header[1]:
            return frozenset()
        raw = self._quiet(header[0], min(header[1], LIMITS["nearby_items"]) * 8) or b""
        return frozenset(p for p in struct.unpack(f"<{len(raw) // 8}Q", raw) if p)

    def lists_plausible(self, obj):
        """{path_items: bool, path_rules: bool}: a list_dyn header at the AI vehicle offsets."""
        out = {}
        for key, field in (("path_items", "active_actor_path_items"), ("path_rules", "active_actor_path_rules")):
            at = self.off(field)
            out[key] = at is not None and self._list_header(obj + at) is not None
        return out

    def _list_of(self, obj, field, key):
        at = self.off(field)
        if at is None:
            return None, None, None, []
        head = self._quiet(obj + at, 0x40)
        header = self.list_size(obj + at, key)
        return at, head, header, (self.list_items(obj + at, LIMITS["paths_list"], key) if header else [])

    def _annotate(self, word, value, ctx):
        """Marks a described word that points at one of this vehicle's path items or rules, or at a
        dumped vehicle (ctx: {"items": {addr: index}, "rules": {addr: index}, "actors": {addr: name}})."""
        if value in ctx.get("items", {}):
            word["path_item_index"] = ctx["items"][value]
        if value in ctx.get("rules", {}):
            word["rule_index"] = ctx["rules"][value]
        else:
            for rule, index in ctx.get("rules", {}).items():
                if rule < value < rule + 0x80:
                    word["into_rule"] = {"index": index, "offset": hx(value - rule)}
                    break
        if value in ctx.get("actors", {}):
            word["actor"] = ctx["actors"][value]
        return word

    def array_elements(self, address, nearby, ctx):
        """array_dyn at address (first qword not checked): header plus the first path_array_elements
        elements read as 8-byte words and classified. Bytes up to twice that are read when readable,
        so a 16-byte element stride shows too ("words_beyond_size")."""
        head = self._quiet(address, 32)
        out = {"address": hx(address), "header_hex": head.hex() if head else None}
        header = self._array_header(address)
        if header is None:
            out["error"] = "no plausible array_dyn header"
            return out
        data, size, capacity = header
        out.update(data=hx(data), size=size, capacity=capacity)
        count = min(size, LIMITS["path_array_elements"])
        if not count:
            return out
        raw = self._quiet(data, count * 16) or self._quiet(data, count * 8)
        if raw is None:
            out["error"] = "elements unreadable"
            return out
        words = []
        for i in range(0, len(raw) - 7, 8):
            value = struct.unpack_from("<Q", raw, i)[0]
            words.append(self._annotate(self.describe_word(i, raw[i:i + 8], nearby), value, ctx))
        out["elements"] = words[:count]
        if len(words) > count:
            out["words_beyond_size"] = words[count:]
        if size > count:
            out["note"] = f"first {count} of {size}"
        return out

    def _node_at(self, pointer):
        """{address, uid, xyz} when pointer leads to a plausible node_item_t (int3 position / 256 in the
        map, a nonzero uid at +0x30, null or heap kdop item pointers at +0x20 / +0x28), else None."""
        if not (USER_MIN <= pointer < USER_MAX) or pointer % 8:
            return None
        raw = self._quiet(pointer, 0x38)
        if raw is None:
            return None
        x, y, z = (v / 256 for v in struct.unpack_from("<3i", raw, 0))
        uid = struct.unpack_from("<Q", raw, LAYOUT["node_uid"])[0]
        back, forward = struct.unpack_from("<2Q", raw, LAYOUT["node_back_item"])
        if not uid or abs(x) >= 500_000 or abs(z) >= 500_000 or abs(y) >= 5_000 or (x == 0 and z == 0):
            return None
        if any(p and not (USER_MIN <= p < USER_MAX and p % 8 == 0) for p in (back, forward)) or not (back or forward):
            return None
        return {"address": hx(pointer), "uid": f"{uid:016x}", "xyz": [round(x, 2), round(y, 2), round(z, 2)]}

    def node_like(self, raw):
        """Words of raw that lead to node_item_t objects: a direct pointer, or an array {data, size,
        capacity} starting at the word whose elements are node pointers (with array_index)."""
        found = []
        for k in range(0, len(raw) - 7, 8):
            value = struct.unpack_from("<Q", raw, k)[0]
            node = self._node_at(value)
            if node:
                found.append(dict(node, off=hx(k)))
            elif k + 24 <= len(raw):
                data, size, capacity = struct.unpack_from("<3Q", raw, k)
                if 0 < size <= 16 and size <= capacity <= 1024 and USER_MIN <= data < USER_MAX and data % 8 == 0:
                    pointers = self._quiet(data, size * 8)
                    for i in range(size if pointers else 0):
                        node = self._node_at(struct.unpack_from("<Q", pointers, 8 * i)[0])
                        if node:
                            found.append(dict(node, off=hx(k), array_index=i))
            if len(found) >= LIMITS["node_like"]:
                break
        return found

    def traffic_item_decoded(self, raw, kind):
        """uid +0x250, the map items of the array at +0x258 (type byte, uid, first map_item_bytes and
        their node-like words) and the traffic segments of the array at +0x60 (docs/34 AI intent)."""
        out = {}
        at = LAYOUT["traffic_item_uid"]
        if len(raw) >= at + 0x28:
            uid, vtable, data, size, capacity = struct.unpack_from("<5Q", raw, at)
            stride = LAYOUT["prefab_map_item_stride"] if kind == 0x200000 else LAYOUT["road_map_item_stride"]
            out["uid"] = f"{uid:016x}"
            out["map_items_header"] = {"vtable_rva": hx(vtable - self.m.base) if self.in_image(vtable) else hx(vtable),
                                       "data": hx(data), "size": size, "capacity": capacity, "stride": hx(stride)}
            items = []
            if 0 < size <= 64 and size <= capacity and USER_MIN <= data < USER_MAX:
                entries = self._quiet(data, min(size, LIMITS["traffic_map_items"]) * stride) or b""
                for i in range(len(entries) // stride):
                    entry = entries[i * stride:(i + 1) * stride]
                    item = struct.unpack_from("<Q", entry, 0)[0]
                    one = {"index": i, "entry_hex": entry.hex(), "address": hx(item)}
                    body = self._quiet(item, LIMITS["map_item_bytes"]) if USER_MIN <= item < USER_MAX else None
                    if body is None and USER_MIN <= item < USER_MAX:
                        body = self._quiet(item, 0x50)
                    if body is not None:
                        vt = struct.unpack_from("<Q", body, 0)[0]
                        item_uid = struct.unpack_from("<Q", body, LAYOUT["kdop_item_uid"])[0]
                        one.update(vtable_rva=hx(vt - self.m.base) if self.in_image(vt) else None,
                                   item_type=body[LAYOUT["kdop_item_type"]], item_type_name=KDOP_ITEM_TYPES.get(body[LAYOUT["kdop_item_type"]]),
                                   uid=f"{item_uid:016x}", hex=body.hex(), node_like=self.node_like(body))
                    items.append(one)
            out["map_items"] = items
        at = LAYOUT["traffic_item_segments"]
        if len(raw) >= at + 0x20:
            vtable, data, size, capacity = struct.unpack_from("<4Q", raw, at)
            segments = {"data": hx(data), "size": size, "capacity": capacity, "elements": []}
            if 0 < size <= 64 and size <= capacity and USER_MIN <= data < USER_MAX:
                pointers = self._quiet(data, min(size, LIMITS["segment_elements"]) * 8) or b""
                for i in range(len(pointers) // 8):
                    pointer = struct.unpack_from("<Q", pointers, 8 * i)[0]
                    body = self._quiet(pointer, LIMITS["segment_bytes"]) if USER_MIN <= pointer < USER_MAX else None
                    segments["elements"].append({"index": i, "address": hx(pointer), "hex": body.hex() if body else None,
                                                 "node_like": self.node_like(body) if body else []})
            out["segments"] = segments
        return out

    def traffic_item_dump(self, address, nearby, table):
        """The traffic item behind a path item's +0x78, dumped once per document into table: first
        traffic_item_bytes classified, the bytes through traffic_item_full_bytes ("full_hex"), the
        decoded uid, map items and traffic segments ("decoded"), and "map_item": the first word that
        leads to an object with a plausible kdop item type byte and uid (or the object itself)."""
        key = hx(address)
        if key in table or len(table) >= LIMITS["traffic_items"]:
            return key if key in table else None
        block = self.describe_block(address, LIMITS["traffic_item_bytes"], "traffic item", nearby)
        full = self._quiet(address, LIMITS["traffic_item_full_bytes"]) or self._quiet(address, 0x2B0)
        if full is not None:
            block["full_hex"] = full.hex()
            block["decoded"] = self.traffic_item_decoded(full, self.typed(address))
        kind = self.typed(address)
        block["traffic_type"] = f"{kind:#x} {type_name(kind)}" if kind is not None else None
        kind_at, uid_at = self.off("kdop_item_type"), self.off("kdop_item_uid")
        own_type = self._quiet(address + kind_at, 1) if kind_at is not None else None
        own_uid = self._quiet_ptr(address + uid_at) if uid_at is not None else None
        if own_type is not None and 0 < own_type[0] < 64 and own_uid:
            block["self_kdop_like"] = {"item_type": own_type[0], "uid": f"{own_uid:016x}"}
        for word in block.get("words", []):
            if "kdop_like" in word:
                block["map_item"] = dict(word["kdop_like"], off=word["off"], address=word["u64"])
                break
        table[key] = block
        return key

    def rule_alone(self, target, kind, nearby, ctx, targets):
        """The rule object cut at its end: the first 8-aligned offset >= 0x18 where a typed traffic
        object starts (the neighbour in the same pool; the second vtable at +0x10 is skipped), else
        the size seen on 1.62.3.3 for that type, else the whole scanned range. Words that point to
        the vehicle's path items or rules are marked; other heap pointers are dumped once per
        document into targets."""
        raw = self._quiet(target, LIMITS["rule_scan_bytes"])
        if raw is None:
            raw = self._quiet(target, LIMITS["path_rule_bytes"]) or self._quiet(target, 0x40)
        if raw is None:
            return {"error": "unreadable"}
        out = {}
        end, how = None, None
        for k in range(0x18, len(raw) - 7, 8):
            value = struct.unpack_from("<Q", raw, k)[0]
            if self.in_image(value):
                neighbour = self.typed(target + k)
                if neighbour is not None:
                    end, how = k, f"typed object at +{k:#x} ({neighbour:#x} {type_name(neighbour)}, vtable rva {value - self.m.base:#x})"
                    break
        hint = LAYOUT["path_rule_sizes"].get(kind)
        if end is not None and hint and hint < end:  # pools are dense; a later neighbour means other objects between
            end, how = hint, f"size seen on 1.62.3.3 (next {how})"
        if end is None:
            end, how = (hint, "size seen on 1.62.3.3 (no typed neighbour in the scanned bytes)") if hint and hint <= len(raw) \
                else (len(raw), "no typed neighbour; whole scanned range")
        out.update(size=hx(end), how=how, size_hint=hx(hint), hex=raw[:end].hex())
        refs = []
        for k in range(0, end - 7, 8):
            value = struct.unpack_from("<Q", raw, k)[0]
            if not value or self.in_image(value) or not (USER_MIN <= value < USER_MAX) or value % 8:
                continue
            word = self._annotate({"off": hx(k), "u64": f"{value:#018x}"}, value, ctx)
            if value == target or value in ctx.get("actors", {}):
                pass
            elif not any(x in word for x in ("path_item_index", "rule_index", "into_rule")):
                key = hx(value)
                if key not in targets and len(targets) < LIMITS["rule_targets"]:
                    targets[key] = self.describe_block(value, LIMITS["rule_target_bytes"], "rule target", nearby)
                    targets[key]["traffic_type"] = (lambda t: f"{t:#x} {type_name(t)}" if t is not None else None)(self.typed(value))
                word["target"] = key if key in targets else "not dumped (limit)"
            refs.append(word)
        out["pointers"] = refs
        return out

    def path_dump(self, obj, nearby, which=("path_items", "path_rules"), tables=None, actors=None):
        """Path items and path rules of one object. tables: document-level dicts ("traffic_items",
        "rule_targets") the per-item / per-rule additions are written into once; actors:
        {address: name} of the dumped vehicles (array elements and rule pointers are marked)."""
        tables = tables if tables is not None else {"traffic_items": {}, "rule_targets": {}}
        out = {}
        lists = {key: self._list_of(obj, field, key)
                 for key, field in (("path_items", "active_actor_path_items"), ("path_rules", "active_actor_path_rules"))
                 if key in which}
        rule_targets = {}
        for i, item in enumerate(lists.get("path_rules", (None, None, None, []))[3]):
            target = self.rule_target(item)[0]
            rule_targets[target or item] = i
        ctx = {"items": {a: i for i, a in enumerate(lists.get("path_items", (None, None, None, []))[3])},
               "rules": rule_targets, "actors": actors or {}}
        for key, field in (("path_items", "active_actor_path_items"), ("path_rules", "active_actor_path_rules")):
            if key not in which:
                continue
            at, head, header, items = lists[key]
            if at is None:
                out[key] = {"skipped": field + " not found"}
                continue
            entry = {"offset": hx(at), "header_hex": head.hex() if head else None,
                     "size": header["size"] if header else None, "walked": len(items)}
            if header and header["size"] > len(items):
                entry["note"] = f"walked {len(items)} of {header['size']} (limit {LIMITS['paths_list']} or list end)"
            entries = []
            for i, item in enumerate(items):
                if key == "path_items":
                    e = dict(index=i, **self.describe_block(item, LIMITS["path_item_bytes"], "path item", nearby))
                    e.update(self.path_item_extra(item, nearby, ctx, tables))
                    entries.append(e)
                    continue
                target, kind, via = self.rule_target(item)
                rule = {"index": i, "item": hx(item), "via": via, "rule_type": hx(kind), "rule_type_name": type_name(kind)}
                if target:
                    rule["object"] = self.describe_block(target, LIMITS["path_rule_bytes"], "path rule", nearby)
                    rule["alone"] = self.rule_alone(target, kind, nearby, ctx, tables["rule_targets"])
                if via != "+0x0":
                    rule["holder"] = self.describe_block(item, LIMITS["rule_holder_bytes"], "path rule holder", nearby)
                entries.append(rule)
            entry["entries"] = entries
            out[key] = entry
        return out

    def path_item_extra(self, item, nearby, ctx, tables):
        """--paths additions per path item: length, bytes [path_item_bytes, +tail), both arrays with
        their elements, and the traffic item behind +0x78 (dumped once per document)."""
        out = {}
        start, size = LIMITS["path_item_bytes"], LIMITS["path_item_tail_bytes"]
        tail = self._quiet(item + start, size)
        if tail is not None:
            out["tail"] = {"from": hx(start), "hex": tail.hex(),
                           "words": [self._annotate(self.describe_word(start + i, tail[i:i + 8], nearby),
                                                    struct.unpack_from("<Q", tail, i)[0], ctx) for i in range(0, size - 7, 8)]}
        length = self._quiet_f32(item + LAYOUT["path_item_length"])
        out["length_m"] = num(length) if length is not None else None
        head = self._quiet(item, LIMITS["path_item_bytes"])
        if head is not None:
            out["decoded"] = decode_path_item(head + (tail or b"")[:0x10], self.typed(item))
        out["arrays"] = {hx(at): self.array_elements(item + at, nearby, ctx) for at in LAYOUT["path_item_arrays"]}
        owner = self._quiet_obj(item + LAYOUT["path_item_traffic_item"])
        out["traffic_item"] = self.traffic_item_dump(owner, nearby, tables["traffic_items"]) if owner else None
        return out

    def player_objects(self, manager):
        """[(role, address)]: the manager's player traffic objects (type 2) and the core's ego actor."""
        found = []
        if manager:
            for p in self._typed_entries(manager, "manager_player_vehicles", 8, (2,), LIMITS["player_vehicles"]):
                found.append(("player_traffic_object", p))
        ctrl = self.root("controller")
        if ctrl and self.off("player_offset") is not None:
            actor = self._quiet_obj(ctrl + self.off("player_offset"))
            if actor:
                found.append(("player_actor", actor))
        return found

    def path_targets(self, count):
        """(player position, the nearest `count` AI vehicles as vehicle() dicts, player objects)."""
        self.prepare()
        manager = self.root("traffic_manager")
        player = self.player_position(manager, [])
        vehicles = self.vehicles(manager) if manager else []
        for v in vehicles:
            v["distance_m"] = distance(v.get("placement"), player)
        ai = sorted((v for v in vehicles if v.get("traffic_type") == 1), key=by_distance)[:count]
        return player, ai, self.player_objects(manager)

    def paths(self, count=LIMITS["paths_vehicles"]):
        """--paths document: every path item's and path rule's bytes with a per-word classification,
        for the nearest AI vehicles and for player objects with plausible lists."""
        player, ai, players = self.path_targets(count)
        nearby = self.nearby_item_set()
        keys = ("address", "traffic_type_name", "vtable_rva", "vehicle_id_name", "vehicle_type_name", "distance_m",
                "placement", "physics", "speed_mps", "acceleration_mps2", "path_items_size", "path_rules_size")
        tables = {"traffic_items": {}, "rule_targets": {}}
        actors = {int(v["address"], 16): v.get("vehicle_id_name") or v["address"] for v in ai}
        actors.update({obj: role for role, obj in players})
        for v in ai:  # trailers are actors too (a lane's +0x18 array may hold them)
            for t in v.get("trailers") or []:
                if t.get("address"):
                    actors[int(t["address"], 16)] = f"trailer of {v.get('vehicle_id_name')}"
        vehicles = [dict({k: v.get(k) for k in keys}, **self.path_dump(int(v["address"], 16), nearby, tables=tables, actors=actors))
                    for v in ai]
        for v in vehicles:
            raw = self._quiet(int(v["address"], 16), LIMITS["vehicle_object_bytes"])
            v["object_hex"] = raw.hex() if raw is not None else None  # the progress offset search (ai_intent_analysis.py)
            if raw is not None:
                entries = (v.get("path_items") or {}).get("entries", [])
                v["ai_candidates"] = ai_candidates(raw, (int(e["address"], 16) for e in entries), actors)
            v["intent"] = intent_summary(v, tables["traffic_items"])
        own = []
        for role, obj in players:
            plausible = self.lists_plausible(obj)
            entry = {"role": role, "address": hx(obj), "lists_plausible": plausible}
            if role == "player_traffic_object":
                entry["placement"] = self.placement(obj, "player vehicle")
            dumped = [k for k, ok in plausible.items() if ok]
            if dumped:
                entry.update(self.path_dump(obj, nearby, dumped, tables=tables, actors=actors))
            missing = [k for k, ok in plausible.items() if not ok]
            if missing:
                entry["note"] = f"no plausible list_dyn header for {', '.join(missing)} at the AI vehicle offsets"
            own.append(entry)
        return {"player": player, "nearby_items": len(nearby), "vehicles": vehicles, "player_objects": own,
                "traffic_items": tables["traffic_items"], "rule_targets": tables["rule_targets"],
                "bytes": {"path_item": hx(LIMITS["path_item_bytes"]), "path_item_tail": hx(LIMITS["path_item_tail_bytes"]),
                          "path_rule": hx(LIMITS["path_rule_bytes"]), "rule_scan": hx(LIMITS["rule_scan_bytes"]),
                          "rule_holder": hx(LIMITS["rule_holder_bytes"]), "traffic_item": hx(LIMITS["traffic_item_bytes"]),
                          "rule_target": hx(LIMITS["rule_target_bytes"]), "array_elements": LIMITS["path_array_elements"]},
                "search": self.search_report(), "layout_used": self.layout_used(),
                "errors": self.errors, "errors_dropped": self.dropped_errors}

    # -- raw watch (--watch-raw) --------------------------------------------------------------
    def present_objects(self):
        """Addresses still in the spawned arrays, the player array and the ego actor slot (quiet)."""
        found = set()
        manager = self.root("traffic_manager")
        for name, stride in (("spawned_1", 16), ("spawned_2", 16), ("manager_player_vehicles", 8)):
            at = self.off(name)
            header = self._array_header(manager + at) if manager and at is not None else None
            if header and header[1]:
                raw = self._quiet(header[0], min(header[1], LIMITS["spawned"]) * stride) or b""
                found.update(struct.unpack_from("<Q", raw, i)[0] for i in range(0, len(raw), stride))
        ctrl = self.root("controller")
        if ctrl and self.off("player_offset") is not None:
            actor = self._quiet_obj(ctrl + self.off("player_offset"))
            if actor:
                found.add(actor)
        found.discard(0)
        return found

    def raw_vehicle(self, address, known_items=frozenset(), physics=True):
        """One raw sample of a vehicle: object bytes [0, raw_object_bytes), pose, speed and
        acceleration, the path item addresses (with the first path_item_bytes of items not in
        known_items), and the path rules as (object address, type, first path_rule_bytes)."""
        out = {"obj": self._quiet(address, LIMITS["raw_object_bytes"]), "pose": None, "speed": None, "accel": None}
        if out["obj"] is None:
            out["obj_error"] = f"{LIMITS['raw_object_bytes']:#x} bytes unreadable"
        at = self.off("actor_placement")
        raw = self._quiet(address + at, 0x20) if at is not None else None
        if raw is not None:
            p = decode_placement(raw, 0)
            if all(math.isfinite(v) for v in p["world_xyz"] + p["quaternion_wxyz"]):
                out["pose"] = {"xyz": [round(v, 4) for v in p["world_xyz"]],
                               "q": [round(v, 6) for v in p["quaternion_wxyz"]]}
        if physics:
            phys = self._field_obj(address, "physics")
            if phys:
                for key, field in (("speed", "speed"), ("accel", "physics_acceleration")):
                    if self.off(field) is not None:
                        value = self._quiet_f32(phys + self.off(field))
                        out[key] = value if value is not None and math.isfinite(value) else None
        items, rules = [], []
        if self.off("active_actor_path_items") is not None:
            items = self.list_items(address + self.off("active_actor_path_items"), LIMITS["paths_list"], "path_items")
        out["items"] = items
        out["item_bytes"] = {i: self._quiet(i, LIMITS["path_item_bytes"]) for i in items if i not in known_items}
        if self.off("active_actor_path_rules") is not None:
            for item in self.list_items(address + self.off("active_actor_path_rules"), LIMITS["paths_list"], "path_rules"):
                target, kind, _ = self.rule_target(item)
                rules.append((target or item, kind, self._quiet(target or item, LIMITS["path_rule_bytes"])))
        out["rules"] = rules
        return out

    # -- documents ------------------------------------------------------------------------
    def semaphores(self):
        self.prepare()
        candidates, stats, manager, objects = self.semaphore_candidates()
        result = [self.semaphore(a, o) for a, o in candidates.items()]
        player = self.player_position(manager, result)
        for s in result:
            s["distance_m"] = distance(s.get("placement"), player)
        result.sort(key=by_distance)
        return result, stats, manager, objects, player

    def dump(self):
        semaphores, stats, manager, objects, player = self.semaphores()
        vehicles = self.vehicles(manager) if manager else []
        for v in vehicles:
            v["distance_m"] = distance(v.get("placement"), player)
        vehicles.sort(key=by_distance)
        rules = self.rule_types(objects, vehicles)
        return {"player": player, "nearby": stats, "semaphores": semaphores, "vehicles": vehicles,
                "rule_types": rules, "search": self.search_report(), "layout_used": self.layout_used(),
                "errors": self.errors, "errors_dropped": self.dropped_errors}


def ai_candidates(raw, items, actors):
    """Static candidates in --paths or --watch-raw. The path and vehicle can change between reads."""
    item, distance = struct.unpack_from("<Qf", raw, LAYOUT["ai_current_item"])
    limit, target = struct.unpack_from("<ff", raw, LAYOUT["ai_speed_limit"])
    leader = struct.unpack_from("<Q", raw, LAYOUT["ai_leader"])[0]
    obstacle = struct.unpack_from("<Q", raw, LAYOUT["ai_obstacle"])[0]
    return {
        "current_item": hx(item), "distance_on_item_m": num(distance),
        "path_index": next((i for i, address in enumerate(items) if address == item), None),
        "speed_limit_raw": num(limit), "target_speed_raw": num(target),
        "leader": hx(leader), "leader_name": actors.get(leader),
        "obstacle_interface": hx(obstacle),
    }


def intent_summary(vehicle, traffic_items, segments=8):
    """What core 0.69.0 publishes as this vehicle's "path" segments, from a --paths entry: kind,
    length, map uid, map node in / out, first / last curve. The map uid as the core takes it: a
    prefab part's map item (index +0x77 in its traffic prefab's list), a road lane's traffic road
    +0x250; None when the dump lacks the bytes."""
    out = []
    for e in (vehicle.get("path_items") or {}).get("entries", [])[:segments]:
        d = e.get("decoded") or {}
        traffic = (traffic_items.get(e.get("traffic_item") or "") or {}).get("decoded") or {}
        uid = None
        if d.get("kind") == "prefab_part":
            index = d.get("map_item_index")
            uid = next((i.get("uid") for i in traffic.get("map_items") or [] if i.get("index") == index), None)
        elif d.get("kind") == "road_lane":
            uid = traffic.get("uid")
        out.append([d.get("kind"), d.get("length_m"), uid, d.get("node_in", -1), d.get("node_out", -1),
                    d.get("curve_first", -1), d.get("curve_last", -1)])
    return out


def by_distance(item):
    d = item.get("distance_m")
    return d if isinstance(d, (int, float)) else 1e12


def distance(placement, player):
    if not placement or not player or not player.get("world_xyz"):
        return None
    a, b = placement["world_xyz"], player["world_xyz"]
    if not all(isinstance(v, (int, float)) for v in a + b):
        return None
    return round(math.dist(a, b), 2)


def watch_row(semaphores):
    """Compact per-sample record of the semaphores."""
    row = []
    for s in semaphores:
        entry = {"address": s["address"], "kind": s.get("kind"), "distance_m": s.get("distance_m"),
                 "raw_lamp_mask": s.get("raw_lamp_mask")}
        if "light" in s:
            entry.update(state=s["light"]["state"], state_raw=s["light"]["state_raw"],
                         time_s=s["light"]["time_remaining_s"])
        elif "gate" in s:
            entry.update(state=s["gate"]["state"], state_raw=s["gate"]["state_raw"],
                         time_s=s["gate"]["reported_time"])
        row.append(entry)
    return row


def changed_words(first, current):
    """Offsets of the 4-byte words that differ between two byte strings."""
    if first is None or current is None:
        return []
    return [hex(i) for i in range(0, min(len(first), len(current)) - 3, 4) if first[i:i + 4] != current[i:i + 4]]


def snapshot_words(probe, semaphores):
    """{actor address: (actor bytes, rule bytes)} for the --watch word-change record (bounded)."""
    out = {}
    for s in semaphores[:LIMITS["watch_semaphores"]]:
        actor = int(s["address"], 16)
        rule = int(s["rule"], 16) if s.get("rule") else None
        out[s["address"]] = (probe._quiet(actor, LIMITS["watch_actor_bytes"]),
                             probe._quiet(rule, LIMITS["watch_rule_bytes"]) if rule else None)
    return out


def summarize_watch(samples):
    """Per semaphore: state and lamp-mask transitions, the countdown rate of the remaining time,
    and the 4-byte words of actor/rule that changed against the first sample.
    samples: [(t_seconds, watch_row(...)), ...]; a row entry may carry "changed": {"actor": [...], "rule": [...]}.
    A countdown of the right member runs at about -1 s per s between transitions."""
    tracks = {}
    for t, row in samples:
        for entry in row:
            tracks.setdefault(entry["address"], []).append((t, entry))
    summary = {}
    for address, track in tracks.items():
        transitions, lamp, slopes = [], [], []
        words = {"actor": {}, "rule": {}}
        for _, e in track:
            for part, offsets in (e.get("changed") or {}).items():
                for o in offsets:
                    words[part][o] = words[part].get(o, 0) + 1
        for (t0, a), (t1, b) in zip(track, track[1:]):
            if a.get("raw_lamp_mask") != b.get("raw_lamp_mask"):
                lamp.append({"t": round(t1, 3), "from": a.get("raw_lamp_mask"), "to": b.get("raw_lamp_mask")})
            if a.get("state_raw") != b.get("state_raw"):
                transitions.append({"t": round(t1, 3), "from": a.get("state"), "to": b.get("state")})
            elif isinstance(a.get("time_s"), (int, float)) and isinstance(b.get("time_s"), (int, float)) and t1 > t0:
                slopes.append((b["time_s"] - a["time_s"]) / (t1 - t0))
        slopes.sort()
        rate = round(slopes[len(slopes) // 2], 3) if slopes else None
        moving = any(s != 0 for s in slopes)
        summary[address] = {"kind": track[0][1].get("kind"), "samples": len(track),
                            "states_seen": sorted({e.get("state") or str(e.get("state_raw")) for _, e in track}),
                            "transitions": transitions, "time_rate_median": rate,
                            "counts_down_1s_per_s": (abs(rate + 1) <= 0.15) if (rate is not None and moving) else None,
                            "lamp_mask_transitions": lamp[:50], "lamp_mask_transition_count": len(lamp),
                            "changed_words": {part: dict(sorted(w.items(), key=lambda kv: int(kv[0], 16)))
                                              for part, w in words.items()}}
    return summary


# -- raw watch file (--watch-raw) ------------------------------------------------------------
# gzip JSONL. Lines: {"type": "metadata", ...}; {"type": "sample", "t", "vehicles": {key: v}};
# {"type": "end", "samples", "capped", "stopped", ...}. v holds, each only when present/changed:
#   "gone": true (once; the vehicle left the spawned arrays or changed type; never sampled again)
#   "obj": {"full": hex} | {"diff": [[offset, hex], ...]} (against the previous sample) | {"error": ...}
#   "pose": {"xyz": world, "q": wxyz}, "speed", "accel"
#   "items": [path item address, ...] (when the list changed), "new_items": {address: first 0x80 bytes hex}
#   "rules": [rule object address, ...] (when the order changed),
#   "rule_data": {address: {"full"|"diff"|"error", "type" (with "full")}} (against that rule's last bytes)
RAW_FORMAT = "world_probe watch-raw 1"


def diff_ranges(previous, current, word=4):
    """[[offset, hex], ...] of the changed word-aligned ranges (runs one unchanged word apart merge)."""
    changed = [i for i in range(0, len(current), word) if previous[i:i + word] != current[i:i + word]]
    ranges = []
    for i in changed:
        if ranges and i - ranges[-1][1] <= word:
            ranges[-1][1] = i + word
        else:
            ranges.append([i, i + word])
    return [[start, current[start:end].hex()] for start, end in ranges]


def apply_blob(previous, blob):
    """Bytes after one "full"/"diff"/"error" record (None after an error)."""
    if "full" in blob:
        return bytes.fromhex(blob["full"])
    if "diff" in blob and previous is not None:
        data = bytearray(previous)
        for offset, text in blob["diff"]:
            chunk = bytes.fromhex(text)
            data[offset:offset + len(chunk)] = chunk
        return bytes(data)
    return None


class RawWatchWriter:
    """Writes the --watch-raw file to a text stream. Every sample record is refused once the
    written text would pass max_bytes (uncompressed): the run stops there and "end" says so."""

    def __init__(self, stream, max_bytes):
        self.stream, self.max_bytes = stream, max_bytes
        self.written, self.samples, self.capped = 0, 0, False
        self.last, self.items, self.rule_order, self.known_items, self.gone = {}, {}, {}, {}, set()

    def _emit(self, record, force=False):
        line = json.dumps(record, separators=(",", ":"), allow_nan=False) + "\n"
        if not force and self.written + len(line) > self.max_bytes:
            self.capped = True
            return False
        self.stream.write(line)
        self.written += len(line)
        return True

    def header(self, meta):
        self._emit({"type": "metadata", "format": RAW_FORMAT, **meta}, force=True)

    def _blob(self, key, data):
        previous = self.last.get(key)
        self.last[key] = data
        if previous is None or len(previous) != len(data):
            return {"full": data.hex()}
        diff = diff_ranges(previous, data)
        return {"diff": diff} if diff else None

    def known(self, key):
        return self.known_items.setdefault(key, set())

    def sample(self, t, vehicles, errors=None):
        """vehicles: {key: Probe.raw_vehicle(...) or None when gone}. False when the cap stops the run."""
        record = {}
        for key, raw in vehicles.items():
            if key in self.gone:
                continue
            if raw is None:
                self.gone.add(key)
                record[key] = {"gone": True}
                continue
            v = {}
            if raw.get("obj") is not None:
                blob = self._blob((key, "obj"), raw["obj"])
                if blob:
                    v["obj"] = blob
            else:
                self.last.pop((key, "obj"), None)
                v["obj"] = {"error": raw.get("obj_error", "unreadable")}
            if raw.get("pose"):
                v["pose"] = raw["pose"]
            for name in ("speed", "accel"):
                if raw.get(name) is not None:
                    v[name] = round(raw[name], 5)
            items = tuple(raw.get("items", ()))
            if items != self.items.get(key):
                v["items"] = [hex(i) for i in items]
                self.items[key] = items
            known = self.known(key)
            new = {hex(a): b.hex() for a, b in (raw.get("item_bytes") or {}).items() if b is not None and a not in known}
            if new:
                v["new_items"] = new
                known.update(int(a, 16) for a in new)
            rules = raw.get("rules", [])
            order = tuple(a for a, _, _ in rules)
            if order != self.rule_order.get(key):
                v["rules"] = [hex(a) for a in order]
                self.rule_order[key] = order
            data = {}
            for address, kind, raw_bytes in rules:
                if raw_bytes is None:
                    self.last.pop((key, "rule", address), None)
                    data[hex(address)] = {"error": "unreadable"}
                    continue
                blob = self._blob((key, "rule", address), raw_bytes)
                if blob:
                    if "full" in blob:
                        blob["type"] = kind
                    data[hex(address)] = blob
            if data:
                v["rule_data"] = data
            record[key] = v
        line = {"type": "sample", "t": round(t, 4), "vehicles": record}
        if errors:
            line["errors"] = errors
        if not self._emit(line):
            return False
        self.samples += 1
        return True

    def end(self, extra=None):
        self._emit({"type": "end", "samples": self.samples, "capped": self.capped, "bytes_uncompressed": self.written,
                    **(extra or {})}, force=True)


def read_raw_watch(path):
    """Rebuilds every sample of a --watch-raw file. Returns {"metadata", "samples", "end", "vehicles",
    "notes"}: samples are [{"t", "vehicles": {key: {"gone": True} | {"obj": bytes|None, "pose",
    "speed", "accel", "items": [int], "rules": [int], "rule_bytes": {int: bytes|None}}}}];
    vehicles[key] = {"rule_types": {int: type}, "item_bytes": {int: bytes}}. A cut-off file (the
    run was killed) keeps the samples read so far and says so in notes."""
    opener = gzip.open if str(path).endswith(".gz") else open
    meta, end, samples, notes, state = None, None, [], [], {}
    try:
        with opener(path, "rt", encoding="utf-8") as stream:
            for number, line in enumerate(stream, 1):
                if not line.strip():
                    continue
                try:
                    record = json.loads(line)
                except ValueError:
                    notes.append(f"line {number} is not JSON (file cut off?); stopped there")
                    break
                kind = record.get("type")
                if kind == "metadata":
                    meta = record
                elif kind == "end":
                    end = record
                elif kind == "sample":
                    snapshot = {}
                    for key, v in record["vehicles"].items():
                        s = state.setdefault(key, {"obj": None, "items": [], "rules": [], "rule_bytes": {},
                                                   "rule_types": {}, "item_bytes": {}, "gone": False})
                        if v.get("gone"):
                            s["gone"] = True
                            continue
                        if "obj" in v:
                            s["obj"] = apply_blob(s["obj"], v["obj"])
                        if "items" in v:
                            s["items"] = [int(a, 16) for a in v["items"]]
                        for a, text in v.get("new_items", {}).items():
                            s["item_bytes"][int(a, 16)] = bytes.fromhex(text)
                        if "rules" in v:
                            s["rules"] = [int(a, 16) for a in v["rules"]]
                        for a, blob in v.get("rule_data", {}).items():
                            address = int(a, 16)
                            s["rule_bytes"][address] = apply_blob(s["rule_bytes"].get(address), blob)
                            if "type" in blob:
                                s["rule_types"][address] = blob["type"]
                        snapshot[key] = {"obj": s["obj"], "pose": v.get("pose"), "speed": v.get("speed"),
                                         "accel": v.get("accel"), "items": s["items"], "rules": s["rules"],
                                         "rule_bytes": {a: s["rule_bytes"].get(a) for a in s["rules"]}}
                    for key, s in state.items():
                        if s["gone"]:
                            snapshot[key] = {"gone": True}
                    samples.append({"t": record["t"], "vehicles": snapshot})
    except (EOFError, OSError) as exc:
        notes.append(f"read stopped: {exc} (file cut off?)")
    if end is None:
        notes.append("no end record (run interrupted or file cut off)")
    return {"metadata": meta, "samples": samples, "end": end, "notes": notes,
            "vehicles": {k: {"rule_types": s["rule_types"], "item_bytes": s["item_bytes"]} for k, s in state.items()}}


def watch_raw(probe, path, seconds, hz, count, max_bytes, meta, clock=time.monotonic, sleep=time.sleep):
    """--watch-raw: chooses the vehicles once (nearest `count` AI vehicles, plus player objects whose
    lists are plausible), then samples them at hz for seconds or until max_bytes (uncompressed).
    A vehicle that leaves the spawned arrays (or changes type) is marked gone once."""
    _, ai, players = probe.path_targets(count)
    targets = [{"key": f"v{i}", "address": int(v["address"], 16), "role": "ai", "expected_type": 1,
                "vehicle_id_name": v.get("vehicle_id_name"), "vehicle_type_name": v.get("vehicle_type_name"),
                "distance_m": v.get("distance_m")} for i, v in enumerate(ai)]
    for role, obj in players:
        plausible = probe.lists_plausible(obj)
        if any(plausible.values()):
            targets.append({"key": f"p{len(targets)}", "address": obj, "role": role,
                            "expected_type": 2 if role == "player_traffic_object" else None,
                            "lists_plausible": plausible})
    header = dict(meta, targets=[dict(t, address=hx(t["address"])) for t in targets], hz=hz, seconds=seconds,
                  max_bytes_uncompressed=max_bytes, object_bytes=LIMITS["raw_object_bytes"],
                  rule_bytes=LIMITS["path_rule_bytes"], item_bytes=LIMITS["path_item_bytes"],
                  layout_used=probe.layout_used(), search=probe.search_report())
    stopped = "time"
    with gzip.open(path, "wt", encoding="utf-8", newline="\n") as stream:
        writer = RawWatchWriter(stream, max_bytes)
        writer.header(header)
        start, n = clock(), 0
        try:
            while targets and clock() - start < seconds:
                t = clock() - start
                sample = probe.sample_copy()
                present = sample.present_objects()
                raws = {}
                for target in targets:
                    key, address = target["key"], target["address"]
                    if key in writer.gone:
                        continue
                    alive = address in present and (target["expected_type"] is None
                                                    or sample.typed(address) == target["expected_type"])
                    raws[key] = sample.raw_vehicle(address, writer.known(key), physics=target["role"] == "ai") \
                        if alive else None
                errors = sample.errors[:5] + ([{"more": len(sample.errors) - 5}] if len(sample.errors) > 5 else [])
                if not writer.sample(t, raws, errors):
                    stopped = f"cap: {max_bytes} bytes of uncompressed text reached"
                    break
                n += 1
                if len(writer.gone) == len(targets):
                    stopped = "every vehicle gone"
                    break
                sleep(max(0.0, start + n / hz - clock()))
            if not targets:
                stopped = "no vehicles to watch"
        except KeyboardInterrupt:
            stopped = "interrupted"
        writer.end({"stopped": stopped, "gone": sorted(writer.gone), "seconds_run": round(clock() - start, 3)})
    return {"output": str(path), "samples": writer.samples, "capped": writer.capped, "stopped": stopped,
            "vehicles": len(targets), "gone": sorted(writer.gone), "bytes_uncompressed": writer.written,
            "bytes_on_disk": Path(path).stat().st_size}


# -- static resolution (exe on disk) ---------------------------------------------------------
def version_key(name):
    try:
        return tuple(int(x) for x in name.split("."))
    except ValueError:
        return None


def load_schema(version):
    """(fields, info): ot/schema/<version>/fields.json when it exists, else the newest schema
    directory, as hints. Never refuses; a missing or unreadable schema leaves fields empty."""
    root = ROOT / "ot" / "schema"
    names = sorted((p.name for p in root.iterdir() if p.is_dir() and version_key(p.name)), key=version_key) \
        if root.is_dir() else []
    exact = version in names if version else False
    chosen = version if exact else (names[-1] if names else None)
    info = {"directory": f"ot/schema/{chosen}" if chosen else None, "matches_running_version": exact}
    if not exact:
        info["note"] = (f"no ot/schema/{version}; using the newest schema directory {chosen} as hints"
                        if chosen else "no schema directory; using built-in 1.62.3.3 hints")
    fields = {}
    if chosen:
        try:
            fields = json.loads((root / chosen / "fields.json").read_text(encoding="utf-8"))
        except (OSError, ValueError) as exc:
            info["error"] = f"fields.json unreadable ({exc}); using built-in 1.62.3.3 hints"
    return fields, info


def schema_hints(fields, label):
    """(hints, sources, vehicle_physics): LAYOUT plus the schema's values (built-in 1.62.3.3 values
    when the schema lacks a key)."""
    vehicle, physics = fields.get("render_vehicle", {}), fields.get("traffic_physics", {})
    mapping = {"controller_rva": fields.get("controller_pointer_rva"), "traffic_rva": vehicle.get("traffic_pointer_rva"),
               "spawned_1": vehicle.get("spawned_array_1_offset"), "spawned_2": vehicle.get("spawned_array_2_offset"),
               "traffic_objects": vehicle.get("traffic_objects_offset"),
               "actor_placement": vehicle.get("actor_placement_offset"), "actor_aabb": vehicle.get("actor_aabb_offset"),
               "physics": physics.get("actor_physics_offset"), "speed": physics.get("speed_offset"),
               "player_offset": fields.get("player_offset")}
    hints = dict(LAYOUT)
    sources = {k: "LAYOUT hint" for k in LAYOUT}
    for key, value in mapping.items():
        if isinstance(value, int):
            hints[key], sources[key] = value, f"schema {label}"
        else:
            hints[key], sources[key] = SCHEMA_HINT_DEFAULTS[key], f"built-in {VERIFIED_VERSION} value"
    vp = {k: v for k, v in fields.get("vehicle_physics", {}).items() if isinstance(v, int)}
    return hints, sources, vp


def text_section(image):
    pe = struct.unpack_from("<I", image, 0x3C)[0]
    if image[pe:pe + 4] != b"PE\0\0":
        raise ValueError("not a PE image")
    count = struct.unpack_from("<H", image, pe + 6)[0]
    table = pe + 24 + struct.unpack_from("<H", image, pe + 20)[0]
    for i in range(count):
        at = table + 40 * i
        if image[at:at + 8].rstrip(b"\0") == b".text":
            va = struct.unpack_from("<I", image, at + 12)[0]
            size, raw = struct.unpack_from("<II", image, at + 16)
            return va, image[raw:raw + size]
    raise ValueError("no .text section")


def find_all(code, pattern):
    regex = b"".join(b"." if p == "?" else re.escape(bytes([int(p, 16)])) for p in pattern.split())
    return [m.start() for m in re.finditer(b"(?=" + regex + b")", code, re.DOTALL)]


def scan_patterns(image):
    """{name: {"values": [...], "matches": n}} for the ETS2LA patterns over .text."""
    va, code = text_section(image)
    result = {}
    for name, (pattern, kind, at, end) in PATTERNS.items():
        values = {}
        matches = find_all(code, pattern)
        for m in matches:
            disp = struct.unpack_from("<i" if kind == "rip" else "<I", code, m + at)[0]
            value = va + m + end + disp if kind == "rip" else disp
            values[value] = values.get(value, 0) + 1
        result[name] = {"matches": len(matches), "values": sorted(values), "count": values}
    return result


def static_candidates(scans, hints, sources=None, scan_error=None):
    """Candidates per root role: every distinct pattern value (most matches first), then the hint.
    Nothing is rejected here; the running game decides."""
    sources = sources or {}
    out = {}
    for role, (pattern, key) in ROOTS.items():
        cands = []

        def add(value, source):
            for c in cands:
                if c["value"] == value:
                    c["sources"].append(source)
                    return
            cands.append({"value": value, "sources": [source]})

        info = (scans or {}).get(pattern)
        if info:
            for value in sorted(info["values"], key=lambda v: -info["count"].get(v, 0)):
                add(value, f"pattern {pattern} ({info['count'].get(value, 0)} of {info['matches']} matches)")
        add(hints[key], sources.get(key, "hint"))
        if role == "controller":
            add(DOCUMENTED_CONTROLLER_RVA, f"documented for {VERIFIED_VERSION}")
        values = info["values"] if info else []
        if scans is None:
            note = f"executable not scanned ({scan_error or 'no image'}); hints only"
        elif not values:
            note = f"pattern {pattern} did not match; falling back to the hint"
        elif len(values) > 1:
            note = f"pattern {pattern} gives {len(values)} values; each is validated at run time"
        elif values[0] != hints[key]:
            note = f"pattern {pattern} and the hint disagree; run-time validation decides"
        else:
            note = f"pattern {pattern} and the hint agree"
        out[role] = {"candidates": cands, "note": note}
    return out


def static_report(static):
    return {role: {"candidates": [{"value": hx(c["value"]), "sources": c["sources"]} for c in v["candidates"]],
                   "note": v["note"]} for role, v in static.items()}


def file_version(path):
    """ProductVersion from the executable's VS_FIXEDFILEINFO."""
    version = C.WinDLL("version", use_last_error=True)
    size = version.GetFileVersionInfoSizeW(str(path), None)
    if not size:
        raise C.WinError(C.get_last_error())
    buf = C.create_string_buffer(size)
    if not version.GetFileVersionInfoW(str(path), 0, size, buf):
        raise C.WinError(C.get_last_error())
    info, length = C.c_void_p(), C.c_uint()
    if not version.VerQueryValueW(buf, "\\", C.byref(info), C.byref(length)):
        raise C.WinError(C.get_last_error())
    ms, ls = struct.unpack_from("<II", C.string_at(info.value, length.value), 16)  # dwProductVersionMS/LS
    return f"{ms >> 16}.{ms & 0xFFFF}.{ls >> 16}.{ls & 0xFFFF}"


def build_info(exe):
    """(image bytes or None, build report). Never refuses: a build other than the verified one
    prints one warning line to stderr and the run continues with search."""
    report = {"exe": str(exe), "product_version": None, "sha256": None, "verified_on": VERIFIED_VERSION,
              "matches_verified_build": False}
    image = None
    try:
        report["product_version"] = file_version(exe)
    except OSError as exc:
        report["product_version_error"] = str(exc)
    try:
        image = Path(exe).read_bytes()
        report["sha256"] = hashlib.sha256(image).hexdigest()
    except OSError as exc:
        report["read_error"] = str(exc)
    report["matches_verified_build"] = (report["product_version"] == VERIFIED_VERSION
                                        and report["sha256"] == VERIFIED_SHA256)
    if not report["matches_verified_build"]:
        print(f"warning: {exe} is ProductVersion {report['product_version']}, sha256 {report['sha256']}; "
              f"values were verified on {VERIFIED_VERSION}, so they are hints and the probe searches", file=sys.stderr)
    return image, report


def startup(exe):
    """Build report, schema hints and static candidates for an executable. No exits."""
    image, build = build_info(exe)
    fields, schema = load_schema(build["product_version"])
    hints, sources, vehicle_physics = schema_hints(fields, schema["directory"] or "none")
    scans, scan_error = None, None
    if image is not None:
        try:
            scans = scan_patterns(image)
        except (ValueError, struct.error) as exc:
            scan_error = f"pattern scan failed: {exc}"
    else:
        scan_error = build.get("read_error", "executable unreadable")
    static = static_candidates(scans, hints, sources, scan_error)
    return {"build": build, "schema": schema, "hints": hints, "sources": sources, "vehicle_physics": vehicle_physics,
            "static": static, "scan_error": scan_error}


# -- process access (Windows) ----------------------------------------------------------------
class ProcessMemory:
    ACCESS = 0x0410  # PROCESS_QUERY_INFORMATION | PROCESS_VM_READ

    def __init__(self, pid):
        from ctypes import wintypes as W
        k = C.WinDLL("kernel32", use_last_error=True)
        k.OpenProcess.argtypes = [W.DWORD, W.BOOL, W.DWORD]
        k.OpenProcess.restype = W.HANDLE
        k.ReadProcessMemory.argtypes = [W.HANDLE, C.c_void_p, C.c_void_p, C.c_size_t, C.POINTER(C.c_size_t)]
        k.ReadProcessMemory.restype = W.BOOL
        k.QueryFullProcessImageNameW.argtypes = [W.HANDLE, W.DWORD, W.LPWSTR, C.POINTER(W.DWORD)]
        k.CloseHandle.argtypes = [W.HANDLE]
        psapi = C.WinDLL("psapi", use_last_error=True)
        psapi.EnumProcessModulesEx.argtypes = [W.HANDLE, C.POINTER(W.HMODULE), W.DWORD, C.POINTER(W.DWORD), W.DWORD]
        self.k = k
        self.handle = k.OpenProcess(self.ACCESS, False, pid)
        if not self.handle:
            raise C.WinError(C.get_last_error())
        try:
            mods, need = (W.HMODULE * 1)(), W.DWORD()
            if not psapi.EnumProcessModulesEx(self.handle, mods, C.sizeof(mods), C.byref(need), 0x02):
                raise C.WinError(C.get_last_error())
            self.base = mods[0]
            size, name = W.DWORD(1024), C.create_unicode_buffer(1024)
            if not k.QueryFullProcessImageNameW(self.handle, 0, name, C.byref(size)):
                raise C.WinError(C.get_last_error())
            self.exe = Path(name.value)
            pe = struct.unpack("<I", self.read(self.base + 0x3C, 4))[0]
            header = self.read(self.base + pe, 0x58)
            if header[:4] != b"PE\0\0":
                raise OSError("module base does not hold a PE header")
            self.image_size = struct.unpack_from("<I", header, 0x50)[0]
        except OSError:
            self.close()
            raise
        self.calls = 0

    def read(self, address, size):
        buf, done = C.create_string_buffer(size), C.c_size_t()
        if not self.k.ReadProcessMemory(self.handle, C.c_void_p(address), buf, size, C.byref(done)) or done.value != size:
            raise OSError(C.get_last_error(), f"ReadProcessMemory at {address:#x}, {size} bytes")
        if hasattr(self, "calls"):
            self.calls += 1
        return buf.raw

    def close(self):
        if self.handle:
            self.k.CloseHandle(self.handle)
            self.handle = None


def find_pid():
    from ctypes import wintypes as W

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
    snap = k.CreateToolhelp32Snapshot(0x2, 0)  # TH32CS_SNAPPROCESS: names only, no process handle
    entry = Entry()
    entry.dwSize = C.sizeof(Entry)
    found = []
    ok = k.Process32FirstW(snap, C.byref(entry))
    while ok:
        if entry.szExeFile.lower() == "eurotrucks2.exe":
            found.append(entry.th32ProcessID)
        ok = k.Process32NextW(snap, C.byref(entry))
    k.CloseHandle(snap)
    if len(found) != 1:
        raise SystemExit(f"expected one eurotrucks2.exe process, found {found}; pass --pid")
    return found[0]


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--once", action="store_true", help="one full dump")
    mode.add_argument("--watch", type=float, metavar="SECONDS", help="sample only the semaphores for SECONDS")
    mode.add_argument("--static-only", action="store_true",
                      help="build report and pattern candidates of the exe on disk; no process access, no validation")
    mode.add_argument("--watch-raw", type=float, metavar="SECONDS",
                      help="raw bytes of the nearest AI vehicles and their rule objects for SECONDS (gzip JSONL)")
    parser.add_argument("--paths", action="store_true",
                        help="with --once: dump path items and path rules of the nearest AI vehicles instead")
    parser.add_argument("--vehicles", type=int, default=LIMITS["paths_vehicles"],
                        help=f"--paths / --watch-raw: nearest AI vehicles (default {LIMITS['paths_vehicles']})")
    parser.add_argument("--max-mb", type=float, default=LIMITS["raw_max_mb"],
                        help=f"--watch-raw cap on the uncompressed text (default {LIMITS['raw_max_mb']} MB)")
    parser.add_argument("--hz", type=float, default=10, help="--watch / --watch-raw sampling rate (default 10)")
    parser.add_argument("--pid", type=int)
    parser.add_argument("--out", type=Path, help="output directory (default research/live/<date>-world-probe)")
    args = parser.parse_args()
    if args.paths and not args.once:
        parser.error("--paths goes with --once")
    if not 1 <= args.vehicles <= 64:
        parser.error("--vehicles: 1..64")
    if args.watch_raw is not None and not (0 < args.watch_raw <= 600 and 0 < args.hz <= 20 and 0 < args.max_mb <= 1024):
        parser.error("watch-raw budget: 0 < SECONDS <= 600, 0 < --hz <= 20, 0 < --max-mb <= 1024")

    if args.static_only:
        ctx = startup(GAME_EXE)
        print(json.dumps({"build": ctx["build"], "schema": ctx["schema"],
                          "static_candidates": static_report(ctx["static"]),
                          "note": "candidates are not validated without the running game"}, indent=1))
        return
    if args.watch is not None and not (0 < args.watch <= 600 and 0 < args.hz <= 20):
        parser.error("watch budget: 0 < SECONDS <= 600 and 0 < --hz <= 20")

    args.pid = args.pid or find_pid()
    try:
        memory = ProcessMemory(args.pid)
    except OSError as exc:
        raise SystemExit(f"cannot open pid {args.pid} with PROCESS_QUERY_INFORMATION | PROCESS_VM_READ: {exc}")
    try:
        ctx = startup(memory.exe)
        probe = Probe(memory, ctx["hints"], ctx["static"], ctx["vehicle_physics"])
        started = time.perf_counter()
        probe.prepare()
        if not probe.roots_found():
            raise SystemExit(probe.root_failure_message())
        out = args.out or ROOT / "research" / "live" / f"{datetime.now():%Y-%m-%d}-world-probe"
        out.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime("%H%M%S")
        meta = {"utc": datetime.now(timezone.utc).isoformat(), "pid": args.pid, "module_base": hex(memory.base),
                "image_size": hex(memory.image_size), "access_mask": hex(ProcessMemory.ACCESS), "build": ctx["build"],
                "schema": ctx["schema"], "static_candidates": static_report(ctx["static"]),
                "search_ms": round((time.perf_counter() - started) * 1000, 1), "coherent_frame": False}
        if args.once and args.paths:
            started = time.perf_counter()
            document = {"metadata": meta, **probe.paths(args.vehicles)}
            document["metadata"]["read_ms"] = round((time.perf_counter() - started) * 1000, 1)
            path = out / f"paths-{stamp}.json"
            path.write_text(json.dumps(document, indent=1), encoding="utf-8", newline="\n")
            print(json.dumps({"output": str(path), "bytes": path.stat().st_size,
                              "build_matches_verified": ctx["build"]["matches_verified_build"],
                              "not_found": [e["field"] for e in document["search"]["not_found"]],
                              "vehicles": [{"address": v["address"], "name": v["vehicle_id_name"],
                                            "distance_m": v["distance_m"],
                                            "path_items": v.get("path_items", {}).get("walked"),
                                            "path_rules": v.get("path_rules", {}).get("walked")}
                                           for v in document["vehicles"]],
                              "player_objects": [{"role": p["role"], "lists_plausible": p["lists_plausible"]}
                                                 for p in document["player_objects"]],
                              "errors": len(document["errors"]) + document["errors_dropped"]}, indent=1))
            return
        if args.watch_raw is not None:
            path = out / f"watch-raw-{stamp}.jsonl.gz"
            result = watch_raw(probe, path, args.watch_raw, args.hz, args.vehicles, int(args.max_mb * 1e6), meta)
            print(json.dumps(result, indent=1))
            return
        if args.once:
            started = time.perf_counter()
            document = {"metadata": meta, **probe.dump()}
            document["metadata"]["read_ms"] = round((time.perf_counter() - started) * 1000, 1)
            path = out / f"world-{stamp}.json"
            path.write_text(json.dumps(document, indent=1), encoding="utf-8", newline="\n")
            lights = [s for s in document["semaphores"] if s.get("kind") == "traffic_light"]
            gates = [s for s in document["semaphores"] if s.get("kind") == "gate"]
            search = document["search"]
            print(json.dumps({"output": str(path), "build_matches_verified": ctx["build"]["matches_verified_build"],
                              "roots": {r: v["chosen"] for r, v in search["roots"].items()},
                              "discovered": search["discovered"], "not_found": [e["field"] for e in search["not_found"]],
                              "player": {"source": document["player"]["source"], "world_xyz": document["player"]["world_xyz"]},
                              "semaphores": len(document["semaphores"]), "lights": len(lights),
                              "gates": len(gates), "vehicles": len(document["vehicles"]),
                              "errors": len(document["errors"]) + document["errors_dropped"],
                              "nearest": watch_row(document["semaphores"][:5])}, indent=1))
            return
        path = out / f"watch-{stamp}.jsonl"
        samples = []
        first_words = {}
        with path.open("x", encoding="utf-8", newline="\n") as stream:
            meta["search"] = probe.search_report()
            meta["layout_used"] = probe.layout_used()
            stream.write(json.dumps({"type": "metadata", **meta}) + "\n")
            start = time.monotonic()
            count = 0
            while time.monotonic() - start < args.watch:
                t = time.monotonic() - start
                sample = probe.sample_copy()
                semaphores = sample.semaphores()[0]
                row = watch_row(semaphores)
                words = snapshot_words(sample, semaphores)
                for entry in row:
                    actor_bytes, rule_bytes = words.get(entry["address"], (None, None))
                    first = first_words.setdefault(entry["address"], (actor_bytes, rule_bytes))
                    changed = {"actor": changed_words(first[0], actor_bytes), "rule": changed_words(first[1], rule_bytes)}
                    if changed["actor"] or changed["rule"]:
                        entry["changed"] = changed
                samples.append((t, row))
                stream.write(json.dumps({"type": "sample", "t": round(t, 4), "semaphores": row,
                                         "errors": sample.errors[:20], "error_count": len(sample.errors)}) + "\n")
                count += 1
                time.sleep(max(0.0, start + count / args.hz - time.monotonic()))
            summary = summarize_watch(samples)
            stream.write(json.dumps({"type": "summary", "samples": count, "semaphores": summary}) + "\n")
        lights = [s for s in summary.values() if s["kind"] == "traffic_light"]
        print(json.dumps({"output": str(path), "samples": count,
                          "lights_counting_down_1s_per_s": sum(bool(s["counts_down_1s_per_s"]) for s in lights),
                          "lights": len(lights), "summary": summary}, indent=1))
    finally:
        memory.close()
        print("Read-only process handle closed.", flush=True)


if __name__ == "__main__":
    main()

"""The current job's spots from a save (no game memory), and a comparison with job_probe.py.

  py -3 research/job_target/save_job.py <game.sii> [--places places.json] [--probe probe.json] [--out job.json]

<game.sii>: a COPY of a profile save (never the original). Text saves (SiiNunit) are read
directly; encrypted ones (ScsC) are decrypted with research/savedec into <copy>.txt next to it.
Binary saves (BSII) are not supported (the profile then saves with another g_save_format).

Output: player.current_job's player_job unit (target_placement*, selected_target,
source_placement, company_trailer, ...), the player's assigned vehicles, and every job offer's
trailer_place and company delivered_pos. --places writes them as company_spots input (map match).
--probe compares the job's spots with a job_probe.py --once reading taken at the same moment as the
save: world positions, rotations and selected_target must agree (README, save check).
"""
import argparse
import json
import math
import re
import struct
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
DOTNET = ROOT / "research" / "tools" / "dotnet10" / "dotnet.exe"
SAVEDEC = ROOT / "research" / "savedec" / "bin" / "Release" / "net10.0" / "savedec.dll"
TARGETS = ["target_placement", "target_placement_medium", "target_placement_hard", "target_placement_rigid"]
TARGET_NAMES = {0xFFFFFFFF: "none", 0: "easy", 1: "medium", 2: "hard", 3: "rigid"}


def number(text):
    text = text.strip()
    if text.startswith("&"):  # SII hex float
        return struct.unpack(">f", bytes.fromhex(text[1:]))[0]
    return float(text)


def placement(text):
    m = re.match(r"\(([^)]*)\)\s*\(([^;]*);([^)]*)\)", text.strip())
    if not m:
        return None
    pos = [number(x) for x in m.group(1).split(",")]
    quat = [number(m.group(2))] + [number(x) for x in m.group(3).split(",")]
    empty = pos == [0.0, 0.0, 0.0] and quat[0] == 1.0
    return {"world_xyz": pos, "quaternion_wxyz": quat, "valid": not empty and pos[1] < 1e20, "empty": empty}


def load_text(path):
    raw = path.read_bytes()
    if raw[:8] == b"SiiNunit":
        return raw.decode("utf-8", "replace").replace("\r\n", "\n")  # the game writes CRLF
    if raw[:4] == b"ScsC":
        out = path.with_suffix(path.suffix + ".txt")
        subprocess.run([str(DOTNET), str(SAVEDEC), str(path), str(out)], check=True)
        return load_text(out)
    if raw[:4] == b"BSII":
        raise SystemExit(f"{path}: binary SII save, not supported (save with a text format)")
    raise SystemExit(f"{path}: unknown save format {raw[:8]!r}")


def units(text):
    found = {}
    for m in re.finditer(r"^(\w+) : ([\w.]+) \{\n(.*?)\n\}", text, re.S | re.M):
        attrs = {}
        for line in m.group(3).splitlines():
            if ":" in line:
                key, value = line.strip().split(":", 1)
                attrs[key.strip()] = value.strip()
        found[m.group(2)] = (m.group(1), attrs)
    return found


def read_job(text):
    u = units(text)
    economy = next(((name, a) for name, (cls, a) in u.items() if cls == "economy"), None)
    player_name = economy[1].get("player") if economy else None
    _, player = u.get(player_name, (None, {}))
    result = {"player": player_name, "current_job": player.get("current_job"), "selected_job": player.get("selected_job"),
              "assigned_vehicles_mode": player.get("assigned_vehicles_mode"), "assigned_vehicles": player.get("assigned_vehicles")}
    vehicles = u.get(player.get("assigned_vehicles", ""), (None, {}))[1]
    result["assigned_vehicles_unit"] = vehicles or None
    job_cls, job = u.get(player.get("current_job", ""), (None, {}))
    if job:
        J = {"class": job_cls}
        for key, value in job.items():
            J[key] = placement(value) if key in TARGETS + ["source_placement"] else value
        raw = job.get("selected_target", "nil")
        selected = 0xFFFFFFFF if raw == "nil" else int(raw)
        J["selected_target_value"] = selected
        J["selected_target_name"] = TARGET_NAMES.get(selected, f"unknown {selected}")
        result["job"] = J
    places = []
    for name, (cls, attrs) in u.items():
        if cls != "company":
            continue
        for key, value in attrs.items():
            if key.startswith("delivered_pos["):
                p = placement(value)
                places.append({"company": name, "kind": "delivered_pos", "pos": p["world_xyz"], "quat_wxyz": p["quaternion_wxyz"]})
            if key.startswith("job_offer["):
                offer = u.get(value, (None, {}))[1]
                for k2, v2 in offer.items():
                    if k2.startswith("trailer_place["):
                        p = placement(v2)
                        places.append({"company": name, "kind": "trailer_place", "offer": value, "target": offer.get("target"),
                                       "trailer_definition": offer.get("trailer_definition"), "pos": p["world_xyz"], "quat_wxyz": p["quaternion_wxyz"]})
    if result.get("job"):
        target = result["job"].get("target_company")
        for key in TARGETS + ["source_placement"]:
            p = result["job"].get(key)
            if p and p["valid"]:
                places.append({"company": target if key != "source_placement" else result["job"].get("source_company"),
                               "kind": key, "pos": p["world_xyz"], "quat_wxyz": p["quaternion_wxyz"]})
    result["places"] = places
    return result


def compare(job, probe):
    """Save spots against a probe reading: position difference (m) and rotation angle (deg)."""
    pj = (probe.get("job") or {})
    rows = {}
    for key in TARGETS + ["source_placement"]:
        a, b = job.get(key), pj.get(key)
        if not a or not isinstance(b, dict):
            rows[key] = "missing on one side"
            continue
        d = math.dist(a["world_xyz"], b["world_xyz"]) if a["valid"] and b["valid"] else None
        qa, qb = a["quaternion_wxyz"], b["quaternion_wxyz"]
        dot = abs(sum(x * y for x, y in zip(qa, qb))) / (math.sqrt(sum(x * x for x in qa)) * math.sqrt(sum(x * x for x in qb)) or 1)
        rows[key] = {"valid_save": a["valid"], "valid_memory": b["valid"], "distance_m": d,
                     "angle_deg": math.degrees(2 * math.acos(min(1.0, dot)))}
    rows["selected_target"] = {"save": job.get("selected_target_value"), "memory": pj.get("selected_target")}
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("save", type=Path)
    parser.add_argument("--places", type=Path)
    parser.add_argument("--probe", type=Path)
    parser.add_argument("--out", type=Path)
    args = parser.parse_args()
    result = read_job(load_text(args.save))
    if args.probe:
        result["compare_with_probe"] = compare(result.get("job") or {}, json.loads(args.probe.read_text(encoding="utf-8")))
    text = json.dumps(result, indent=1)
    if args.out:
        args.out.write_text(text, encoding="utf-8")
    print(text if not args.out else f"wrote {args.out}: job {result['current_job']}, {len(result['places'])} places", file=sys.stdout)
    if args.places:
        args.places.write_text(json.dumps(result["places"], indent=1), encoding="utf-8")


if __name__ == "__main__":
    main()

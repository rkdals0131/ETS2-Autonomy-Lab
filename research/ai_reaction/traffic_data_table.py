"""The game's AI traffic parameters (traffic_data unit): property names, offsets and the values the
code sets before traffic_data.sii is read, straight from eurotrucks2.exe. Read-only; no game access.

  py -3 -I research/ai_reaction/traffic_data_table.py [--exe PATH] [--json OUT]

How it finds them (no fixed addresses, so it also works after a game update; versions are hints):
  - the property table: every record {offset u64, type u64, aux u64, name pointer, handler} whose
    name pointer points at a string of the block that holds "ai_yield_wait_time"; offset -1 marks
    an obsolete property (the game reads and drops it). Types: 0x5 float, 0x7 float pair
    (min, max), 0x27 u32, 0x6/0x8/0x9 arrays and vectors.
  - the defaults: the constructor's `mov dword [reg+disp32], imm32` writes around the one that
    stores 20.0 at +0x1FC (ai_yield_wait_time min); each float pair is shown as (min, max).
On 1.62.3.3 (sha256 055ec534...) the table sits at RVA 0x2E4D6A0 and the constructor at 0x1268A10.

The game's def/traffic_data.sii (1.61.1.1 and 1.62.3.3 alike) leaves every ai_* line commented out,
so these constructor values are the ones in force. Ranged values are mixed per vehicle by its
patience (+0x44C) or safety (+0x448) factor in [0, 1], e.g. yield wait = (min - max) * patience + max.
"""
import argparse
import hashlib
import json
import re
import struct
from pathlib import Path

import pefile

EXE = "D:/SteamLibrary/steamapps/common/Euro Truck Simulator 2/bin/win_x64/eurotrucks2.exe"
KNOWN_SHA = {"055ec5343d53bd427de54b06eca74937f0d348dbb0c5d71862edddcf45e2db66": "1.62.3.3"}
TYPE = {0x5: "float", 0x7: "float pair", 0x27: "u32", 0x6: "array", 0x8: "array", 0x9: "vector", 0x28: "array", 0x33: "uid", 0x3A: "array"}


def load(path):
    data = Path(path).read_bytes()
    pe = pefile.PE(data=data, fast_load=True)
    base = pe.OPTIONAL_HEADER.ImageBase
    img = bytearray(pe.OPTIONAL_HEADER.SizeOfImage)
    sections = {}
    for s in pe.sections:
        raw = data[s.PointerToRawData:s.PointerToRawData + min(s.SizeOfRawData, s.Misc_VirtualSize)]
        img[s.VirtualAddress:s.VirtualAddress + len(raw)] = raw
        sections[s.Name.rstrip(b"\0").decode()] = (s.VirtualAddress, s.Misc_VirtualSize)
    return bytes(img), base, sections, hashlib.sha256(data).hexdigest()


def cstr(img, rva):
    end = img.index(b"\0", rva)
    return img[rva:end].decode("latin1")


def property_table(img, base, sections):
    anchor = img.find(b"ai_yield_wait_time\x00")
    if anchor < 0:
        raise SystemExit("no ai_yield_wait_time string: not an ETS2/ATS executable?")
    lo, hi = anchor - 0x1800, anchor + 0x1800          # the string block of the traffic_data names
    rows = {}
    for name in ("ai_yield_wait_time", "ai_horn_delay", "ai_stop_distance"):
        ptr = struct.pack("<Q", base + img.find(name.encode() + b"\0"))
        at = img.find(ptr)
        if at < 0:
            continue
        # walk the record array both ways from this record (stride 0x28: off, type, aux, name, handler)
        for step in (-0x28, 0x28):
            a = at
            while True:
                q = struct.unpack_from("<Q", img, a)[0] - base
                if not (lo <= q < hi):
                    break
                off, typ, aux = struct.unpack_from("<QQQ", img, a - 0x18)
                rows[a] = (off if off != 0xFFFFFFFFFFFFFFFF else -1, cstr(img, q), typ)
                a += step
        break
    return sorted(rows.values(), key=lambda r: (r[0] < 0, r[0], r[1]))


def constructor_defaults(img, sections):
    text_va, text_size = sections[".text"]
    hit = re.search(rb"\xC7[\x80-\x87]\xFC\x01\x00\x00\x00\x00\xA0\x41", img[text_va:text_va + text_size])
    if not hit:
        return {}, None
    at = text_va + hit.start()
    out = {}
    for m in re.finditer(rb"\xC7[\x80-\x87](....)(....)", img[at - 0x800:at + 0x800], re.S):
        disp = struct.unpack("<i", m.group(1))[0]
        if 0x100 <= disp <= 0x260 and disp % 4 == 0:
            out.setdefault(disp, struct.unpack("<f", m.group(2))[0])
    return out, at


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--exe", default=EXE)
    ap.add_argument("--json", type=Path)
    a = ap.parse_args()
    img, base, sections, sha = load(a.exe)
    version = KNOWN_SHA.get(sha)
    print(f"exe sha256 {sha} ({version or 'unknown build: values below are read the same way, check them'})")
    table = property_table(img, base, sections)
    defaults, ctor_hit = constructor_defaults(img, sections)
    print(f"{len(table)} properties; constructor write of +0x1FC at RVA {ctor_hit:#x}" if ctor_hit else f"{len(table)} properties; constructor not found")
    out = []
    for off, name, typ in table:
        if off < 0:
            value = "obsolete"
        elif typ == 0x7:
            value = (defaults.get(off), defaults.get(off + 4))
        elif typ == 0x5:
            value = defaults.get(off)
        else:
            value = None
        out.append({"offset": off, "name": name, "type": TYPE.get(typ, hex(typ)), "default": value})
        if name.startswith("ai_") or off < 0:
            shown = value if not isinstance(value, tuple) else f"({value[0]}, {value[1]})"
            print(f"  {('-1' if off < 0 else hex(off)):>6}  {name:36s} {TYPE.get(typ, hex(typ)):10s} {shown}")
    if a.json:
        a.json.write_text(json.dumps({"sha256": sha, "version": version, "properties": out}, indent=1))


if __name__ == "__main__":
    main()

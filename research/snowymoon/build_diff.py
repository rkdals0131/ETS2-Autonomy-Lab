"""Carry dxgi RVAs from one snowymoon proxy build to another (static, file bytes only).

  py -3 research/snowymoon/build_diff.py                          # legacy -> 2.5.15, every .pdata function
  py -3 research/snowymoon/build_diff.py 1A890 C780E8 ...         # also print these RVAs (code or data)
  py -3 research/snowymoon/build_diff.py --show 1A440             # instruction diff of one old function
  py -3 research/snowymoon/build_diff.py --old legacy --new 2.5.15 --json out.json

Same idea as research/rebase_rvas.py, for the proxy: every .pdata function of both copies
(work/, ghidra.py BUILDS) is disassembled with capstone and normalized: RIP-relative
displacements and branch targets are cut out, everything else (struct offsets, immediates,
registers) stays. Equal normalized bodies match (unique hash, or nearest to the local
image delta when the hash repeats); the rest are paired between matched neighbours by
similarity. Data moves come from the matched pairs: each RIP-relative operand votes
old target -> new target. A pair is "same" when the normalized bodies are equal and every
branch and RIP-relative target lands where the maps put the old target; "moved" counts
those; "changed" lists the differing instructions. capstone sits in the user site-packages,
so run it without -I, as sm.py. Never loads or runs the DLL.
"""
import argparse
import bisect
import difflib
import hashlib
import json
import re
import struct
from collections import Counter, defaultdict
from pathlib import Path

import capstone
import pefile

from ghidra import BUILDS, LEGACY, copy_path

HERE = Path(__file__).resolve().parent
RIP = re.compile(r"\[rip ([+-]) (0x[0-9a-f]+|\d+)\]")
HEX = re.compile(r"^0x[0-9a-f]+$")


class Build:
    def __init__(self, name):
        self.name = name
        path = copy_path(name)
        self.pe = pefile.PE(str(path), fast_load=True)
        self.base = self.pe.OPTIONAL_HEADER.ImageBase
        self.mem = self.pe.get_memory_mapped_image()
        self.sections = [(s.Name.rstrip(b"\0").decode(), s.VirtualAddress, s.Misc_VirtualSize) for s in self.pe.sections]
        va, size = self.pe.OPTIONAL_HEADER.DATA_DIRECTORY[3].VirtualAddress, self.pe.OPTIONAL_HEADER.DATA_DIRECTORY[3].Size
        text = next(s for s in self.sections if s[0] == ".text")
        rows = {struct.unpack_from("<II", self.mem, va + i) for i in range(0, size, 12)}
        self.functions = sorted((b, e) for b, e in rows if text[1] <= b < text[1] + text[2] and e > b)
        self.starts = [b for b, _ in self.functions]
        self.cs = capstone.Cs(capstone.CS_ARCH_X86, capstone.CS_MODE_64)
        self._bodies = {}

    def section(self, rva):
        for name, va, size in self.sections:
            if va <= rva < va + size:
                return name
        return None

    def function_of(self, rva):
        i = bisect.bisect_right(self.starts, rva) - 1
        if i >= 0 and self.functions[i][0] <= rva < self.functions[i][1]:
            return self.functions[i]
        return None

    def body(self, begin, end):
        """[(rva, normalized text, kind, target)] with kind 'rip', 'br' or None."""
        key = (begin, end)
        if key not in self._bodies:
            rows = []
            for address, size, mnemonic, op in self.cs.disasm_lite(self.mem[begin:end], self.base + begin):
                rva = address - self.base
                kind = target = None
                m = RIP.search(op)
                if m:
                    disp = int(m.group(2), 0) * (1 if m.group(1) == "+" else -1)
                    target, kind = rva + size + disp, "rip"
                    op = RIP.sub("[rip+X]", op)
                elif (mnemonic.startswith("j") or mnemonic.startswith("call") or mnemonic.startswith("loop")) and HEX.match(op):
                    target, kind = int(op, 16) - self.base, "br"
                    op = "T"
                rows.append((rva, f"{mnemonic} {op}", kind, target))
            self._bodies[key] = rows
        return self._bodies[key]

    def signature(self, f):
        return hashlib.sha1("\n".join(t for _, t, _, _ in self.body(*f)).encode()).hexdigest()


class Diff:
    def __init__(self, old, new):
        self.old, self.new = old, new
        cache = HERE / "work" / f"build_diff_{old.name}_{new.name}.json"
        if cache.exists():
            saved = json.loads(cache.read_text(encoding="utf-8"))
            self.pairs = {int(k, 16): int(v, 16) for k, v in saved["pairs"].items()}
            self.data = defaultdict(Counter, {int(k, 16): Counter({int(t, 16): c for t, c in v.items()})
                                               for k, v in saved["data"].items()})
            return
        self.pairs = {}  # old function start -> new function start
        self._match()
        self.data = self._data_votes()
        cache.write_text(json.dumps({"pairs": {f"{o:#x}": f"{n:#x}" for o, n in self.pairs.items()},
                                     "data": {f"{k:#x}": {f"{t:#x}": c for t, c in v.items()} for k, v in self.data.items()}}),
                         encoding="utf-8")

    def locate(self, rva, count=24, radius=0x10000):
        """New RVA of old code outside any paired .pdata function: the place whose next `count`
        normalized instructions equal the old ones, nearest to the local delta (None if absent)."""
        want = [t for _, t, _, _ in self.old.body(rva, rva + count * 15)[:count]]
        anchors = sorted(self.pairs.items())
        i = max(0, bisect.bisect_right([a for a, _ in anchors], rva) - 1)
        guess = rva + (anchors[i][1] - anchors[i][0])
        head = self.old.mem[rva:rva + 2]
        hits = []
        mem = self.new.mem
        lo = max(0, guess - radius)
        pos = mem.find(head, lo, guess + radius)
        while pos >= 0:
            got = [t for _, t, _, _ in self.new.body(pos, pos + count * 15)[:count]]
            self.new._bodies.pop((pos, pos + count * 15), None)
            if got == want:
                hits.append(pos)
            pos = mem.find(head, pos + 1, guess + radius)
        return min(hits, key=lambda h: abs(h - guess)) if hits else None, len(hits)

    def _match(self):
        old, new = self.old, self.new
        by_sig = defaultdict(list)
        for f in new.functions:
            by_sig[(new.signature(f), f[1] - f[0])].append(f)
        pending = []
        for f in old.functions:
            cands = by_sig.get((old.signature(f), f[1] - f[0]), [])
            if len(cands) == 1:
                self.pairs[f[0]] = cands[0][0]
            elif cands:
                pending.append((f, cands))
        anchors = sorted(self.pairs.items())
        keys = [a for a, _ in anchors]

        def local_delta(rva):
            i = max(0, bisect.bisect_right(keys, rva) - 1)
            return anchors[i][1] - anchors[i][0] if anchors else 0
        used = set(self.pairs.values())
        for f, cands in pending:  # repeated bodies: nearest to the local delta
            guess = f[0] + local_delta(f[0])
            best = min((c for c in cands if c[0] not in used), key=lambda c: abs(c[0] - guess), default=None)
            if best and abs(best[0] - guess) < 0x200:
                self.pairs[f[0]] = best[0]
                used.add(best[0])
        # changed bodies: between consecutive anchors, pair the leftovers in order by similarity
        anchors = sorted(self.pairs.items())
        old_free = [f for f in old.functions if f[0] not in self.pairs]
        new_free = [f for f in new.functions if f[0] not in used]
        new_starts = [f[0] for f in new_free]
        for f in old_free:
            guess = f[0] + local_delta(f[0])
            i = bisect.bisect_left(new_starts, guess)
            best, score = None, 0.0
            a = [t for _, t, _, _ in old.body(*f)]
            for g in new_free[max(0, i - 6):i + 6]:
                if g[0] in used:
                    continue
                b = [t for _, t, _, _ in new.body(*g)]
                if abs(len(a) - len(b)) > max(len(a), len(b)) * 0.6 + 4:
                    continue
                s = difflib.SequenceMatcher(None, a, b, autojunk=False).ratio()
                if s > score:
                    best, score = g, s
            if best and score >= 0.5:
                self.pairs[f[0]] = best[0]
                used.add(best[0])

    def _data_votes(self):
        votes = defaultdict(Counter)
        for o, n in self.pairs.items():
            fo, fn = self.old.function_of(o), self.new.function_of(n)
            a, b = self.old.body(*fo), self.new.body(*fn)
            sm = difflib.SequenceMatcher(None, [t for _, t, _, _ in a], [t for _, t, _, _ in b], autojunk=False)
            for tag, i1, i2, j1, j2 in sm.get_opcodes():
                if tag != "equal":
                    continue
                for k in range(i2 - i1):
                    x, y = a[i1 + k], b[j1 + k]
                    if x[2] == "rip" and y[2] == "rip" and not self.old.function_of(x[3]):
                        votes[x[3]][y[3]] += 1
        return votes

    def code(self, rva):
        """New RVA of an old code address: its function's partner plus the same offset, adjusted by alignment."""
        f = self.old.function_of(rva)
        if not f or f[0] not in self.pairs:
            return None
        n = self.pairs[f[0]]
        a, b = self.old.body(*f), self.new.body(*self.new.function_of(n))
        sm = difflib.SequenceMatcher(None, [t for _, t, _, _ in a], [t for _, t, _, _ in b], autojunk=False)
        idx = next((i for i, row in enumerate(a) if row[0] >= rva), None)
        if idx is None:
            return n + (rva - f[0])
        for tag, i1, i2, j1, j2 in sm.get_opcodes():
            if tag == "equal" and i1 <= idx < i2:
                return b[j1 + idx - i1][0] + (rva - a[idx][0])
        return None

    def datum(self, rva):
        """(new RVA, votes, how) of an old data address."""
        if rva in self.data:
            target, n = self.data[rva].most_common(1)[0]
            return target, n, "direct"
        keys = sorted(self.data)
        i = bisect.bisect_left(keys, rva)
        near = [k for k in keys[max(0, i - 4):i + 4] if abs(k - rva) <= 0x400]
        if not near:
            return None, 0, "none"
        deltas = Counter(self.data[k].most_common(1)[0][0] - k for k in near)
        delta, n = deltas.most_common(1)[0]
        return rva + delta, n, f"neighbours {len(near)}"

    def same(self, old_start):
        """(normalized equal, list of target mismatches) for a matched pair."""
        f = self.old.function_of(old_start)
        n = self.pairs.get(f[0])
        if n is None:
            return None, []
        a, b = self.old.body(*f), self.new.body(*self.new.function_of(n))
        if [t for _, t, _, _ in a] != [t for _, t, _, _ in b]:
            return False, []
        bad = []
        for x, y in zip(a, b):
            if x[2] == "br":
                fo = self.old.function_of(x[3])
                want = (self.pairs.get(fo[0]) + (x[3] - fo[0])) if fo and fo[0] in self.pairs else None
                if fo and fo[0] == f[0]:
                    want = n + (x[3] - f[0])
                if want is not None and want != y[3]:
                    bad.append((x[0], y[0], x[3], y[3], want))
            elif x[2] == "rip":
                fo = self.old.function_of(x[3])
                if fo:
                    want = self.pairs.get(fo[0], None)
                    want = want + (x[3] - fo[0]) if want is not None else None
                else:
                    want = self.datum(x[3])[0]
                if want is not None and want != y[3]:
                    bad.append((x[0], y[0], x[3], y[3], want))
        return True, bad

    def show(self, old_start):
        f = self.old.function_of(old_start)
        n = self.pairs.get(f[0])
        if n is None:
            print(f"; {f[0]:#x} has no partner")
            return
        g = self.new.function_of(n)
        a, b = self.old.body(*f), self.new.body(*g)
        print(f"; old {f[0]:#x}-{f[1]:#x} ({len(a)} ins)  new {g[0]:#x}-{g[1]:#x} ({len(b)} ins)")
        sm = difflib.SequenceMatcher(None, [t for _, t, _, _ in a], [t for _, t, _, _ in b], autojunk=False)

        def fmt(build, row):
            rva, text, kind, target = row
            note = ""
            if target is not None:
                note = f"  -> {target:#x}"
                if build.section(target) in (".rdata", ".data"):
                    m = re.match(rb"[ -~]{4,}", build.mem[target:target + 120])
                    if m and build.mem[target + len(m.group())] == 0:
                        note += f" {m.group().decode()!r}"
            return f"{rva:#08x}  {text}{note}"
        for tag, i1, i2, j1, j2 in sm.get_opcodes():
            if tag == "equal":
                continue
            print(f"@@ {tag} old[{i1}:{i2}] new[{j1}:{j2}]")
            for r in a[i1:i2]:
                print("- " + fmt(self.old, r))
            for r in b[j1:j2]:
                print("+ " + fmt(self.new, r))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--old", default=LEGACY, choices=sorted(BUILDS))
    ap.add_argument("--new", default="2.5.15", choices=sorted(BUILDS))
    ap.add_argument("--show", action="append", default=[], help="old function RVA: print the instruction diff")
    ap.add_argument("--json", help="write every pair and data vote")
    ap.add_argument("rvas", nargs="*")
    args = ap.parse_args()
    old, new = Build(args.old), Build(args.new)
    diff = Diff(old, new)
    moved = changed = 0
    for f in old.functions:
        if f[0] in diff.pairs:
            eq, bad = diff.same(f[0])
            if eq and not bad:
                moved += 1
            else:
                changed += 1
    print(f"{args.old} -> {args.new}: {len(old.functions)} / {len(new.functions)} .pdata functions, "
          f"{len(diff.pairs)} paired ({moved} same body, {changed} changed), "
          f"{len(old.functions) - len(diff.pairs)} old without partner, {len(diff.data)} data targets voted")
    for text in args.rvas:
        rva = int(text, 16)
        if old.section(rva) == ".text" and (not old.function_of(rva) or old.function_of(rva)[0] not in diff.pairs):
            hit, n = diff.locate(rva)
            f = old.function_of(rva)
            print(f"code {rva:#x} ({'fn ' + hex(f[0]) if f else 'outside .pdata'}) -> {hit:#x} by 24 normalized instructions ({n} hits)"
                  if hit is not None else f"code {rva:#x} -> ? (24 normalized instructions not found)")
        elif old.function_of(rva):
            f = old.function_of(rva)
            new_rva = diff.code(rva)
            eq, bad = diff.same(f[0])
            state = "same" if eq and not bad else ("targets differ" if eq else "body changed")
            g = diff.pairs.get(f[0])
            print(f"code {rva:#x} (fn {f[0]:#x}) -> {new_rva:#x} (fn {g:#x}) {state}" if new_rva is not None and g is not None
                  else f"code {rva:#x} (fn {f[0]:#x}) -> ? ({'fn ' + hex(g) if g else 'no partner'}) {state}")
            for x in bad[:8]:
                print(f"    target at {x[0]:#x}/{x[1]:#x}: old {x[2]:#x} new {x[3]:#x} expected {x[4]:#x}")
        else:
            target, n, how = diff.datum(rva)
            votes = dict(diff.data.get(rva, {}))
            extra = f" all {', '.join(f'{k:#x}:{v}' for k, v in votes.items())}" if len(votes) > 1 else ""
            print(f"data {rva:#x} ({old.section(rva)}) -> {target:#x} ({new.section(target)}) votes {n} {how}{extra}"
                  if target is not None else f"data {rva:#x} -> ? ({how})")
    for text in args.show:
        diff.show(int(text, 16))
    if args.json:
        rows = {"pairs": {f"{o:#x}": f"{n:#x}" for o, n in sorted(diff.pairs.items())},
                "data": {f"{k:#x}": {f"{t:#x}": c for t, c in v.items()} for k, v in sorted(diff.data.items())}}
        Path(args.json).write_text(json.dumps(rows, indent=1), encoding="utf-8")


if __name__ == "__main__":
    main()

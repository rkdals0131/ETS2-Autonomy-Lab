#!/usr/bin/env python3
"""Comment lint for hand-written production sources.

Comments may only state external constraints. Usage:
  lint_comments.py --diff [BASE]   added or changed comment lines against BASE (default HEAD), exit 1 on errors
  lint_comments.py --all [--report] [--strict-ratio]
"""
import argparse
import bisect
import re
import subprocess
import sys
from collections import Counter

EXTS = ('.c', '.cc', '.cpp', '.h', '.hpp', '.cs', '.py')
EXCLUDE = re.compile(r'^(ot/vendor/|apps/control/matlab/[^/]+/generated/|apps/replay/out/|research/|tests/)'
                     r'|(^|/)codegen/|(^|/)tests?/|_test\.cpp$|(^|/)test_[^/]*\.py$')
RULES = {
    'diary-ref': re.compile(r'\b(S\d{2}[a-z]?|P\d+-\d+[a-z]?|docs/\d+|43-\d+[a-z]?|contract C\d|before S\d{2})\b'),
    'cya-excuse': re.compile(r'\b(workaround|for now|copied|must match|keep in sync|kept in sync|in sync with|caller must'
                             r'|must stay|do not change without|good enough|should be fine|quick and dirty|kludge|hack)\b',
                             re.I),
}
EXTERNAL = re.compile(r'\bexternal:')
C_TOKENS = re.compile(r'''(?=[/"'@uULR])(?:(?P<lc>//[^\n]*)|(?P<bc>/\*.*?(?:\*/|\Z))'''
                      r'''|(?P<raw>\b(?:u8|[uUL])?R"(?P<d>[^()\\\s]{0,16})\(.*?\)(?P=d)")'''
                      r'''|(?P<tq>"""(?:.|\n)*?""")|(?P<vs>@"(?:[^"]|"")*")'''
                      r'''|(?P<s>"(?:\\.|[^"\\\n])*"?)|(?P<ch>(?<!\w)'(?:\\.|[^'\\\n])*'?))''', re.S)
PY_TOKENS = re.compile(r"""(?=[#\"'])(?:(?P<lc>#[^\n]*)|(?P<tq>'''.*?'''|\"\"\".*?\"\"\")"""
                       r"""|(?P<s>'(?:\\.|[^'\\\n])*'?|"(?:\\.|[^"\\\n])*"?))""", re.S)
RATIO_MIN_LINES, RATIO_MAX = 50, 0.30


def git(*args):
    return subprocess.run(['git', *args], capture_output=True, text=True, encoding='utf-8', check=True).stdout


def wanted(path):
    return path.endswith(EXTS) and not EXCLUDE.search(path)


def comments(path, src):
    """Line number -> comment text on that line (strings removed before matching)."""
    out = {}
    py = path.endswith('.py')
    starts = [0] + [m.end() for m in re.finditer('\n', src)]
    for m in (PY_TOKENS if py else C_TOKENS).finditer(src):
        kind = m.lastgroup if m.lastgroup != 'd' else 'raw'
        if kind not in ('lc', 'bc'):
            continue
        line = bisect.bisect_right(starts, m.start())
        cut = 1 if py else 2
        body = m.group()[2:-2] if kind == 'bc' and m.group().endswith('*/') else m.group()[cut:]
        for k, part in enumerate(body.split('\n')):
            out[line + k] = out.get(line + k, '') + ' ' + part
    return out


def check(path, lines_to_check=None):
    try:
        src = open(path, encoding='utf-8', errors='replace').read()
    except OSError:
        return [], None, []
    found, exempt = [], []
    cmt = comments(path, src)
    for line, text in sorted(cmt.items()):
        if lines_to_check is not None and line not in lines_to_check:
            continue
        for rule, rx in RULES.items():
            m = rx.search(text)
            if not m:
                continue
            if rule == 'cya-excuse' and EXTERNAL.search(text):
                exempt.append((path, line, text.strip()[:100]))
                continue
            found.append((path, line, rule, m.group(), text.strip()[:110]))
    nonblank = sum(1 for s in src.splitlines() if s.strip())
    lines = src.count('\n') + 1
    ratio = (sum(1 for t in cmt.values() if t.strip()) / nonblank) if nonblank else 0.0
    return found, (ratio if lines >= RATIO_MIN_LINES else None), exempt


def diff_targets(base):
    targets, cur = {}, None
    for row in git('diff', '-U0', '--no-color', base, '--').splitlines():
        if row.startswith('+++ '):
            cur = row[6:] if row.startswith('+++ b/') else None
            if cur and wanted(cur):
                targets.setdefault(cur, set())
            else:
                cur = None
        elif cur and row.startswith('@@'):
            m = re.match(r'@@ -\S+ \+(\d+)(?:,(\d+))? @@', row)
            start, count = int(m.group(1)), int(m.group(2) or 1)
            targets[cur].update(range(start, start + count))
    for path in git('ls-files', '--others', '--exclude-standard').splitlines():
        if wanted(path):
            targets[path] = None
    return targets


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    mode = ap.add_mutually_exclusive_group(required=True)
    mode.add_argument('--diff', nargs='?', const='HEAD', metavar='BASE')
    mode.add_argument('--all', action='store_true')
    ap.add_argument('--report', action='store_true', help='statistics per rule and file, exemptions; exit 0')
    ap.add_argument('--strict-ratio', action='store_true', help='comment ratio above 30%% is an error')
    a = ap.parse_args()
    sys.stdout.reconfigure(encoding='utf-8', errors='replace')
    targets = diff_targets(a.diff) if a.diff else {p: None for p in git('ls-files').splitlines() if wanted(p)}
    errors, ratios, exempt = [], [], []
    for path, lines in sorted(targets.items()):
        found, ratio, ex = check(path, lines)
        errors += found
        exempt += ex
        if ratio is not None and ratio > RATIO_MAX:
            ratios.append((ratio, path))
    level = 'error' if a.strict_ratio else 'warning'
    if a.report:
        per_rule = Counter(e[2] for e in errors)
        per_file = Counter(e[0] for e in errors)
        print(f'files {len(targets)}  ' + '  '.join(f'{r} {per_rule[r]}' for r in RULES) + f'  comment-ratio {len(ratios)}')
        print('\n== files with most findings')
        for path, n in per_file.most_common(25):
            print(f'{n:5d}  {path}')
        print(f'\n== comment ratio above {RATIO_MAX:.0%} ({RATIO_MIN_LINES}+ lines)')
        for ratio, path in sorted(ratios, reverse=True)[:25]:
            print(f'{ratio:6.1%}  {path}')
        print(f'\n== external: exemptions ({len(exempt)})')
        for path, line, text in exempt:
            print(f'{path}:{line}: {text}')
        return 0
    for path, line, rule, hit, text in errors:
        print(f'{path}:{line}: error: {rule} "{hit}": {text}')
    for ratio, path in sorted(ratios, reverse=True):
        print(f'{path}: {level}: comment-ratio {ratio:.1%} > {RATIO_MAX:.0%}')
    print(f'{len(errors)} error(s), {len(ratios)} comment-ratio {level}(s) in {len(targets)} file(s)', file=sys.stderr)
    return 1 if errors or (a.strict_ratio and ratios) else 0


if __name__ == '__main__':
    sys.exit(main())

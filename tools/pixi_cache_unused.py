#!/usr/bin/env python3
"""List (or delete) pixi package-cache entries that no environment on this volume links to.

pixi installs packages as hardlinks into the rattler cache, so a cache package none of whose files has a
second link is used by no environment here. Default: list them and their total size. --delete removes them.
Run it while no `pixi install` or `pixi update` is running.
"""
import argparse
import os
import shutil
import sys

DEFAULT = os.path.join(os.environ.get('LOCALAPPDATA', ''), 'rattler', 'cache', 'pkgs')


def package_size(path):
    total, linked = 0, False
    for folder, _, files in os.walk(path):
        for name in files:
            try:
                st = os.stat(os.path.join(folder, name), follow_symlinks=False)
            except OSError:
                continue
            total += st.st_size
            linked = linked or st.st_nlink > 1
    return total, linked


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--cache', default=DEFAULT, help=f'rattler pkgs folder (default {DEFAULT})')
    ap.add_argument('--delete', action='store_true', help='delete the unlinked packages')
    a = ap.parse_args()
    sys.stdout.reconfigure(encoding='utf-8', errors='replace')
    unused, used_bytes = [], 0
    for entry in os.scandir(a.cache):
        if not entry.is_dir():
            continue
        size, linked = package_size(entry.path)
        if linked:
            used_bytes += size
        else:
            unused.append((size, entry.path))
    unused.sort(reverse=True)
    free = sum(s for s, _ in unused)
    for size, path in unused:
        print(f'{size / 1e6:9.1f} MB  {os.path.basename(path)}')
    print(f'{len(unused)} unlinked packages, {free / 1e9:.2f} GB; linked packages {used_bytes / 1e9:.2f} GB')
    if a.delete:
        for _, path in unused:
            shutil.rmtree(path, ignore_errors=True)
        print('deleted')
    return 0


if __name__ == '__main__':
    sys.exit(main())

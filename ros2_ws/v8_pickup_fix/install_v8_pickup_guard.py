#!/usr/bin/env python3
"""Install a tested V8-only pickup guard, without touching URDF, Nav2, or V9.
Run from extracted fix directory. Fails closed if original V8 source differs.
"""
from datetime import datetime
from pathlib import Path
import argparse
import hashlib
import shutil
import sys

ORIGINAL_SHA256 = {
    'wall_e_v8/mission_core.py': '4bdc4373f4649e0dbf6212ac7eb1ca35d5d2a95e81e6f5b899a5600946c7705c',
    'wall_e_v8/vision_collect_node.py': 'b08f63c64d5c2c6ea88ad33ec0ffde4b75f0b0cec4ef87969c367be6cf4195d1',
    'test/test_mission_core.py': '2dd789f6428463c7b2ce116d467272159b9d2462de0bc55452e2679728ecc57f',
}

p = argparse.ArgumentParser()
p.add_argument('--restore', action='store_true')
args = p.parse_args()
workspace = Path.home() / 'wall_e_ws'
project = workspace / 'src/wall_e_v8'
source = Path(__file__).resolve().parent / 'src/wall_e_v8'
backups = Path.home() / 'wall_e_ws_backups/v8_pickup_guard'
files = [Path(x) for x in ORIGINAL_SHA256]

if args.restore:
    snapshots = sorted(x for x in backups.glob('*') if x.is_dir())
    if not snapshots:
        sys.exit('No V8 pickup-guard backup exists. Nothing changed.')
    latest = snapshots[-1]
    for item in files:
        backup_file = latest / item
        if not backup_file.is_file():
            sys.exit(f'Restore stopped: missing {backup_file}')
    for item in files:
        dest = project / item
        dest.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(latest / item, dest)
    print('Restored V8 files from', latest)
    exit(0)

for item in files:
    dest = project / item
    new = source / item
    if not dest.is_file() or not new.is_file():
        sys.exit(f'Missing source or patch file: {item}; no changes made.')
    current = hashlib.sha256(dest.read_bytes()).hexdigest()
    if current != ORIGINAL_SHA256[str(item)]:
        if dest.read_bytes() == new.read_bytes():
            print(f'Already patched: {item}')
        else:
            sys.exit(f'V8 source differs from expected version: {dest}. '
                     'No files changed. Do not overwrite manually.')

if all((project / f).read_bytes() == (source / f).read_bytes() for f in files):
    print('Already installed. No changes made.')
    exit(0)

snapshot = backups / datetime.now().strftime('%Y%m%d_%H%M%S_%f')
for item in files:
    target = snapshot / item
    target.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(project / item, target)
for item in files:
    shutil.copy2(source / item, project / item)
print('V8 ground-truth pickup guard installed; backup at', snapshot)
print('Robot geometry, Nav2 tuning, and acceleration were NOT modified.')

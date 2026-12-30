#!/usr/bin/env python3
"""Conservative Nav2 velocity tuning for the existing ROS 2 Jazzy WALL-E arena.

Run from an extracted package at ~/wall_e_ws/speed_tuning_v4/.
Changes ONLY nav2_trash_params.yaml; refuses unexpected previous values.
"""

from __future__ import annotations

import argparse
import ast
import difflib
import os
from pathlib import Path
import re
import shutil
import stat
import tempfile
from datetime import datetime

WORKSPACE = Path(__file__).resolve().parent.parent
CONFIG = WORKSPACE / 'src/wall_e_description/config/nav2_trash_params.yaml'

# Path in YAML mapping -> (expected working version, new tuning).
TUNING = {
    ('controller_server', 'ros__parameters', 'FollowPath', 'desired_linear_vel'):
        (0.16, 0.20),
    ('controller_server', 'ros__parameters', 'FollowPath', 'rotate_to_heading_angular_vel'):
        (0.45, 0.50),
    ('behavior_server', 'ros__parameters', 'max_rotational_vel'):
        (0.55, 0.60),
    ('velocity_smoother', 'ros__parameters', 'max_velocity'):
        ([0.16, 0.0, 0.55], [0.20, 0.0, 0.60]),
    ('velocity_smoother', 'ros__parameters', 'min_velocity'):
        ([-0.08, 0.0, -0.55], [-0.08, 0.0, -0.60]),
    ('velocity_smoother', 'ros__parameters', 'max_accel'):
        ([0.4, 0.0, 1.0], [0.55, 0.0, 1.3]),
    ('velocity_smoother', 'ros__parameters', 'max_decel'):
        ([-0.4, 0.0, -1.0], [-0.55, 0.0, -1.3]),
}

KEY_PATTERN = re.compile(r'^( *)([A-Za-z0-9_]+):([ \t]*)(.*?)(\r?\n?)$')


def numeric_value(value: str):
    text = value.split('#', 1)[0].strip()
    try:
        parsed = ast.literal_eval(text)
    except (SyntaxError, ValueError):
        return text
    if isinstance(parsed, (float, int, list)):
        return parsed
    return text


def revised_config(source: str):
    lines = source.splitlines(keepends=True)
    stack = []
    seen = set()
    changed = []
    errors = []
    updated = []
    for line in lines:
        match = KEY_PATTERN.match(line)
        if not match:
            updated.append(line)
            continue
        indent, key, spaces, value, ending = match.groups()
        level = len(indent)
        while stack and stack[-1][0] >= level:
            stack.pop()
        path = tuple(k for _, k in stack) + (key,)
        if path in TUNING:
            if path in seen:
                errors.append(f'Duplicate setting: {"/".join(path)}')
            seen.add(path)
            old, new = TUNING[path]
            current = numeric_value(value)
            if current == new:
                updated.append(line)
            elif current != old:
                errors.append(f'Unexpected value for {"/".join(path)}: {current!r}; expected {old!r}.')
                updated.append(line)
            else:
                suffix = '  #' + value.split('#', 1)[1] if '#' in value else ''
                formatted = repr(new) if isinstance(new, list) else str(new)
                updated.append(f'{indent}{key}:{spaces}{formatted}{suffix}{ending}')
                changed.append('/'.join(path))
        else:
            updated.append(line)
        # Mapping nodes are paths, scalar leaves are not.
        if not value.strip() or value.lstrip().startswith('#'):
            stack.append((level, key))
    for path in TUNING:
        if path not in seen:
            errors.append(f'Setting missing from configuration: {"/".join(path)}')
    return ''.join(updated), changed, errors


def restore():
    candidates = sorted(CONFIG.parent.glob(CONFIG.name + '.bak.v4_*'))
    if not candidates:
        raise SystemExit('No V4 backup found. Nothing restored.')
    backup = candidates[-1]
    current = CONFIG.parent / (CONFIG.name + '.before_restore_' + datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    shutil.copy2(CONFIG, current)
    shutil.copy2(backup, CONFIG)
    print(f'Restored from: {backup}')
    print(f'Previous version retained at: {current}')
    print('Rebuild and restart Gazebo to load the restored settings.')


def apply(dry_run: bool):
    if not CONFIG.is_file():
        raise SystemExit(f'Cannot find the Nav2 YAML file: {CONFIG}')
    original = CONFIG.read_text(encoding='utf-8')
    new_text, changed, errors = revised_config(original)
    if errors:
        print('No files changed; refusing to overwrite unexpected configuration values:')
        for error in errors:
            print(' -', error)
        raise SystemExit(2)
    if not changed:
        print('All V4 speed parameters are already present; no changes required.')
        return
    print('Speed tuning differences:')
    print(''.join(difflib.unified_diff(original.splitlines(True), new_text.splitlines(True),
                                       fromfile='before/Nav2', tofile='V4/Nav2')))
    if dry_run:
        print('Dry-run only: no files changed.')
        return
    backup = CONFIG.parent / (CONFIG.name + '.bak.v4_' + datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    shutil.copy2(CONFIG, backup)
    mode = stat.S_IMODE(CONFIG.stat().st_mode)
    temp_name = None
    try:
        with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', dir=CONFIG.parent,
                                         prefix='.nav2_speed_v4_', delete=False) as f:
            temp_name = f.name
            f.write(new_text)
            f.flush()
            os.fsync(f.fileno())
        os.chmod(temp_name, mode)
        os.replace(temp_name, CONFIG)
    except Exception:
        if temp_name and os.path.exists(temp_name):
            os.unlink(temp_name)
        raise
    print(f'Updated exactly {len(changed)} parameters in: {CONFIG}')
    print(f'Working V3 configuration safely backed up at: {backup}')
    print('Rebuild and restart Gazebo for the new speed settings.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    action = parser.add_mutually_exclusive_group()
    action.add_argument('--dry-run', action='store_true', help='Preview changes without writing.')
    action.add_argument('--restore', action='store_true', help='Restore newest V4 backup of config.')
    args = parser.parse_args()
    if args.restore:
        restore()
    else:
        apply(dry_run=args.dry_run)


if __name__ == '__main__':
    main()

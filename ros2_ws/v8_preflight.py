#!/usr/bin/env python3
"""Read-only checks. Run from ~/wall_e_ws after extracting V8."""
from pathlib import Path
import sys

ROOT = Path.cwd()
files = [
    'src/wall_e_description/launch/trash_nav2_v7_base.launch.py',
    'src/wall_e_vision/wall_e_vision/color_vision_node.py',
    'src/wall_e_vision/wall_e_vision/vision_core.py',
    'src/wall_e_vision/wall_e_vision/map_localizer_node.py',
    'src/wall_e_vision/resource/wall_e_vision',
    'src/wall_e_vision/setup.cfg',
    'src/wall_e_v7/wall_e_v7/vision_targets.py',
    'src/wall_e_v8/resource/wall_e_v8',
    'src/wall_e_v8/setup.cfg',
    'src/wall_e_v8/launch/vision_collect.launch.py',
]
missing = [file for file in files if not (ROOT / file).is_file()]
for file in files:
    print(('MISSING' if file in missing else 'OK     ') + '  ' + file)
if not missing:
    base = (ROOT / files[0]).read_text()
    if "executable='nav2_trash_mission'" in base:
        print('ERROR: V7 base still contains the fixed-coordinate mission!')
        sys.exit(1)
print('\n' + ('FAIL: restore missing dependencies before building.' if missing else
              'PASS: source files and fixed-target-free launch exist.'))
sys.exit(1 if missing else 0)

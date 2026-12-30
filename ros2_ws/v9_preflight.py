#!/usr/bin/env python3
"""Read-only prerequisite checks, without touching any existing versions."""
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

root=Path.cwd()
files = [
    'src/wall_e_description/urdf/wall_e.urdf.xacro',
    'src/wall_e_description/urdf/wall_e_v9.urdf.xacro',
    'src/wall_e_description/worlds/trash_sorting_v9.sdf',
    'src/wall_e_description/config/controllers_v9.yaml',
    'src/wall_e_description/launch/trash_nav2_v9_base.launch.py',
    'src/wall_e_v7/wall_e_v7/vision_targets.py',
    'src/wall_e_vision/wall_e_vision/vision_core.py',
    'src/wall_e_vision/wall_e_vision/color_vision_node.py',
    'src/wall_e_vision/wall_e_vision/map_localizer_node.py',
    'src/wall_e_v9/launch/vision_sort.launch.py',
    'src/wall_e_v9/wall_e_v9/mission_core.py',
    'src/wall_e_v9/wall_e_v9/vision_sort_node.py',
    'src/wall_e_v9/resource/wall_e_v9',
    'src/wall_e_v9/setup.cfg',
]
missing=[]
for f in files:
    p=root/f
    print(('OK     ' if p.is_file() else 'MISSING')+'  '+f)
    if not p.is_file():missing.append(f)
if not missing:
    ET.parse(root/'src/wall_e_description/urdf/wall_e_v9.urdf.xacro')
    ET.parse(root/'src/wall_e_description/worlds/trash_sorting_v9.sdf')
    base=(root/'src/wall_e_description/launch/trash_nav2_v9_base.launch.py').read_text()
    if "executable='nav2_trash_mission'" in base:
        print('FAIL: fixed-target Nav2 mission still present.');sys.exit(1)
print('PASS: files present and no old mission in V9' if not missing else 'FAIL: source missing')
sys.exit(1 if missing else 0)

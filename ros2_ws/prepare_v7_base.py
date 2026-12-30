"""Create V7-only base launch from *your* working Nav2 launch, untouched.

Fails safely if the mission stanza is different from the expected version.
"""
from pathlib import Path
import argparse
import shutil

HERE = Path(__file__).resolve().parent
BASE_DIR = HERE / 'src' / 'wall_e_description' / 'launch'
SOURCE_NAME = 'trash_nav2.launch.py'
DEST_NAME = 'trash_nav2_v7_base.launch.py'

FIXED_MISSION = """        # Nav2 action client waits for map->odom->base_link and action server.
        TimerAction(
            period=16.0,
            actions=[Node(
                package='wall_e_nav2', executable='nav2_trash_mission',
                name='wall_e_nav2_trash_mission',
                parameters=[{'use_sim_time': True}],
                output='screen'
            )]
        ),
"""


def derive(base):
    if base.count(FIXED_MISSION) != 1:
        raise ValueError('Cannot safely identify original fixed-target mission. No files changed.')
    result = base.replace(FIXED_MISSION,
                          '        # V7: fixed-coordinate mission intentionally NOT started.\n')
    compile(result, DEST_NAME, 'exec')
    assert "executable='nav2_trash_mission'" not in result
    return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--dry-run', action='store_true')
    parser.add_argument('--workspace', type=Path, default=Path.home() / 'wall_e_ws')
    args = parser.parse_args()
    launchdir = args.workspace / 'src' / 'wall_e_description' / 'launch'
    source, dest = launchdir / SOURCE_NAME, launchdir / DEST_NAME
    result = derive(source.read_text())
    if args.dry_run:
        print('PASS: original launch recognized. Will create only:', dest)
    else:
        if dest.exists():
            raise FileExistsError(f'{dest} already exists; refusing to overwrite it')
        dest.write_text(result)
        print('Created:', dest)
        print('Original launch preserved:', source)


if __name__ == '__main__':
    main()

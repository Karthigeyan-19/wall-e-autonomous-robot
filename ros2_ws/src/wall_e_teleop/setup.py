from setuptools import find_packages, setup

package_name = 'wall_e_teleop'


setup(

    name=package_name,

    version='0.0.0',

    packages=find_packages(
        exclude=['test']
    ),

    data_files=[

        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name]
        ),

        (
            'share/' + package_name,
            ['package.xml']
        ),

    ],

    install_requires=[
        'setuptools'
    ],

    zip_safe=True,

    maintainer='karthigeyan',

    maintainer_email='karthigeyan@example.com',

    description=(
        'Keyboard teleoperation and '
        'LiDAR obstacle safety for Wall-E'
    ),

    license='Apache-2.0',

    entry_points={

        'console_scripts': [

            'keyboard_teleop = '
            'wall_e_teleop.keyboard_teleop:main',

            'obstacle_stop = '
            'wall_e_teleop.obstacle_stop:main',

        ],

    },

)

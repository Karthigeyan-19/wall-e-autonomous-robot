from setuptools import setup

package_name = 'wall_e_nav2'
setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='karthigeyan',
    maintainer_email='karthigeyan@example.com',
    description='Nav2 autonomous navigation to known litter in WALL-E Gazebo',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'nav2_trash_mission = wall_e_nav2.nav2_trash_mission:main',
        ],
    },
)

from setuptools import setup

package_name = 'wall_e_v7'
setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/vision_nav.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='WALL-E project',
    maintainer_email='maintainer@example.com',
    description='V7 camera-based projected target to Nav2 goal experiment',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'vision_nav = wall_e_v7.vision_nav_node:main',
    ]},
)

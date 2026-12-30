from setuptools import setup

package_name = 'wall_e_vision'
setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/vision_observe.launch.py', 'launch/vision_localize.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='WALL-E project',
    maintainer_email='maintainer@example.com',
    description='Read-only simulated colored-litter camera observations for WALL-E',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'color_vision = wall_e_vision.color_vision_node:main',
            'map_localizer = wall_e_vision.map_localizer_node:main',
        ],
    },
)

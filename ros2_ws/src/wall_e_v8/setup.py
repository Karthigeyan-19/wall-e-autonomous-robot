from setuptools import setup

package_name = 'wall_e_v8'
setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/vision_collect.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='WALL-E project',
    maintainer_email='maintainer@example.com',
    description='V8 camera-based autonomous trash collection (virtual Gazebo removal)',
    license='Apache-2.0',
    entry_points={'console_scripts': ['vision_collect = wall_e_v8.vision_collect_node:main']},
)

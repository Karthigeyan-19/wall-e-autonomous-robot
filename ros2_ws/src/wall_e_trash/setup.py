from setuptools import setup

package_name = 'wall_e_trash'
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
    description='Autonomous simulated trash collection in a known Gazebo arena',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'trash_mission = wall_e_trash.trash_mission:main',
            'camera_color_detector = wall_e_trash.camera_color_detector:main',
        ],
    },
)

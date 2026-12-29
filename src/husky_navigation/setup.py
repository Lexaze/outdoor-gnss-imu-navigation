from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'husky_navigation'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{package_name}']),
        (f'share/{package_name}', ['package.xml']),
    ] + [
        (os.path.join('share', package_name, d), glob(f'{d}/*'))
        for d in ('config', 'launch', 'missions', 'rviz', 'urdf')
    ],
    install_requires=['setuptools', 'numpy'],
    zip_safe=True,
    maintainer='Outdoor GNSS-IMU Navigation Team (Person 3)',
    maintainer_email='team@example.com',
    description='Nav2 terrain-aware waypoint navigation for Husky A200.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'waypoint_mission = husky_navigation.waypoint_mission:main',
        ],
    },
)

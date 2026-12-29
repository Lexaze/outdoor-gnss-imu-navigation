from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'terrain_perception'

data_files = [
    ('share/ament_index/resource_index/packages', [f'resource/{package_name}']),
    (f'share/{package_name}', ['package.xml']),
    (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
]

if os.path.isdir('launch'):
    data_files.append((os.path.join('share', package_name, 'launch'), glob('launch/*.py')))
if os.path.isdir('rviz'):
    data_files.append((os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')))
if os.path.isdir('worlds'):
    data_files.append((os.path.join('share', package_name, 'worlds'), glob('worlds/*.sdf')))

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=data_files,
    install_requires=['setuptools', 'numpy', 'scipy'],
    zip_safe=True,
    maintainer='Outdoor GNSS-IMU Navigation Team (Person 2)',
    maintainer_email='team@example.com',
    description='3D LiDAR terrain perception and traversability mapping for Husky A200.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'terrain_perception_node = terrain_perception.terrain_perception_node:main',
            'synthetic_lidar_node = terrain_perception.synthetic_lidar_node:main',
            'evaluate_terrain = terrain_perception.evaluate:main',
        ],
    },
)

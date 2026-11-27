from setuptools import setup
from glob import glob
import os

package_name = 'kitti_lidar_slam'

setup(
    name=package_name,
    version='0.0.1',

    packages=[package_name],

    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name]
        ),
        (
            'share/' + package_name,
            ['package.xml']
        ),
        (
            os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')
        ),
        (
            os.path.join('share', package_name, 'config'),
            glob('config/*.yaml')
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,

    maintainer='yokota',
    maintainer_email='user@example.com',

    description='KITTI LiDAR SLAM with RTAB-Map',
    license='Apache-2.0',

    entry_points={
        'console_scripts': [],
    },
)
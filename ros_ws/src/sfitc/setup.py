from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'sfitc'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Mehmetmrtgl',
    maintainer_email='mehmetmrt1999@gmail.com',
    description='GPU-accelerated iterative stereo-camera and LiDAR depth fusion.',
    license='GPL-3.0-only',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'lu = sfitc.lu:main',
            'pg = sfitc.pg:main',
            'pg_bulut = sfitc.pg_bulut:main',
            'lidar_halka = sfitc.lidar_halka:main',
            'ideal_lidar = sfitc.ideal_lidar:main',
            'odom_tf = sfitc.odom_tf:main',
        ],
    },
)

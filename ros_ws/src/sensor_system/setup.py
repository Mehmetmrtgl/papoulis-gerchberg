from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'sensor_system'

setup(
    name=package_name,
    version='0.0.0',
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
    description='Tez pipeline yardımcı düğümleri: senkronizasyon, ArNav odometrisi, quaternion normalizasyonu.',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'meas_topic_stats = sensor_system.meas_topic_stats:main',
            'arnav_imu_combiner = sensor_system.arnav_imu_combiner:main',
            'odom_child_frame_fixer = sensor_system.odom_child_frame_fixer:main',
            'quat_normalizer = sensor_system.quat_normalizer:main',
        ],
    },
)

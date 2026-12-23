# SPDX-FileCopyrightText: 2026 Takumi Yokoyama
# SPDX-License-Identifier: BSD-3-Clause

from setuptools import find_packages, setup

package_name = 'gnss_imu_fusion'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Takumi Yokoyama',
    maintainer_email='s25c1126MY@chibatech.ac.jp',
    description='Position estimation using GNSS and IMU sensor fusion.',
    license='BSD-3-Clause',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'fusion_node = gnss_imu_fusion.fusion_node:main',
        ],
    },
)

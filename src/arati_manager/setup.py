from setuptools import setup, find_packages
import os
from glob import glob

package_name = 'arati_manager'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'),
            glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools', 'pymavlink'],
    zip_safe=True,
    maintainer='Muhammad Fahim Faisal',
    description='AUV manager node -- MAVLink connection, live logger, /arati/move action server',
    license='MIT',
    entry_points={
        'console_scripts': [
            'start            = arati_manager.auv_manager_node:main',
            'auv_manager      = arati_manager.auv_manager_node:main',  # kept for compat
            'auv_manager_node = arati_manager.auv_manager_node:main',  # kept for compat
            'bringup_check    = arati_manager.bringup_check:main',
            'connect          = arati_manager.srot_connect:main',
            'dash             = arati_manager.dash:main',
            'flare_order      = arati_manager.flare_order_send:main',
            'autotune         = arati_manager.srot_autotune:main',
        ],
    },
)

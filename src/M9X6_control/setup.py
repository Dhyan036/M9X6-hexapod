import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'M9X6_control'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Dhyanesh',
    maintainer_email='Dhyan036@users.noreply.github.com',
    description='Inverse kinematics, tripod gait controller and joint relay for the M9X6 hexapod',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'hexapod_ik_node = M9X6_control.hexapod_ik_node:main',
            'gait_controller_node = M9X6_control.gait_controller_node:main',
            'joint_cmd_relay    = M9X6_control.joint_cmd_relay:main'
        ],
    },
)

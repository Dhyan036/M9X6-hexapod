import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'M9X6_hardware'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Dhyanesh',
    maintainer_email='Dhyan036@users.noreply.github.com',
    description='Hardware interface package for M9X6 hexapod — ros2_control SystemInterface + Pico UART serial bridge',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'pico_serial_bridge = M9X6_hardware.pico_serial_bridge:main',
            'hexapod_hardware_interface = M9X6_hardware.hexapod_hardware_interface:main',
            'servo_gui = M9X6_hardware.servo_gui:main',
            'leg_sequence = M9X6_hardware.leg_sequence:main',
            'static_joint_states = M9X6_hardware.static_joint_states:main',
        ],
    },
)

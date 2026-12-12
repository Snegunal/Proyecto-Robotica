from setuptools import find_packages, setup
from glob import glob
import os
package_name = 'pincher_control'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    package_data={'': ['py.typed']},
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='emmanuelbm',
    maintainer_email='emmanuelbm@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'control_servo = pincher_control.control_servo:main',
            'pincher_gui = pincher_control.pincher_gui:main',
            'scan_dynamixel = pincher_control.scan_dynamixel:main',
        ],
    },
)

import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'festival_comms'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Ella',
    maintainer_email='ella@example.com',
    description='Communication bridge between drone and ground robot',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'bridge = festival_comms.bridge:main',
            'fake_drone = festival_comms.fake_drone:main',
            'fake_robot = festival_comms.fake_robot:main',
            'sos_beacon = festival_comms.sos_beacon:main',
        ],
    },
)

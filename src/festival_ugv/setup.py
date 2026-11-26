from setuptools import find_packages, setup

package_name = 'festival_ugv'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='alayham',
    maintainer_email='Alayham.aw.1@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'go_to_goal = festival_ugv.go_to_goal:main',
            'incident_responder = festival_ugv.incident_responder:main',
            'cargo_display = festival_ugv.cargo_display:main',
        ],
    },
)

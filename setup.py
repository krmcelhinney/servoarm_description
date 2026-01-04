"""Setup script for servoarm_description package."""

import os
from glob import glob
from setuptools import setup, find_packages

package_name = 'servoarm_description'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        # Install package.xml
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),

        # Install URDF files
        (os.path.join('share', package_name, 'urdf'),
            glob('urdf/*.urdf') + glob('urdf/*.xacro') + glob('*.urdf')),

        # Install mesh files
        (os.path.join('share', package_name, 'meshes'),
            glob('meshes/*.stl') + glob('meshes/*.dae') + glob('meshes/*.obj')),

        # Install launch files (if any exist)
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.py') + glob('launch/*.xml') + glob('launch/*.yaml')),

        # Install config files (if any exist)
        (os.path.join('share', package_name, 'config'),
            glob('config/*.yaml') + glob('config/*.yml')),
    ],
    install_requires=[
        'setuptools',
    ],
    zip_safe=True,
    maintainer='Ken McElhinney',
    maintainer_email='krmcelhinney@gmail.com',
    description='6DOF servo robot arm URDF and PCA9685 hardware driver for ROS 2',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            # Main servo driver node
            'servo_driver = servoarm_description.servo_driver:main',
        ],
    },
)

"""Setup script for servoarm_description package."""

import os
from glob import glob
from setuptools import setup, find_packages

package_name = 'servoarm_description'


def package_files(directory):
    """Recursively collect all files in a directory for data_files."""
    paths = []
    for (path, directories, filenames) in os.walk(directory):
        for filename in filenames:
            file_path = os.path.join(path, filename)
            install_path = os.path.join('share', package_name, path)
            # Find existing entry or create new one
            found = False
            for i, (dest, files) in enumerate(paths):
                if dest == install_path:
                    paths[i][1].append(file_path)
                    found = True
                    break
            if not found:
                paths.append((install_path, [file_path]))
    return paths


# Collect all data files
data_files = [
    # Ament index resource marker
    ('share/ament_index/resource_index/packages',
        ['resource/' + package_name]),
    # Package manifest
    ('share/' + package_name, ['package.xml']),
]

# Add directories - use explicit file lists to ensure all files are included
# URDF files
urdf_files = glob('urdf/*.urdf') + glob('urdf/*.xacro')
if urdf_files:
    data_files.append((os.path.join('share', package_name, 'urdf'), urdf_files))

# Also include root-level URDF if present
root_urdf = glob('*.urdf')
if root_urdf:
    data_files.append((os.path.join('share', package_name, 'urdf'), root_urdf))

# Mesh files - include ALL mesh formats
mesh_files = (
    glob('meshes/*.stl') +
    glob('meshes/*.STL') +
    glob('meshes/*.dae') +
    glob('meshes/*.DAE') +
    glob('meshes/*.obj') +
    glob('meshes/*.OBJ')
)
if mesh_files:
    data_files.append((os.path.join('share', package_name, 'meshes'), mesh_files))

# Launch files
launch_files = glob('launch/*.py') + glob('launch/*.xml') + glob('launch/*.yaml')
if launch_files:
    data_files.append((os.path.join('share', package_name, 'launch'), launch_files))

# RViz config files
rviz_files = glob('rviz/*.rviz')
if rviz_files:
    data_files.append((os.path.join('share', package_name, 'rviz'), rviz_files))

# Config/param files
config_files = glob('config/*.yaml') + glob('config/*.yml')
if config_files:
    data_files.append((os.path.join('share', package_name, 'config'), config_files))

# MoveIt config files (in config/moveit/)
moveit_config_files = (
    glob('config/moveit/*.yaml') +
    glob('config/moveit/*.yml') +
    glob('config/moveit/*.srdf')
)
if moveit_config_files:
    data_files.append((os.path.join('share', package_name, 'config', 'moveit'), moveit_config_files))

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=data_files,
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
            'servo_driver = servoarm_description.servo_driver:main',
        ],
    },
)

"""Setup script for servoarm_description package."""

import os
from glob import glob
from setuptools import setup, find_packages

package_name = 'servoarm_description'


def get_data_files():
    """
    Build the data_files list for ROS 2 ament_python package.

    This function explicitly collects all files that need to be installed
    to the share directory, using os.path.join for cross-platform compatibility.
    """
    data_files = []

    # Required: Ament index resource marker
    data_files.append((
        os.path.join('share', 'ament_index', 'resource_index', 'packages'),
        [os.path.join('resource', package_name)]
    ))

    # Required: Package manifest
    data_files.append((
        os.path.join('share', package_name),
        ['package.xml']
    ))

    # Launch files (*.py, *.xml, *.yaml)
    launch_files = (
        glob(os.path.join('launch', '*.py')) +
        glob(os.path.join('launch', '*.xml')) +
        glob(os.path.join('launch', '*.yaml'))
    )
    if launch_files:
        data_files.append((
            os.path.join('share', package_name, 'launch'),
            launch_files
        ))

    # URDF files from urdf/ directory
    urdf_files = (
        glob(os.path.join('urdf', '*.urdf')) +
        glob(os.path.join('urdf', '*.xacro'))
    )
    if urdf_files:
        data_files.append((
            os.path.join('share', package_name, 'urdf'),
            urdf_files
        ))

    # Root-level URDF files (if any)
    root_urdf_files = glob('*.urdf')
    if root_urdf_files:
        data_files.append((
            os.path.join('share', package_name, 'urdf'),
            root_urdf_files
        ))

    # Mesh files (STL, DAE, OBJ - case insensitive)
    mesh_files = (
        glob(os.path.join('meshes', '*.stl')) +
        glob(os.path.join('meshes', '*.STL')) +
        glob(os.path.join('meshes', '*.dae')) +
        glob(os.path.join('meshes', '*.DAE')) +
        glob(os.path.join('meshes', '*.obj')) +
        glob(os.path.join('meshes', '*.OBJ'))
    )
    if mesh_files:
        data_files.append((
            os.path.join('share', package_name, 'meshes'),
            mesh_files
        ))

    # RViz config files
    rviz_files = glob(os.path.join('rviz', '*.rviz'))
    if rviz_files:
        data_files.append((
            os.path.join('share', package_name, 'rviz'),
            rviz_files
        ))

    # Config files in config/ root
    config_root_files = (
        glob(os.path.join('config', '*.yaml')) +
        glob(os.path.join('config', '*.yml'))
    )
    if config_root_files:
        data_files.append((
            os.path.join('share', package_name, 'config'),
            config_root_files
        ))

    # MoveIt config files in config/moveit/
    moveit_config_files = (
        glob(os.path.join('config', 'moveit', '*.yaml')) +
        glob(os.path.join('config', 'moveit', '*.yml')) +
        glob(os.path.join('config', 'moveit', '*.srdf')) +
        glob(os.path.join('config', 'moveit', '*.xml'))
    )
    if moveit_config_files:
        data_files.append((
            os.path.join('share', package_name, 'config', 'moveit'),
            moveit_config_files
        ))

    return data_files


setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=get_data_files(),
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

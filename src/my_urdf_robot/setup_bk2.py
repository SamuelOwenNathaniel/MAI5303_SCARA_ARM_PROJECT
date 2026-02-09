from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'my_urdf_robot'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        # Required for ROS package discovery
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),

        # Package metadata
        ('share/' + package_name, ['package.xml']),

        # Install launch files
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')),

        # Install URDF files
        (os.path.join('share', package_name, 'urdf'),
            glob('urdf/*.urdf')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='root',
    maintainer_email='root@todo.todo',
    description='URDF visualization package',
    license='Apache License 2.0',
)

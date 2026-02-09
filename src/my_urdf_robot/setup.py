from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'my_urdf_robot'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        # REQUIRED: package index
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),

        # REQUIRED: package.xml
        ('share/' + package_name, ['package.xml']),

        # Launch files
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')),

        # URDF files
        (os.path.join('share', package_name, 'urdf'),
            glob('urdf/*.urdf')),

        #  YAML
        (os.path.join('share', package_name, 'config'),
            glob('config/*.yaml')),
        #World
        (os.path.join('share', package_name, 'worlds'),
            glob('worlds/*.sdf')),
        
        # Install mesh files
        (os.path.join('share', package_name, 'urdf', 'meshes'),
            glob('urdf/meshes/*.stl')),

    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='root',
    maintainer_email='root@todo.todo',
    description='URDF + ros2_control demo',
    license='Apache License 2.0',
)

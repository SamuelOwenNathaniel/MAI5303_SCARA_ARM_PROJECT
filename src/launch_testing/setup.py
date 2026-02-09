from setuptools import find_packages, setup

package_name = 'launch_testing'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
    	('share/ament_index/resource_index/packages',
        	['resource/launch_testing']),
    	('share/launch_testing', ['package.xml']),
    	('share/launch_testing/launch', ['launch/turtlesim_launch.py']),
],

    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='root',
    maintainer_email='root@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
        ],
    },
)

from launch import LaunchDescription
from launch.actions import (
    IncludeLaunchDescription,
    TimerAction,
    ExecuteProcess,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os
import tempfile


def generate_launch_description():

    # --------------------------------------------------
    # Package paths
    # --------------------------------------------------
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')
    pkg_my_robot = get_package_share_directory('my_urdf_robot')

    urdf_path = os.path.join(pkg_my_robot, 'urdf', 'simple_robot.urdf')
    controllers_yaml = os.path.join(pkg_my_robot, 'config', 'controllers.yaml')
    world_path = os.path.join(pkg_my_robot, 'worlds', 'empty.world.sdf')

    # --------------------------------------------------
    # Load and patch URDF
    # --------------------------------------------------
    with open(urdf_path, 'r') as f:
        robot_description = f.read()

    robot_description = robot_description.replace(
        "__CONTROLLERS_YAML__", controllers_yaml
    )

    assert "__CONTROLLERS_YAML__" not in robot_description, \
        "URDF placeholder was not replaced!"

    # --------------------------------------------------
    # Spawn robot using a temp URDF file
    # --------------------------------------------------
    def spawn_robot(context):

        tmp_urdf = tempfile.NamedTemporaryFile(
            delete=False,
            suffix='.urdf'
        )
        tmp_urdf.write(robot_description.encode())
        tmp_urdf.close()

        return [
            ExecuteProcess(
                cmd=[
                    'ros2', 'run', 'ros_gz_sim', 'create',
                    '-name', 'simple_bot',
                    '-file', tmp_urdf.name,
                    '-z', '5'
                ],
                output='screen'
            )
        ]

    # --------------------------------------------------
    # Launch description
    # --------------------------------------------------
    return LaunchDescription([

        # 1️⃣ Launch Gazebo Harmonic WITH world and auto-run
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')
            ),
            launch_arguments={
                # -r = run immediately (not paused)
                'gz_args': f'-r {world_path}'
            }.items(),
        ),

        # 2️⃣ Robot State Publisher
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description}],
            output='screen'
        ),

        # 3️⃣ Spawn robot AFTER Gazebo is ready
        TimerAction(
            period=3.0,
            actions=[
                OpaqueFunction(function=spawn_robot)
            ]
        ),
    ])

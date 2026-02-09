from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, ExecuteProcess, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():

    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')
    pkg_my_robot = get_package_share_directory('my_urdf_robot')

    urdf_file = os.path.join(pkg_my_robot, 'urdf', 'simple_robot.urdf')
    controllers_file = os.path.join(pkg_my_robot, 'config', 'controllers.yaml')

    with open(urdf_file, 'r') as f:
        robot_description = f.read()

    return LaunchDescription([

        # 1️⃣ Launch Gazebo Harmonic
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')
            ),
        ),

        # 2️⃣ Robot State Publisher (required by ros2_control)
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description}],
            output='screen'
        ),

        # 3️⃣ Spawn robot into Gazebo (AFTER Gazebo starts)
        TimerAction(
            period=3.0,
            actions=[
                ExecuteProcess(
                    cmd=[
                        'ros2', 'run', 'ros_gz_sim', 'create',
                        '-name', 'simple_bot',
                        '-file', urdf_file,
                        '-z', '0.5'
                    ],
                    output='screen'
                )
            ]
        ),

        # 4️⃣ Start controller manager
        Node(
            package='controller_manager',
            executable='ros2_control_node',
            parameters=[{'robot_description': robot_description},
                        controllers_file],
            output='screen'
        ),

    ])

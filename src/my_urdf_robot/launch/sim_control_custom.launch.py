from launch import LaunchDescription
from launch.actions import (
    IncludeLaunchDescription,
    TimerAction,
    ExecuteProcess,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os
import tempfile


def generate_launch_description():

    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')
    pkg_my_robot = get_package_share_directory('my_urdf_robot')

    urdf_path = os.path.join(pkg_my_robot, 'urdf', 'Robotic_Arm_Assembled_V2_3.urdf')
    controllers_yaml = os.path.join(pkg_my_robot, 'config', 'controllers.yaml')
    world_path = os.path.join(pkg_my_robot, 'worlds', 'empty.world.sdf')

    # ---------------- LOAD URDF ----------------
    with open(urdf_path, 'r') as f:
        robot_description = f.read()

    # Inject controller config
    robot_description = robot_description.replace(
        "__CONTROLLERS_YAML__", controllers_yaml
    )

    # FIX mesh paths (CRITICAL)
    mesh_dir = os.path.join(pkg_my_robot, 'urdf', 'meshes')
    robot_description = robot_description.replace(
        'package://my_urdf_robot/urdf/meshes',
        f'file://{mesh_dir}'
    )

    # ---------------- SPAWN FUNCTION ----------------
    def spawn_robot():

        tmp_urdf = tempfile.NamedTemporaryFile(delete=False, suffix='.urdf')
        tmp_urdf.write(robot_description.encode())
        tmp_urdf.close()

        return ExecuteProcess(
            cmd=[
                'ros2', 'run', 'ros_gz_sim', 'create',
                '-name', 'robotic_arm',
                '-file', tmp_urdf.name,
                '-z', '0.2'
            ],
            output='screen'
        )

    # ---------------- LAUNCH ----------------
    return LaunchDescription([

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')
            ),
            launch_arguments={'gz_args': f'-r {world_path}'}.items(),
        ),

        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[
                {'robot_description': robot_description},
                {'use_sim_time': True}
            ],
            output='screen'
        ),

        TimerAction(
            period=3.0,
            actions=[spawn_robot()]
        ),
    ])

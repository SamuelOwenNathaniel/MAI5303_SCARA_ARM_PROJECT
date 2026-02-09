from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction, IncludeLaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.substitutions import FindPackageShare
import os


def generate_launch_description():

    # Package paths
    pkg_share = get_package_share_directory("simple_scara_arm")

    urdf_path = os.path.join(pkg_share, "urdf", "myrobot2.urdf")
    world_path = os.path.join(pkg_share, "worlds", "inspection.world.sdf")

    with open(urdf_path, "r") as f:
        robot_description = f.read()

    # ---------------- Gazebo ----------------
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [FindPackageShare("ros_gz_sim"), "/launch/gz_sim.launch.py"]
        ),
        launch_arguments={"gz_args": f"-r {world_path}"}.items(),
    )

    # ---------------- Robot State Publisher ----------------
    rsp = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{
            "robot_description": robot_description,
            "use_sim_time": True
        }],
        output="screen",
    )

    # ---------------- Spawn robot ----------------
    spawn_robot = ExecuteProcess(
        cmd=[
            "ros2", "run", "ros_gz_sim", "create",
            "-name", "simple_scara",
            "-string", robot_description,
            "-x", "0", "-y", "0", "-z", "0.01"
        ],
        output="screen",
    )

    # ---------------- ros2_control ----------------
    controller_manager = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[{"robot_description": robot_description}],
        output="screen",
    )

    jsb = ExecuteProcess(
        cmd=[
            "ros2", "run", "controller_manager", "spawner",
            "joint_state_broadcaster",
            "--controller-manager", "/controller_manager"
        ],
        output="screen",
    )

    arm_ctrl = ExecuteProcess(
        cmd=[
            "ros2", "run", "controller_manager", "spawner",
            "arm_position_controller",
            "--controller-manager", "/controller_manager"
        ],
        output="screen",
    )

    # ---------------- Gazebo <-> ROS bridge ----------------
    """  bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
            "/camera/image@sensor_msgs/msg/Image[gz.msgs.Image",
            "/scara/attach@std_msgs/msg/Empty@gz.msgs.Empty",
            "/scara/detach@std_msgs/msg/Empty@gz.msgs.Empty",
        ],
        output="screen",
    )"""

    gazebo_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
            "/camera/image@sensor_msgs/msg/Image[gz.msgs.Image",
            
            # --- CHANGE THIS LINE ---
            "/scara/attach@ros_gz_interfaces/msg/EntityFactory@gz.msgs.EntityFactory",
            #"/scara/attach@std_msgs/msg/Empty@gz.msgs.Empty",
            
            # Detach is already correct (Empty)
            "/scara/detach@std_msgs/msg/Empty@gz.msgs.Empty",
        ],
        output="screen",
    )


    # ---------------- Launch order ----------------
    return LaunchDescription([
        gazebo,
        gazebo_bridge,
        rsp,
        TimerAction(period=1.0, actions=[spawn_robot]),
        TimerAction(period=2.0, actions=[controller_manager]),
        TimerAction(period=3.0, actions=[jsb]),
        TimerAction(period=4.0, actions=[arm_ctrl]),
    ])

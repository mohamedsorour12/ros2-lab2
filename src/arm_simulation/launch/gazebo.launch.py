import os
import shutil
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _is_gazebo_fortress() -> bool:
    """Detect whether the environment uses Gazebo Fortress (ROS 2 Humble) vs Harmonic/Jetty (Jazzy)."""
    ros_distro = os.environ.get('ROS_DISTRO', '').lower()
    has_gz = shutil.which('gz') is not None
    has_ign = shutil.which('ign') is not None
    if ros_distro == 'humble' and (has_ign or not has_gz):
        return True
    return has_ign and not has_gz


def generate_launch_description():
    pkg_description = get_package_share_directory('arm_description')
    pkg_simulation = get_package_share_directory('arm_simulation')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')

    use_fortress = _is_gazebo_fortress()

    urdf_path = os.path.join(pkg_description, 'urdf', 'robotic_arm.urdf')
    rviz_config_path = os.path.join(pkg_description, 'rviz', 'arm_view.rviz')
    world_filename = 'arm_world_fortress.sdf' if use_fortress else 'arm_world.sdf'
    bridge_filename = 'ros_gz_bridge_fortress.yaml' if use_fortress else 'ros_gz_bridge.yaml'
    world_path = os.path.join(pkg_simulation, 'worlds', world_filename)
    bridge_config_path = os.path.join(pkg_simulation, 'config', bridge_filename)

    with open(urdf_path, 'r', encoding='utf-8') as urdf_file:
        robot_description = urdf_file.read()

    # Adapt Gazebo plugin library/namespace strings automatically for Gazebo Fortress (ROS 2 Humble)
    spawn_urdf = robot_description
    if use_fortress:
        spawn_urdf = (
            spawn_urdf
            .replace('gz-sim-', 'ignition-gazebo-')
            .replace('gz::sim::systems::', 'ignition::gazebo::systems::')
        )

    launch_rviz_arg = DeclareLaunchArgument(
        'launch_rviz',
        default_value='true',
        description='Launch RViz2 alongside Gazebo.',
    )

    # 1. Start Gazebo running immediately (-r) with our world SDF
    gz_launch_path = os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')
    gz_launch_arg_name = 'gz_args'
    if not os.path.exists(gz_launch_path):
        gz_launch_path = os.path.join(pkg_ros_gz_sim, 'launch', 'ign_gazebo.launch.py')
        gz_launch_arg_name = 'ign_args'

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_launch_path),
        launch_arguments={gz_launch_arg_name: f'-r {world_path}'}.items(),
    )

    # 2. Publish robot description and TF tree for RViz2
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'robot_description': robot_description,
        }],
    )

    # 3. Spawn the URDF model into the Gazebo world
    spawn_arm_node = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=[
            '-string', spawn_urdf,
            '-name', 'robotic_arm',
            '-x', '0.0',
            '-y', '0.0',
            '-z', '0.0',
        ],
    )

    # 4. Bridge /clock, /joint_states (GZ->ROS), and /arm/joint*/cmd_pos (ROS->GZ)
    ros_gz_bridge_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        output='screen',
        parameters=[{'config_file': bridge_config_path}],
    )

    # 5. Convert /arm_controller/joint_trajectory -> Gazebo joint position commands
    trajectory_to_gz_node = Node(
        package='arm_controller',
        executable='trajectory_to_gz',
        name='trajectory_to_gz',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'publish_joint_states': False,
        }],
    )

    # 6. RViz2 visualization (Fixed Frame: base_link, driven by Gazebo /joint_states)
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_path],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('launch_rviz')),
    )

    return LaunchDescription([
        launch_rviz_arg,
        gz_sim,
        robot_state_publisher_node,
        spawn_arm_node,
        ros_gz_bridge_node,
        trajectory_to_gz_node,
        rviz_node,
    ])

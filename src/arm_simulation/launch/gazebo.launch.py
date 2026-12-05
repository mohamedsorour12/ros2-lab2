import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_description = get_package_share_directory('arm_description')
    pkg_simulation = get_package_share_directory('arm_simulation')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')

    urdf_path = os.path.join(pkg_description, 'urdf', 'robotic_arm.urdf')
    rviz_config_path = os.path.join(pkg_description, 'rviz', 'arm_view.rviz')
    world_path = os.path.join(pkg_simulation, 'worlds', 'arm_world.sdf')
    bridge_config_path = os.path.join(pkg_simulation, 'config', 'ros_gz_bridge.yaml')

    with open(urdf_path, 'r', encoding='utf-8') as urdf_file:
        robot_description = urdf_file.read()

    launch_rviz_arg = DeclareLaunchArgument(
        'launch_rviz',
        default_value='true',
        description='Launch RViz2 alongside Gazebo.',
    )

    # 1. Start Gazebo (gz sim) running immediately (-r) with our world SDF
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': f'-r {world_path}'}.items(),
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
            '-string', robot_description,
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

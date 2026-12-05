import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_simulation = get_package_share_directory('arm_simulation')

    launch_rviz_arg = DeclareLaunchArgument(
        'launch_rviz',
        default_value='true',
        description='Launch RViz2 alongside Gazebo.',
    )
    launch_gui_arg = DeclareLaunchArgument(
        'launch_gui',
        default_value='true',
        description='Launch the interactive Tkinter joint trajectory slider GUI.',
    )
    launch_hardware_arg = DeclareLaunchArgument(
        'launch_hardware',
        default_value='false',
        description='Launch the serial hardware bridge node to drive real servos.',
    )
    serial_port_arg = DeclareLaunchArgument(
        'serial_port',
        default_value='/dev/ttyUSB0',
        description='Serial port connected to the Arduino Nano (typically /dev/ttyUSB0 or /dev/ttyACM0).',
    )
    baud_rate_arg = DeclareLaunchArgument(
        'baud_rate',
        default_value='115200',
        description='Serial baud rate matching the microcontroller firmware.',
    )
    dry_run_arg = DeclareLaunchArgument(
        'dry_run',
        default_value='false',
        description='Run hardware bridge in dry-run mode (log serial packets without opening a port).',
    )

    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_simulation, 'launch', 'gazebo.launch.py')
        ),
        launch_arguments={
            'launch_rviz': LaunchConfiguration('launch_rviz'),
        }.items(),
    )

    arm_gui_node = Node(
        package='arm_controller',
        executable='arm_gui',
        name='arm_gui',
        output='screen',
        condition=IfCondition(LaunchConfiguration('launch_gui')),
    )

    hardware_bridge_node = Node(
        package='arm_hardware_bridge',
        executable='serial_bridge',
        name='serial_bridge',
        output='screen',
        parameters=[{
            'serial_port': LaunchConfiguration('serial_port'),
            'baud_rate': LaunchConfiguration('baud_rate'),
            'dry_run': LaunchConfiguration('dry_run'),
        }],
        condition=IfCondition(LaunchConfiguration('launch_hardware')),
    )

    return LaunchDescription([
        launch_rviz_arg,
        launch_gui_arg,
        launch_hardware_arg,
        serial_port_arg,
        baud_rate_arg,
        dry_run_arg,
        gazebo_launch,
        arm_gui_node,
        hardware_bridge_node,
    ])

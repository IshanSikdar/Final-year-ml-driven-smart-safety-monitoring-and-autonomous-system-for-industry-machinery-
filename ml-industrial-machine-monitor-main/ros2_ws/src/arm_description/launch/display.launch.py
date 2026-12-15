import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('arm_description')
    urdf_path = os.path.join(pkg_share, 'urdf', 'arm.urdf')
    rviz_config = os.path.join(pkg_share, 'rviz', 'arm.rviz')

    with open(urdf_path, 'r') as infp:
        robot_desc = infp.read()

    use_hardware = LaunchConfiguration('use_hardware')
    port = LaunchConfiguration('port')
    log_dir = LaunchConfiguration('log_dir')
    sliders = LaunchConfiguration('sliders')
    plots = LaunchConfiguration('plots')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_hardware', default_value='false',
            description='Start the serial bridge to the STM32'),
        DeclareLaunchArgument(
            'port', default_value='/dev/ttyACM0',
            description='Serial port of the STM32 Nucleo'),
        DeclareLaunchArgument(
            'log_dir', default_value='',
            description='Folder for telemetry CSV logs (empty: no CSV)'),
        DeclareLaunchArgument(
            'sliders', default_value='true',
            description='Show the ROS slider window. false = the ESP32 web '
                        'dashboard controls the arm (the sliders would override it)'),
        DeclareLaunchArgument(
            'plots', default_value='false',
            description='Open the current, IMU and temperature/humidity graphs'),

        # Publishes the 3D model transforms to ROS 2
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_desc}],
            condition=IfCondition(sliders)
        ),
        # Web mode (no sliders): the 3D model follows the REAL arm, using the
        # angles the STM32 reports (published by the serial bridge)
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_desc}],
            remappings=[('/joint_states', '/arm/joint_states_measured')],
            condition=UnlessCondition(sliders)
        ),
        # Generates a GUI with sliders for each servo joint
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            name='joint_state_publisher_gui',
            output='screen',
            condition=IfCondition(sliders)
        ),
        # Launches RViz with the arm preconfigured
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', rviz_config]
        ),
        # Forwards joint states to the real arm (only with use_hardware:=true)
        Node(
            package='arm_description',
            executable='serial_bridge',
            name='arm_serial_bridge',
            output='screen',
            parameters=[{'port': port, 'log_dir': log_dir}],
            condition=IfCondition(use_hardware)
        ),
        # Live graphs (need the serial bridge for data)
        Node(package='arm_description', executable='current_plot',
             name='current_plot', output='screen', condition=IfCondition(plots)),
        Node(package='arm_description', executable='imu_plot',
             name='imu_plot', output='screen', condition=IfCondition(plots)),
        Node(package='arm_description', executable='env_plot',
             name='env_plot', output='screen', condition=IfCondition(plots)),
    ])

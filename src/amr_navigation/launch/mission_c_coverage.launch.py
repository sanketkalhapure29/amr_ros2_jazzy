import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    nav = get_package_share_directory('amr_navigation')
    gz = get_package_share_directory('amr_gazebo')
    default_params = os.path.join(nav, 'config', 'mission_c_coverage.yaml')

    # The robot spawns in the corridor at y = -1.06 m (first lane); the navigator would also
    # cope with any other start position (it measures the corridor and shifts to lane 0).
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gz, 'launch', 'simulation.launch.py')),
        launch_arguments={'world': 'coverage.world', 'x': LaunchConfiguration('x'),
                          'y': LaunchConfiguration('y'), 'yaw': LaunchConfiguration('yaw'),
                          'gui': LaunchConfiguration('gui'),
                          'rviz': LaunchConfiguration('rviz')}.items())

    navigator = Node(package='amr_navigation', executable='coverage_navigator',
                     name='coverage_navigator', output='screen',
                     parameters=[LaunchConfiguration('params_file'), {'use_sim_time': True}])
    imu_mag = Node(package='amr_navigation', executable='bno055_mag_sim',
                   name='bno055_mag_sim', output='screen', parameters=[{'use_sim_time': True}])

    us_conv = Node(package='amr_navigation', executable='ultrasonic_converter',
                   name='ultrasonic_converter', output='screen', parameters=[{'use_sim_time': True}])

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='-1.06'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('params_file', default_value=default_params),
        sim, us_conv, imu_mag, navigator,
    ])

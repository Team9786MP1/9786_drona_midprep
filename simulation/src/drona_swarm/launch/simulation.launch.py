"""Bring up the complete hardware-independent four-drone ROS 2 simulator."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    mission = LaunchConfiguration('mission')
    noise = LaunchConfiguration('camera_noise')
    wind = LaunchConfiguration('wind')
    return LaunchDescription([
        DeclareLaunchArgument('num_drones', default_value='4'),
        SetEnvironmentVariable('DRONA_NUM_DRONES',
                               LaunchConfiguration('num_drones')),
        DeclareLaunchArgument('mission', default_value='line',
                              description='line or circle'),
        DeclareLaunchArgument('camera_noise', default_value='0.012'),
        DeclareLaunchArgument('wind', default_value='true'),
        Node(package='drona_swarm', executable='plant', name='plant',
             parameters=[{'wind_enabled': wind}]),
        Node(package='drona_swarm', executable='camera', name='camera',
             parameters=[{'noise_sigma': noise}]),
        Node(package='drona_swarm', executable='localization', name='localization'),
        Node(package='drona_swarm', executable='mission', name='mission',
             parameters=[{'initial_mission': mission, 'auto_start': False}]),
        Node(package='drona_swarm', executable='controller', name='controller'),
        Node(package='drona_swarm', executable='safety', name='safety'),
        Node(package='drona_swarm', executable='monitor', name='monitor'),
    ])

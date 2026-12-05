"""Start only the browser dashboard.

Attach to a running swarm:
    ros2 launch drona_swarm dashboard.launch.py
Or let the dashboard launch and relaunch Gazebo with any number of drones:
    ros2 launch drona_swarm dashboard.launch.py supervisor:=true
Then open http://localhost:8080
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    def num(name, kind=float):
        return ParameterValue(LaunchConfiguration(name), value_type=kind)
    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='8080'),
        DeclareLaunchArgument('host', default_value='0.0.0.0'),
        DeclareLaunchArgument('supervisor', default_value='false',
                              description='true lets the page start/stop the simulation'),
        DeclareLaunchArgument('critical_distance', default_value='0.50'),
        DeclareLaunchArgument('warning_distance', default_value='0.56'),
        DeclareLaunchArgument('safe_distance', default_value='0.65'),
        DeclareLaunchArgument('max_fps', default_value='12.0'),
        Node(package='drona_swarm', executable='dashboard_server', name='swarm_dashboard',
             output='screen',
             parameters=[{'use_sim_time': True,
                          'port': num('port', int),
                          'host': LaunchConfiguration('host'),
                          'supervisor': num('supervisor', bool),
                          'max_fps': num('max_fps'),
                          'critical_distance': num('critical_distance'),
                          'warning_distance': num('warning_distance'),
                          'safe_distance': num('safe_distance')}]),
    ])

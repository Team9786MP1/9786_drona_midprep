"""Launch four 6-DOF PlutoX-visual quadcopters, ROS-Gazebo bridge and swarm controller.

ROS 2 Jazzy + Gazebo Harmonic. Can use source-installed Jazzy on Ubuntu 22.04. All drones are loaded from the self-contained
world file, so spawning is deterministic and needs no Fuel download.
"""
from pathlib import Path
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, SetEnvironmentVariable
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def agents(context):
    """architecture:=hybrid: one drone_agent per drone (Gazebo backend)."""
    if LaunchConfiguration('architecture').perform(context)!='hybrid':
        return []
    n=int(LaunchConfiguration('num_drones').perform(context))
    f=lambda name:float(LaunchConfiguration(name).perform(context))
    shared={'use_sim_time':True,'backend':'gazebo','timing_tolerance':f('timing_tolerance'),
            'min_separation':f('critical_distance'),'prediction_separation':f('warning_distance'),
            'prediction_sec':f('prediction_horizon'),'xy_limit':1.26,'z_limit':3.048,
            'kp_xy':1.2,'kd_xy':0.4,'kp_z':1.0,'kd_z':0.30,'max_z_speed':0.38,
            'max_xy_speed':0.60,'max_acceleration':0.70,
            'on_peer_loss':LaunchConfiguration('on_peer_loss').perform(context),
            'on_coordinator_loss':LaunchConfiguration('on_coordinator_loss').perform(context),
            'coordinator_grace':f('coordinator_grace'),'loss_grace':f('loss_grace')}
    return [Node(package='drona_swarm',executable='drone_agent',name=f'drone_agent_d{i}',output='screen',
                 parameters=[dict(shared,drone_id=f'd{i}')]) for i in range(1,n+1)]


def generate_launch_description():
    share=Path(get_package_share_directory('drona_swarm'))
    world=LaunchConfiguration('world')
    bridge=LaunchConfiguration('bridge_config')
    camera_bridge=LaunchConfiguration('camera_bridge_config')
    headless=LaunchConfiguration('headless')
    mission=LaunchConfiguration('mission')
    vision=LaunchConfiguration('vision_mode')
    rgbd=IfCondition(PythonExpression(["'",vision,"' == 'rgbd'"]))
    opencv=IfCondition(PythonExpression(["'",vision,"' in ('opencv','truth')"]))
    truth=IfCondition(PythonExpression(["'",vision,"' == 'truth'"]))
    legacy=IfCondition(PythonExpression(["'",vision,"' in ('emulated','rgbd')"]))
    emulated=IfCondition(PythonExpression(["'",vision,"' == 'emulated'"]))
    window=IfCondition(PythonExpression(["'",vision,"' in ('opencv','truth') and '",
        LaunchConfiguration('opencv_window'),"'.lower() in ('true','1') and '",headless,"'.lower() not in ('true','1')"]))
    def as_float(name):return ParameterValue(LaunchConfiguration(name),value_type=float)
    # Simulation only. Gazebo's clock keeps running while a busy computer delivers a
    # message late, so the strict limits of the real swarm would turn a short stall of
    # the computer into a latched landing. hardware.launch.py sets neither value.
    tolerance={'timing_tolerance':as_float('timing_tolerance')}
    simtime={'use_sim_time':True}
    arch=LaunchConfiguration('architecture')
    central=IfCondition(PythonExpression(["'",arch,"' != 'hybrid'"]))
    nodes=[
        DeclareLaunchArgument('headless',default_value='false'),
        DeclareLaunchArgument('architecture',default_value='central',choices=['central','hybrid'],
                              description='hybrid: one drone_agent per drone instead of controller + safety'),
        DeclareLaunchArgument('on_peer_loss',default_value='land',choices=['land','hold','continue'],
                              description='hybrid: what the other drones do when one drone or agent is lost'),
        DeclareLaunchArgument('on_coordinator_loss',default_value='continue',choices=['continue','hold','land'],
                              description='hybrid: what the swarm does when the mission node stops'),
        DeclareLaunchArgument('coordinator_grace',default_value='15.0',
                              description='hybrid: seconds of flight without the mission node before landing'),
        DeclareLaunchArgument('num_drones',default_value='4',description='2 to 10; must match the world'),
        DeclareLaunchArgument('bridge_config',default_value=str(share/'config/gazebo_bridge.yaml')),
        DeclareLaunchArgument('mission',default_value='line'),
        DeclareLaunchArgument('spacing_scale',default_value='1.0'),
        DeclareLaunchArgument('performance_mode',default_value='standard',choices=['standard','cpu']),
        DeclareLaunchArgument('opencv_window',default_value='true'),
        DeclareLaunchArgument('show_depth',default_value='false'),
        DeclareLaunchArgument('critical_distance',default_value='0.50'),
        DeclareLaunchArgument('warning_distance',default_value='0.56'),
        DeclareLaunchArgument('safe_distance',default_value='0.65'),
        DeclareLaunchArgument('prediction_horizon',default_value='0.65'),
        DeclareLaunchArgument('vision_mode',default_value='emulated',
                              choices=['emulated','rgbd','opencv','truth','aruco','whycon'],
                              description='opencv uses camera; truth is explicit simulation-only debug; '
                                          'aruco and whycon expect positioning_adapter from indoor_rgbd.launch.py'),
        DeclareLaunchArgument('altitude',default_value='1.10'),
        DeclareLaunchArgument('timing_tolerance',default_value='3.0',
            description='factor on the data-freshness limits, 1.0 (strict, as on hardware) to 5.0'),
        DeclareLaunchArgument('loss_grace',default_value='3.0',
            description='seconds the swarm hovers on late data before a landing is latched; 0 = at once, as on hardware'),
        DeclareLaunchArgument('circle_radius',default_value='-1.0',description='<= 0: default for the swarm size'),
        DeclareLaunchArgument('vision_config',default_value=str(share/'config/vision_localization_indoor.yaml')),
        DeclareLaunchArgument('world',default_value=str(share/'worlds/swarm_arena.sdf')),
        DeclareLaunchArgument('camera_bridge_config',default_value=str(share/'config/gazebo_camera_bridge.yaml')),
        DeclareLaunchArgument('camera_streams',default_value='true',
                              description='Publish real RGB-D streams in either localization mode'),
        DeclareLaunchArgument('camera_height',default_value='5.3'),
        DeclareLaunchArgument('horizontal_fov',default_value='1.40'),
        DeclareLaunchArgument('marker_height',default_value='0.1405'),
        DeclareLaunchArgument('pixel_min_area',default_value='30.0'),
        # Old point-mass path remains available separately under simulation.launch.py.
        SetEnvironmentVariable('DRONA_NUM_DRONES',LaunchConfiguration('num_drones')),
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH',str(share/'models')+':'+os.environ.get('GZ_SIM_RESOURCE_PATH','')),
        ExecuteProcess(cmd=['gz','sim','-r','-v','3',world],output='screen',
                       condition=UnlessCondition(headless)),
        ExecuteProcess(cmd=['gz','sim','-r','-s','--headless-rendering','-v','3',world],output='screen',
                       condition=IfCondition(headless)),
        Node(package='ros_gz_bridge',executable='parameter_bridge',
             name='gazebo_bridge',output='screen',
             parameters=[simtime,{'config_file':ParameterValue(bridge,value_type=str)}]),
        Node(package='ros_gz_bridge',executable='parameter_bridge',
             name='gazebo_rgbd_bridge',condition=IfCondition(LaunchConfiguration('camera_streams')),output='screen',
             parameters=[simtime,{'config_file':camera_bridge}]),
        Node(package='drona_swarm',executable='gazebo_truth',
             parameters=[simtime,tolerance],output='screen'),
        Node(package='drona_swarm',executable='gazebo_command',
             parameters=[simtime,tolerance,{'input_mode':ParameterValue(PythonExpression(
                 ["'agents' if '",arch,"' == 'hybrid' else 'swarm'"]),value_type=str)}],output='screen'),
        Node(package='drona_swarm',executable='camera',
             condition=emulated,parameters=[simtime],output='screen'),
        Node(package='drona_swarm',executable='gazebo_rgbd_vision',
             condition=rgbd,parameters=[simtime,{
                 name:ParameterValue(LaunchConfiguration(name),value_type=float)
                 for name in ('camera_height','horizontal_fov','marker_height','pixel_min_area')
             }],output='screen'),
        Node(package='drona_swarm',executable='localization',
             condition=legacy,
             parameters=[simtime],output='screen'),
        Node(package='drona_swarm',executable='drone_detection_node',condition=opencv,
             parameters=[simtime,{'pixel_min_area':ParameterValue(LaunchConfiguration('pixel_min_area'),value_type=float)}],output='screen'),
        Node(package='drona_swarm',executable='depth_localization_node',condition=opencv,
             parameters=[simtime,{'marker_height':ParameterValue(LaunchConfiguration('marker_height'),value_type=float),
                                  'sync_slop':.015,'max_age':.15}],output='screen'),
        Node(package='drona_swarm',executable='drone_tracking_node',condition=opencv,
             parameters=[simtime,{'config_file':ParameterValue(LaunchConfiguration('vision_config'),value_type=str),
                 'min_capture_hz':ParameterValue(PythonExpression(["8.0 if '",LaunchConfiguration('performance_mode'),"' == 'cpu' else 10.0"]),value_type=float),
                 'output_topic':ParameterValue(PythonExpression(["'/vision/camera_estimated_state' if '",vision,
                    "' == 'truth' else '/swarm/estimated_state'"]),value_type=str)}],output='screen'),
        Node(package='drona_swarm',executable='truth_localization',condition=truth,
             parameters=[simtime,tolerance,{'output_topic':'/swarm/estimated_state','max_age':.15}],output='screen'),
        Node(package='drona_swarm',executable='camera_overlay_node',condition=opencv,
             parameters=[simtime],output='screen'),
        Node(package='drona_swarm',executable='collision_monitor',
             parameters=[simtime,{'critical_distance':as_float('critical_distance'),
                 'warning_distance':as_float('warning_distance'),'safe_distance':as_float('safe_distance'),
                 'prediction_horizon':as_float('prediction_horizon')}],output='screen'),
        Node(package='drona_swarm',executable='opencv_viewer',condition=window,
             parameters=[simtime,{'control_source':ParameterValue(PythonExpression(["'truth' if '",vision,
                 "' == 'truth' else 'camera'"]),value_type=str),
                 'show_depth':ParameterValue(LaunchConfiguration('show_depth'),value_type=bool)}],output='screen'),
        Node(package='drona_swarm',executable='mission',
             parameters=[simtime,tolerance,{'initial_mission':mission,'auto_start':False,
                 'architecture':ParameterValue(arch,value_type=str),
                 'require_onboard_ready':True,
                 'altitude':as_float('altitude'),'circle_radius':as_float('circle_radius'),
                 'preflight_min_separation':as_float('warning_distance'),
                 'spacing_scale':ParameterValue(LaunchConfiguration('spacing_scale'),value_type=float)}],
             output='screen'),
        Node(package='drona_swarm',executable='controller',condition=central,
             parameters=[simtime,tolerance,{'kp_xy':1.2,'kd_xy':0.4,'kp_z':1.0,
                                  'kd_z':0.30,'max_z_speed':0.38,
                                  'max_xy_speed':0.60,'max_acceleration':0.70}],
             output='screen'),
        Node(package='drona_swarm',executable='safety',condition=central,
             parameters=[simtime,tolerance,{'loss_grace':as_float('loss_grace'),'min_separation':as_float('critical_distance'),
                 'prediction_separation':as_float('warning_distance'),
                 'prediction_sec':as_float('prediction_horizon'),'xy_limit':1.26,'z_limit':3.048}],output='screen'),
        Node(package='drona_swarm',executable='monitor',
             parameters=[simtime],output='screen'),
        OpaqueFunction(function=agents),
    ]
    return LaunchDescription(nodes)

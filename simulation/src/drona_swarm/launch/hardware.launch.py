"""Fly the swarm on physical Pluto drones.

Starts, in place of Gazebo and gazebo_command:
  * one unmodified Drona plutonode per drone (IP taken from hardware.yaml),
  * pluto_bridge, positioning_adapter and flight_logger,
and the same mission, controller, safety, collision monitor, monitor and
dashboard nodes as the simulation, all on wall-clock time.

    ros2 launch drona_swarm hardware.launch.py
    ros2 launch drona_swarm hardware.launch.py config:=/path/to/hardware.yaml
    ros2 launch drona_swarm hardware.launch.py links:=false     # no drones: dry run

Values that are only known at the arena can be given on the command line
instead of editing the file:
    ips:=192.168.4.11,192.168.4.12,192.168.4.13,192.168.4.14   drone addresses, d1 first
    camera:=/dev/video2                                        camera device
    camera_height:=2.95                                        lens height above the floor [m]
    altitude:=0.70                                             flight altitude [m]; with one webcam ( placeholder lens ) looking
                                                               straight down use lens height - 2.25
    count:=2                                                   fly only the first two drones of the file
                                                               (first flights); pads are then at x = -0.32, +0.32

    architecture:=hybrid                                       one drone_agent per drone instead of
                                                               pluto_bridge + controller + safety
                                                               (default: the 'architecture' line of the file)

architecture:=hybrid (see docs/HYBRID.md): every drone has its own agent process
that flies its slot of the mission plan, shares its state peer to peer with the
other agents and agrees with them on HOLD / LAND. The mission node becomes the
coordinator and is not needed once the drones fly. If an agent exits, only its
drone's plutonode is stopped, so the firmware lands that drone; the other agents
follow agent.on_peer_loss.

Flight is never started by this launch file. Use the dashboard or
    ros2 service call /mission/select_line_circle_wave std_srvs/srv/Trigger '{}'
"""
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, LogInfo, OpaqueFunction,
                            RegisterEventHandler, SetEnvironmentVariable)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown, matches_action
from launch.events.process import ShutdownProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

WALL_CLOCK = {'use_sim_time': False}


def truthy(value):
    return str(value).lower() in ('true', '1', 'yes')


def setup(context):
    share = Path(get_package_share_directory('drona_swarm'))
    path = Path(LaunchConfiguration('config').perform(context)).expanduser()
    cfg = yaml.safe_load(path.read_text()) or {}
    drones = cfg.get('drones') or []
    count = LaunchConfiguration('count').perform(context).strip()
    if count:
        if not 2 <= int(count) <= len(drones):
            raise RuntimeError(f'count:= must be 2 to {len(drones)} (the drones listed in {path})')
        drones = drones[:int(count)]
    n = len(drones)
    if not 2 <= n <= 10:
        raise RuntimeError(f'{path}: "drones" must list 2 to 10 drones, found {n}')
    given = [v.strip() for v in LaunchConfiguration('ips').perform(context).split(',') if v.strip()]
    if given:
        if len(given) != n:
            raise RuntimeError(f'ips:= needs {n} addresses (d1 first, separated by commas), got {len(given)}')
        for drone, address in zip(drones, given):
            ip, _, port = address.partition(':')
            drone['ip'] = ip
            if port:
                drone['port'] = int(port)
    ips = [str(d['ip']) for d in drones]
    if len(set(ips)) != n:
        raise RuntimeError(f'{path}: every drone needs its own IP address')
    architecture = (LaunchConfiguration('architecture').perform(context).strip() or
                    str(cfg.get('architecture', 'central')))
    if architecture not in ('central', 'hybrid'):
        raise RuntimeError("architecture must be 'central' or 'hybrid'")
    hybrid = architecture == 'hybrid'
    agent = dict(cfg.get('agent') or {})
    bridge = dict(cfg.get('bridge') or {})
    positioning = dict(cfg.get('positioning') or {})
    controller = dict(cfg.get('controller') or {})
    mission = dict(cfg.get('mission') or {})
    collision = dict(cfg.get('collision') or {})
    logger = dict(cfg.get('logger') or {})
    dashboard = dict(cfg.get('dashboard') or {})
    mode = positioning.get('mode', 'aruco')
    if mode not in ('aruco', 'whycon', 'rgbd_relay'):
        raise RuntimeError("positioning.mode must be 'aruco', 'whycon' or 'rgbd_relay'")
    if mode == 'whycon' and str(bridge.get('arm_yaw_source', 'config')) == 'vision':
        raise RuntimeError('positioning.mode whycon measures no heading: set bridge.arm_yaw_source: config '
                           'and arm_yaw_deg for every drone (place each drone with its nose as configured)')
    if mode == 'rgbd_relay' and n != 4:
        raise RuntimeError('rgbd_relay uses the four-colour marker tracker and needs exactly four drones')
    FLIGHT_HEADROOM = 0.35       # line-to-ring stagger (0.30 m) plus margin, above the flight altitude
    altitude = LaunchConfiguration('altitude').perform(context).strip()
    if altitude:
        if not 0.5 <= float(altitude) <= 2.5:
            raise RuntimeError('altitude:= must be 0.5 to 2.5 m')
        mission['altitude'] = float(altitude)
        positioning['envelope_z_max'] = float(altitude) + FLIGHT_HEADROOM
    critical = float(collision.get('critical_distance', 0.50))
    warning = float(collision.get('warning_distance', 0.56))
    safe = float(collision.get('safe_distance', 0.65))
    horizon = float(collision.get('prediction_horizon', 0.65))
    xy_limit = float(mission.get('xy_limit', 1.26))
    z_limit = float(mission.get('z_limit', 3.048))

    # The swarm size is read by drona_swarm.core when each node starts.
    actions = [SetEnvironmentVariable('DRONA_NUM_DRONES', str(n)),
               LogInfo(msg=f'Hardware swarm: {n} drones from {path}; positioning mode {mode}; '
                           f'{architecture} architecture')]

    link_nodes = {}
    if truthy(LaunchConfiguration('links').perform(context)):
        for i, drone in enumerate(drones, start=1):
            link_nodes[i] = Node(
                package='drona_swarm', executable='pluto_link', namespace=f'drone_{i}',
                output='screen',
                additional_env={'PLUTO_IP': str(drone['ip']), 'PLUTO_PORT': str(drone.get('port', 23))},
                # plutonode uses the absolute name /drone_command; its telemetry
                # service name is relative and follows the namespace.
                remappings=[('/drone_command', f'/drone_{i}/drone_command')],
                # plutonode exits when the drone is unreachable: keep retrying.
                respawn=True, respawn_delay=3.0)
            actions.append(link_nodes[i])

    if not hybrid:
        bridge['arm_yaw_deg'] = [float(d.get('arm_yaw_deg', 0.0)) for d in drones]
        bridge_node = Node(package='drona_swarm', executable='pluto_bridge', output='screen',
                           parameters=[WALL_CLOCK, bridge])
        # plutonode keeps sending the last sticks it received. If the bridge ever
        # exits, stop everything: the plutonodes close their sockets and the
        # firmware's own signal-loss failsafe lands the drones.
        actions += [bridge_node, RegisterEventHandler(OnProcessExit(
            target_action=bridge_node,
            on_exit=[LogInfo(msg='pluto_bridge exited: shutting down so the drones land on signal loss'),
                     EmitEvent(event=Shutdown(reason='pluto_bridge exited'))]))]
    else:
        # One agent per drone: the per-drone half of the bridge settings, the
        # controller gains, the collision limits and the agent section.
        shared = {k: v for k, v in bridge.items() if k not in ('arm_yaw_deg', 'command_timeout', 'mission_timeout')}
        shared.update({k: float(v) for k, v in controller.items()})
        shared.update({'min_separation': critical, 'prediction_separation': warning,
                       'prediction_sec': horizon, 'xy_limit': xy_limit, 'z_limit': z_limit})
        shared.update(agent)
        for i, drone in enumerate(drones, start=1):
            agent_node = Node(package='drona_swarm', executable='drone_agent', name=f'drone_agent_d{i}',
                              output='screen',
                              parameters=[WALL_CLOCK, dict(shared, drone_id=f'd{i}', backend='pluto',
                                                           arm_yaw_deg=float(drone.get('arm_yaw_deg', 0.0)))])
            actions.append(agent_node)
            if i in link_nodes:
                # plutonode keeps sending the last sticks it received: if this
                # agent exits, stop ITS plutonode only, so the firmware's
                # signal-loss failsafe lands this drone. The other agents notice
                # the silence and follow agent.on_peer_loss.
                actions.append(RegisterEventHandler(OnProcessExit(
                    target_action=agent_node,
                    on_exit=[LogInfo(msg=f'drone_agent_d{i} exited: stopping its plutonode so d{i} lands on signal loss'),
                             EmitEvent(event=ShutdownProcess(process_matcher=matches_action(link_nodes[i])))])))

    relay_pose = positioning.pop('relay_camera_pose', [0., 0., 5.15, 0.7071068, -0.7071068, 0., 0.])
    vision_config = positioning.pop('vision_config', '') or str(share/'config/vision_localization_indoor.yaml')
    marker_height = float(positioning.pop('marker_height', 0.1405))
    pixel_min_area = float(positioning.pop('pixel_min_area', 8.0))
    positioning['drone_marker_ids'] = [int(d.get('marker_id', i)) for i, d in enumerate(drones)]
    # WhyCon rings carry no id: each drone is identified on its pad, the line pads of the mission.
    positioning.setdefault('pad_spacing_scale', float(mission.get('spacing_scale', 1.0)))
    # Camera coverage check: by default the area the safety supervisor allows.
    for axis in ('envelope_x', 'envelope_y'):
        if not float(positioning.get(axis) or 0.0) > 0.0:
            positioning[axis] = xy_limit
    camera = LaunchConfiguration('camera').perform(context).strip()
    if camera:
        positioning['capture_source'] = camera
    lens = LaunchConfiguration('camera_height').perform(context).strip()
    if lens:
        if not 1.5 <= float(lens) <= 10.0 or len(positioning.get('camera_T') or []) != 3:
            raise RuntimeError('camera_height:= must be 1.5 to 10 m, and positioning.camera_T must be set')
        positioning['camera_T'] = [float(positioning['camera_T'][0]), float(positioning['camera_T'][1]), float(lens)]
    positioning['capture_source'] = str(positioning.get('capture_source', '') or '')
    actions.append(LogInfo(msg='Drones: ' + ', '.join(f"d{i} {d['ip']}:{d.get('port', 23)} tag {positioning['drone_marker_ids'][i - 1]}"
                                                      for i, d in enumerate(drones, start=1))
                           + f"; camera {positioning['capture_source'] or positioning.get('image_topic')}"
                           + (f", lens {positioning['camera_T'][2]:.2f} m up" if len(positioning.get('camera_T') or []) == 3 else '')
                           + f"; flight altitude {float(mission.get('altitude', 1.10)):.2f} m"))
    actions.append(Node(package='drona_swarm', executable='positioning_adapter', output='screen',
                        parameters=[WALL_CLOCK, positioning]))
    if mode == 'rgbd_relay':
        frame = str(positioning.get('optical_frame', 'overhead_rgbd_optical_frame'))
        x, y, z, qx, qy, qz, qw = (str(float(v)) for v in relay_pose)
        actions += [
            Node(package='tf2_ros', executable='static_transform_publisher', name='overhead_camera_tf',
                 output='screen', arguments=['--x', x, '--y', y, '--z', z, '--qx', qx, '--qy', qy,
                                             '--qz', qz, '--qw', qw, '--frame-id', 'map',
                                             '--child-frame-id', frame]),
            Node(package='drona_swarm', executable='drone_detection_node', output='screen',
                 parameters=[WALL_CLOCK, {'pixel_min_area': pixel_min_area}]),
            Node(package='drona_swarm', executable='depth_localization_node', output='screen',
                 parameters=[WALL_CLOCK, {'marker_height': marker_height, 'sync_slop': .015, 'max_age': .15}]),
            Node(package='drona_swarm', executable='drone_tracking_node', output='screen',
                 parameters=[WALL_CLOCK, {'config_file': vision_config, 'min_capture_hz': 10.0,
                                          'output_topic': '/swarm/estimated_state'}]),
            Node(package='drona_swarm', executable='camera_overlay_node', output='screen',
                 parameters=[WALL_CLOCK]),
        ]

    # Optional formation settings: left out, the mission node keeps its own defaults.
    shape = {key: float(mission[key]) for key in ('circle_radius', 'wave_amplitude', 'wave_period', 'line_wave_sec')
             if mission.get(key) is not None}
    actions += [
        Node(package='drona_swarm', executable='collision_monitor', output='screen',
             parameters=[WALL_CLOCK, {'critical_distance': critical, 'warning_distance': warning,
                                      'safe_distance': safe, 'prediction_horizon': horizon}]),
        Node(package='drona_swarm', executable='mission', output='screen',
             parameters=[WALL_CLOCK, {
                 'initial_mission': str(mission.get('initial_mission', 'line')),
                 'architecture': architecture,
                 # hybrid: readiness comes from the agents (every agent READY)
                 'auto_start': False, 'require_onboard_ready': not hybrid,
                 'altitude': float(mission.get('altitude', 1.10)),
                 'spacing_scale': float(mission.get('spacing_scale', 1.0)),
                 'preflight_min_separation': warning, 'xy_limit': xy_limit, 'z_limit': z_limit,
                 **shape}]),
        Node(package='drona_swarm', executable='monitor', output='screen', parameters=[WALL_CLOCK]),
    ]
    if not hybrid:
        # In the hybrid architecture every agent runs its own controller and
        # separation check; there is no central controller or safety gate.
        actions += [
            Node(package='drona_swarm', executable='controller', output='screen',
                 parameters=[WALL_CLOCK, {key: float(value) for key, value in controller.items()}]),
            Node(package='drona_swarm', executable='safety', output='screen',
                 parameters=[WALL_CLOCK, {'min_separation': critical, 'prediction_separation': warning,
                                          'prediction_sec': horizon, 'xy_limit': xy_limit,
                                          'z_limit': z_limit}]),
        ]

    if truthy(logger.get('enabled', True)) and truthy(LaunchConfiguration('logger').perform(context)):
        actions.append(Node(package='drona_swarm', executable='flight_logger', output='screen',
                            parameters=[WALL_CLOCK, {'source': 'hardware',
                                                     'log_dir': str(logger.get('log_dir', '~/drona_logs')),
                                                     'rate_hz': float(logger.get('rate_hz', 20.0))}]))

    if truthy(dashboard.get('enabled', True)) and truthy(LaunchConfiguration('dashboard').perform(context)):
        feeds = [str(t) for t in (dashboard.get('image_topics') or ['/vision/debug/image'])]
        actions.append(Node(package='drona_swarm', executable='dashboard_server', name='swarm_dashboard',
                            output='screen',
                            parameters=[WALL_CLOCK, {'port': int(dashboard.get('port', 8080)),
                                                     'num_drones': n, 'image_topics': feeds,
                                                     'critical_distance': critical,
                                                     'warning_distance': warning,
                                                     'safe_distance': safe}]))
    return actions


def generate_launch_description():
    share = Path(get_package_share_directory('drona_swarm'))
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=str(share/'config/hardware.yaml'),
                              description='hardware configuration file'),
        DeclareLaunchArgument('links', default_value='true',
                              description='false leaves the plutonodes out (dry run without drones)'),
        DeclareLaunchArgument('ips', default_value='',
                              description='drone addresses, d1 first, separated by commas; replaces the ones in the file'),
        DeclareLaunchArgument('camera', default_value='',
                              description='camera device, for example /dev/video2; replaces positioning.capture_source'),
        DeclareLaunchArgument('camera_height', default_value='',
                              description='lens height above the floor in metres; replaces the z of positioning.camera_T'),
        DeclareLaunchArgument('count', default_value='',
                              description='use only the first N drones of the file (2 or more)'),
        DeclareLaunchArgument('altitude', default_value='',
                              description='flight altitude in metres; replaces mission.altitude and the height '
                                          'the camera coverage check uses'),
        DeclareLaunchArgument('architecture', default_value='',
                              description="central or hybrid; empty = the 'architecture' line of the file"),
        DeclareLaunchArgument('logger', default_value='true'),
        DeclareLaunchArgument('dashboard', default_value='true'),
        OpaqueFunction(function=setup),
    ])

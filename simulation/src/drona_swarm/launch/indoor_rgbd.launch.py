"""Run the indoor room through the swarm bringup, for 2 to 10 drones.

num_drones:=4 uses the original world unchanged. Any other count (or the
perspective camera) uses a generated copy of the world and bridge config in
~/.ros/drona_generated/; the installed files are never modified.
Flight with num_drones other than 4 requires vision_mode:=truth, aruco or whycon
because the colour-marker tracker is configured for the four marked drones.

vision_mode:=aruco rehearses the hardware set-up: every drone carries an ArUco
tag, one overhead RGB camera standing in for the Lenovo FHD WC replaces the
RGB-D camera, and the same positioning_adapter node as on hardware produces
/swarm/estimated_state. Camera pose, tag size, flight area, altitude, ring
radius and spacing are read from hardware_config (default config/hardware.yaml),
so what flies here is the flight that file describes. The drones start on the
hardware launch pads.

vision_mode:=whycon is the same rehearsal with a WhyCon ring (black ring, white
centre, positioning.whycon_outer_m / whycon_inner_m) on every drone instead of a
tag. Rings carry no identity: the adapter identifies each drone on its pad and
then follows it. Switch between the two from the dashboard, or relaunch with
the other vision_mode; everything else stays the same, so the localization
error of the two methods can be compared run against run.

The camera must deliver its frames on time in simulated time. If the status
says "no camera frame for ... s" and the drones land right after take-off, the
computer cannot render fast enough: add sim_speed:=0.25 (or lower) and
perspective_camera:=false. The flight is the same, only slower to watch.

    ros2 launch drona_swarm indoor_rgbd.launch.py vision_mode:=aruco
    ros2 launch drona_swarm indoor_rgbd.launch.py vision_mode:=whycon
    ros2 launch drona_swarm indoor_rgbd.launch.py vision_mode:=aruco hardware_config:=/path/hardware.yaml
    ros2 launch drona_swarm indoor_rgbd.launch.py vision_mode:=truth architecture:=hybrid
"""
import os
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction,
                            SetEnvironmentVariable)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from drona_swarm.gazebo_math import camera_mount_pose

FLOOR_ALLOWANCE = 0.02     # m, see aruco_setup

ARGS = {
    'headless': 'false', 'vision_mode': 'opencv', 'performance_mode': 'standard',
    'opencv_window': 'true', 'show_depth': 'false', 'critical_distance': '0.50',
    'warning_distance': '0.56', 'safe_distance': '0.65', 'prediction_horizon': '0.65',
    'spacing_scale': '1.0', 'mission': 'line', 'num_drones': '4',
    'perspective_camera': 'true', 'dashboard': 'true', 'dashboard_port': '8080',
    'hardware_config': '',       # aruco mode: empty = the installed config/hardware.yaml
    'sim_speed': '1.0',          # aruco mode: simulation speed, 1.0 = real time; lower it on a slow computer
    'timing_tolerance': '3.0',   # simulation only: factor on the data-freshness limits (1.0 = strict, as on hardware)
    'loss_grace': '3.0',         # simulation only: seconds of hover on late data before a landing is latched (was 1.0)
    'architecture': 'central',   # hybrid: one drone_agent per drone (docs/HYBRID.md)
    'on_peer_loss': 'land',      # hybrid only: land | hold | continue
    'on_coordinator_loss': 'continue',   # hybrid only: continue | hold | land
    'coordinator_grace': '15.0', # hybrid only: s of flight without the mission node
}


def truthy(value):
    return str(value).lower() in ('true', '1', 'yes')


MARKER_MODES = ('aruco', 'whycon')     # overhead Lenovo FHD WC rehearsal of hardware.yaml


def aruco_setup(path, n, cpu, speed=1.0, method='aruco'):
    """Scene, adapter parameters and mission settings for vision_mode:=aruco or whycon."""
    import math
    import yaml
    from drona_swarm.world_builder import ARUCO_IMAGE_TOPIC, ARUCO_INFO_TOPIC, ARUCO_MARKER_HEIGHT
    cfg = yaml.safe_load(Path(path).expanduser().read_text()) or {}
    pos, mission = dict(cfg.get('positioning') or {}), dict(cfg.get('mission') or {})
    R, T = [float(v) for v in pos.get('camera_R') or []], [float(v) for v in pos.get('camera_T') or []]
    K = [float(v) for v in pos.get('camera_matrix') or []]
    if len(R) != 9 or len(T) != 3 or len(K) != 9:
        raise RuntimeError(f'{path}: vision_mode:={method} needs positioning.camera_matrix, camera_R and camera_T')
    size = [int(v) for v in pos.get('camera_resolution') or []]
    if len(size) != 2 or min(size) <= 0:
        size = [int(pos.get('capture_width') or 1280), int(pos.get('capture_height') or 720)]
    width, height = size
    focal = K[0]
    # The model carries its tag on top of the cap, higher than on a real Pluto.
    # The camera is raised by the same amount, so every tag is exactly as far
    # from the lens, as large in the image and as close to its edge as on hardware.
    lift = ARUCO_MARKER_HEIGHT - float(pos.get('marker_height_m', 0.03))
    T = [T[0], T[1], T[2] + lift]
    drones = cfg.get('drones') or []
    ids = [int(d.get('marker_id', i)) for i, d in enumerate(drones)][:n]
    ids += [i for i in range(50) if i not in ids][:n - len(ids)]
    xy_limit = float(mission.get('xy_limit', 1.26))
    scene = {
        'marker_size': float(pos.get('marker_size_m', 0.08)), 'marker_ids': ids,
        'dictionary': str(pos.get('aruco_dictionary', 'DICT_4X4_50')),
        'camera_xyz': T, 'camera_R': R, 'width': width, 'height': height, 'focal': focal,
        'spacing_scale': float(mission.get('spacing_scale', 1.0)), 'rate': 15.0 if cpu else 30.0,
        'real_time_factor': speed, 'marker_type': method,
        'whycon_outer': float(pos.get('whycon_outer_m', 0.10)),
        'whycon_inner': float(pos.get('whycon_inner_m', 0.041)),
    }
    adapter = {
        'use_sim_time': True, 'mode': 'aruco', 'capture_source': '',
        'image_topic': ARUCO_IMAGE_TOPIC, 'camera_info_topic': ARUCO_INFO_TOPIC,
        # Gazebo renders an ideal pinhole camera: same focal length, centre in the middle, no distortion.
        'camera_matrix': [focal, 0.0, width/2, 0.0, focal, height/2, 0.0, 0.0, 1.0],
        'distortion': [0.0, 0.0, 0.0, 0.0, 0.0], 'camera_resolution': [width, height],
        'camera_R': R, 'camera_T': T, 'floor_marker_ids': [-1],
        'aruco_dictionary': scene['dictionary'], 'marker_size_m': scene['marker_size'],
        # 2 cm less than the true tag height: every drone reads 2 cm high, so one standing on the
        # floor never reads below zero (the mission refuses to start below the floor). The same
        # allowance hardware.yaml asks for with "must read slightly above z = 0".
        'drone_marker_ids': ids, 'marker_height_m': ARUCO_MARKER_HEIGHT - FLOOR_ALLOWANCE,
        'marker_yaw_offset_deg': 90.0,          # the generated tags have their top edge at the nose
        'envelope_x': float(pos.get('envelope_x') or 0.0) or xy_limit,
        'envelope_y': float(pos.get('envelope_y') or 0.0) or xy_limit,
        'envelope_z_max': float(pos.get('envelope_z_max', 1.5)),
        'coverage_policy': str(pos.get('coverage_policy', 'block')),
        'min_marker_px': float(pos.get('min_marker_px', 22.0)),
        # Rendering is slower and less regular than a real camera.
        'ok_timeout_s': 0.30 if cpu else 0.20, 'lost_timeout_s': 0.45 if cpu else 0.35,
    }
    if method == 'whycon':
        adapter.update({
            'mode': 'whycon', 'whycon_outer_m': scene['whycon_outer'], 'whycon_inner_m': scene['whycon_inner'],
            'pad_spacing_scale': scene['spacing_scale'],       # the drones stand on the line pads
            'whycon_min_outer_px': float(pos.get('whycon_min_outer_px', 14.0)),
            'pad_gate_m': float(pos.get('pad_gate_m', 0.20)), 'track_gate_m': float(pos.get('track_gate_m', 0.25)),
        })
    for key in ('arena_x', 'arena_y', 'arena_z'):
        if pos.get(key):
            adapter[key] = [float(v) for v in pos[key]]
    flight = {'spacing_scale': str(scene['spacing_scale']),
              'altitude': str(float(mission.get('altitude', 1.10))),
              'circle_radius': str(float(mission.get('circle_radius', -1.0)))}
    markers = (f"{scene['whycon_outer']*1000:.0f} mm WhyCon rings (centre {scene['whycon_inner']*1000:.0f} mm)"
               if method == 'whycon' else f"{scene['marker_size']*1000:.0f} mm tags {ids}")
    summary = (f"camera {T[2] - lift:.2f} m up (drawn {lift*100:.0f} cm higher for the model's tag height), {width}x{height}, {math.degrees(2*math.atan(width/(2*focal))):.1f} deg; "
               f"{markers}; altitude {flight['altitude']} m, "
               f"ring {flight['circle_radius']} m, spacing scale {flight['spacing_scale']}")
    return scene, adapter, flight, summary


def setup(context):
    share = Path(get_package_share_directory('drona_swarm'))
    v = {k: LaunchConfiguration(k).perform(context) for k in ARGS}
    v['vision_config'] = LaunchConfiguration('vision_config').perform(context)
    n = int(v['num_drones'])
    if not 2 <= n <= 10:
        raise RuntimeError(f'num_drones must be between 2 and 10, got {n}')
    if v['architecture'] not in ('central', 'hybrid'):
        raise RuntimeError('architecture must be central or hybrid')
    if v['vision_mode'] not in ('emulated', 'rgbd', 'opencv', 'truth') + MARKER_MODES:
        raise RuntimeError('vision_mode must be emulated, rgbd, opencv, truth, aruco or whycon')
    aruco = v['vision_mode'] in MARKER_MODES
    if n != 4 and v['vision_mode'] not in ('truth',) + MARKER_MODES:
        raise RuntimeError(f'num_drones:={n} needs vision_mode:=truth, aruco or whycon. The colour-marker '
                           'tracker only knows the four marked drones.')
    world = share/('worlds/indoor_rgbd_arena_cpu.sdf' if v['performance_mode'] == 'cpu'
                   else 'worlds/indoor_rgbd_arena.sdf')
    bridge = share/'config/gazebo_bridge.yaml'
    perspective = truthy(v['perspective_camera'])
    # First, before any node starts: every node that imports drona_swarm.core sizes the swarm
    # ( core.IDS ) from this variable. positioning_adapter starts ahead of the included
    # gazebo.launch.py, which sets it only for the nodes after it, so with other than 4 drones the
    # adapter used to size the swarm as 4 and stop ( "drone_marker_ids needs 4 ids" ).
    actions = [SetEnvironmentVariable('DRONA_NUM_DRONES', str(n))]
    scene = adapter = flight = None
    if aruco:
        # hardware.yaml is the 4-drone hardware rehearsal ( its ring and camera view fit 4 drones );
        # other counts fly the whole arena under a higher camera ( config/sim_swarm.yaml ).
        config = v['hardware_config'] or str(share/('config/hardware.yaml' if n == 4 else 'config/sim_swarm.yaml'))
        speed = float(v['sim_speed'])
        if not 0.01 <= speed <= 1.0:
            raise RuntimeError('sim_speed must be between 0.01 and 1.0')
        scene, adapter, flight, summary = aruco_setup(config, n, v['performance_mode'] == 'cpu', speed,
                                                      method=v['vision_mode'])
        actions.append(LogInfo(msg=f"{'WhyCon' if v['vision_mode'] == 'whycon' else 'ArUco'} rehearsal from {config}: {summary}"))
    if n != 4 or perspective or aruco:
        from drona_swarm.world_builder import build_bridge, build_world
        out = Path(os.environ.get('ROS_HOME', Path.home()/'.ros'))/'drona_generated'
        tag = (f"{n}{'_cpu' if v['performance_mode'] == 'cpu' else ''}{'_persp' if perspective else ''}"
               f"{'_' + v['vision_mode'] if aruco else ''}")
        if aruco and float(v['sim_speed']) != 1.0:
            tag += f"_x{float(v['sim_speed']):g}"
        world = build_world(world, n, out/f'indoor_{tag}.sdf', perspective=perspective, aruco=scene)
        bridge = build_bridge(bridge, n, out/f'bridge_{n}{"_persp" if perspective else ""}{"_aruco" if aruco else ""}.yaml',
                              perspective=perspective, aruco=aruco)
        actions.append(LogInfo(msg=f'Generated {n}-drone world {world}'))
        if aruco and adapter.get('mode') == 'whycon':
            # WhyCon height calibration: what a drone standing on its pad must read,
            # the model's ground height plus the floor allowance every marker mode uses.
            import xml.etree.ElementTree as ET
            pose = ET.parse(world).getroot().find("world/model[@name='drone_1']/pose").text.split()
            adapter['pad_height_m'] = float(pose[2]) + FLOOR_ALLOWANCE
    mount, orientation, optical_frame = camera_mount_pose(share/'worlds/indoor_rgbd_arena.sdf')
    args = {
        'world': str(world), 'bridge_config': str(bridge), 'num_drones': str(n),
        'camera_bridge_config': str(share/'config/indoor_camera_bridge.yaml'),
        'camera_streams': 'true', 'camera_height': '5.15',
        'horizontal_fov': '1.396263401595464', 'marker_height': '0.1405', 'pixel_min_area': '8.0',
    }
    for k in ('headless', 'vision_mode', 'mission', 'vision_config', 'spacing_scale',
              'performance_mode', 'opencv_window', 'show_depth', 'critical_distance',
              'warning_distance', 'safe_distance', 'prediction_horizon',
              'timing_tolerance', 'loss_grace', 'architecture', 'on_peer_loss',
              'on_coordinator_loss', 'coordinator_grace'):
        args[k] = v[k]
    if aruco:
        args.update(flight)          # the flight hardware.yaml describes
        actions.append(Node(package='drona_swarm', executable='positioning_adapter', output='screen',
                            parameters=[adapter]))
    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(share/'launch/gazebo.launch.py')),
        launch_arguments=args.items()))
    actions.append(Node(package='tf2_ros', executable='static_transform_publisher',
                        name='indoor_camera_sdf_tf', output='screen', arguments=[
                            '--x', str(mount[0]), '--y', str(mount[1]), '--z', str(mount[2]),
                            '--qx', str(orientation[0]), '--qy', str(orientation[1]),
                            '--qz', str(orientation[2]), '--qw', str(orientation[3]),
                            '--frame-id', 'map', '--child-frame-id', optical_frame]))
    if truthy(v['dashboard']):
        feeds = (['/vision/debug/image', '/arena/perspective/image', '/arena/c920/image'] if aruco
                 else ['/arena/rgbd/image', '/vision/debug/image', '/vision/depth/debug_image'] if n == 4
                 else ['/arena/rgbd/image', '/arena/perspective/image', '/vision/debug/image'])
        actions.append(Node(package='drona_swarm', executable='dashboard_server',
                            name='swarm_dashboard', output='screen',
                            parameters=[{'use_sim_time': True, 'port': int(v['dashboard_port']),
                                         'num_drones': n, 'image_topics': feeds,
                                         'critical_distance': float(v['critical_distance']),
                                         'warning_distance': float(v['warning_distance']),
                                         'safe_distance': float(v['safe_distance'])}]))
    return actions


def generate_launch_description():
    share = Path(get_package_share_directory('drona_swarm'))
    decl = [DeclareLaunchArgument(k, default_value=d) for k, d in ARGS.items()]
    decl.append(DeclareLaunchArgument('vision_config',
                default_value=str(share/'config/vision_localization_indoor.yaml')))
    return LaunchDescription(decl + [OpaqueFunction(function=setup)])

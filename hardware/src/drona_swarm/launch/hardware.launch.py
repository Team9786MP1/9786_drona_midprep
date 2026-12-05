"""Complete hardware launch: no Gazebo, no fabricated ground truth."""
from pathlib import Path
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    path=LaunchConfiguration('config').perform(context)
    cfg=yaml.safe_load(Path(path).read_text())
    from drona_swarm.airlink_core import validate_config
    errors=validate_config(cfg)
    if errors:raise ValueError('; '.join(errors))
    wall={'use_sim_time':False}
    def node(name,params=None):return Node(package='drona_swarm',executable=name,output='screen',parameters=[wall,params or {}])
    pos=dict(cfg['positioning']);pos['drone_marker_ids']=[d['marker_id'] for d in cfg['drones']]
    pos['image_transport']='compressed'   # airlink_web forwards the uploaded JPEG; raw only for viewers
    m=dict(cfg['mission']);m.pop('transfer_stagger_m',None);mirror=bool(m.pop('mirror_x',False));m.update(auto_start=False,require_onboard_ready=True,preflight_min_separation=cfg['collision']['warning_distance'])
    m['hardware_envelope']=[float(pos[k]) for k in ('envelope_x','envelope_y','envelope_z_max')]
    c=dict(cfg['collision'])
    # Hardware default ( 2 Dec ): no collision prediction; a measured gap below land_distance ( 0.35 m ) lands the swarm,
    # the close drones first flying apart. predict_collisions: true restores the predicted-path checks.
    sep={'predict_collisions':bool(c.pop('predict_collisions',False)),'land_separation':float(c.pop('land_distance',0.35)),
         'diverge_sec':float(c.pop('diverge_sec',0.6)),'diverge_speed':float(c.pop('diverge_speed',0.30)),
         # 4 Dec: the look-ahead checks X / Y only; height above z_limit is handled on the measured height.
         'predict_vertical':bool(c.pop('predict_vertical',False))}
    return [SetEnvironmentVariable('DRONA_NUM_DRONES',str(len(cfg['drones']))),
            SetEnvironmentVariable('DRONA_MIRROR_X','1' if mirror else '0'),
            SetEnvironmentVariable('DRONA_TRANSFER_STAGGER',str(float(cfg.get('mission',{}).get('transfer_stagger_m',0.25)))),
        node('pluto_bridge',{'config_file':path}),node('positioning_adapter',pos),
        node('mission',m),node('controller',cfg['controller']),node('collision_monitor',c),
        node('safety',{'min_separation':c['critical_distance'],'prediction_separation':c['warning_distance'],
                       'prediction_sec':c['prediction_horizon'],'xy_limit':m['xy_limit'],'z_limit':m['z_limit'],
                       'rectangular_limits':[float(pos['arena_x'][1]),float(pos['arena_y'][1])],
                       'tracking_loss_grace_s':float(cfg['bridge'].get('flight_vision_grace_s',0.0)),**sep}),
        node('flight_logger',{'rate_hz':float(cfg['logger']['rate_hz']),'source':'hardware','log_dir':'/data'}),
        node('airlink_web',{'port':cfg['dashboard']['port'],'num_drones':len(cfg['drones']),
                            'drone_ips':[str(d['ip']) for d in cfg['drones']],
                            'drone_marker_ids':[int(d['marker_id']) for d in cfg['drones']],
                            'safety_box':[float(pos['arena_x'][1]),float(pos['arena_y'][1])],
                            'min_battery_v':float(cfg['bridge']['min_battery_v']),
                            'expected_fc_version':str(cfg['bridge'].get('expected_fc_version','')),
                            'image_topics':['/vision/debug/image'],'supervisor':False,
                            'capture_width':pos['capture_width'],'capture_height':pos['capture_height'],
                            'capture_fps':pos['capture_fps']})]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('config',default_value='/config/hardware.yaml'),OpaqueFunction(function=setup)])

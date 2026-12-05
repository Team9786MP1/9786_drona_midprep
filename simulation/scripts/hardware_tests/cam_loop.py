"""Whole flight with the real camera pipeline in the loop (test only, about 2 min per run).

    python3 -I cam_loop.py <drona_swarm pkg> <drona_interfaces> <custom_msgs> [aruco|whycon] [options]
      --speed V        controller max_xy_speed (default: hardware.yaml)
      --latency S      camera delay in seconds (default 0.06)
      --fps F          camera frame rate (default 30)
      --skip P         probability that a frame is not delivered (default 0)

The mission, controller, safety, collision monitor and the real
positioning_adapter run unchanged, with the flight of hardware.yaml. The
drones are the simulated Plutos of closed_loop.py. Instead of a noisy copy of
the truth, every camera frame is DRAWN from the generated Gazebo marker world
(render_world.py) with each drone at its true position and tilt, and given to
the adapter as an image. So tracking losses of the camera pipeline itself
(marker leaving the picture, too small, tilted, two drones confused, a track
dropped by its gate) show up as they would in Gazebo.

Prints, per drone, how long its estimate was invalid while airborne and why,
the minimum separation, the collision level reached, and whether the flight
ended in an emergency.
"""
import importlib.util, json, math, os, sys, tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import closed_loop as cl                                   # noqa: E402  (loads the interfaces)
from closed_loop import CTX, call_service, check           # noqa: E402
import fakeros                                             # noqa: E402
import render_world as rw                                  # noqa: E402
import numpy as np                                         # noqa: E402
import yaml                                                # noqa: E402

PKG = sys.argv[1]
args = sys.argv[4:]
METHOD = args[0] if args and not args[0].startswith('--') else 'aruco'


def opt(name, default):
    return float(args[args.index(name) + 1]) if name in args else default


SPEED, LATENCY, FPS, SKIP = opt('--speed', None), opt('--latency', 0.06), opt('--fps', 30.0), opt('--skip', 0.0)

from sensor_msgs.msg import Image                          # noqa: E402
from std_msgs.msg import String                            # noqa: E402
from drona_interfaces.msg import SwarmState                # noqa: E402
from drona_swarm import positioning_adapter as pa          # noqa: E402
from drona_swarm import world_builder as wb                # noqa: E402
from drona_swarm.common import state_dict                  # noqa: E402

# ---- the launch file's own settings for this marker method ----
for name in ('launch', 'launch.actions', 'launch.conditions', 'launch.launch_description_sources',
             'launch_ros.actions', 'launch_ros.parameter_descriptions', 'launch.substitutions'):
    m = fakeros.module(name)
    m.__getattr__ = lambda attr: type(attr, (), {'__init__': lambda self, *a, **k: None})
fakeros.module('ament_index_python.packages').get_package_share_directory = lambda pkg: PKG
spec = importlib.util.spec_from_file_location('indoor_launch', Path(PKG) / 'launch/indoor_rgbd.launch.py')
launch_file = importlib.util.module_from_spec(spec)
spec.loader.exec_module(launch_file)
CONFIG_PATH = Path(PKG) / 'config/hardware.yaml'
CFG = yaml.safe_load(CONFIG_PATH.read_text())
N = len(cl.IDS)
scene, ADAPTER, FLIGHT, SUMMARY = launch_file.aruco_setup(CONFIG_PATH, N, False, 1.0, method=METHOD)
TMP = Path(tempfile.mkdtemp())
WORLD = wb.build_world(Path(PKG) / 'worlds/indoor_rgbd_arena.sdf', N, TMP / 'world.sdf', perspective=False, aruco=scene)
_, DRONES, CAMERA = rw.read_world(WORLD)


class CameraRig(cl.Rig):
    """closed_loop.Rig with the drawn camera and the real adapter instead of a noisy copy of the truth."""

    def __init__(self, **kw):
        super().__init__(**kw)
        CTX.pubs['/swarm/estimated_state'].remove(self.state_pub)     # the adapter is the only source
        self.image_pub = self.create_publisher(Image, wb.ARUCO_IMAGE_TOPIC, 10)
        self.queue = []
        self.rng = np.random.default_rng(5)
        self.frame_no = 0
        self.invalid = {d: 0.0 for d in cl.IDS}
        self.reasons = {}
        self.levels = {}
        self.est = None
        self.create_subscription(SwarmState, '/swarm/estimated_state', lambda m: setattr(self, 'est', m), 10)
        self.create_subscription(String, '/vision/localization_status', self.on_status, 10)
        self.create_subscription(String, '/swarm/collision_status', self.on_collision, 10)
        self.create_timer(0.05, self.watch)

    def publish_estimate(self):
        pass                                     # the adapter publishes /swarm/estimated_state

    def camera(self):
        self.queue.append((CTX.t, {d: (tuple(p.p), (p.tilt[1], p.tilt[0], p.yaw)) for d, p in self.plants.items()}))
        while self.queue and CTX.t - self.queue[0][0] >= LATENCY:
            t, poses = self.queue.pop(0)
            self.frame_no += 1
            if not self.vision_on or self.rng.random() < SKIP:
                continue
            numbered = {int(d[1:]): (p[0], p[1], p[2], a[0], a[1], a[2]) for d, (p, a) in poses.items()}
            picture = rw.draw(CAMERA, DRONES, numbered, seed=self.frame_no)
            msg = Image()
            msg.header.stamp = fakeros.TimeObj(nanoseconds=int(round(t * 1e9))).to_msg()
            msg.height, msg.width, msg.encoding, msg.step = picture.shape[0], picture.shape[1], 'mono8', picture.shape[1]
            msg.data = picture.tobytes()
            self.image_pub.publish(msg)

    def on_status(self, msg):
        self.last_status = json.loads(msg.data)

    def on_collision(self, msg):
        try:
            status = json.loads(msg.data).get('status')
        except ValueError:
            return
        if any(p.p[2] > p.floor + 0.3 for p in self.plants.values()):
            self.levels[status] = self.levels.get(status, 0) + 1

    def watch(self):
        if self.est is None:
            return
        states = state_dict(self.est)
        for d, plant in self.plants.items():
            if plant.p[2] > plant.floor + 0.15 and not states.get(d, {}).get('valid'):
                self.invalid[d] += 0.05
                reason = getattr(self, 'last_status', {}).get('reason', '')
                self.reasons[reason] = self.reasons.get(reason, 0) + 1


cl.Rig = CameraRig
cl.CTX.params = {}


def run():
    mission = CFG['mission']
    shape = {k: float(mission[k]) for k in ('altitude', 'spacing_scale', 'circle_radius', 'wave_amplitude')
             if mission.get(k) is not None}
    limits = {'xy_limit': float(mission['xy_limit']), 'z_limit': float(mission['z_limit'])}
    coll = CFG['collision']
    starts = [tuple(DRONES[i]['pose'][:3]) for i in range(1, N + 1)]
    nodes = cl.build(TMP / 'log', mission_params=dict(shape, preflight_min_separation=float(coll['warning_distance'])),
                     limits=limits, starts=starts)
    controller = dict(CFG['controller'])
    if SPEED:
        controller['max_xy_speed'] = SPEED
    nodes['controller'].gains.update({k: float(v) for k, v in controller.items() if k in nodes['controller'].gains})
    CTX.params['positioning_adapter'] = {k: v for k, v in ADAPTER.items() if k != 'use_sim_time'}
    adapter = pa.PositioningAdapter()
    rig, bridge = nodes['rig'], nodes['bridge']
    CTX.run(3.0)
    answer = None
    for _ in range(60):
        answer = call_service('/mission/select_line_circle_wave')
        if answer.success:
            break
        CTX.run(0.1)
    print(f'  [{METHOD}] {SUMMARY}')
    print(f"  start: {answer.message}  (status {rig.last_status.get('phase') if hasattr(rig, 'last_status') else '?'})")
    CTX.run(80.0)
    return nodes, adapter


if __name__ == '__main__':
    nodes, adapter = run()
    rig, bridge = nodes['rig'], nodes['bridge']
    wave = rig.history['error'].get('circle_wave', [])
    print(f"  phases {rig.history['phases']}")
    print(f"  emergency: {bridge.emergency_reason}; safety: {rig.statuses['safety'].mode} {rig.statuses['safety'].reason[:100]}")
    print(f"  invalid while airborne (s): {({d: round(v, 2) for d, v in rig.invalid.items()})}")
    print(f"  reasons: {dict(sorted(rig.reasons.items(), key=lambda kv: -kv[1])[:5])}")
    print(f"  min separation {rig.history['min_sep']:.2f} m; collision levels in the air: {rig.levels}; "
          f"circle wave rms {cl.rms([r[0] for r in wave])*100:.1f} cm")
    nodes['logger'].destroy_node()
    if '--report-only' not in args:
        check('circle_wave' in rig.history['phases'] and bridge.emergency_reason is None,
              f'[{METHOD}] Task 1 then Task 2 flown with the camera in the loop, no emergency')
        check(max(rig.invalid.values()) == 0.0, f'[{METHOD}] no drone lost by the camera pipeline while airborne')
        check(set(rig.levels) == {'SAFE'}, f'[{METHOD}] collision status SAFE for the whole flight ({rig.levels})')
        check(rig.history['min_sep'] > 0.65, f"[{METHOD}] true separation never under 0.65 m ({rig.history['min_sep']:.2f} m)")
        print(f"\n{'ALL CAMERA-LOOP CHECKS PASSED' if not check.failed else str(check.failed) + ' CAMERA-LOOP CHECK(S) FAILED'}")
        sys.exit(1 if check.failed else 0)

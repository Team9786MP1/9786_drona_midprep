"""Browser dashboard for the four-drone PlutoX swarm.

One ROS 2 node that
  * subscribes to Gazebo odometry, estimated state, collision/safety/mission
    status topics and any sensor_msgs/Image topic,
  * serves a single-page dashboard over plain HTTP (stdlib only),
  * streams telemetry as Server-Sent Events (/api/stream, ~10 Hz),
  * streams Gazebo camera topics as MJPEG (/video?topic=...),
  * exposes a whitelisted set of mission services (/api/service).

Open http://localhost:8080 once the simulation is running.
The dashboard is observation-only except for the mission buttons (same services
as the documented `ros2 service call` commands), the formation sliders (ROS
parameters of /swarm_mission) and, in supervisor mode, the simulation launcher.

Supervisor mode (`-p supervisor:=true`, see scripts/swarm_dashboard.sh) lets the
dashboard start and stop `indoor_rgbd.launch.py` itself, so the number of drones
can be changed from the browser. With "start the mission automatically" (the
default) it then starts "Line wave, then circle" by itself once every drone is
tracked and ready.
"""
import json
import math
import os
import signal
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy, HistoryPolicy
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image, Imu
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from drona_interfaces.msg import MissionStatus, SafetyStatus, SwarmState, PeerState, SwarmReference

from .dashboard_core import (ALL_IDS, MAX_DRONES, finite_or_none, image_to_bgr,
                             nearest_neighbours, odometry_summary, per_drone_collision)

try:
    import cv2
except ImportError:  # pragma: no cover - python3-opencv is an exec_depend
    cv2 = None

DEFAULT_IMAGE_TOPICS = ['/arena/rgbd/image', '/vision/debug/image', '/vision/depth/debug_image']
FEEDS_OTHER_COUNTS = ['/arena/rgbd/image', '/arena/perspective/image', '/vision/debug/image']
FEEDS_ARUCO = ['/vision/debug/image', '/arena/perspective/image', '/arena/c920/image']
MARKER_MODES = ('aruco', 'whycon')    # overhead Lenovo FHD WC rehearsal: ArUco tags or WhyCon rings
GENERATED = Path(os.environ.get('ROS_HOME', Path.home() / '.ros')) / 'drona_generated'


def camera_rate(vision):
    """frame_rate_hz from a /vision/localization_status entry, or None."""
    if not vision or _age(vision[1]) > 2.0:
        return None
    rate = vision[0].get('frame_rate_hz')
    return float(rate) if isinstance(rate, (int, float)) else None


def _default_signals():
    # A child of a backgrounded process inherits "ignore SIGINT"; ros2 launch
    # needs the default handler to shut Gazebo down cleanly.
    signal.signal(signal.SIGINT, signal.SIG_DFL)
    signal.signal(signal.SIGTERM, signal.SIG_DFL)


class SimSupervisor:
    """Starts and stops one `ros2 launch drona_swarm indoor_rgbd.launch.py` child."""

    def __init__(self, enabled, logger):
        self.enabled = enabled
        self.log = logger
        self.proc = None
        self.options = None
        self.started = None
        self.stopping = False
        self.lock = threading.Lock()
        self.log_path = GENERATED / 'sim_launch.log'
        self.auto = {'state': 'off', 'message': ''}

    @staticmethod
    def command(o):
        cmd = ['ros2', 'launch', 'drona_swarm', 'indoor_rgbd.launch.py',
               f"num_drones:={o['num_drones']}", f"vision_mode:={o['vision_mode']}",
               f"performance_mode:={o['performance_mode']}", 'opencv_window:=false',
               f"spacing_scale:={o['spacing_scale']}",
               f"perspective_camera:={'true' if o['perspective_camera'] else 'false'}",
               f"headless:={'true' if o['headless'] else 'false'}", 'dashboard:=false',
               f"architecture:={o.get('architecture', 'central')}"]
        if o['vision_mode'] in MARKER_MODES:
            cmd.append(f"sim_speed:={o['sim_speed']:g}")
        return cmd

    @staticmethod
    def validate(body):
        try:
            n = int(body.get('num_drones', 4))
            spacing = float(body.get('spacing_scale', 1.0))
        except (TypeError, ValueError):
            raise ValueError('num_drones and spacing_scale must be numbers')
        if not 2 <= n <= MAX_DRONES:
            raise ValueError(f'Choose between 2 and {MAX_DRONES} drones')
        if not 0.8 <= spacing <= 1.0:
            raise ValueError('spacing_scale must be between 0.8 and 1.0')
        vision = str(body.get('vision_mode', 'truth'))
        if vision not in ('truth', 'opencv') + MARKER_MODES:
            raise ValueError('vision_mode must be truth, opencv, aruco or whycon')
        if n != 4 and vision == 'opencv':
            vision = 'truth'          # the colour-cap tracker only knows the four marked drones
        perf = str(body.get('performance_mode', 'cpu'))
        if perf not in ('cpu', 'standard'):
            raise ValueError('performance_mode must be cpu or standard')
        try:
            speed = float(body.get('sim_speed', 1.0))
        except (TypeError, ValueError):
            raise ValueError('sim_speed must be a number')
        if not 0.01 <= speed <= 1.0:
            raise ValueError('sim_speed must be between 0.01 and 1.0')
        architecture = str(body.get('architecture', 'central'))
        if architecture not in ('central', 'hybrid'):
            raise ValueError('architecture must be central or hybrid')
        return {'num_drones': n, 'vision_mode': vision, 'performance_mode': perf,
                'architecture': architecture,
                'spacing_scale': round(spacing, 2),
                'perspective_camera': bool(body.get('perspective_camera', True)),
                'headless': bool(body.get('headless', False)),
                'sim_speed': round(speed, 3),
                'auto_mission': bool(body.get('auto_mission', True))}

    def running(self):
        return self.proc is not None and self.proc.poll() is None

    def start(self, body):
        if not self.enabled:
            return {'ok': False, 'message': 'This dashboard was started by the swarm launch. '
                    'Start it with scripts/swarm_dashboard.sh to launch simulations from the browser.'}
        try:
            options = self.validate(body)
        except ValueError as exc:
            return {'ok': False, 'message': str(exc)}
        with self.lock:
            if self.running() or self.stopping:
                return {'ok': False, 'message': 'A simulation is still running. Stop it first.'}
            GENERATED.mkdir(parents=True, exist_ok=True)
            logf = open(self.log_path, 'w')
            cmd = self.command(options)
            logf.write('$ ' + ' '.join(cmd) + '\n')
            logf.flush()
            try:
                self.proc = subprocess.Popen(cmd, stdout=logf, stderr=subprocess.STDOUT,
                                             stdin=subprocess.DEVNULL, start_new_session=True,
                                             preexec_fn=_default_signals)
            except OSError as exc:
                logf.write(f'Could not start ros2: {exc}\n')
                logf.close()
                return {'ok': False, 'message': f'Could not run ros2 launch ({exc}). '
                        'Source /opt/ros/jazzy and the workspace before starting the dashboard.'}
            self.options, self.started, self.stopping = options, time.time(), False
            self.auto = ({'state': 'waiting', 'message': 'Waiting for Gazebo and every drone to be ready',
                          'attempts': 0, 'ready_since': None}
                         if options['auto_mission'] else {'state': 'off', 'message': ''})
        self.log.info('Launched: ' + ' '.join(cmd))
        return {'ok': True, 'message': f"Launching {options['num_drones']} drones. "
                "Gazebo takes 20 to 60 s to come up." +
                (" The mission starts by itself once every drone is ready." if options['auto_mission'] else '')}

    def stop(self):
        if not self.enabled:
            return {'ok': False, 'message': 'Stop the swarm launch from its terminal with Ctrl+C.'}
        with self.lock:
            if not self.running():
                return {'ok': True, 'message': 'No simulation is running'}
            self.stopping = True
            proc = self.proc
        threading.Thread(target=self._terminate, args=(proc,), daemon=True).start()
        return {'ok': True, 'message': 'Stopping the simulation'}

    def _terminate(self, proc):
        try:
            pgid = os.getpgid(proc.pid)
        except ProcessLookupError:
            self.stopping = False
            return
        for sig, wait in ((signal.SIGINT, 15), (signal.SIGTERM, 5), (signal.SIGKILL, 3)):
            try:
                os.killpg(pgid, sig)
            except ProcessLookupError:
                break
            try:
                proc.wait(wait)
            except subprocess.TimeoutExpired:
                continue
            # Gazebo children may outlive the launch process: keep going while
            # anything in the group is alive.
            deadline = time.time() + wait
            while time.time() < deadline:
                try:
                    os.killpg(pgid, 0)
                except ProcessLookupError:
                    break
                time.sleep(0.3)
            else:
                continue
            break
        self.stopping = False

    def status(self):
        tail = []
        if self.log_path.exists():
            with open(self.log_path, 'rb') as f:
                f.seek(0, 2)
                f.seek(max(0, f.tell() - 6000))
                tail = f.read().decode(errors='replace').splitlines()[-30:]
        return {'enabled': self.enabled, 'running': self.running(), 'stopping': self.stopping,
                'options': self.options,
                'uptime': round(time.time() - self.started, 1) if self.running() else None,
                'returncode': None if self.proc is None else self.proc.poll(),
                'command': ' '.join(self.command(self.options)) if self.options else '',
                'auto_mission': {k: v for k, v in self.auto.items() if k in ('state', 'message')},
                'log': tail}

    def shutdown(self):
        if self.running():
            self._terminate(self.proc)

# button id -> (service name, type, request data)
SERVICES = {
    'line_circle': ('/mission/select_line_circle_wave', Trigger, None),
    'line_wave': ('/mission/select_circle', SetBool, False),
    'circle_wave': ('/mission/select_circle', SetBool, True),
    'rotating_wave': ('/mission/select_rotating_circle_wave', Trigger, None),
    'orbit': ('/mission/select_orbit', Trigger, None),
    'start': ('/mission/start', Trigger, None),
    'stop': ('/mission/stop', Trigger, None),
    'land': ('/mission/land', Trigger, None),
    'reset_ids': ('/vision/reset_ids', Trigger, None),
}


def _clean(value):
    """Replace NaN/inf with None so the browser's JSON.parse never fails."""
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    if isinstance(value, dict):
        return {k: _clean(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_clean(v) for v in value]
    return value


def _age(stamp):
    return None if stamp is None else round(time.monotonic() - stamp, 3)


class ImageFeed:
    """Latest frame of one topic; JPEG-encoded lazily, shared by all viewers."""

    def __init__(self):
        self.cond = threading.Condition()
        self.msg = None
        self.seq = 0
        self.jpeg = None
        self.jpeg_seq = -1
        self.received = None
        self.times = []
        self.error = ''

    def push(self, msg):
        with self.cond:
            now = time.monotonic()
            self.msg = msg
            self.seq += 1
            self.received = now
            self.times.append(now)
            if len(self.times) > 30:
                self.times = self.times[-30:]
            self.cond.notify_all()

    def fps(self):
        t = [x for x in self.times if time.monotonic() - x < 3.0]
        return round((len(t) - 1) / (t[-1] - t[0]), 1) if len(t) > 1 and t[-1] > t[0] else 0.0

    def frame(self, last_seq, max_width, quality, timeout):
        with self.cond:
            if self.seq == last_seq:
                self.cond.wait(timeout)
            if self.msg is None or self.seq == last_seq:
                return None, last_seq
            if self.jpeg_seq != self.seq:
                msg = self.msg
                try:
                    img = image_to_bgr(msg.encoding, msg.width, msg.height, msg.step, msg.data)
                    if max_width and img.shape[1] > max_width:
                        h = int(img.shape[0] * max_width / img.shape[1])
                        img = cv2.resize(img, (max_width, h), interpolation=cv2.INTER_AREA)
                    ok, enc = cv2.imencode('.jpg', img, [int(cv2.IMWRITE_JPEG_QUALITY), quality])
                    if not ok:
                        raise ValueError('JPEG encoding failed')
                    self.jpeg = enc.tobytes()
                    self.error = ''
                except Exception as exc:  # keep streaming other topics
                    self.error = str(exc)
                    self.jpeg = None
                self.jpeg_seq = self.seq
            return self.jpeg, self.seq


class DashboardNode(Node):
    def __init__(self):
        super().__init__('swarm_dashboard')
        p = {'host': '0.0.0.0', 'port': 8080, 'image_topics': DEFAULT_IMAGE_TOPICS,
             'jpeg_quality': 70, 'max_fps': 12.0, 'image_max_width': 720,
             'critical_distance': .50, 'warning_distance': .56, 'safe_distance': .65,
             'xy_limit': 1.26, 'z_limit': 3.048, 'web_root': '',
             'num_drones': 0, 'supervisor': False}
        for k, v in p.items():
            self.declare_parameter(k, v)
        g = lambda k: self.get_parameter(k).value
        self.host, self.port = str(g('host')), int(g('port'))
        self.quality = int(g('jpeg_quality'))
        self.max_fps = max(1.0, float(g('max_fps')))
        self.max_width = int(g('image_max_width'))
        self.limits = {k: float(g(k)) for k in
                       ('critical_distance', 'warning_distance', 'safe_distance', 'xy_limit', 'z_limit')}
        self.web_root = str(g('web_root'))
        self.num_drones_param = int(g('num_drones'))
        self.supervisor = SimSupervisor(bool(g('supervisor')), self.get_logger())
        self.mission_config = None
        self.mission_config_t = None
        self.cb = ReentrantCallbackGroup()
        self.lock = threading.Lock()

        self.truth = {d: None for d in ALL_IDS}
        self.truth_t = {d: None for d in ALL_IDS}
        self.imu = {d: None for d in ALL_IDS}
        self.imu_t = {d: None for d in ALL_IDS}
        self.estimate = None
        self.estimate_t = None
        self.reference = None
        self.reference_t = None
        self.collision = None
        self.collision_t = None
        self.status = {}  # name -> (dict, monotonic)
        self.agents = {}  # drone id -> (dict, monotonic), hybrid architecture only
        self.heard = {}   # drone id -> {peer: {...}} from /drone_<i>/agent_report (who hears whom)
        for i in range(1, 11):
            self.create_subscription(String, f'/drone_{i}/agent_report', self.on_agent_report, 10,
                                     callback_group=self.cb)
        self.create_subscription(PeerState, '/swarm/peer_state', self.on_peer,
                                 QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                                            history=HistoryPolicy.KEEP_LAST), callback_group=self.cb)

        for i, d in enumerate(ALL_IDS, start=1):
            self.create_subscription(Odometry, f'/gazebo/drone_{i}/odom',
                                     lambda m, k=d: self.on_odom(k, m), 10, callback_group=self.cb)
            self.create_subscription(Imu, f'/drone_{i}/imu',
                                     lambda m, k=d: self.on_imu(k, m), qos_profile_sensor_data,
                                     callback_group=self.cb)
        self.create_subscription(SwarmState, '/swarm/estimated_state', self.on_estimate, 10,
                                 callback_group=self.cb)
        self.create_subscription(SwarmReference, '/swarm/reference', self.on_reference, 10,
                                 callback_group=self.cb)
        self.create_subscription(String, '/swarm/collision_status', self.on_collision, 10,
                                 callback_group=self.cb)
        for name, topic in (('safety', '/swarm/safety_status'),
                            ('onboard', '/swarm/onboard_landing_status')):
            self.create_subscription(SafetyStatus, topic,
                                     lambda m, n=name: self.on_safety(n, m), 10, callback_group=self.cb)
        self.create_subscription(MissionStatus, '/swarm/mission_status', self.on_mission, 10,
                                 callback_group=self.cb)
        self.create_subscription(String, '/swarm/mission_config', self.on_mission_config, 10,
                                 callback_group=self.cb)
        self.param_client = self.create_client(SetParameters, '/swarm_mission/set_parameters',
                                               callback_group=self.cb)
        for name, topic in (('truth_localization', '/swarm/truth_localization_status'),
                            ('vision_localization', '/vision/localization_status')):
            self.create_subscription(String, topic, lambda m, n=name: self.on_text(n, m), 10,
                                     callback_group=self.cb)

        self.feeds = {}
        self.feed_lock = threading.Lock()
        for topic in list(g('image_topics')):
            self.feed(topic)
        self.image_topics = list(g('image_topics'))
        self.image_topics_t = 0.0
        # Feeds named by the launch file (for example the ArUco ones) are the panels' defaults.
        self.launch_feeds = list(g('image_topics')) if list(g('image_topics')) != DEFAULT_IMAGE_TOPICS else None

        self.clients_ = {}
        for key, (name, kind, _) in SERVICES.items():
            if name not in self.clients_:
                self.clients_[name] = self.create_client(kind, name, callback_group=self.cb)
        threading.Thread(target=self.auto_mission_loop, daemon=True).start()

    # ---------------- automatic mission start ----------------
    AUTO_READY_FOR = 3.0      # s of continuous readiness before the mission is started
    AUTO_ATTEMPTS = 20
    MIN_CAMERA_HZ = 5.0       # camera frames per simulated second needed to start (marker modes; was 10,
                              # too strict for the CPU profile; flights were checked at 5)

    def swarm_ready(self):
        """True when the mission node, every drone's onboard check and localization are ready."""
        with self.lock:
            mission = self.status.get('mission')
            onboard = self.status.get('onboard')
            safety = self.status.get('safety')
            vision = self.status.get('vision_localization')
            est, est_t = self.estimate, self.estimate_t
        if not mission or not onboard or not est:
            return False, 'Waiting for the swarm nodes to start'
        if _age(mission[1]) > 2.0 or _age(onboard[1]) > 2.0 or _age(est_t) > 2.0:
            return False, 'Waiting for the swarm nodes to report'
        if mission[0]['phase'] == 'emergency_landing':
            return False, 'Emergency landing latched: stop and relaunch the simulation'
        if mission[0]['phase'] != 'idle':
            return False, f"Mission already running ({mission[0]['phase']})"
        if onboard[0]['mode'] != 'ONBOARD_READY':
            return False, f"Waiting for the drones: {onboard[0]['mode']}"
        if not est or not all(v['valid'] for v in est.values()):
            missing = [k for k, v in (est or {}).items() if not v['valid']]
            return False, 'Waiting for positions of ' + (', '.join(missing) or 'all drones')
        if not mission[0]['ready']:
            return False, 'Waiting for the mission node to accept a start'
        rate = camera_rate(vision)
        if rate is not None and rate < self.MIN_CAMERA_HZ:
            # A camera that renders slower than this loses drones in flight and the
            # swarm lands. Starting now would only end in an emergency landing.
            return False, (f'Camera delivers {rate:.0f} frames per simulated second (needs '
                           f'{self.MIN_CAMERA_HZ:.0f}): stop, choose a lower Simulation speed and relaunch')
        if safety and _age(safety[1]) < 2.0 and safety[0]['mode'] not in ('WAITING', 'FLIGHT', 'HOLD'):
            return False, f"Safety supervisor: {safety[0]['mode']}"
        return True, 'Ready'

    def auto_mission_loop(self):
        while rclpy.ok():
            time.sleep(0.5)
            sup = self.supervisor
            auto = sup.auto
            if auto.get('state') not in ('waiting', 'starting'):
                continue
            if not sup.running():
                auto.update(state='off', message='')
                continue
            ready, why = self.swarm_ready()
            if not ready:
                auto.update(ready_since=None, message=why)
                if why.startswith('Mission already running'):
                    auto.update(state='started', message='Mission running')
                continue
            if auto.get('ready_since') is None:
                auto['ready_since'] = time.monotonic()
            if time.monotonic() - auto['ready_since'] < self.AUTO_READY_FOR:
                auto['message'] = 'All drones ready; starting the mission in a moment'
                continue
            auto['state'] = 'starting'
            result = self.call('line_circle')
            if result['ok']:
                auto.update(state='started', message='"Line wave, then circle" started automatically')
                self.get_logger().info('Automatic mission start: ' + result['message'])
            else:
                auto['attempts'] = auto.get('attempts', 0) + 1
                auto.update(ready_since=None, message='Start refused, retrying: ' + result['message'])
                if auto['attempts'] >= self.AUTO_ATTEMPTS:
                    auto.update(state='failed', message='Could not start the mission: ' + result['message'])
                else:
                    auto['state'] = 'waiting'

    # ---------------- subscriptions ----------------
    def on_odom(self, drone, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        v, w = msg.twist.twist.linear, msg.twist.twist.angular
        try:
            summary = odometry_summary((p.x, p.y, p.z), (q.x, q.y, q.z, q.w),
                                       (v.x, v.y, v.z), (w.x, w.y, w.z))
        except ValueError:
            return
        with self.lock:
            self.truth[drone] = summary
            self.truth_t[drone] = time.monotonic()

    def on_imu(self, drone, msg):
        a = msg.linear_acceleration
        with self.lock:
            self.imu[drone] = [a.x, a.y, a.z]
            self.imu_t[drone] = time.monotonic()

    def on_estimate(self, msg):
        data = {}
        for s in msg.drones:
            data[s.drone_id] = {'p': [s.position.x, s.position.y, s.position.z],
                                'v': [s.velocity.x, s.velocity.y, s.velocity.z],
                                'valid': bool(s.valid), 'confidence': finite_or_none(s.confidence)}
        with self.lock:
            self.estimate = data
            self.estimate_t = time.monotonic()

    def on_reference(self, msg):
        data = {r.drone_id: [r.position.x, r.position.y, r.position.z] for r in msg.drones}
        with self.lock:
            self.reference = data
            self.reference_t = time.monotonic()

    def on_collision(self, msg):
        try:
            report = json.loads(msg.data)
        except ValueError:
            return
        with self.lock:
            self.collision = report
            self.collision_t = time.monotonic()

    def on_safety(self, name, msg):
        data = {'safe': bool(msg.safe), 'mode': msg.mode, 'reason': msg.reason,
                'min_separation': finite_or_none(msg.min_separation),
                'tracking_rmse': finite_or_none(msg.tracking_rmse),
                'flagged_ids': list(msg.flagged_ids)}
        with self.lock:
            self.status[name] = (data, time.monotonic())

    def on_peer(self, msg):
        item = {'id': msg.drone_id, 'mode': msg.mode, 'intent': msg.intent, 'reason': msg.reason,
                'phase': msg.phase, 'plan_id': int(msg.plan_id), 'plan_clock': float(msg.plan_clock),
                'lag': float(msg.lag), 'armed': bool(msg.armed), 'position_valid': bool(msg.position_valid),
                # Hybrid: the slot this drone's own agent is flying to (its own plan clock).
                'target': [float(msg.target.x), float(msg.target.y), float(msg.target.z)]}
        with self.lock:
            self.agents[msg.drone_id] = (item, time.monotonic())

    def on_agent_report(self, msg):
        try:
            report = json.loads(msg.data)
        except ValueError:
            return
        if isinstance(report.get('drone'), str) and isinstance(report.get('heard'), dict):
            with self.lock:
                self.heard[report['drone']] = report['heard']

    def on_mission(self, msg):
        data = {'phase': msg.phase, 'mission': msg.mission,
                'elapsed_sec': finite_or_none(msg.elapsed_sec),
                'ready': bool(msg.ready), 'reason': msg.reason}
        with self.lock:
            self.status['mission'] = (data, time.monotonic())

    def on_mission_config(self, msg):
        try:
            config = json.loads(msg.data)
        except ValueError:
            return
        with self.lock:
            self.mission_config = config
            self.mission_config_t = time.monotonic()

    def on_text(self, name, msg):
        entry = {'text': msg.data[:600]}
        try:                              # the adapter's status is JSON: keep its key figures whole
            data = json.loads(msg.data)
        except ValueError:
            data = None
        if isinstance(data, dict):
            for key in ('method', 'phase', 'reason', 'frame_rate_hz', 'longest_gap_s'):
                if key in data:
                    entry[key] = data[key]
        with self.lock:
            self.status[name] = (entry, time.monotonic())

    # ---------------- images ----------------
    def feed(self, topic):
        with self.feed_lock:
            if topic not in self.feeds:
                f = ImageFeed()
                self.feeds[topic] = f
                self.create_subscription(Image, topic, f.push, qos_profile_sensor_data,
                                         callback_group=self.cb)
            return self.feeds[topic]

    def list_image_topics(self):
        if time.monotonic() - self.image_topics_t > 2.0:
            found = [n for n, types in self.get_topic_names_and_types()
                     if 'sensor_msgs/msg/Image' in types]
            self.image_topics = sorted(set(found) | set(self.feeds))
            self.image_topics_t = time.monotonic()
        return self.image_topics

    # ---------------- services ----------------
    def call(self, key, timeout=6.0):
        if key not in SERVICES:
            return {'ok': False, 'message': f'unknown action {key}'}
        name, kind, data = SERVICES[key]
        client = self.clients_[name]
        if not client.wait_for_service(timeout_sec=1.0):
            return {'ok': False, 'message': f'{name} is not available. Is the swarm launch running?'}
        req = kind.Request()
        if kind is SetBool:
            req.data = bool(data)
        future = client.call_async(req)
        done = threading.Event()
        future.add_done_callback(lambda _: done.set())
        if not done.wait(timeout):
            return {'ok': False, 'message': f'{name} did not answer within {timeout:.0f} s'}
        res = future.result()
        return {'ok': bool(res.success), 'message': res.message or name}

    def set_formation(self, body, timeout=4.0):
        names = {'radius': 'circle_radius', 'amplitude': 'wave_amplitude', 'period': 'wave_period',
                 'line_wave': 'line_wave_sec'}
        params = []
        for key, name in names.items():
            if body.get(key) is not None:
                try:
                    value = float(body[key])
                except (TypeError, ValueError):
                    return {'ok': False, 'message': f'{key} must be a number'}
                params.append(Parameter(name=name, value=ParameterValue(
                    type=ParameterType.PARAMETER_DOUBLE, double_value=value)))
        if not params:
            return {'ok': False, 'message': 'Nothing to change'}
        if not self.param_client.wait_for_service(timeout_sec=1.0):
            return {'ok': False, 'message': 'The mission node is not running'}
        future = self.param_client.call_async(SetParameters.Request(parameters=params))
        done = threading.Event()
        future.add_done_callback(lambda _: done.set())
        if not done.wait(timeout):
            return {'ok': False, 'message': 'The mission node did not answer'}
        failed = [r.reason for r in future.result().results if not r.successful]
        if failed:
            return {'ok': False, 'message': failed[0]}
        return {'ok': True, 'message': 'Formation updated'}

    def active_count(self, config, truth_age):
        if config and isinstance(config.get('num_drones'), int):
            return max(1, min(MAX_DRONES, config['num_drones']))
        opts = self.supervisor.options
        if opts and self.supervisor.running():
            return opts['num_drones']
        if self.num_drones_param:
            return self.num_drones_param
        live = [i for i, d in enumerate(ALL_IDS, start=1)
                if truth_age[d] is not None and truth_age[d] < 2.0]
        return max(live) if live else 4

    def default_feeds(self, n):
        opts = self.supervisor.options if self.supervisor.running() else None
        if opts:
            if opts['vision_mode'] in MARKER_MODES:
                return FEEDS_ARUCO
            return DEFAULT_IMAGE_TOPICS if opts['num_drones'] == 4 and opts['vision_mode'] == 'opencv' else FEEDS_OTHER_COUNTS
        if self.launch_feeds:
            return self.launch_feeds
        return DEFAULT_IMAGE_TOPICS if n == 4 else FEEDS_OTHER_COUNTS

    # ---------------- snapshot ----------------
    def snapshot(self):
        with self.lock:
            truth = dict(self.truth)
            truth_age = {d: _age(self.truth_t[d]) for d in ALL_IDS}
            imu = dict(self.imu)
            imu_age = {d: _age(self.imu_t[d]) for d in ALL_IDS}
            est, est_age = self.estimate, _age(self.estimate_t)
            ref, ref_age = self.reference, _age(self.reference_t)
            coll, coll_age = self.collision, _age(self.collision_t)
            status = {k: dict(v[0], age=_age(v[1])) for k, v in self.status.items()}
            config, config_age = self.mission_config, _age(self.mission_config_t)
            agents = [dict(item, age=_age(at), heard=self.heard.get(d, {}))
                      for d, (item, at) in sorted(self.agents.items(), key=lambda kv: int(kv[0][1:]))
                      if _age(at) is not None and _age(at) < 5.0]
        if config_age is not None and config_age > 5.0:
            config = None
        n = self.active_count(config, truth_age)
        ids = ALL_IDS[:n]
        per = per_drone_collision(coll, ids)
        fresh = {d: truth[d]['p'] for d in ids
                 if truth[d] is not None and truth_age[d] is not None and truth_age[d] < 1.0}
        nn = nearest_neighbours(fresh)
        flagged = set((status.get('safety') or {}).get('flagged_ids', []))
        # Target of each drone. Hybrid: the target its own agent reports in
        # /swarm/peer_state (agents run their own plan clock). Central: the
        # mission node's /swarm/reference.
        agent_target = {a['id']: a['target'] for a in agents
                        if a.get('age') is not None and a['age'] < 1.0 and a.get('plan_id', 0) > 0
                        and a.get('mode') in ('FLYING', 'HOLD', 'LANDING')}
        mission_target = (ref or {}) if ref_age is not None and ref_age < 1.0 else {}
        drones = []
        for i, d in enumerate(ids, start=1):
            t = truth[d]
            # Camera estimate; ignored once older than 0.5 s so a stopped camera
            # does not keep reporting its last position as a localization error.
            e = (est or {}).get(d) if est_age is not None and est_age < 0.5 else None
            err = None
            if t and e and e['valid'] and truth_age[d] is not None and truth_age[d] < 1.0:
                err = math.dist(t['p'], e['p'])
            drones.append({'id': d, 'index': i, 'truth': t, 'truth_age': truth_age[d],
                           'estimate': e, 'estimate_error_m': err,
                           'target': agent_target.get(d) or mission_target.get(d),
                           'target_source': ('agent' if d in agent_target else
                                             'mission' if mission_target.get(d) else None),
                           'accel': imu.get(d), 'imu_age': imu_age[d],
                           'collision': per[d], 'truth_nearest': nn.get(d),
                           'flagged': d in flagged})
        sim_time = self.get_clock().now().nanoseconds * 1e-9
        with self.feed_lock:
            images = {t: {'fps': f.fps(), 'age': _age(f.received), 'error': f.error,
                          'size': [f.msg.width, f.msg.height] if f.msg else None,
                          'encoding': f.msg.encoding if f.msg else None}
                      for t, f in self.feeds.items()}
        return _clean({'wall_time': time.time(), 'sim_time': sim_time, 'drones': drones,
                'architecture': 'hybrid' if agents else 'central',
                'num_drones': n, 'mission_config': config, 'supervisor': self.supervisor.status(),
                'default_feeds': self.default_feeds(n),
                'collision': {'status': (coll or {}).get('status', 'UNKNOWN'),
                              'pairs': (coll or {}).get('pairs', []), 'age': coll_age},
                'estimate_age': est_age, 'status': status, 'limits': self.limits, 'agents': agents,
                'images': images, 'image_topics': self.list_image_topics()})


def find_web_root(node):
    if node.web_root:
        return Path(node.web_root)
    try:
        from ament_index_python.packages import get_package_share_directory
        share = Path(get_package_share_directory('drona_swarm')) / 'web'
        if share.exists():
            return share
    except Exception:
        pass
    return Path(__file__).resolve().parent.parent / 'web'


def make_handler(node, web_root):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'

        def log_message(self, *args):
            pass

        def _send(self, code, body, ctype='application/json'):
            data = body if isinstance(body, bytes) else body.encode()
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(data)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            url = urlparse(self.path)
            if url.path in ('/', '/index.html'):
                page = web_root / 'dashboard.html'
                if not page.exists():
                    return self._send(500, f'dashboard.html not found in {web_root}', 'text/plain')
                return self._send(200, page.read_bytes(), 'text/html; charset=utf-8')
            if url.path == '/api/state':
                return self._send(200, json.dumps(node.snapshot()))
            if url.path == '/api/stream':
                return self.stream_events()
            if url.path == '/video':
                topic = parse_qs(url.query).get('topic', [''])[0]
                if not topic.startswith('/'):
                    return self._send(400, 'topic must be an absolute ROS topic name', 'text/plain')
                return self.stream_video(topic)
            self._send(404, 'not found', 'text/plain')

        def do_POST(self):
            url = urlparse(self.path)
            length = int(self.headers.get('Content-Length', 0) or 0)
            try:
                body = json.loads(self.rfile.read(length) or b'{}')
            except ValueError:
                return self._send(400, json.dumps({'ok': False, 'message': 'invalid JSON'}))
            if url.path == '/api/service':
                result = node.call(str(body.get('action', '')))
            elif url.path == '/api/formation':
                result = node.set_formation(body)
            elif url.path == '/api/sim/start':
                result = node.supervisor.start(body)
            elif url.path == '/api/sim/stop':
                result = node.supervisor.stop()
            else:
                return self._send(404, 'not found', 'text/plain')
            self._send(200, json.dumps(result))

        def stream_events(self):
            self.send_response(200)
            self.send_header('Content-Type', 'text/event-stream')
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Connection', 'keep-alive')
            self.end_headers()
            try:
                while rclpy.ok():
                    payload = json.dumps(node.snapshot(), allow_nan=False, default=str)
                    self.wfile.write(f'data: {payload}\n\n'.encode())
                    self.wfile.flush()
                    time.sleep(0.1)
            except (BrokenPipeError, ConnectionResetError, ValueError):
                pass
            self.close_connection = True

        def stream_video(self, topic):
            feed = node.feed(topic)
            self.send_response(200)
            self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Connection', 'close')
            self.end_headers()
            seq, period = -1, 1.0 / node.max_fps
            try:
                while rclpy.ok():
                    start = time.monotonic()
                    jpeg, seq = feed.frame(seq, node.max_width, node.quality, timeout=1.0)
                    if jpeg:
                        self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\n'
                                         + f'Content-Length: {len(jpeg)}\r\n\r\n'.encode()
                                         + jpeg + b'\r\n')
                        self.wfile.flush()
                    rest = period - (time.monotonic() - start)
                    if rest > 0:
                        time.sleep(rest)
            except (BrokenPipeError, ConnectionResetError):
                pass
            self.close_connection = True

    return Handler


def main():
    rclpy.init()
    node = DashboardNode()
    if cv2 is None:
        node.get_logger().error('python3-opencv is missing; camera feeds will not stream')
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    web_root = find_web_root(node)
    server = ThreadingHTTPServer((node.host, node.port), make_handler(node, web_root))
    server.daemon_threads = True
    shown = 'localhost' if node.host in ('0.0.0.0', '') else node.host
    node.get_logger().info(f'Swarm dashboard on http://{shown}:{node.port}  (web root {web_root})')
    try:
        server.serve_forever(poll_interval=0.5)
    except KeyboardInterrupt:
        pass
    finally:
        node.supervisor.shutdown()
        server.shutdown()
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

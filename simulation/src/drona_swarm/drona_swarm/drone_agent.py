"""One drone's agent in the hybrid architecture (one process per drone).

    ros2 run drona_swarm drone_agent --ros-args -p drone_id:=d2 -p backend:=pluto

Every agent:
  * reads its OWN entry of /swarm/estimated_state (the camera),
  * reads the MissionPlan of the coordinator (mission node) once, and its heartbeat,
  * computes its own slot of the formation from the plan (no coordinator needed in flight),
  * shares a PeerState with every other agent, peer to peer, and agrees with them
    on HOLD / LAND (strictest wins, see hybrid_core),
  * flies its drone through one backend:
        pluto   Drona's unmodified plutonode for this drone (/drone_<i>/drone_command),
                with the same stick mathematics as pluto_bridge
        gazebo  /drone_<i>/agent_command to gazebo_command, which plays the firmware

All decisions are in hybrid_core.AgentBrain (ROS-free, tested offline); this file is
the ROS glue. If this process stops, the launch file stops this drone's plutonode
and the firmware's signal-loss landing brings the drone down; the other agents see
the silence within peer_timeout and follow on_peer_loss.
"""
import json
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rcl_interfaces.msg import ParameterDescriptor
from std_msgs.msg import String
from drona_interfaces.msg import SwarmState, MissionPlan, PeerState, SafetyStatus, AgentCommand
from .core import IDS
from .common import now, age, point, vector, xyz, timing_tolerance
from . import hybrid_core as hc

G = 9.80665

PEER_QOS = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
PLAN_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL)


def read_parameters(node, defaults):
    """Declare every default; cast the value to the default's type."""
    any_type = ParameterDescriptor(dynamic_typing=True)
    values = {}
    for key, default in defaults.items():
        node.declare_parameter(key, default, any_type)
        value = node.get_parameter(key).value
        if isinstance(default, bool):
            value = bool(value)
        elif isinstance(default, int):
            value = int(value)
        elif isinstance(default, float):
            value = float(value)
        else:
            value = str(value)
        values[key] = value
    return values


def plan_dict(msg):
    return {'plan_id': int(msg.plan_id), 'command': msg.command, 'kind': msg.kind,
            'start_time': float(msg.start_time), 'altitude': float(msg.altitude),
            'spacing_scale': float(msg.spacing_scale), 'radius': float(msg.radius),
            'wave_amplitude': float(msg.wave_amplitude), 'wave_period': float(msg.wave_period),
            'line_wave_sec': float(msg.line_wave_sec), 'drone_ids': list(msg.drone_ids),
            'start_positions': [xyz(p) for p in msg.start_positions],
            'start_velocities': [xyz(v) for v in msg.start_velocities]}


def peer_dict(msg):
    return {'drone_id': msg.drone_id, 'seq': int(msg.seq), 'plan_id': int(msg.plan_id),
            'mode': msg.mode, 'intent': msg.intent, 'reason': msg.reason, 'phase': msg.phase,
            'armed': bool(msg.armed), 'position_valid': bool(msg.position_valid),
            'position': xyz(msg.position), 'velocity': xyz(msg.velocity),
            'lag': float(msg.lag), 'plan_clock': float(msg.plan_clock)}


# --------------------------------------------------------------------------
# Backends
# --------------------------------------------------------------------------
class PlutoBackend:
    """This drone's plutonode: the per-drone half of pluto_bridge."""

    def __init__(self, node, drone_id, index, p):
        from . import pluto_bridge as pb          # imported here: needs custom_msgs
        from custom_msgs.msg import PlutoMsg
        from custom_msgs.srv import PlutoPilot
        from sensor_msgs.msg import Imu
        from nav_msgs.msg import Odometry
        self.pb, self.PlutoMsg, self.Imu, self.Odometry = pb, PlutoMsg, Imu, Odometry
        self.node, self.id, self.index, self.p = node, drone_id, index, p
        self.curve = pb.StickCurve(p['rc_rate'], p['rc_expo'], p['max_angle_decideg'])
        self.link = pb.DroneLink(drone_id, index,
                                 pb.TiltController(p['kv_xy'], p['ki_xy'], p['max_tilt_deg'],
                                                   p['max_integral_tilt_deg'], p['tilt_slew_deg_per_s']),
                                 pb.ClimbRateModulator(p['throttle_per_mps'], p['throttle_deadband'],
                                                       p['max_z_speed'], p['climb_quantum_m']))
        self.config_yaw = math.radians(p['arm_yaw_deg'])
        self.link.arm_yaw = self.config_yaw
        self.vision_yaw = None
        self.landed = False
        self.liftoff_failed = False
        self.heartbeat_high, self.heartbeat_at = False, None
        self.pub = node.create_publisher(PlutoMsg, f'/drone_{index}/drone_command', 10)
        self.imu_pub = node.create_publisher(Imu, f'/drone_{index}/imu', 10)
        self.odom_pub = (node.create_publisher(Odometry, f'/gazebo/drone_{index}/odom', 10)
                         if p['publish_dashboard_odom'] else None)
        node.create_service(PlutoPilot, f'/drone_{index}/pluto_service', self.on_telemetry)
        node.create_subscription(String, '/vision/drone_yaw', self.on_yaw, 10)

    # inputs
    def on_telemetry(self, request, response):
        values = {
            'roll': float(request.roll), 'pitch': float(request.pitch), 'yaw': float(request.yaw),
            'acc': (float(request.acc_x), float(request.acc_y), float(request.acc_z)),
            'gyro': (float(request.gyro_x), float(request.gyro_y), float(request.gyro_z)),
            'mag': (float(request.mag_x), float(request.mag_y), float(request.mag_z)),
            'alt': float(request.alt), 'battery': float(request.battery), 'rssi': int(request.rssi)}
        self.link.observe(values, now(self.node))
        return response

    def on_yaw(self, msg):
        try:
            yaw = json.loads(msg.data).get(self.id)
        except (ValueError, AttributeError):
            return
        if isinstance(yaw, (int, float)) and math.isfinite(yaw):
            self.vision_yaw = (float(yaw), now(self.node))

    # status for the brain
    def status(self, t):
        p, link = self.p, self.link
        problem = link.link_problem(t, p['telemetry_timeout'], p['max_ground_tilt_deg'], p['min_battery_v'])
        ground = link.state == self.pb.DISARMED
        return {'ready': ground and not problem, 'problem': problem if link.state in self.pb.AIRBORNE else '',
                'ground_problem': problem, 'landed': self.landed, 'liftoff_failed': self.liftoff_failed,
                'link_age': (t - link.telemetry_changed_at) if link.telemetry_changed_at is not None else -1.0,
                'armed': link.state in self.pb.AIRBORNE + (self.pb.EMERGENCY,)}

    def message(self, roll, pitch, throttle, armed, command, aux2):
        p = self.p
        msg = self.PlutoMsg()
        msg.rc_roll, msg.rc_pitch, msg.rc_yaw = int(roll), int(pitch), 1500
        msg.rc_throttle = int(throttle)
        msg.rc_aux1, msg.rc_aux2, msg.rc_aux3 = int(p['aux1']), int(aux2), int(p['aux3'])
        msg.rc_aux4 = int(p['aux4_armed'] if armed else p['aux4_disarmed'])
        msg.pluto_index = self.index - 1
        msg.command_type = int(command)
        msg.trim_roll = msg.trim_pitch = 0          # never trim through plutonode
        msg.is_auto_pilot_on = False
        self.link.sticks = (int(roll), int(pitch), 1500, int(throttle))
        return msg

    def step(self, t, dt, out, own):
        """Same state machine as pluto_bridge.control_step, for one drone."""
        pb, p, link = self.pb, self.p, self.link
        action, want = out['action'], out['velocity']
        tracked = bool(own and own['valid'] and all(math.isfinite(v) for v in tuple(own['p']) + tuple(own['v'])))
        if action == hc.A_TAKEOFF and link.state == pb.DISARMED:
            link.arm_yaw = self.config_yaw
            if p['arm_yaw_source'] == 'vision':
                if self.vision_yaw is not None and 0 <= t - self.vision_yaw[1] < 1.0:
                    link.arm_yaw = self.vision_yaw[0]
                else:
                    self.node.get_logger().warn(f'{self.id}: no fresh vision yaw, using arm_yaw_deg')
            link.tilt.rest()
            link.climb.reset()
            link.ground_z = own['p'][2] if tracked else None
            link.set_state(pb.TAKEOFF, t)
            link.request(pb.CMD_TAKEOFF, t, 1)
            self.landed = self.liftoff_failed = False
        elapsed = t - link.state_since
        if link.state == pb.TAKEOFF and elapsed >= p['takeoff_settle_sec']:
            link.set_state(pb.FLYING, t)
            if tracked and link.ground_z is not None and own['p'][2] - link.ground_z < p['takeoff_min_climb']:
                self.liftoff_failed = True
        if action == hc.A_TOUCHDOWN and link.state == pb.FLYING:
            link.set_state(pb.TOUCHDOWN, t)
            link.request(pb.CMD_LAND, t, int(p['land_command_repeats']))
        if action == hc.A_EMERGENCY and link.state in pb.AIRBORNE:
            link.set_state(pb.EMERGENCY, t)
            link.request(pb.CMD_LAND, t, int(p['land_command_repeats']))
        elapsed = t - link.state_since
        down = not tracked or own['p'][2] < p['touchdown_height'] + 0.10
        if link.state == pb.TOUCHDOWN and elapsed >= p['land_complete_sec'] and (
                down or elapsed >= 3.0 * p['land_complete_sec']):
            link.set_state(pb.DISARMED, t)
            self.landed = True
        if link.state == pb.EMERGENCY and elapsed >= p['emergency_land_sec'] and (
                down or elapsed >= 3.0 * p['emergency_land_sec']):
            link.set_state(pb.EMERGENCY_DONE, t)

        roll = pitch = throttle = 1500
        armed = True
        if link.state in (pb.DISARMED, pb.EMERGENCY_DONE):
            link.tilt.rest()
            link.climb.reset()
            throttle, armed = int(p['idle_throttle']), False
        else:
            xy_active = tracked and not (
                (link.state == pb.TAKEOFF and elapsed < p['takeoff_xy_delay_sec']) or
                (link.state == pb.TOUCHDOWN and own['p'][2] < p['touchdown_level_height']))
            if xy_active:
                tilt = link.tilt.step(want[:2], own['v'][:2], dt,
                                      integrate=link.state in (pb.TAKEOFF, pb.FLYING))
            else:
                tilt = link.tilt.level(dt)
            roll, pitch = pb.world_tilt_to_sticks(tilt, link.arm_yaw, self.curve, p['stick_limit'])
            if link.state == pb.FLYING:
                throttle = link.climb.step(want[2], dt)
        aux2 = int(p['aux2'])
        if p['dev_watchdog']:
            # The on-board watchdog lands the drone when these flips stop: flip
            # only while this agent is producing commands from fresh data.
            if out['own_valid'] and (self.heartbeat_at is None or t - self.heartbeat_at >= p['heartbeat_period']):
                self.heartbeat_high = not self.heartbeat_high
                self.heartbeat_at = t
            aux2 = int(p['heartbeat_high'] if self.heartbeat_high else p['heartbeat_low'])
        command = link.take_command(t, p['command_spacing_sec'])
        self.pub.publish(self.message(roll, pitch, throttle, armed, command, aux2))
        self.publish_imu()
        self.publish_odom(own)

    def land_now(self, reason, repeats=3, pause=0.1):
        """Level sticks and the firmware land command, sent directly. Used on a
        fault inside the agent and when the agent is shut down."""
        pb, link = self.pb, self.link
        t = now(self.node)
        if link.state in pb.AIRBORNE:
            link.set_state(pb.EMERGENCY, t)
            link.request(pb.CMD_LAND, t, int(self.p['land_command_repeats']))
        flying = link.state == pb.EMERGENCY and t - link.state_since < 2.0 * self.p['emergency_land_sec']
        for k in range(repeats):
            command = link.take_command(now(self.node), self.p['command_spacing_sec']) if flying else pb.CMD_NONE
            self.pub.publish(self.message(1500, 1500, 1500 if flying else int(self.p['idle_throttle']),
                                          flying, command, int(self.p['aux2'])))
            if pause and k < repeats - 1:
                time.sleep(pause)

    def report(self):
        link, tel = self.link, self.link.telemetry or {}
        return {'state': link.state, 'sticks': list(link.sticks),
                'tilt_deg': [math.degrees(v) for v in link.tilt.tilt],
                'integral_tilt_deg': [math.degrees(math.atan(v / G)) for v in link.tilt.integral],
                'arm_yaw_deg': math.degrees(link.arm_yaw),
                'roll': tel.get('roll'), 'pitch': tel.get('pitch'), 'yaw': tel.get('yaw'),
                'alt': tel.get('alt'), 'battery': tel.get('battery'), 'rssi': tel.get('rssi')}

    def attitude(self):
        tel = self.link.telemetry
        return self.pb.quaternion_from_rpy(math.radians(tel['roll']), math.radians(tel['pitch']), self.link.arm_yaw)

    def publish_imu(self):
        tel = self.link.telemetry
        if tel is None:
            return
        imu = self.Imu()
        imu.header.stamp = self.node.get_clock().now().to_msg()
        imu.header.frame_id = f'drone_{self.index}'
        imu.orientation.x, imu.orientation.y, imu.orientation.z, imu.orientation.w = self.attitude()
        scale = G / float(self.p['acc_lsb_per_g'])
        (imu.linear_acceleration.x, imu.linear_acceleration.y,
         imu.linear_acceleration.z) = (float(v) * scale for v in tel['acc'])
        self.imu_pub.publish(imu)

    def publish_odom(self, own):
        """Camera estimate plus on-board attitude for the dashboard cards."""
        if self.odom_pub is None or self.link.telemetry is None or not (own and own['valid']):
            return
        q = self.attitude()
        odom = self.Odometry()
        odom.header.stamp = self.node.get_clock().now().to_msg()
        odom.header.frame_id = 'map'
        odom.child_frame_id = f'drone_{self.index}'
        odom.pose.pose.position = point(own['p'])
        (odom.pose.pose.orientation.x, odom.pose.pose.orientation.y,
         odom.pose.pose.orientation.z, odom.pose.pose.orientation.w) = q
        x, y, z, w = -q[0], -q[1], -q[2], q[3]
        vx, vy, vz = own['v']
        tx, ty, tz = 2 * (y * vz - z * vy), 2 * (z * vx - x * vz), 2 * (x * vy - y * vx)
        odom.twist.twist.linear.x = float(vx + w * tx + (y * tz - z * ty))
        odom.twist.twist.linear.y = float(vy + w * ty + (z * tx - x * tz))
        odom.twist.twist.linear.z = float(vz + w * tz + (x * ty - y * tx))
        self.odom_pub.publish(odom)


class GazeboBackend:
    """Simulation: this drone's velocity to gazebo_command (input_mode:=agents),
    which plays the firmware, including the on-board landing on signal loss."""

    def __init__(self, node, drone_id, index, p, tolerance):
        self.node, self.id, self.index, self.p = node, drone_id, index, p
        self.status_timeout = 1.0 * tolerance
        self.onboard = None
        self.onboard_at = None
        self.touchdown_since = None
        self.landed = False
        self.pub = node.create_publisher(AgentCommand, f'/drone_{index}/agent_command', 10)
        node.create_subscription(SafetyStatus, '/swarm/onboard_landing_status', self.on_onboard, 10)

    def on_onboard(self, msg):
        self.onboard, self.onboard_at = msg, now(self.node)

    def status(self, t):
        fresh = self.onboard is not None and 0 <= t - self.onboard_at < self.status_timeout
        problem = ''
        if not fresh:
            problem = 'no on-board status from gazebo_command'
        elif self.id in self.onboard.flagged_ids:
            problem = 'on-board sensors not ready'
        return {'ready': not problem, 'problem': problem, 'ground_problem': problem,
                'landed': self.landed, 'liftoff_failed': False, 'link_age': -1.0, 'armed': None}

    def step(self, t, dt, out, own):
        action = out['action']
        msg = AgentCommand()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.drone_id = self.id
        v = (0., 0., 0.)
        if action == hc.A_IDLE:
            mode = 'IDLE'
            self.touchdown_since = None
        elif action == hc.A_EMERGENCY:
            mode = 'LAND'
        elif action == hc.A_TOUCHDOWN:
            # Settle onto the pad, then report the landing done.
            mode, v = 'FLIGHT', (0., 0., -0.05)
            if self.touchdown_since is None:
                self.touchdown_since = t
            if t - self.touchdown_since >= 1.5 and own and own['valid'] and own['p'][2] < 0.12:
                self.landed = True
        else:
            mode, v = 'FLIGHT', out['velocity']
            if action == hc.A_TAKEOFF:
                self.landed = False
        msg.mode = mode
        msg.velocity = vector(v)
        self.pub.publish(msg)

    def land_now(self, reason, repeats=3, pause=0.0):
        msg = AgentCommand()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.drone_id, msg.mode = self.id, 'LAND'
        for _ in range(repeats):
            self.pub.publish(msg)

    def report(self):
        return {'state': 'gazebo'}


# --------------------------------------------------------------------------
# The agent node
# --------------------------------------------------------------------------
class DroneAgent(Node):
    def __init__(self, drone_id=None):
        super().__init__(f'drone_agent_{drone_id}' if drone_id else 'drone_agent')
        any_type = ParameterDescriptor(dynamic_typing=True)
        self.declare_parameter('drone_id', drone_id or '', any_type)
        self.declare_parameter('backend', 'pluto', any_type)
        self.declare_parameter('peer_rate_hz', 25.0, any_type)
        self.id = str(self.get_parameter('drone_id').value)
        backend = str(self.get_parameter('backend').value)
        if self.id not in IDS:
            raise ValueError(f'drone_id must be one of {IDS} (DRONA_NUM_DRONES={len(IDS)}), got {self.id!r}')
        if backend not in ('pluto', 'gazebo'):
            raise ValueError("backend must be 'pluto' or 'gazebo'")
        self.index = IDS.index(self.id) + 1
        tolerance = timing_tolerance(self)
        defaults = dict(hc.AGENT_DEFAULTS)
        if backend == 'pluto':
            from .pluto_bridge import DEFAULTS as BRIDGE
            for key, value in BRIDGE.items():
                if key in ('arm_yaw_deg', 'command_timeout', 'estimate_timeout', 'mission_timeout'):
                    continue
                defaults.setdefault(key, value)
            defaults['arm_yaw_deg'] = 0.0
        self.p = read_parameters(self, defaults)
        brain_params = {k: self.p[k] for k in hc.AGENT_DEFAULTS}
        for key in ('peer_timeout', 'coordinator_timeout', 'estimate_timeout'):
            # Simulation only (1.0 on hardware): Gazebo's clock runs on while a busy computer is late.
            brain_params[key] = min(5.0, brain_params[key] * tolerance)
        self.brain = hc.AgentBrain(self.id, IDS, brain_params)
        self.backend = (PlutoBackend(self, self.id, self.index, self.p) if backend == 'pluto'
                        else GazeboBackend(self, self.id, self.index, self.p, tolerance))
        self.backend_name = backend
        self.estimate = None
        self.last_out = None
        self.last_t = None
        self.seq = 0
        self.received = {d: 0 for d in IDS if d != self.id}   # PeerState messages heard from each peer
        self.failed = False
        self.logged = 0
        self.peer_pub = self.create_publisher(PeerState, '/swarm/peer_state', PEER_QOS)
        self.report_pub = self.create_publisher(String, f'/drone_{self.index}/agent_report', 10)
        self.create_subscription(SwarmState, '/swarm/estimated_state', self.on_estimate, 10)
        self.create_subscription(MissionPlan, '/swarm/mission_plan', self.on_plan, PLAN_QOS)
        self.create_subscription(PeerState, '/swarm/peer_state', self.on_peer, PEER_QOS)
        self.create_timer(0.02, self.update)
        self.create_timer(1.0 / max(5.0, min(50.0, float(self.get_parameter('peer_rate_hz').value))),
                          self.publish_peer)
        self.create_timer(0.1, self.publish_report)
        self.get_logger().info(f'Agent {self.id} ready ({backend}); on_peer_loss={self.p["on_peer_loss"]}, '
                               f'on_coordinator_loss={self.p["on_coordinator_loss"]}')

    # ---------------- inputs ----------------
    def on_estimate(self, msg):
        self.estimate = msg

    def on_plan(self, msg):
        self.brain.on_plan(plan_dict(msg), now(self))

    def on_peer(self, msg):
        if msg.drone_id != self.id:
            self.brain.on_peer(peer_dict(msg), now(self))
            if msg.drone_id in self.received:
                self.received[msg.drone_id] += 1

    def own_state(self):
        if self.estimate is None:
            return None
        for item in self.estimate.drones:
            if item.drone_id == self.id:
                return {'p': xyz(item.position), 'v': xyz(item.velocity),
                        'valid': bool(item.valid and math.isfinite(item.confidence)),
                        'age': age(self, self.estimate)}
        return None

    # ---------------- loop ----------------
    def update(self):
        try:
            self.control_step()
        except Exception as exc:                      # noqa: BLE001
            if not self.failed:
                self.failed = True
                self.get_logger().error(f'Agent fault, landing {self.id}: {type(exc).__name__}: {exc}')
                self.brain.emergency(f'agent fault: {type(exc).__name__}', now(self))
            self.backend.land_now(f'agent fault: {exc}', repeats=1, pause=0.0)

    def control_step(self):
        t = now(self)
        dt = min(0.05, max(0.0, t - self.last_t)) if self.last_t is not None else 0.02
        self.last_t = t
        own = self.own_state()
        status = self.backend.status(t)
        brain_own = own or {'p': (0., 0., 0.), 'v': (0., 0., 0.), 'valid': False, 'age': None}
        out = self.brain.step(t, dt, brain_own, status)
        out['link_age'], out['armed'] = status['link_age'], status['armed']
        self.backend.step(t, dt, out, own)
        self.last_out = out
        for when, text in self.brain.events[self.logged:]:
            log = (self.get_logger().error if text.startswith('EMERGENCY') else
                   self.get_logger().warn if ('lost' in text or 'intent' in text) else self.get_logger().info)
            log(f'{self.id}: {text}')
        self.logged = len(self.brain.events)

    # ---------------- outputs ----------------
    def publish_peer(self):
        out = self.last_out
        if out is None:
            return
        own = self.own_state()
        msg = PeerState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.drone_id = self.id
        self.seq += 1
        msg.seq = self.seq
        msg.plan_id = int(out['plan_id'])
        msg.mode, msg.intent, msg.reason, msg.phase = out['mode'], out['intent'], str(out['reason'])[:200], out['phase']
        armed = out['armed']
        msg.armed = bool(armed if armed is not None else out['mode'] in ('FLYING', 'HOLD', 'LANDING', 'EMERGENCY'))
        msg.position_valid = bool(out['own_valid'])
        if own is not None:
            msg.position, msg.velocity = point(own['p']), vector(own['v'])
        msg.target = point(out['target'])
        msg.link_age = float(out['link_age'])
        msg.lag = float(out['lag'])
        msg.plan_clock = float(out['plan_clock'])
        self.peer_pub.publish(msg)

    def publish_report(self):
        out = self.last_out or {}
        report = {'drone': self.id, 'backend': self.backend_name, 'mode': out.get('mode'),
                  'intent': out.get('intent'), 'reason': out.get('reason'), 'phase': out.get('phase'),
                  'plan_id': out.get('plan_id'), 'plan_clock': out.get('plan_clock'), 'rate': out.get('rate'),
                  'lag': out.get('lag'), 'closest': (self.brain.closest if math.isfinite(self.brain.closest) else None),
                  'lost_peers': {d: why for d, (_, why) in self.brain.lost.items()},
                  'coordinator': 'ok' if self.brain.coordinator_fresh(now(self)) else 'lost',
                  'heard': self.heard(),
                  'link': self.backend.report()}
        self.report_pub.publish(String(data=json.dumps(report, allow_nan=False, default=str)))

    def heard(self):
        """What this agent has heard from every other agent: how long ago (ms),
        how many messages in total, and what that agent said. This is the
        evidence of the peer-to-peer link (scripts: ros2 run drona_swarm peer_links)."""
        t = now(self)
        out = {}
        for d in IDS:
            if d == self.id:
                continue
            item = self.brain.peers.get(d)
            age = self.brain.peers.age(d, t)
            out[d] = {'age_ms': round(1000.0 * age) if math.isfinite(age) else None,
                      'messages': self.received.get(d, 0),
                      'fresh': self.brain.peers.fresh(d, t),
                      'mode': item['mode'] if item else None,
                      'intent': item['intent'] if item else None,
                      'plan_clock': round(item['plan_clock'], 3) if item else None}
        return out

    def land_now(self, reason):
        self.brain.emergency(reason, now(self))
        self.backend.land_now(reason)


def main():
    # Keep Ctrl+C from closing ROS before the landing command below is sent.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = DroneAgent()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.land_now(f'agent {node.id} is shutting down')
        node.destroy_node()
        rclpy.try_shutdown()

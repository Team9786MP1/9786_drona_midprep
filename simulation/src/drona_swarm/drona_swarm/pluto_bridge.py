"""Safe swarm commands to Pluto stick commands: the hardware twin of gazebo_command.

Inputs are exactly what gazebo_command consumes: /swarm/safe_command (world-frame
velocities from the safety supervisor) and /swarm/safety_status. Outputs go to
Drona's unmodified plutonode, one per drone:

    /drone_<i>/drone_command   custom_msgs/PlutoMsg       stick values, about 50 Hz
    /drone_<i>/pluto_service   custom_msgs/srv/PlutoPilot telemetry, served here

It also publishes /swarm/onboard_landing_status with the same modes the mission
node already understands (ONBOARD_READY, ONBOARD_NOT_READY, ONBOARD_LANDING,
ONBOARD_LANDED).

What differs from Gazebo, and why (MagisV2 3.2.2 source):
  * Roll and pitch sticks set a tilt ANGLE, not a speed. The bridge closes a
    velocity loop on the camera estimate (PI on velocity error -> tilt). The
    integral term removes the steady position offset a trim error would cause.
  * In altitude hold the throttle stick sets climb rate: (stick-1500)/4 cm/s,
    ignored inside +-40. Rates under 0.10 m/s are delivered as short pulses.
  * Head-free mode keeps stick directions fixed to the heading at arming, so
    world-frame commands need only each drone's yaw at arming.
  * Take-off and landing use the firmware commands (command_type 1 and 2).

Nothing here is flight-proven. Tune kv_xy, ki_xy and max_tilt_deg on one drone,
with a low ceiling, before flying four.
"""
import bisect
import json
import math
import os
import time

G = 9.80665

DISARMED = 'DISARMED'
TAKEOFF = 'TAKEOFF'
FLYING = 'FLYING'
TOUCHDOWN = 'TOUCHDOWN'
EMERGENCY = 'EMERGENCY'
EMERGENCY_DONE = 'EMERGENCY_DONE'
AIRBORNE = (TAKEOFF, FLYING, TOUCHDOWN)

CMD_NONE, CMD_TAKEOFF, CMD_LAND = 0, 1, 2
LAND_MODES = ('TRACKING_LOSS_LAND', 'CONTROL_LOSS_LAND')
FLIGHT_MODES = ('FLIGHT', 'RECOVERY_DESCEND')


# --------------------------------------------------------------------------
# ROS-independent mathematics (unit-testable without a drone or ROS).
# --------------------------------------------------------------------------
class StickCurve:
    """MagisV2 roll/pitch stick curve in angle mode, and its inverse.

    rc_curves.cpp: lookup[i] = (2500 + expo*(i*i-25)) * i * rate / 2500
    mw.cpp:        rcCommand = linear interpolation of lookup over |stick-1500|
    pid.cpp:       desired angle [deci-degrees] = 2 * rcCommand, limited to
                   max_angle_inclination.
    """

    def __init__(self, rc_rate=90, rc_expo=65, max_angle_decideg=200):
        self.lookup = [int((2500 + rc_expo * (i * i - 25)) * i * rc_rate / 2500)
                       for i in range(7)]
        self.max_angle = int(max_angle_decideg)
        self.angles = [self._decideg(offset) for offset in range(501)]

    def _decideg(self, offset):
        offset = min(500, abs(int(offset)))
        k = min(5, offset // 100)
        rc_command = (self.lookup[k] + (offset - k * 100) *
                      (self.lookup[k + 1] - self.lookup[k]) // 100)
        return min(self.max_angle, 2 * rc_command)

    def tilt_rad(self, offset):
        """Tilt the firmware asks for at a stick offset from 1500."""
        value = math.radians(self.angles[min(500, abs(int(offset)))] / 10.0)
        return math.copysign(value, offset)

    def offset(self, tilt_rad):
        """Smallest stick offset from 1500 whose commanded tilt is closest to
        tilt_rad. The firmware resolves 0.2 degrees, about three stick units."""
        if not math.isfinite(tilt_rad):
            return 0
        want = min(float(self.max_angle), abs(math.degrees(tilt_rad)) * 10.0)
        i = min(bisect.bisect_left(self.angles, want), len(self.angles) - 1)
        if i > 0 and want - self.angles[i - 1] <= self.angles[i] - want:
            i -= 1
        i = bisect.bisect_left(self.angles, self.angles[i])     # first stick of that plateau
        return int(math.copysign(i, tilt_rad)) if i else 0


class ClimbRateModulator:
    """Throttle stick for a commanded climb rate in MagisV2 altitude hold.

    altitudehold.cpp: outside the dead band setVelocity = (stick-1500)/4 in
    whole cm/s; inside it the drone holds altitude. With the default dead band
    of 40 the slowest rate it can fly is 10 cm/s. Slower commands are delivered
    as pulses at that rate: a pulse starts once `quantum` metres of commanded
    travel have accumulated and ends when that travel has been delivered, so
    altitude follows the command within about one quantum.
    """

    def __init__(self, units_per_mps=400.0, deadband=40, max_rate=0.38, quantum=0.02):
        self.per_cms = float(units_per_mps) / 100.0          # stick units per cm/s (4)
        self.min_cms = int(deadband // self.per_cms)          # 10 cm/s
        while self.offset(self.min_cms) <= deadband:
            self.min_cms += 1
        self.min_rate = self.min_cms / 100.0
        self.pulse = self.offset(self.min_cms)                # 41
        self.max_rate = float(max_rate)
        self.quantum = float(quantum)
        self.reset()

    def offset(self, cms):
        """Stick offset the firmware truncates to exactly `cms` cm/s."""
        return int(cms * self.per_cms) + 1

    def reset(self):
        self.pending = 0.0
        self.direction = 0

    def step(self, vz, dt):
        vz = float(vz)
        if not math.isfinite(vz):
            vz = 0.0
        vz = max(-self.max_rate, min(self.max_rate, vz))
        limit = 2.0 * self.quantum
        if abs(vz) >= self.min_rate:
            # The firmware flies whole cm/s. Alternate between the two nearest
            # rates so the remainder is delivered within about half a second.
            sign = 1 if vz > 0 else -1
            cms = max(self.min_cms, int(round((abs(vz) + sign * self.pending / 0.5) * 100.0)))
            self.pending = max(-limit, min(limit, self.pending + (vz - sign * cms / 100.0) * dt))
            self.direction = 0
            return 1500 + sign * self.offset(cms)
        self.pending += vz * dt
        if self.direction:
            self.pending -= self.direction * self.min_rate * dt
            if self.pending * self.direction <= 0.0:
                self.direction = 0
        elif abs(self.pending) >= self.quantum:
            self.direction = 1 if self.pending > 0 else -1
        self.pending = max(-limit, min(limit, self.pending))
        return 1500 + self.direction * self.pulse


class TiltController:
    """World-frame velocity error -> world-frame tilt (PI with anti-windup)."""

    def __init__(self, kv=2.0, ki=0.6, max_tilt_deg=8.0, max_integral_tilt_deg=4.0,
                 slew_deg_per_s=60.0):
        self.kv, self.ki = float(kv), float(ki)
        self.max_tilt = math.radians(max_tilt_deg)
        self.max_integral_accel = G * math.tan(math.radians(max_integral_tilt_deg))
        self.slew = math.radians(slew_deg_per_s)
        self.reset()

    def reset(self):
        self.integral = [0.0, 0.0]      # m/s^2, already multiplied by ki
        self.tilt = [0.0, 0.0]

    def rest(self):
        """Level the command but keep the integral: it holds the trim this
        drone needed, which is still right for its next take-off."""
        self.tilt = [0.0, 0.0]

    def step(self, v_cmd, v_est, dt, integrate=True):
        error = (v_cmd[0] - v_est[0], v_cmd[1] - v_est[1])
        accel = [self.kv * error[0] + self.integral[0],
                 self.kv * error[1] + self.integral[1]]
        magnitude = math.hypot(*accel)
        want = math.atan(magnitude / G)
        saturated = want > self.max_tilt
        want = min(want, self.max_tilt)
        target = ([want * accel[0] / magnitude, want * accel[1] / magnitude]
                  if magnitude > 1e-9 else [0.0, 0.0])
        if integrate and self.ki > 0.0:
            for axis in (0, 1):
                # While saturated only allow the integral to unwind.
                if not saturated or error[axis] * self.integral[axis] < 0.0:
                    self.integral[axis] += self.ki * error[axis] * dt
            size = math.hypot(*self.integral)
            if size > self.max_integral_accel:
                self.integral = [v * self.max_integral_accel / size for v in self.integral]
        step = self.slew * dt
        change = (target[0] - self.tilt[0], target[1] - self.tilt[1])
        distance = math.hypot(*change)
        if distance > step > 0.0:
            change = (change[0] * step / distance, change[1] * step / distance)
        self.tilt = [self.tilt[0] + change[0], self.tilt[1] + change[1]]
        return tuple(self.tilt)

    def level(self, dt):
        """Slew back to level without touching the integral."""
        step = self.slew * dt
        distance = math.hypot(*self.tilt)
        self.tilt = ([0.0, 0.0] if distance <= step else
                     [v * (1.0 - step / distance) for v in self.tilt])
        return tuple(self.tilt)


def world_tilt_to_sticks(tilt_xy, arm_yaw_rad, curve, stick_limit=150):
    """World-frame tilt (toward +x, +y) -> (roll, pitch) sticks in head-free mode.

    Head-free sticks act in the frame of the nose direction at arming:
    forward = (cos yaw, sin yaw), right = (sin yaw, -cos yaw) in the map frame.
    """
    c, s = math.cos(arm_yaw_rad), math.sin(arm_yaw_rad)
    forward = tilt_xy[0] * c + tilt_xy[1] * s
    right = tilt_xy[0] * s - tilt_xy[1] * c
    limit = int(stick_limit)
    pitch = max(-limit, min(limit, curve.offset(forward)))
    roll = max(-limit, min(limit, curve.offset(right)))
    return 1500 + roll, 1500 + pitch


def quaternion_from_rpy(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


class DroneLink:
    """Flight state, controllers and telemetry bookkeeping for one drone."""

    def __init__(self, drone_id, index, tilt, climb):
        self.drone_id, self.index = drone_id, index
        self.tilt, self.climb = tilt, climb
        self.state = DISARMED
        self.state_since = 0.0
        self.arm_yaw = 0.0
        self.pending_command = CMD_NONE
        self.commands_left = 0
        self.next_command_at = 0.0
        self.telemetry = None
        self.signature = None
        self.telemetry_changed_at = None
        self.sticks = (1500, 1500, 1500, 1300)
        self.hold_point = None
        self.ground_z = None

    def hold_velocity(self, position, gain, max_speed):
        """Velocity that keeps the drone where it was when the hold began."""
        if self.hold_point is None:
            self.hold_point = (position[0], position[1])
        vx = gain * (self.hold_point[0] - position[0])
        vy = gain * (self.hold_point[1] - position[1])
        speed = math.hypot(vx, vy)
        if speed > max_speed:
            vx, vy = vx * max_speed / speed, vy * max_speed / speed
        return (vx, vy, 0.0)

    def set_state(self, state, t):
        self.state, self.state_since = state, t

    def request(self, command, t, repeats=1):
        self.pending_command, self.commands_left, self.next_command_at = command, repeats, t

    def take_command(self, t, spacing):
        if self.commands_left > 0 and t >= self.next_command_at:
            self.commands_left -= 1
            self.next_command_at = t + spacing
            return self.pending_command
        return CMD_NONE

    def observe(self, values, t):
        """Telemetry is alive only while its numbers keep changing: plutonode
        keeps calling the service with the last values after a link drops."""
        signature = tuple(values[k] for k in ('roll', 'pitch', 'yaw', 'acc', 'gyro', 'mag', 'alt'))
        if signature != self.signature:
            self.signature, self.telemetry_changed_at = signature, t
        self.telemetry = values

    def link_problem(self, t, timeout, max_ground_tilt_deg, min_battery_v):
        if self.telemetry is None or self.telemetry_changed_at is None:
            return 'no telemetry'
        if not 0.0 <= t - self.telemetry_changed_at < timeout:
            return 'telemetry stale'
        if self.state == DISARMED and max(abs(self.telemetry['roll']),
                                          abs(self.telemetry['pitch'])) > max_ground_tilt_deg:
            return 'not level on the ground'
        if min_battery_v > 0.0 and self.telemetry['battery'] < min_battery_v:
            return 'battery low'
        return ''


# --------------------------------------------------------------------------
# ROS node
# --------------------------------------------------------------------------
import rclpy                                                   # noqa: E402
from rclpy.node import Node                                    # noqa: E402
from rclpy.executors import ExternalShutdownException         # noqa: E402
from rclpy.signals import SignalHandlerOptions                 # noqa: E402
from rcl_interfaces.msg import ParameterDescriptor             # noqa: E402
from nav_msgs.msg import Odometry                              # noqa: E402
from sensor_msgs.msg import Imu                                # noqa: E402
from std_msgs.msg import String                                # noqa: E402
from custom_msgs.msg import PlutoMsg                           # noqa: E402
from custom_msgs.srv import PlutoPilot                         # noqa: E402
from drona_interfaces.msg import (SwarmCommand, SwarmState,    # noqa: E402
                                  SafetyStatus, MissionStatus)
from .core import IDS                                          # noqa: E402
from .common import command_dict, state_dict, now, age         # noqa: E402

DEFAULTS = {
    'arm_yaw_deg': [0.0],            # nose direction in the map frame at arming, per drone
    'arm_yaw_source': 'config',      # 'config' or 'vision' (/vision/drone_yaw)
    'kv_xy': 2.0, 'ki_xy': 0.6,
    'hold_kp': 1.0, 'hold_max_speed': 0.30,
    'max_tilt_deg': 8.0, 'max_integral_tilt_deg': 4.0, 'tilt_slew_deg_per_s': 60.0,
    'rc_rate': 90, 'rc_expo': 65, 'max_angle_decideg': 200, 'stick_limit': 150,
    'throttle_per_mps': 400.0, 'throttle_deadband': 40, 'max_z_speed': 0.38,
    'climb_quantum_m': 0.02,
    'aux1': 1500, 'aux2': 1000, 'aux3': 1500, 'aux4_armed': 1500, 'aux4_disarmed': 1200,
    'idle_throttle': 1300,
    'dev_watchdog': False, 'heartbeat_low': 1470, 'heartbeat_high': 1530,
    'heartbeat_period': 0.2,
    'command_timeout': 0.35, 'estimate_timeout': 0.25, 'mission_timeout': 1.0,
    'telemetry_timeout': 1.0, 'max_ground_tilt_deg': 12.0, 'min_battery_v': 0.0,
    'takeoff_settle_sec': 2.5, 'takeoff_xy_delay_sec': 0.6, 'takeoff_min_climb': 0.10,
    'touchdown_height': 0.20, 'touchdown_level_height': 0.10, 'land_complete_sec': 3.0,
    'emergency_land_sec': 10.0, 'land_command_repeats': 2, 'command_spacing_sec': 0.4,
    'publish_dashboard_odom': True, 'acc_lsb_per_g': 512.0,
}


def read_parameters(node, defaults):
    """Declare every default and return the values cast to the default's type,
    so `2` in the YAML file is accepted where `2.0` is expected."""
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
        elif isinstance(default, list):
            items = [value] if isinstance(value, (str, bytes)) or not hasattr(value, '__iter__') else value
            value = [type(default[0])(item) for item in items]
        else:
            value = str(value)
        values[key] = value
    return values


class PlutoBridge(Node):
    def __init__(self):
        super().__init__('pluto_bridge')
        self.p = read_parameters(self, DEFAULTS)
        yaws = [float(v) for v in self.p['arm_yaw_deg']]
        if len(yaws) == 1:
            yaws = yaws * len(IDS)
        if len(yaws) != len(IDS):
            raise ValueError('arm_yaw_deg needs one value per drone')
        if self.p['arm_yaw_source'] not in ('config', 'vision'):
            raise ValueError("arm_yaw_source must be 'config' or 'vision'")
        if not 0.0 < float(self.p['command_timeout']) <= 0.5:
            raise ValueError('command_timeout must be in (0, 0.5] s')
        self.config_yaw = {d: math.radians(y) for d, y in zip(IDS, yaws)}
        self.curve = StickCurve(self.p['rc_rate'], self.p['rc_expo'], self.p['max_angle_decideg'])
        self.links = {}
        self.cmd_publishers = {}
        self.odom_publishers = {}
        self.imu_publishers = {}
        for i, d in enumerate(IDS, start=1):
            link = DroneLink(d, i,
                             TiltController(self.p['kv_xy'], self.p['ki_xy'], self.p['max_tilt_deg'],
                                            self.p['max_integral_tilt_deg'],
                                            self.p['tilt_slew_deg_per_s']),
                             ClimbRateModulator(self.p['throttle_per_mps'],
                                                self.p['throttle_deadband'],
                                                self.p['max_z_speed'], self.p['climb_quantum_m']))
            link.arm_yaw = self.config_yaw[d]
            self.links[d] = link
            self.cmd_publishers[d] = self.create_publisher(PlutoMsg, f'/drone_{i}/drone_command', 10)
            self.create_service(PlutoPilot, f'/drone_{i}/pluto_service',
                                lambda request, response, ident=d: self.on_telemetry(ident, request, response))
            self.imu_publishers[d] = self.create_publisher(Imu, f'/drone_{i}/imu', 10)
            if self.p['publish_dashboard_odom']:
                self.odom_publishers[d] = self.create_publisher(Odometry, f'/gazebo/drone_{i}/odom', 10)
        self.last_cmd = self.last_safety = self.last_state = self.last_mission = None
        self.vision_yaw = {}
        self.emergency_reason = None
        self.emergency_at = None
        self.last_t = None
        self.heartbeat_high = False
        self.heartbeat_at = None
        self.ticks = 0
        self.missed_takeoff = False
        self.failed = False
        self.status_pub = self.create_publisher(SafetyStatus, '/swarm/onboard_landing_status', 10)
        self.report_pub = self.create_publisher(String, '/swarm/pluto_status', 10)
        self.create_subscription(SwarmCommand, '/swarm/safe_command', self.on_command, 10)
        self.create_subscription(SafetyStatus, '/swarm/safety_status', self.on_safety, 10)
        self.create_subscription(SwarmState, '/swarm/estimated_state', self.on_state, 10)
        self.create_subscription(MissionStatus, '/swarm/mission_status', self.on_mission, 10)
        self.create_subscription(String, '/vision/drone_yaw', self.on_yaw, 10)
        self.create_timer(0.02, self.update)
        self.get_logger().info('Pluto bridge ready for %d drones; all disarmed' % len(IDS))

    # ---------------- inputs ----------------
    def on_command(self, msg):
        if 0 <= age(self, msg) <= self.p['command_timeout']:
            entries = command_dict(msg)
            if set(entries) == set(IDS) and all(all(math.isfinite(a) for a in v)
                                                for v in entries.values()):
                self.last_cmd = msg

    def on_safety(self, msg):
        if 0 <= age(self, msg) < self.p['command_timeout']:
            self.last_safety = msg

    def on_state(self, msg):
        self.last_state = msg

    def on_mission(self, msg):
        self.last_mission = msg

    def on_yaw(self, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        t = now(self)
        for d, yaw in data.items():
            if d in self.links and isinstance(yaw, (int, float)) and math.isfinite(yaw):
                self.vision_yaw[d] = (float(yaw), t)

    def on_telemetry(self, drone_id, request, response):
        values = {
            'roll': float(request.roll), 'pitch': float(request.pitch), 'yaw': float(request.yaw),
            'acc': (float(request.acc_x), float(request.acc_y), float(request.acc_z)),
            'gyro': (float(request.gyro_x), float(request.gyro_y), float(request.gyro_z)),
            'mag': (float(request.mag_x), float(request.mag_y), float(request.mag_z)),
            'alt': float(request.alt), 'battery': float(request.battery), 'rssi': int(request.rssi)}
        self.links[drone_id].observe(values, now(self))
        return response

    # ---------------- helpers ----------------
    def fresh(self, msg, timeout):
        return msg is not None and 0 <= age(self, msg) < timeout

    def start_emergency(self, reason, t):
        if self.emergency_reason is not None:
            return
        self.emergency_reason = reason
        self.emergency_at = t
        self.get_logger().error('EMERGENCY LANDING: ' + reason)
        for link in self.links.values():
            if link.state in AIRBORNE:
                link.set_state(EMERGENCY, t)
                link.request(CMD_LAND, t, int(self.p['land_command_repeats']))

    def message(self, link, roll, pitch, throttle, armed, command, aux2):
        msg = PlutoMsg()
        msg.rc_roll, msg.rc_pitch, msg.rc_yaw = int(roll), int(pitch), 1500
        msg.rc_throttle = int(throttle)
        msg.rc_aux1, msg.rc_aux2, msg.rc_aux3 = int(self.p['aux1']), int(aux2), int(self.p['aux3'])
        msg.rc_aux4 = int(self.p['aux4_armed'] if armed else self.p['aux4_disarmed'])
        msg.pluto_index = link.index - 1
        msg.command_type = int(command)
        msg.trim_roll = msg.trim_pitch = 0          # never trim through plutonode
        msg.is_auto_pilot_on = False
        link.sticks = (int(roll), int(pitch), 1500, int(throttle))
        return msg

    # ---------------- main loop ----------------
    def update(self):
        """plutonode keeps sending the last sticks it was given, so this loop
        must never simply stop: any unexpected error becomes a landing."""
        try:
            self.control_step()
        except Exception as exc:                      # noqa: BLE001
            if not self.failed:
                self.failed = True
                self.get_logger().error(f'Bridge fault, landing all drones: {type(exc).__name__}: {exc}')
            self.land_now(f'bridge fault: {type(exc).__name__}: {exc}', repeats=1, pause=0.0)

    def land_now(self, reason, repeats=3, pause=0.1):
        """Level sticks and the firmware land command for every drone in the
        air, sent directly. Used on a fault and when the node is shut down."""
        t = now(self)
        self.start_emergency(reason, t)
        # Disarm only once the firmware has had ample time to land and disarm itself.
        expired = t - self.emergency_at >= 2.0 * self.p['emergency_land_sec']
        for k in range(repeats):
            for d, link in self.links.items():
                flying = link.state in AIRBORNE + (EMERGENCY,) and not expired
                command = link.take_command(now(self), self.p['command_spacing_sec']) if flying else CMD_NONE
                self.cmd_publishers[d].publish(self.message(
                    link, 1500, 1500, 1500 if flying else int(self.p['idle_throttle']), flying, command,
                    int(self.p['aux2'])))
            if pause and k < repeats - 1:
                time.sleep(pause)

    def control_step(self):
        t = now(self)
        dt = min(0.05, max(0.0, t - self.last_t)) if self.last_t is not None else 0.02
        self.last_t = t
        p = self.p
        command_fresh = self.fresh(self.last_cmd, p['command_timeout'])
        safety_fresh = self.fresh(self.last_safety, p['command_timeout'])
        estimate_fresh = self.fresh(self.last_state, p['estimate_timeout'])
        phase = self.last_mission.phase if self.fresh(self.last_mission, p['mission_timeout']) else None
        commands = command_dict(self.last_cmd) if command_fresh else {}
        states = state_dict(self.last_state) if estimate_fresh else {}
        problems = {d: link.link_problem(t, p['telemetry_timeout'], p['max_ground_tilt_deg'],
                                         p['min_battery_v']) for d, link in self.links.items()}
        links_ready = not any(problems.values())
        authorized = (safety_fresh and self.last_safety.mode in FLIGHT_MODES and
                      command_fresh and links_ready)
        active = [link for link in self.links.values() if link.state in AIRBORNE]

        if active and self.emergency_reason is None:
            lost = [d for d, link in self.links.items() if link.state in AIRBORNE and problems[d]]
            if safety_fresh and self.last_safety.mode in LAND_MODES:
                self.start_emergency('safety supervisor: ' + self.last_safety.reason, t)
            elif not command_fresh or not safety_fresh:
                self.start_emergency('safe command or safety status stream lost', t)
            elif lost:
                self.start_emergency('drone link lost: ' + ', '.join(
                    f'{d} ({problems[d]})' for d in lost), t)
            elif phase == 'emergency_landing':
                self.start_emergency('mission latched an emergency landing', t)

        if (self.emergency_reason is None and authorized and phase == 'takeoff' and
                all(link.state == DISARMED for link in self.links.values())):
            for d, link in self.links.items():
                link.arm_yaw = self.config_yaw[d]
                if p['arm_yaw_source'] == 'vision':
                    yaw = self.vision_yaw.get(d)
                    if yaw is not None and 0 <= t - yaw[1] < 1.0:
                        link.arm_yaw = yaw[0]
                    else:
                        self.get_logger().warn(f'{d}: no fresh vision yaw, using arm_yaw_deg')
                link.tilt.rest()
                link.climb.reset()
                state = states.get(d)
                link.ground_z = state['p'][2] if state and state['valid'] else None
                link.set_state(TAKEOFF, t)
                link.request(CMD_TAKEOFF, t, 1)
            self.missed_takeoff = False
            self.get_logger().info('Take-off commanded for all drones')
        elif (not self.missed_takeoff and self.emergency_reason is None and not active and
              phase not in (None, 'idle', 'takeoff', 'landing', 'landed', 'emergency_landing')):
            self.missed_takeoff = True
            self.get_logger().error(
                'The mission left its take-off phase with the drones still on the ground '
                '(flight was never authorised during take-off: check /swarm/safety_status). '
                'Land the mission and start it again.')

        aux2 = int(p['aux2'])
        if p['dev_watchdog']:
            # The on-board watchdog lands the drone when these flips stop, so
            # they are produced only while a fresh safe command is being used.
            if command_fresh and (self.heartbeat_at is None or
                                  t - self.heartbeat_at >= p['heartbeat_period']):
                self.heartbeat_high = not self.heartbeat_high
                self.heartbeat_at = t
            aux2 = int(p['heartbeat_high'] if self.heartbeat_high else p['heartbeat_low'])

        for d, link in self.links.items():
            state = states.get(d)
            tracked = bool(state and state['valid'] and
                           all(math.isfinite(v) for v in state['p'] + state['v']))
            elapsed = t - link.state_since
            roll = pitch = 1500
            throttle = 1500
            armed = True
            if link.state == TAKEOFF and elapsed >= p['takeoff_settle_sec']:
                link.set_state(FLYING, t)
                if (tracked and link.ground_z is not None and
                        state['p'][2] - link.ground_z < p['takeoff_min_climb']):
                    # Typically a drone that refused to arm. Flying the formation
                    # with a gap in it is not what was validated before take-off.
                    self.start_emergency(f'{d} did not lift off', t)
            if link.state == FLYING and phase in ('landing', 'landed') and (
                    phase == 'landed' or (tracked and state['p'][2] < p['touchdown_height'])):
                link.set_state(TOUCHDOWN, t)
                link.request(CMD_LAND, t, int(p['land_command_repeats']))
                elapsed = 0.0
            # The firmware disarms itself on touchdown. The disarm sent from here
            # only stops a re-arm, so it waits while the camera still sees the
            # drone above the ground (some firmware settings cut the motors at
            # once on a disarm in the air).
            down = not tracked or state['p'][2] < p['touchdown_height'] + 0.10
            if link.state == TOUCHDOWN and elapsed >= p['land_complete_sec'] and (
                    down or elapsed >= 3.0 * p['land_complete_sec']):
                link.set_state(DISARMED, t)
            if link.state == EMERGENCY and elapsed >= p['emergency_land_sec'] and (
                    down or elapsed >= 3.0 * p['emergency_land_sec']):
                link.set_state(EMERGENCY_DONE, t)

            if link.state in (DISARMED, EMERGENCY_DONE):
                link.tilt.rest()
                link.climb.reset()
                link.hold_point = None
                throttle, armed = int(p['idle_throttle']), False
            else:
                xy_active = tracked and not (
                    (link.state == TAKEOFF and elapsed < p['takeoff_xy_delay_sec']) or
                    (link.state == TOUCHDOWN and state['p'][2] < p['touchdown_level_height']))
                if authorized and link.state != EMERGENCY:
                    want = commands.get(d, (0., 0., 0.))
                    link.hold_point = None
                elif tracked:
                    # Safety HOLD (zero velocity) or a firmware landing: Gazebo
                    # stops dead on a zero command, a real drone drifts, so
                    # hold the horizontal position it had when this began.
                    want = link.hold_velocity(state['p'], p['hold_kp'], p['hold_max_speed'])
                else:
                    want = (0., 0., 0.)
                if xy_active:
                    # The integral also runs during a safety HOLD (zero velocity
                    # requested): without it a trim error becomes a steady drift.
                    tilt = link.tilt.step(want[:2], state['v'][:2], dt,
                                          integrate=link.state in (TAKEOFF, FLYING))
                else:
                    tilt = link.tilt.level(dt)
                roll, pitch = world_tilt_to_sticks(tilt, link.arm_yaw, self.curve, p['stick_limit'])
                if link.state == FLYING:
                    throttle = link.climb.step(want[2], dt)
            command = link.take_command(t, p['command_spacing_sec'])
            self.cmd_publishers[d].publish(self.message(link, roll, pitch, throttle, armed, command, aux2))
            self.publish_imu(d, link)

        self.publish_status(t, problems, links_ready)
        self.ticks += 1
        if self.ticks % 5 == 0:
            self.publish_report(t, problems, states, phase, authorized)

    # ---------------- outputs ----------------
    def publish_status(self, t, problems, links_ready):
        status = SafetyStatus()
        status.header.stamp = self.get_clock().now().to_msg()
        status.header.frame_id = 'map'
        emergency = {d: link.state for d, link in self.links.items()
                     if link.state in (EMERGENCY, EMERGENCY_DONE)}
        touchdown = [d for d, link in self.links.items() if link.state == TOUCHDOWN]
        if self.emergency_reason is not None and emergency:
            status.mode = ('ONBOARD_LANDED' if all(s == EMERGENCY_DONE for s in emergency.values())
                           else 'ONBOARD_LANDING')
            status.reason = (self.emergency_reason + '; firmware landing commanded for ' +
                             ', '.join(emergency) + '; restart the nodes after checking touchdown')
            status.safe = False
        elif self.emergency_reason is not None:
            status.mode, status.safe = 'ONBOARD_NOT_READY', False
            status.reason = self.emergency_reason + ' (latched; restart the nodes)'
        elif touchdown:
            status.mode, status.safe = 'ONBOARD_NOT_READY', False
            status.reason = 'touchdown and disarm in progress: ' + ', '.join(touchdown)
        else:
            status.mode = 'ONBOARD_READY' if links_ready else 'ONBOARD_NOT_READY'
            status.safe = bool(links_ready)
            status.reason = ('telemetry fresh on every drone' if links_ready else
                             '; '.join(f'{d}: {problem}' for d, problem in problems.items() if problem))
        status.min_separation = -1.0
        status.tracking_rmse = -1.0
        status.flagged_ids = [d for d, problem in problems.items() if problem]
        self.status_pub.publish(status)

    def publish_report(self, t, problems, states, phase, authorized):
        report = {'t': t, 'phase': phase, 'authorized': bool(authorized),
                  'emergency': self.emergency_reason, 'drones': {}}
        for d, link in self.links.items():
            tel = link.telemetry or {}
            report['drones'][d] = {
                'state': link.state, 'link': problems[d] or 'ok',
                'sticks': {'roll': link.sticks[0], 'pitch': link.sticks[1],
                           'yaw': link.sticks[2], 'throttle': link.sticks[3]},
                'tilt_deg': [math.degrees(v) for v in link.tilt.tilt],
                'integral_tilt_deg': [math.degrees(math.atan(v / G)) for v in link.tilt.integral],
                'arm_yaw_deg': math.degrees(link.arm_yaw),
                'roll': tel.get('roll'), 'pitch': tel.get('pitch'), 'yaw': tel.get('yaw'),
                'alt': tel.get('alt'), 'battery': tel.get('battery'), 'rssi': tel.get('rssi')}
            if d in self.odom_publishers:
                self.publish_odom(d, link, states.get(d))
        self.report_pub.publish(String(data=json.dumps(report, allow_nan=False, default=str)))

    def attitude(self, link):
        tel = link.telemetry
        return quaternion_from_rpy(math.radians(tel['roll']), math.radians(tel['pitch']), link.arm_yaw)

    def publish_imu(self, d, link):
        """On-board attitude and acceleration, on the topic the simulation uses.
        The sign convention of the firmware's roll and pitch and the scale of
        its raw acceleration have not been checked on a drone."""
        tel = link.telemetry
        if tel is None:
            return
        imu = Imu()
        imu.header.stamp = self.get_clock().now().to_msg()
        imu.header.frame_id = f'drone_{link.index}'
        (imu.orientation.x, imu.orientation.y,
         imu.orientation.z, imu.orientation.w) = self.attitude(link)
        scale = G / float(self.p['acc_lsb_per_g'])
        (imu.linear_acceleration.x, imu.linear_acceleration.y,
         imu.linear_acceleration.z) = (v * scale for v in tel['acc'])
        self.imu_publishers[d].publish(imu)

    def publish_odom(self, d, link, state):
        """Feeds the existing dashboard cards. On hardware this is the camera
        ESTIMATE plus on-board attitude; there is no ground truth."""
        if link.telemetry is None or not (state and state['valid']):
            return
        q = self.attitude(link)
        odom = Odometry()
        odom.header.stamp = self.get_clock().now().to_msg()
        odom.header.frame_id = 'map'
        odom.child_frame_id = f'drone_{link.index}'
        odom.pose.pose.position.x, odom.pose.pose.position.y, odom.pose.pose.position.z = state['p']
        (odom.pose.pose.orientation.x, odom.pose.pose.orientation.y,
         odom.pose.pose.orientation.z, odom.pose.pose.orientation.w) = q
        # The dashboard rotates the twist from body to world with this quaternion.
        x, y, z, w = -q[0], -q[1], -q[2], q[3]
        vx, vy, vz = state['v']
        tx, ty, tz = 2 * (y * vz - z * vy), 2 * (z * vx - x * vz), 2 * (x * vy - y * vx)
        odom.twist.twist.linear.x = vx + w * tx + (y * tz - z * ty)
        odom.twist.twist.linear.y = vy + w * ty + (z * tx - x * tz)
        odom.twist.twist.linear.z = vz + w * tz + (x * ty - y * tx)
        self.odom_publishers[d].publish(odom)

def main():
    # Keep Ctrl+C from closing ROS before the landing commands below are sent.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = PlutoBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.land_now('pluto_bridge is shutting down')
        node.destroy_node()
        rclpy.try_shutdown()


def link_main():
    """Run Drona's plutonode, unmodified, against the drone named in PLUTO_IP.

    plutodrone/Common.py holds the IP in a module variable that connectSock()
    reads when it is called, so setting it before the node starts is enough.
    """
    import plutodrone.Common as common
    ip = os.environ.get('PLUTO_IP', '').strip()
    if ip:
        common.IP_ADDRESS = ip
    port = os.environ.get('PLUTO_PORT', '').strip()
    if port:
        common.PORT = int(port)
    print(f'plutonode -> {common.IP_ADDRESS}:{common.PORT}', flush=True)
    from plutodrone.PlutoNode import main as pluto_main
    pluto_main()

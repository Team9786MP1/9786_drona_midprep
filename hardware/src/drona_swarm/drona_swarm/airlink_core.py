"""Hardware math and configuration checks; no ROS, sockets or motor side effects."""
import math
import ipaddress


def clamp(x, lo, hi):
    return min(hi, max(lo, x))


def validate_config(cfg, flight=False):
    errors = []
    drones = cfg.get('drones', [])
    if not 2 <= len(drones) <= 4:
        errors.append('configure two to four drones (Airlink PS runs use four)')
    ips = [d.get('ip', '') for d in drones]
    markers = [d.get('marker_id') for d in drones]
    if len(set(ips)) != len(ips): errors.append('drone IPs must be distinct')
    if len(set(markers)) != len(markers): errors.append('marker IDs must be distinct')
    for d in drones:
        try:
            ipaddress.ip_address(d['ip'])
            assert 1 <= int(d.get('port', 23)) <= 65535
            assert 0 <= int(d['marker_id']) < 50
            assert math.isfinite(float(d['arm_yaw_deg']))
        except (ValueError, KeyError, AssertionError, TypeError):
            errors.append('invalid drone endpoint, marker ID or arm heading')
    p = cfg.get('positioning', {})
    if p.get('mode') != 'aruco': errors.append('browser deployment uses RGB ArUco mode')
    if p.get('capture_source'): errors.append('direct webcam capture is unavailable on Airlink')
    if int(p.get('capture_width', 0)) <= 0 or int(p.get('capture_height', 0)) <= 0:
        errors.append('set calibrated camera resolution')
    if list(p.get('camera_resolution', [])) != [p.get('capture_width'), p.get('capture_height')]:
        errors.append('camera_resolution must match browser capture resolution')
    if p.get('coverage_policy') != 'block':
        errors.append('Airlink requires blocking camera coverage checks')
    from .hardware_envelope import geometry_error
    m = cfg.get('mission', {})
    envelope = tuple(float(p.get(k, 0.)) for k in ('envelope_x', 'envelope_y', 'envelope_z_max'))
    problem = geometry_error(float(m.get('circle_radius', .5)), float(m.get('wave_amplitude', .1)),
                             float(m.get('altitude', .6)), float(m.get('spacing_scale', .8)), envelope,
                             n=max(2, min(4, len(drones))),
                             stagger=float(m.get('transfer_stagger_m', .25)))
    if problem: errors.append(problem)
    if not (.5 <= float(m.get('settle_sec', 3.)) <= 3. and 2. <= float(m.get('transition_sec', 6.)) <= 6.):
        errors.append('mission.settle_sec must be in [0.5, 3] s and transition_sec in [2, 6] s')
    if not .1 <= float(m.get('circle_omega', .2)) <= .4:
        errors.append('mission.circle_omega must be in [0.1, 0.4] rad/s')
    if not 0. <= float(cfg.get('bridge', {}).get('flight_vision_grace_s', 0.)) <= 1.:
        errors.append('bridge.flight_vision_grace_s must be in [0, 1] s')
    arena = cfg.get('arena', {})
    if arena.get('camera_mounts') != 1: errors.append('the supplied arena has one camera mount')
    collision = cfg.get('collision', {})
    critical=float(collision.get('critical_distance', 0.))
    warning=float(collision.get('warning_distance', 0.))
    safe=float(collision.get('safe_distance', 0.))
    if not .35 <= critical <= warning <= safe:
        errors.append('separation thresholds must satisfy 0.35 <= critical <= warning <= safe')
    land = float(collision.get('land_distance', .35))
    if not .10 <= land <= critical:
        errors.append('collision.land_distance must be in [0.10 m, critical_distance]')
    if not 0 <= float(collision.get('diverge_sec', .6)) <= 1.5 or not 0 < float(collision.get('diverge_speed', .3)) <= .40:
        errors.append('collision.diverge_sec must be in [0, 1.5] s and diverge_speed in (0, 0.40] m/s')
    for axis in ('x', 'y'):
        available = float(arena.get('size_'+axis+'_m', 0))/2 - float(arena.get('vehicle_margin_m', .16))
        bounds = p.get('arena_'+axis, [])
        if len(bounds) != 2 or not -available-1e-9 <= bounds[0] < bounds[1] <= available+1e-9:
            errors.append('arena_'+axis+' exceeds physical arena minus vehicle margin')
        if float(p.get('envelope_'+axis, 0)) > available:
            errors.append('camera flight envelope exceeds the physical arena')
    b = cfg.get('bridge', {})
    if b.get('firmware_profile') not in ('local_v391', 'legacy_div4'):
        errors.append('select a supported firmware profile')
    if b.get('arm_yaw_source', 'config') not in ('vision', 'config'):
        errors.append('arm_yaw_source must be vision or config')
    if b.get('aux1') != 1500 or b.get('aux2') != 1000 or b.get('aux3') != 1500:
        errors.append('bridge requires Rx_ESP HEADFREE + BARO with Developer Mode off')
    if float(b.get('max_tilt_deg', 100)) > 8 or float(b.get('max_tilt_deg', 0)) <= 0:
        errors.append('max_tilt_deg must be in (0, 8]')
    if not 0 < float(b.get('max_descent_mps', 0)) <= .3:
        errors.append('max_descent_mps must be in (0, 0.3]')
    if flight:
        for key in ('calibration_verified', 'firmware_verified', 'axis_signs_verified', 'failsafe_verified'):
            if cfg.get('readiness', {}).get(key) is not True: errors.append(key + ' is not confirmed')
        k = p.get('camera_matrix', [])
        if len(k) != 9 or not all(math.isfinite(float(v)) for v in k) or k[0] <= 0 or k[4] <= 0:
            errors.append('camera intrinsics are missing or invalid')
        if not cfg.get('readiness', {}).get('calibration_id'):
            errors.append('record calibration_id')
        if not b.get('expected_fc_version'):
            errors.append('record installed firmware MSP version')
    return errors


def throttle_for_velocity(v, cfg):
    """Invert the selected firmware's normal BARO stick mapping, NOT its LAND path."""
    if not math.isfinite(v): raise ValueError('nonfinite vertical command')
    v = clamp(v, -cfg['max_descent_mps'], cfg['max_climb_mps'])
    if abs(v) < .005: return 1500
    dead = cfg.get('throttle_deadband', 40)
    if cfg['firmware_profile'] == 'local_v391':
        max_v = .4 if v > 0 else .3
        # Ceil counters the firmware's integer cm/s truncation.
        travel = dead + math.ceil((500-dead)*abs(v)/max_v)
    else:
        travel = max(dead + 1, math.ceil(abs(v)*400))
    return int(clamp(1500 + math.copysign(travel, v), 1000, 2000))


def stick_angle(stick, cfg):
    """Rx_ESP roll/pitch expo table followed by the PID angle scale (degrees)."""
    offset = stick - 1500
    x = max(0, min(500, abs(offset)) - cfg.get('rc_deadband', 0))
    table = [int((2500 + cfg['rc_expo']*(i*i-25))*i*cfg['rc_rate']/2500) for i in range(7)]
    idx = int(x)//100
    command = table[idx] + int((x-idx*100)*(table[idx+1]-table[idx])/100)
    return math.copysign(min(command*cfg['angle_scale']/10, cfg['max_angle_decideg']/10), offset)


def stick_for_angle(deg, cfg):
    limit = int(cfg['stick_limit'])
    return min(range(1500-limit, 1501+limit), key=lambda rc: (abs(stick_angle(rc, cfg)-deg),abs(rc-1500)))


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


class VelocityRC:
    """Outer velocity PI -> acceleration -> small-angle tilt -> RC.

    HEADFREE is active: rotate map vectors into the arm-heading frame once.
    Positive pitch is forward and positive roll right only after bench verification.
    """
    def __init__(self, cfg, arm_yaw_deg):
        self.cfg = cfg
        self.yaw = math.radians(arm_yaw_deg)
        self.integral = [0., 0.]
        self.last = [0., 0.]
        self.climb = ClimbRateModulator(deadband=cfg.get("throttle_deadband",40),
                                      max_rate=max(cfg["max_climb_mps"],cfg["max_descent_mps"])) if cfg["firmware_profile"]=="legacy_div4" else None

    def update(self, wanted, measured, dt):
        if not all(math.isfinite(v) for v in tuple(wanted)+tuple(measured)):
            raise ValueError('nonfinite velocity')
        c = self.cfg
        dt = clamp(dt, 0., .05)
        limit = 9.80665*math.tan(math.radians(c['max_tilt_deg']))
        ilimit = 9.80665*math.tan(math.radians(c['max_integral_tilt_deg']))
        a = []
        for i in range(2):
            error = wanted[i]-measured[i]
            proposed = clamp(self.integral[i]+c['ki_xy']*error*dt, -ilimit, ilimit)
            value = c['kv_xy']*error+proposed
            if abs(value) <= limit or value*error < 0: self.integral[i] = proposed
            a.append(c['kv_xy']*error+self.integral[i])
        vz=clamp(wanted[2],-c['max_descent_mps'],c['max_climb_mps'])
        throttle=self.climb.step(vz,dt) if self.climb else throttle_for_velocity(vz,c)
        return self._sticks(a, dt, throttle)

    def hold(self, dt):
        """Sticks for a drone the camera has just lost ( inside flight_vision_grace_s ).

        Flies only the learned trim ( the integral term ) with throttle centred, so the drone keeps the
        small lean it needed to hover instead of dropping to level sticks and sliding ( 4 Dec: d1 needed
        about 2 degrees of trim; on centred sticks it slid 0.3-0.6 m/s ). The integral is not changed.
        """
        return self._sticks(list(self.integral), clamp(dt, 0., .05), 1500)

    def _sticks(self, a, dt, throttle):
        c = self.cfg
        limit = 9.80665*math.tan(math.radians(c['max_tilt_deg']))
        size = math.hypot(*a)
        if size > limit: a = [v*limit/size for v in a]
        forward = math.cos(self.yaw)*a[0]+math.sin(self.yaw)*a[1]
        left = -math.sin(self.yaw)*a[0]+math.cos(self.yaw)*a[1]
        angles = [c['roll_sign']*math.degrees(math.atan2(-left,9.80665)),
                  c['pitch_sign']*math.degrees(math.atan2(forward,9.80665))]
        for i in range(2):
            angles[i] = clamp(angles[i], self.last[i]-c['tilt_slew_deg_per_s']*dt,
                              self.last[i]+c['tilt_slew_deg_per_s']*dt)
        self.last = angles
        return [stick_for_angle(v,c) for v in angles]+[throttle,1500,
                 c['aux1'],c['aux2'],c['aux3'],c['aux4_armed']]


class HoverTest:
    """Operator hover test: firmware take-off, climb to a height, hold, then land.

    Needs no camera: each height comes from vision when that drone is tracked, else
    from the barometer relative to the take-off point. XY is not controlled.
    step() returns ( {drone: climb rate m/s}, phase, reason ); phase 'land' ends it.
    """
    def __init__(self, target_m=1.0, hold_s=5.0, settle_s=5.0, climb_timeout_s=8.0,
                 band_m=0.05, gain=0.8, max_rate=0.25, ceiling_margin_m=0.35):
        if not (0.3 <= target_m <= 1.5 and 1.0 <= hold_s <= 30.0 and settle_s >= 0.0):
            raise ValueError('hover target must be 0.3-1.5 m and hold 1-30 s')
        self.target, self.hold_s, self.settle_s = float(target_m), float(hold_s), float(settle_s)
        self.climb_timeout, self.band, self.gain = climb_timeout_s, band_m, gain
        self.max_rate, self.ceiling = max_rate, float(target_m) + ceiling_margin_m
        self.phase, self.t0, self.mark = 'takeoff', None, None

    def step(self, t, heights):
        if self.t0 is None:
            self.t0 = t
        zero = {d: 0.0 for d in heights}
        known = {d: h for d, h in heights.items() if h is not None and math.isfinite(h)}
        if any(h > self.ceiling for h in known.values()):
            self.phase = 'land'
            return zero, 'land', 'hover test: above %.2f m ceiling' % self.ceiling
        if self.phase == 'takeoff':
            if t - self.t0 < self.settle_s:
                return zero, 'takeoff', 'hover test: firmware take-off'
            self.phase, self.mark = 'climb', t
        if self.phase == 'climb':
            if (len(known) == len(heights) and all(abs(h - self.target) <= self.band for h in known.values())) \
                    or t - self.mark > self.climb_timeout:
                self.phase, self.mark = 'hold', t
            else:
                rates = {d: 0.0 if d not in known or abs(self.target - known[d]) <= self.band else
                         clamp(self.gain * (self.target - known[d]), -self.max_rate, self.max_rate)
                         for d in heights}
                return rates, 'climb', 'hover test: climbing to %.2f m' % self.target
        if self.phase == 'hold':
            if t - self.mark >= self.hold_s:
                self.phase = 'land'
                return zero, 'land', 'hover test complete'
            return zero, 'hold', 'hover test: holding %.0f of %.0f s' % (t - self.mark, self.hold_s)
        return zero, 'land', 'hover test complete'

"""Flight data and event log for the performance report.

Works unchanged in simulation and on hardware, because it reads only the swarm
topics both share. Set the `source` parameter to 'simulation' or 'hardware':
it is written into every row, the folder name and the summary, so the two sets
of results never get mixed.

Each run writes a folder  <log_dir>/<source>_<YYYYmmdd_HHMMSS>/  containing

  samples.csv   one row per drone at rate_hz: target, estimate, error, requested
                and safe velocity commands, stick values, on-board telemetry,
                modes and the measured minimum separation
  events.csv    every change of mission phase, safety mode, on-board mode,
                collision level, localisation phase, per-drone validity and
                bridge state, with the reason text
  summary.json  per phase and per drone: RMS and maximum position error, valid
                fraction, formation error, timing lag, synchronisation spread
                and minimum separation (rewritten every few seconds, so a
                killed run still leaves a summary)

Definitions used in summary.json:
  formation_rmse_m  RMS over drone pairs of | |p_i-p_j| - |r_i-r_j| |: how well
                    the shape is held, ignoring a common shift of the swarm.
  timing_lag_s      position error projected on the target velocity, divided by
                    target speed: how far behind (+) or ahead (-) a drone runs.
  sync_spread_s     standard deviation of timing_lag_s across drones at one
                    instant: 0 means the drones move in step.
"""
import csv
import itertools
import json
import math
import os
import time
from pathlib import Path

SAMPLE_COLUMNS = [
    'time', 't_rel', 'source', 'mission', 'attempt_id', 'phase', 'drone_id',
    'ref_x', 'ref_y', 'ref_z', 'ref_vx', 'ref_vy', 'ref_vz',
    'est_x', 'est_y', 'est_z', 'est_vx', 'est_vy', 'est_vz', 'valid', 'confidence',
    'err_x', 'err_y', 'err_z', 'err_xy', 'err_3d',
    'req_vx', 'req_vy', 'req_vz', 'cmd_vx', 'cmd_vy', 'cmd_vz',
    'safety_mode', 'onboard_mode', 'min_separation_m', 'bridge_state',
    'stick_roll', 'stick_pitch', 'stick_throttle',
    'tel_roll', 'tel_pitch', 'tel_yaw', 'tel_alt', 'tel_battery']
IDLE_PHASES = ('', 'idle', 'landed', None)


class Stats:
    """Running error statistics for one (phase, drone)."""

    def __init__(self):
        self.n = self.valid = 0
        self.sum_xy = self.sum_z = self.sum_3d = 0.0
        self.max_3d = 0.0
        self.lag_sum = 0.0
        self.lag_n = 0

    def add(self, error, valid, lag):
        self.n += 1
        if not valid:
            return
        self.valid += 1
        xy2 = error[0] ** 2 + error[1] ** 2
        self.sum_xy += xy2
        self.sum_z += error[2] ** 2
        self.sum_3d += xy2 + error[2] ** 2
        self.max_3d = max(self.max_3d, math.sqrt(xy2 + error[2] ** 2))
        if lag is not None:
            self.lag_sum += lag
            self.lag_n += 1

    def report(self):
        if not self.valid:
            return {'samples': self.n, 'valid_fraction': 0.0}
        return {'samples': self.n, 'valid_fraction': self.valid / self.n,
                'rmse_xy_m': math.sqrt(self.sum_xy / self.valid),
                'rmse_z_m': math.sqrt(self.sum_z / self.valid),
                'rmse_3d_m': math.sqrt(self.sum_3d / self.valid),
                'max_error_m': self.max_3d,
                'mean_timing_lag_s': self.lag_sum / self.lag_n if self.lag_n else None}


class Recorder:
    """ROS-independent bookkeeping: rows, events and the summary."""

    def __init__(self, folder, source, ids, lag_min_speed=0.05):
        self.folder = Path(folder)
        self.folder.mkdir(parents=True, exist_ok=True)
        self.source, self.ids = source, list(ids)
        self.lag_min_speed = lag_min_speed
        self.samples_file = (self.folder / 'samples.csv').open('w', newline='')
        self.events_file = (self.folder / 'events.csv').open('w', newline='')
        self.samples = csv.writer(self.samples_file)
        self.events = csv.writer(self.events_file)
        self.samples.writerow(SAMPLE_COLUMNS)
        self.events.writerow(['time', 't_rel', 'source', 'category', 'subject', 'value', 'detail'])
        self.t0 = None
        self.last = {}
        self.stats = {}
        self.group = {}
        self.event_counts = {}
        self.min_separation = None
        self.flight_start = self.flight_end = None
        self.attempt = 0
        self.was_flying = False
        self.last_mission = None

    def relative(self, t):
        if self.t0 is None:
            self.t0 = t
        return t - self.t0

    def event(self, t, category, subject, value, detail=''):
        """Log only changes of (category, subject)."""
        key = (category, subject)
        if self.last.get(key) == value:
            return False
        first = key not in self.last
        self.last[key] = value
        self.events.writerow([f'{t:.3f}', f'{self.relative(t):.3f}', self.source,
                              category, subject, value, detail])
        if not first:
            self.event_counts[category] = self.event_counts.get(category, 0) + 1
        return True

    def sample(self, t, mission, phase, reference, estimate, requested, safe, safety_mode,
               onboard_mode, bridge):
        rel = self.relative(t)
        flying = phase not in IDLE_PHASES and bool(reference)
        if flying and (not self.was_flying or mission != self.last_mission):
            self.attempt += 1
        self.was_flying, self.last_mission = flying, mission
        group_key = f'{self.attempt:03d}/{mission}/{phase}'
        valid_points = {d: s['p'] for d, s in estimate.items()
                        if s.get('valid') and all(math.isfinite(v) for v in s['p'])}
        separation = None
        for a, b in itertools.combinations(sorted(valid_points), 2):
            distance = math.dist(valid_points[a], valid_points[b])
            separation = distance if separation is None else min(separation, distance)
        if flying:
            self.flight_start = t if self.flight_start is None else self.flight_start
            self.flight_end = t
            if separation is not None and (self.min_separation is None or
                                           separation < self.min_separation[0]):
                self.min_separation = (separation, rel, phase)
        lags = []
        for d in self.ids:
            ref, est = reference.get(d), estimate.get(d)
            row = {'time': f'{t:.3f}', 't_rel': f'{rel:.3f}', 'source': self.source,
                   'mission': mission or '', 'attempt_id': self.attempt, 'phase': phase or '', 'drone_id': d,
                   'safety_mode': safety_mode or '', 'onboard_mode': onboard_mode or '',
                   'min_separation_m': '' if separation is None else f'{separation:.4f}'}
            error = lag = None
            valid = bool(est and est.get('valid') and all(math.isfinite(v) for v in est['p'] + est['v']))
            if ref:
                row.update(zip(('ref_x', 'ref_y', 'ref_z'), ref['p']))
                row.update(zip(('ref_vx', 'ref_vy', 'ref_vz'), ref['v']))
            if est:
                row.update(zip(('est_x', 'est_y', 'est_z'), est['p']))
                row.update(zip(('est_vx', 'est_vy', 'est_vz'), est['v']))
                row['valid'], row['confidence'] = int(valid), est.get('confidence', '')
            if ref and est and valid:
                error = tuple(e - r for e, r in zip(est['p'], ref['p']))
                row.update(zip(('err_x', 'err_y', 'err_z'), error))
                row['err_xy'] = math.hypot(error[0], error[1])
                row['err_3d'] = math.sqrt(sum(v * v for v in error))
                speed2 = sum(v * v for v in ref['v'])
                if speed2 > self.lag_min_speed ** 2:
                    lag = -sum(e * v for e, v in zip(error, ref['v'])) / speed2
                    lags.append(lag)
            if d in requested:
                row.update(zip(('req_vx', 'req_vy', 'req_vz'), requested[d]))
            if d in safe:
                row.update(zip(('cmd_vx', 'cmd_vy', 'cmd_vz'), safe[d]))
            info = bridge.get(d) or {}
            sticks = info.get('sticks') or {}
            row.update({'bridge_state': info.get('state', ''),
                        'stick_roll': sticks.get('roll', ''), 'stick_pitch': sticks.get('pitch', ''),
                        'stick_throttle': sticks.get('throttle', ''),
                        'tel_roll': info.get('roll', ''), 'tel_pitch': info.get('pitch', ''),
                        'tel_yaw': info.get('yaw', ''), 'tel_alt': info.get('alt', ''),
                        'tel_battery': info.get('battery', '')})
            self.samples.writerow([self.cell(row.get(column, '')) for column in SAMPLE_COLUMNS])
            if flying and ref:
                self.stats.setdefault((group_key, d), Stats()).add(error or (0., 0., 0.), error is not None, lag)
        if flying:
            group = self.group.setdefault(group_key, {'n': 0, 'formation': 0.0, 'sync_n': 0, 'sync': 0.0})
            pairs = [(a, b) for a, b in itertools.combinations(self.ids, 2)
                     if a in valid_points and b in valid_points and a in reference and b in reference]
            if pairs:
                group['n'] += 1
                group['formation'] += sum(
                    (math.dist(valid_points[a], valid_points[b]) -
                     math.dist(reference[a]['p'], reference[b]['p'])) ** 2 for a, b in pairs) / len(pairs)
            if len(lags) >= 2:
                mean = sum(lags) / len(lags)
                group['sync_n'] += 1
                group['sync'] += sum((v - mean) ** 2 for v in lags) / len(lags)

    @staticmethod
    def cell(value):
        if isinstance(value, float):
            return f'{value:.5f}' if math.isfinite(value) else ''
        return '' if value is None else value

    def summary(self):
        phases = {}
        for (phase, d), stats in self.stats.items():
            phases.setdefault(phase, {'drones': {}})['drones'][d] = stats.report()
        for phase, group in self.group.items():
            entry = phases.setdefault(phase, {'drones': {}})
            entry['formation_rmse_m'] = math.sqrt(group['formation'] / group['n']) if group['n'] else None
            entry['sync_spread_s'] = math.sqrt(group['sync'] / group['sync_n']) if group['sync_n'] else None
        overall = {}
        for d in self.ids:
            total = Stats()
            for (phase, drone), stats in self.stats.items():
                if drone == d:
                    for name in ('n', 'valid', 'sum_xy', 'sum_z', 'sum_3d', 'lag_sum', 'lag_n'):
                        setattr(total, name, getattr(total, name) + getattr(stats, name))
                    total.max_3d = max(total.max_3d, stats.max_3d)
            overall[d] = total.report()
        return {
            'source': self.source, 'drones': self.ids,
            'flight_seconds': (self.flight_end - self.flight_start
                               if self.flight_start is not None else 0.0),
            'minimum_separation': (None if self.min_separation is None else
                                   {'distance_m': self.min_separation[0],
                                    't_rel': self.min_separation[1], 'phase': self.min_separation[2]}),
            'overall': overall, 'phases': phases, 'event_counts': self.event_counts}

    def flush(self):
        self.samples_file.flush()
        self.events_file.flush()
        temporary = self.folder / 'summary.json.tmp'
        temporary.write_text(json.dumps(self.summary(), indent=2))
        os.replace(temporary, self.folder / 'summary.json')

    def close(self):
        if not self.samples_file.closed:
            self.flush()
            self.samples_file.close()
            self.events_file.close()


# --------------------------------------------------------------------------
# ROS node
# --------------------------------------------------------------------------
import rclpy                                                        # noqa: E402
from rclpy.node import Node                                         # noqa: E402
from rcl_interfaces.msg import ParameterDescriptor                  # noqa: E402
from std_msgs.msg import String                                     # noqa: E402
from drona_interfaces.msg import (SwarmState, SwarmReference,       # noqa: E402
                                  SwarmCommand, SafetyStatus, MissionStatus)
from .core import IDS                                               # noqa: E402
from .common import now, age, state_dict, reference_dict, command_dict  # noqa: E402


class FlightLogger(Node):
    def __init__(self):
        super().__init__('flight_logger')
        anything = ParameterDescriptor(dynamic_typing=True)
        self.declare_parameter('log_dir', '~/drona_logs', anything)
        self.declare_parameter('source', 'hardware', anything)
        self.declare_parameter('rate_hz', 20.0, anything)
        self.declare_parameter('stale_after_s', 0.5, anything)
        source = str(self.get_parameter('source').value)
        if source not in ('hardware', 'simulation'):
            raise ValueError("source must be 'hardware' or 'simulation'")
        rate = min(100.0, max(1.0, float(self.get_parameter('rate_hz').value)))
        self.stale = float(self.get_parameter('stale_after_s').value)
        folder = (Path(os.path.expanduser(str(self.get_parameter('log_dir').value))) /
                  f"{source}_{time.strftime('%Y%m%d_%H%M%S')}")
        folder = Path(os.environ.get('AIRLINK_RUN_DIR', str(folder)))
        self.recorder = Recorder(folder, source, IDS)
        self.folder = folder
        self.flown = False                  # a drone reached TAKEOFF in this run
        self.all_landed_at = None
        self.post_flight_done = False
        self.raw_file = (folder / 'topics.jsonl').open('w')
        from rosidl_runtime_py.convert import message_to_ordereddict
        self.to_dict = message_to_ordereddict
        raw_topics = [(SwarmReference, '/swarm/reference'), (SwarmState, '/swarm/estimated_state'),
                      (SwarmCommand, '/swarm/control_request'), (SwarmCommand, '/swarm/safe_command'),
                      (SafetyStatus, '/swarm/safety_status'), (MissionStatus, '/swarm/mission_status'),
                      (String, '/vision/localization_status'), (String, '/camera/ingress_status'),
                      (String, '/swarm/pluto_status')]
        for typ, topic in raw_topics:
            self.create_subscription(typ, topic, lambda msg, name=topic: self.log_raw(name, msg), 10)
        self.reference = self.estimate = self.request = self.safe = None
        self.safety = self.onboard = self.mission = None
        self.bridge = {}
        self.bridge_at = None
        self.ticks = 0
        self.flush_every = max(1, int(rate * 3))
        self.create_subscription(SwarmReference, '/swarm/reference', lambda m: setattr(self, 'reference', m), 10)
        self.create_subscription(SwarmState, '/swarm/estimated_state', lambda m: setattr(self, 'estimate', m), 10)
        self.create_subscription(SwarmCommand, '/swarm/control_request', lambda m: setattr(self, 'request', m), 10)
        self.create_subscription(SwarmCommand, '/swarm/safe_command', lambda m: setattr(self, 'safe', m), 10)
        self.create_subscription(SafetyStatus, '/swarm/safety_status', self.on_safety, 10)
        self.create_subscription(SafetyStatus, '/swarm/onboard_landing_status', self.on_onboard, 10)
        self.create_subscription(MissionStatus, '/swarm/mission_status', self.on_mission, 10)
        self.create_subscription(String, '/swarm/collision_status', self.on_collision, 10)
        self.create_subscription(String, '/vision/localization_status', self.on_localization, 10)
        self.create_subscription(String, '/swarm/pluto_status', self.on_bridge, 10)
        self.create_timer(1.0 / rate, self.tick)
        self.get_logger().info(f'Logging {source} flight data to {folder}')

    def log_raw(self, topic, msg):
        self.raw_file.write(json.dumps({'received': now(self), 'topic': topic, 'message': self.to_dict(msg)}) + '\n')

    def on_safety(self, msg):
        self.safety = msg
        self.recorder.event(now(self), 'safety_mode', 'swarm', msg.mode, msg.reason)

    def on_onboard(self, msg):
        self.onboard = msg
        self.recorder.event(now(self), 'onboard_mode', 'swarm', msg.mode, msg.reason)

    def on_mission(self, msg):
        self.mission = msg
        t = now(self)
        self.recorder.event(t, 'mission', 'swarm', msg.mission)
        self.recorder.event(t, 'mission_phase', 'swarm', msg.phase, msg.reason)

    def on_collision(self, msg):
        try:
            report = json.loads(msg.data)
        except ValueError:
            return
        t = now(self)
        self.recorder.event(t, 'collision_level', 'swarm', str(report.get('status')))
        for pair in report.get('pairs') or []:
            self.recorder.event(t, 'collision_level', f"{pair.get('a')}-{pair.get('b')}",
                                str(pair.get('level')), f"distance={pair.get('distance_m')}")

    def on_localization(self, msg):
        try:
            report = json.loads(msg.data)
        except ValueError:
            return
        self.recorder.event(now(self), 'localization_phase', 'swarm', str(report.get('phase')),
                            str(report.get('reason', '')))

    def on_bridge(self, msg):
        try:
            report = json.loads(msg.data)
        except ValueError:
            return
        t = now(self)
        self.bridge, self.bridge_at = report.get('drones') or {}, t
        if report.get('emergency'):
            self.recorder.event(t, 'emergency', 'swarm', 'EMERGENCY LANDING', str(report['emergency']))
        for d, info in self.bridge.items():
            self.recorder.event(t, 'bridge_state', d, str(info.get('state')))
            self.recorder.event(t, 'drone_link', d, str(info.get('link')))

    def fresh(self, msg):
        return msg is not None and 0 <= age(self, msg) < self.stale

    def tick(self):
        t = now(self)
        estimate = state_dict(self.estimate) if self.fresh(self.estimate) else {}
        for d in IDS:
            self.recorder.event(t, 'localization_valid', d,
                                'valid' if estimate.get(d, {}).get('valid') else 'invalid')
        mission = self.mission if self.fresh(self.mission) else None
        bridge = self.bridge if self.bridge_at is not None and t - self.bridge_at < 1.0 else {}
        self.recorder.sample(
            t, mission.mission if mission else None, mission.phase if mission else None,
            reference_dict(self.reference) if self.fresh(self.reference) else {}, estimate,
            command_dict(self.request) if self.fresh(self.request) else {},
            command_dict(self.safe) if self.fresh(self.safe) else {},
            self.safety.mode if self.fresh(self.safety) else None,
            self.onboard.mode if self.fresh(self.onboard) else None, bridge)
        self.ticks += 1
        if self.ticks % self.flush_every == 0:
            self.recorder.flush()
            self.raw_file.flush()
        self.check_post_flight(t)

    def check_post_flight(self, t):
        """2 s after every drone reports LANDED, write report.txt and plots/ into the run folder."""
        states = [str(info.get('state')) for info in self.bridge.values()]
        if any(s in ('TAKEOFF', 'FLIGHT', 'LANDING') for s in states):
            self.flown = True
        if not self.flown or self.post_flight_done:
            return
        if states and all(s == 'LANDED' for s in states):
            self.all_landed_at = self.all_landed_at or t
            if t - self.all_landed_at >= 2.0:
                self.post_flight(wait=False)
        else:
            self.all_landed_at = None

    def post_flight(self, wait):
        self.post_flight_done = True
        self.recorder.flush()
        self.raw_file.flush()
        scripts = Path(os.environ.get('AIRLINK_SCRIPTS', '/opt/airlink/scripts'))
        if not (scripts / 'plot_run.py').exists():
            self.get_logger().warning(f'post-flight plots skipped: no {scripts / "plot_run.py"}')
            return
        import subprocess, sys
        cmd = (f'"{sys.executable}" "{scripts / "flight_report.py"}" "{self.folder}"; '
               f'"{sys.executable}" "{scripts / "plot_run.py"}" "{self.folder}"')
        log = open(self.folder / 'post_flight.log', 'w')
        proc = subprocess.Popen(['bash', '-c', cmd], stdout=log, stderr=subprocess.STDOUT)
        self.get_logger().info(f'post-flight report and plots -> {self.folder}')
        if wait:
            try:
                proc.wait(timeout=20)
            except subprocess.TimeoutExpired:
                pass

    def destroy_node(self):
        if self.flown and not self.post_flight_done:
            try:
                self.post_flight(wait=True)          # stopped before the drones reported LANDED
            except Exception as err:                 # never block shutdown on the plots
                self.get_logger().warning(f'post-flight plots failed: {err}')
        self.recorder.close()
        self.raw_file.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = FlightLogger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

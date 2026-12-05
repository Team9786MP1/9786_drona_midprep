"""Unit checks of the bridge mathematics against the MagisV2 formulas (test only)."""
import array
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import fakeros                                            # noqa: E402
from fakeros import CTX                                   # noqa: E402

PKG, IFACES, CUSTOM = sys.argv[1], sys.argv[2], sys.argv[3]
fakeros.load_interfaces('drona_interfaces', IFACES)
fakeros.load_interfaces('custom_msgs', CUSTOM)
sys.path.insert(0, PKG)
fakeros.Logger.echo = False
from drona_swarm import pluto_bridge as pb                # noqa: E402

failed = 0


def check(condition, text):
    global failed
    print(f"  {'PASS' if condition else 'FAIL'}  {text}")
    failed += not condition


def firmware_decideg(stick, rate=90, expo=65, max_angle=200):
    """C integer arithmetic of rc_curves.cpp, mw.cpp annexCode and pidRewrite."""
    tmp = min(abs(stick - 1500), 500)
    lookup = [int((2500 + expo * (i * i - 25)) * i * rate / 2500) for i in range(7)]
    tmp2 = tmp // 100
    rc = lookup[tmp2] + (tmp - tmp2 * 100) * (lookup[tmp2 + 1] - lookup[tmp2]) // 100 if tmp2 < 6 else lookup[6]
    angle = min(max_angle, 2 * rc)
    return angle if stick >= 1500 else -angle


print('== stick curve ==')
curve = pb.StickCurve()
check(all(abs(math.degrees(curve.tilt_rad(s - 1500)) * 10 - firmware_decideg(s)) < 1e-9 for s in range(1000, 2001)),
      'forward curve equals the firmware formula for every stick value 1000..2000')
worst = 0.0
for tenth in range(0, 201):
    for sign in (1, -1):
        want = sign * math.radians(tenth / 10.0)
        got = math.radians(firmware_decideg(1500 + curve.offset(want)) / 10.0)
        worst = max(worst, abs(math.degrees(got - want)))
check(worst <= 0.2, f'inverse reproduces any tilt 0..20 deg within {worst:.2f} deg (firmware resolution is 0.2 deg)')
check(curve.offset(0.0) == 0 and curve.offset(math.radians(45)) == curve.offset(math.radians(20)),
      'zero tilt gives a centred stick; requests above 20 deg saturate at the firmware limit')
print(f'    stick offset for 1/2/4/8 deg: {[curve.offset(math.radians(a)) for a in (1, 2, 4, 8)]}')

print('== head-free stick directions ==')
tilt = math.radians(4)
roll, pitch = pb.world_tilt_to_sticks((tilt, 0.0), 0.0, curve)
check(pitch > 1500 and roll == 1500, f'nose along +X, push toward +X -> pitch forward only (roll {roll}, pitch {pitch})')
roll, pitch = pb.world_tilt_to_sticks((0.0, tilt), 0.0, curve)
check(pitch == 1500 and roll < 1500, f'nose along +X, push toward +Y (left) -> roll left only (roll {roll}, pitch {pitch})')
roll, pitch = pb.world_tilt_to_sticks((0.0, tilt), math.radians(90), curve)
check(pitch > 1500 and roll == 1500, f'nose along +Y, push toward +Y -> pitch forward only (roll {roll}, pitch {pitch})')
roll, pitch = pb.world_tilt_to_sticks((math.radians(20), 0.0), 0.0, curve, stick_limit=150)
check(pitch == 1650, 'stick_limit clamps the stick at 1500 +- 150')

print('== climb-rate modulator against the firmware rule setVelocity = (stick-1500)/4 ==')


def firmware_rate(stick):
    offset = stick - 1500
    return max(-100, min(120, int(offset / 4))) / 100.0 if abs(offset) > 40 else 0.0


for vz in (0.0, 0.005, 0.03, 0.05, 0.088, -0.07, 0.10, 0.104, 0.117, 0.20, -0.30, 0.9):
    mod, dt, delivered, commanded, worst = pb.ClimbRateModulator(), 0.02, 0.0, 0.0, 0.0
    flips, last = 0, 1500
    for _ in range(int(60 / dt)):
        stick = mod.step(vz, dt)
        flips += stick != last
        last = stick
        delivered += firmware_rate(stick) * dt
        commanded += max(-0.38, min(0.38, vz)) * dt
        worst = max(worst, abs(delivered - commanded))
    check(worst <= 0.025, f'vz {vz:+.3f} m/s: altitude stays within {worst*100:.1f} cm of the command over 60 s '
                          f'({flips} stick changes)')
mod, delivered, commanded, worst, t = pb.ClimbRateModulator(), 0.0, 0.0, 0.0, 0.0
while t < 60:
    vz = 0.14 * 2 * math.pi / 10 * math.cos(2 * math.pi * t / 10)       # the default Z wave
    delivered += firmware_rate(mod.step(vz, 0.02)) * 0.02
    commanded += vz * 0.02
    worst = max(worst, abs(delivered - commanded))
    t += 0.02
check(worst <= 0.03, f'0.14 m, 10 s Z wave (peak 0.088 m/s, all below the firmware minimum): within {worst*100:.1f} cm')
check(pb.ClimbRateModulator().step(float('nan'), 0.02) == 1500 and pb.ClimbRateModulator().step(float('inf'), 0.02) == 1500, 'a non-finite rate request holds altitude')
mod = pb.ClimbRateModulator()
check((mod.min_rate, mod.pulse) == (0.10, 41) and all(firmware_rate(mod.step(c / 100.0, 0.02)) == c / 100.0 for c in range(10, 39)), 'every whole cm/s from 10 to 38 maps to a stick the firmware turns back into exactly that rate')

print('== velocity loop ==')
ctrl, v, bias = pb.TiltController(), [0.0, 0.0], (0.4, -0.2)
for _ in range(int(20 / 0.02)):
    tilt = ctrl.step((0.0, 0.0), v, 0.02)
    for k in (0, 1):
        v[k] += (pb.G * math.tan(tilt[k]) + bias[k]) * 0.02
check(math.hypot(*v) < 0.01 and abs(ctrl.integral[0] + 0.4) < 0.03 and abs(ctrl.integral[1] - 0.2) < 0.03,
      f'a constant push of (0.4, -0.2) m/s^2 is cancelled by the integral: speed {math.hypot(*v):.3f} m/s')
ctrl = pb.TiltController(max_tilt_deg=8, max_integral_tilt_deg=4)
biggest = 0.0
for _ in range(2000):
    tilt = ctrl.step((5.0, 0.0), (0.0, 0.0), 0.02)
    biggest = max(biggest, math.hypot(*tilt))
check(abs(math.degrees(biggest) - 8) < 1e-6 and math.hypot(*ctrl.integral) < 1e-9,
      'a huge error saturates at max_tilt_deg and does not wind the integral up')
ctrl = pb.TiltController(slew_deg_per_s=60)
first = ctrl.step((5.0, 0.0), (0.0, 0.0), 0.02)
check(abs(math.degrees(math.hypot(*first)) - 1.2) < 1e-6, 'tilt changes by at most tilt_slew_deg_per_s * dt per step')

print('== link supervision ==')
link = pb.DroneLink('d1', 1, pb.TiltController(), pb.ClimbRateModulator())
sample = {'roll': 0., 'pitch': 0., 'yaw': 10., 'acc': (1., 2., 500.), 'gyro': (0., 0., 0.), 'mag': (0., 0., 0.),
          'alt': 0., 'battery': 3.9, 'rssi': 0}
check(link.link_problem(0.0, 1.0, 12.0, 0.0) == 'no telemetry', 'no telemetry yet -> not ready')
link.observe(dict(sample), 10.0)
check(link.link_problem(10.5, 1.0, 12.0, 0.0) == '', 'fresh telemetry -> ready')
link.observe(dict(sample), 11.4)
check(link.link_problem(11.5, 1.0, 12.0, 0.0) == 'telemetry stale', 'identical numbers for over a second -> link reported stale')
link.observe(dict(sample, acc=(2., 2., 500.)), 11.6)
check(link.link_problem(11.7, 1.0, 12.0, 0.0) == '', 'numbers change again -> ready')
link.observe(dict(sample, roll=20., acc=(3., 2., 500.)), 11.8)
check(link.link_problem(11.9, 1.0, 12.0, 0.0) == 'not level on the ground', 'tilted on the ground -> not ready')
check(link.link_problem(11.9, 1.0, 12.0, 3.5) != '' and
      pb.DroneLink.link_problem(link, 11.9, 1.0, 30.0, 3.5) == '', 'battery check only when min_battery_v > 0')

print('== parameters given with the "wrong" YAML number type ==')
CTX.reset()
CTX.params = {'pluto_bridge': {'kv_xy': 3, 'stick_limit': 120.0, 'arm_yaw_deg': array.array('d', [0, 90, 180, 270]),
                               'dev_watchdog': False, 'aux2': 1000, 'max_tilt_deg': 6}}
node = pb.PlutoBridge()
check(node.p['kv_xy'] == 3.0 and isinstance(node.p['kv_xy'], float) and node.p['stick_limit'] == 120 and
      isinstance(node.p['stick_limit'], int) and [round(math.degrees(v)) for v in node.config_yaw.values()] == [0, 90, 180, 270],
      'integers for float settings (and the reverse) are accepted and converted')

print('== quaternion helper ==')
x, y, z, w = pb.quaternion_from_rpy(0.0, 0.0, math.pi / 2)
check(abs(z - math.sin(math.pi / 4)) < 1e-12 and abs(w - math.cos(math.pi / 4)) < 1e-12 and abs(x) + abs(y) < 1e-12,
      'yaw-only quaternion is correct')

print(f"\n{'ALL UNIT CHECKS PASSED' if not failed else str(failed) + ' UNIT CHECK(S) FAILED'}")
sys.exit(1 if failed else 0)

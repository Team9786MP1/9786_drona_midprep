#!/usr/bin/env python3
"""One command set for a hardware session: drones, IPs, mission, checks, start / stop, logs.

Runs on the laptop ( Windows PowerShell, or any shell with Python 3 and PyYAML ), outside Docker, from the
hardware folder. It never edits the calibrated base config: every change goes to config/active.yaml, which the
container flies.

    python scripts/swarm_ctl.py setup --base config/hardware.yaml --drones 2 --mission circle
    python scripts/swarm_ctl.py ips                 # after a hotspot reconnect: find the drones' new IPs
    python scripts/swarm_ctl.py mission --mission line --altitude 0.8
    python scripts/swarm_ctl.py check               # config check + link, firmware and battery of every drone
    python scripts/swarm_ctl.py start               # check, then start the container on the active config
    python scripts/swarm_ctl.py report              # after touchdown: stop, report, plots, zip on the Desktop
    python scripts/swarm_ctl.py show | stop | status | camera --camera 1

Drones are found by MAC address in config/fleet.yaml ( the hotspot's "Connected devices" list shows each one as
ESP_xxxxxx with its MAC ). A drone with no MAC there is matched by its ESP name: ESP_51AF30 has a MAC ending
51:af:30. The IP search sends one TCP connection to port 23 of every address on the hotspot subnet, then reads the
laptop's ARP table; it is refused while the container runs, because each drone accepts one connection.
"""
import argparse
import concurrent.futures as cf
import copy
import ipaddress
import os
import re
import shutil
import socket
import subprocess
import sys
import time
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent
CONFIG = ROOT / 'config'
ACTIVE = CONFIG / 'active.yaml'
FLEET = CONFIG / 'fleet.yaml'
CONTAINER = 'swarm-airlink'
IMAGE = os.environ.get('AIRLINK_IMAGE', 'swarm-airlink:test')


def say(*a):
    print(*a, flush=True)


def load(path):
    return yaml.safe_load(Path(path).read_text())


def save(cfg, path=ACTIVE):
    with open(path, 'w', newline='\n') as fh:
        fh.write('# Written by scripts/swarm_ctl.py from the base config: change it with swarm_ctl, not by hand.\n')
        fh.write(yaml.safe_dump(cfg, sort_keys=False))


def active():
    if not ACTIVE.exists():
        sys.exit('No config/active.yaml yet: run  python scripts/swarm_ctl.py setup --base config/<calibrated>.yaml')
    return load(ACTIVE)


def fleet():
    if not FLEET.exists():
        sys.exit('config/fleet.yaml is missing ( list of drones: name, mac, marker_id )')
    return load(FLEET) or []


def norm_mac(m):
    h = re.sub('[^0-9a-f]', '', str(m or '').lower())
    return ':'.join(h[i:i + 2] for i in range(0, len(h), 2)) if len(h) == 12 else ''


def mac_matches(entry, mac):
    if norm_mac(entry.get('mac')):
        return norm_mac(entry['mac']) == mac
    suffix = re.sub('[^0-9a-f]', '', str(entry.get('name', '')).lower().replace('esp_', ''))
    return len(suffix) == 6 and mac.replace(':', '').endswith(suffix)


def container_running():
    try:
        out = subprocess.run(['docker', 'ps', '--filter', f'name=^{CONTAINER}$', '--format', '{{.Names}}'],
                             capture_output=True, text=True, timeout=20)
        return CONTAINER in out.stdout.split()
    except (OSError, subprocess.TimeoutExpired):
        return False


# ---------------------------------------------------------------- IP discovery
def subnet_of(cfg):
    for d in cfg.get('drones', []):
        try:
            return ipaddress.ip_network(f"{d['ip']}/24", strict=False)
        except (KeyError, ValueError):
            pass
    return ipaddress.ip_network('192.168.137.0/24')     # Windows Mobile Hotspot


def touch(ip, port=23, timeout=.4):
    try:
        with socket.create_connection((str(ip), port), timeout=timeout):
            return True
    except OSError:
        return False


def arp_table():
    """IP -> MAC from the operating system's neighbour table."""
    cmds = [['arp', '-a']] if os.name == 'nt' else [['ip', 'neigh'], ['arp', '-an']]
    table = {}
    for cmd in cmds:
        try:
            out = subprocess.run(cmd, capture_output=True, text=True, timeout=15).stdout
        except (OSError, subprocess.TimeoutExpired):
            continue
        for line in out.splitlines():
            ip = re.search(r'(\d+\.\d+\.\d+\.\d+)', line)
            mac = re.search(r'([0-9a-fA-F]{2}[:-]){5}[0-9a-fA-F]{2}', line)
            if ip and mac and norm_mac(mac.group(0)) not in ('ff:ff:ff:ff:ff:ff', '00:00:00:00:00:00'):
                table[ip.group(1)] = norm_mac(mac.group(0))
        if table:
            break
    return table


def discover(net):
    say(f'Searching {net} for drones ( port 23 )…')
    hosts = list(net.hosts())
    with cf.ThreadPoolExecutor(64) as pool:
        open23 = {str(ip) for ip, ok in zip(hosts, pool.map(touch, hosts)) if ok}
    table = arp_table()
    return open23, table


def assign_ips(cfg, want=None):
    """Fill drones[].ip from fleet.yaml MACs. want: marker IDs to use, in order ( None = keep current ones )."""
    if container_running():
        sys.exit('The container is running ( it holds each drone\'s only connection ): python scripts/swarm_ctl.py stop')
    fl = fleet()
    tags = want if want is not None else [int(d['marker_id']) for d in cfg['drones']]
    by_tag = {int(e['marker_id']): e for e in fl}
    missing = [t for t in tags if t not in by_tag]
    if missing:
        sys.exit(f'Tags {missing} are not in config/fleet.yaml')
    open23, table = discover(subnet_of(cfg))
    found, problems = {}, []
    for t in tags:
        e = by_tag[t]
        hits = [ip for ip, mac in table.items() if mac_matches(e, mac)]
        hits = sorted(hits, key=lambda ip: ip not in open23)
        if hits:
            found[t] = hits[0]
            say(f"  tag {t}  {e.get('name') or '?':<12} {hits[0]:<16} {'port 23 open' if hits[0] in open23 else 'NO answer on port 23'}")
            if hits[0] not in open23:
                problems.append(f'tag {t}: seen at {hits[0]} but port 23 did not answer')
        else:
            problems.append(f"tag {t} ( {e.get('name') or 'no name'} ): not found; is it on and joined to the hotspot?")
    unknown = sorted(ip for ip in open23 if ip not in found.values())
    if unknown:
        say('  other addresses answering on port 23: ' + ', '.join(f'{ip} ( {table.get(ip, "MAC unknown")} )' for ip in unknown))
    return found, problems


# ---------------------------------------------------------------- commands
def cmd_setup(a):
    base = load(a.base)
    cfg = load(ACTIVE) if ACTIVE.exists() and not a.fresh else copy.deepcopy(base)
    cfg['positioning'] = base['positioning']       # calibration always from the base
    cfg['readiness'] = base.get('readiness', {})
    fl = fleet()
    if a.tags:
        tags = [int(t) for t in a.tags.split(',')]
    else:
        n = a.drones or len(cfg['drones'])
        tags = [int(e['marker_id']) for e in fl][:n]
    if not 2 <= len(tags) <= 4:
        sys.exit('Use 2 to 4 drones')
    template = (cfg.get('drones') or base['drones'])[0]
    old = {int(d['marker_id']): d for d in cfg.get('drones', []) + base.get('drones', [])}
    cfg['drones'] = [dict(old[t]) if t in old else dict(template, marker_id=t, ip='') for t in tags]
    if not a.no_ips:
        found, problems = assign_ips(cfg, tags)
        for d in cfg['drones']:
            if d['marker_id'] in found:
                d['ip'] = found[d['marker_id']]
        for p in problems:
            say('  ! ' + p)
    for d in cfg['drones']:
        if not d.get('ip'):
            say(f"  ! tag {d['marker_id']}: no IP yet ( python scripts/swarm_ctl.py ips, or ips --ip {d['marker_id']}=<IP> )")
    apply_mission(cfg, a)
    save(cfg)
    (CONFIG / '.swarm_base').write_text(str(Path(a.base)))
    say(f'Wrote config/active.yaml: {len(tags)} drones, tags {tags}')
    show(cfg)
    return validate(structural=True)


def cmd_ips(a):
    cfg = active()
    found, problems = assign_ips(cfg)
    for d in cfg['drones']:
        if d['marker_id'] in found:
            d['ip'] = found[d['marker_id']]
    for ip_set in a.ip or []:
        tag, ip = ip_set.split('=')
        for d in cfg['drones']:
            if int(d['marker_id']) == int(tag):
                d['ip'] = ip
    save(cfg)
    for p in problems:
        say('  ! ' + p)
    show(cfg)
    return 1 if problems and not a.ip else 0


def apply_mission(cfg, a):
    m, b = cfg['mission'], cfg['bridge']
    for key, attr in (('initial_mission', 'mission'), ('altitude', 'altitude'), ('circle_radius', 'radius'),
                      ('circle_omega', 'omega'), ('spacing_scale', 'spacing'), ('wave_amplitude', 'wave'),
                      ('settle_sec', 'settle'), ('transition_sec', 'transition'), ('wave_period', 'wave_period')):
        v = getattr(a, attr, None)
        if v is not None:
            m[key] = v
    if getattr(a, 'grace', None) is not None:
        b['flight_vision_grace_s'] = a.grace


def cmd_mission(a):
    cfg = active()
    apply_mission(cfg, a)
    save(cfg)
    show(cfg)
    return validate(structural=True)


def show(cfg=None, *_):
    cfg = cfg if isinstance(cfg, dict) else active()
    m, b = cfg['mission'], cfg['bridge']
    say('  drones   ' + '  '.join(f"d{i + 1}=tag{d['marker_id']}@{d['ip']}" for i, d in enumerate(cfg['drones'])))
    say(f"  mission  {m.get('initial_mission')}  altitude {m.get('altitude')}  radius {m.get('circle_radius')}  "
        f"omega {m.get('circle_omega', 0.2)}  spacing {m.get('spacing_scale')}  wave {m.get('wave_amplitude')}  "
        f"settle {m.get('settle_sec', 3.0)}  transition {m.get('transition_sec', 6.0)}")
    say(f"  bridge   vision grace {b.get('flight_vision_grace_s')} s  min battery {b.get('min_battery_v')} V  "
        f"firmware {b.get('expected_fc_version')}")
    return 0


def validate(structural=False):
    cmd = [sys.executable, str(ROOT / 'scripts/preflight.py'), str(ACTIVE)] + (['--structural'] if structural else [])
    r = subprocess.run(cmd, cwd=ROOT)
    return r.returncode


def links(cfg):
    sys.path.insert(0, str(ROOT / 'scripts'))
    import pluto_link_check
    return all([pluto_link_check.check(d['ip']) for d in cfg['drones']])


def cmd_check(a):
    cfg = active()
    if container_running():
        sys.exit('The container is running ( it holds each drone\'s only connection ): python scripts/swarm_ctl.py stop')
    say('Config check'); ok = validate() == 0
    say('\nLink check ( firmware, battery, round trip )'); ok = links(cfg) and ok
    say('\nREADY' if ok else '\nNOT READY: fix the items above')
    return 0 if ok else 1


def cmd_start(a):
    cmd_stop(a, quiet=True)
    if not a.skip_check and cmd_check(a) != 0:
        sys.exit('Not started ( --skip-check starts anyway )')
    (ROOT / 'results').mkdir(exist_ok=True)
    run = ['docker', 'run', '-d', '--rm', '--init', '--name', CONTAINER, '-p', '8080:8080',
           '-v', f"{CONFIG}:/config:ro", '-v', f"{ROOT / 'results'}:/data",
           '-e', 'AIRLINK_CONFIG=/config/active.yaml', '-e', 'AIRLINK_LINKS=1', '-e', 'AIRLINK_ENABLE_FLIGHT=1', a.image]
    r = subprocess.run(run)
    if r.returncode == 0:
        say('Started. Dashboard: http://localhost:8080   Camera ( second window ): python scripts/swarm_ctl.py camera --camera <N>')
    return r.returncode


def cmd_stop(a, quiet=False):
    try:
        r = subprocess.run(['docker', 'stop', CONTAINER], capture_output=True, text=True, timeout=60)
    except (OSError, subprocess.TimeoutExpired) as exc:
        sys.exit(f'docker stop failed: {exc}')
    if not quiet:
        say('Stopped.' if r.returncode == 0 else 'Not running.')
    if r.returncode == 0:
        time.sleep(1.0)
    return 0


def latest_run():
    runs = sorted((ROOT / 'results').glob('hardware_*'), key=lambda p: p.stat().st_mtime)
    runs = [r for r in runs if (r / 'samples.csv').exists()]
    return runs[-1] if runs else None


def cmd_report(a):
    if not a.keep_running:
        cmd_stop(a, quiet=True)
    run = Path(a.run) if a.run else latest_run()
    if not run:
        sys.exit('No run with samples.csv under results/')
    say(f'Run {run.name}')
    for script in ('flight_report.py', 'plot_run.py'):
        subprocess.run([sys.executable, str(ROOT / 'scripts' / script), str(run)], cwd=ROOT,
                       env=dict(os.environ, MPLBACKEND='Agg'))
    dest = Path(a.to) if a.to else Path.home() / 'Desktop'
    dest = dest if dest.is_dir() else ROOT / 'results'
    zip_path = shutil.make_archive(str(dest / run.name), 'zip', root_dir=run.parent, base_dir=run.name)
    say(f'\nZip: {zip_path}')
    return 0


def cmd_status(a):
    say(f"Container {CONTAINER}: {'RUNNING' if container_running() else 'stopped'}  ( image {a.image} )")
    if ACTIVE.exists():
        show(load(ACTIVE))
    run = latest_run()
    say(f'Latest run: {run.name if run else "none"}')
    return 0


def cmd_camera(a):
    cmd = [sys.executable, str(ROOT / 'scripts/direct_camera.py'), '--camera', str(a.camera), '--backend', a.backend]
    if a.exposure_ms:
        cmd += ['--exposure-ms', str(a.exposure_ms)]
    return subprocess.call(cmd, cwd=ROOT)


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--image', default=IMAGE, help='docker image ( default: $AIRLINK_IMAGE or swarm-airlink:test )')
    sub = p.add_subparsers(dest='cmd', required=True)

    def mission_args(q):
        q.add_argument('--mission', choices=['line', 'circle'])
        q.add_argument('--altitude', type=float); q.add_argument('--radius', type=float)
        q.add_argument('--omega', type=float, help='circle turn rate, rad/s ( 0.1-0.4 )')
        q.add_argument('--spacing', type=float); q.add_argument('--wave', type=float, help='wave amplitude, m ( 0 = off )')
        q.add_argument('--wave-period', type=float); q.add_argument('--settle', type=float); q.add_argument('--transition', type=float)
        q.add_argument('--grace', type=float, help='vision grace in flight, s ( 0-1 )')

    q = sub.add_parser('setup', help='choose drones ( and mission ), find their IPs, write config/active.yaml')
    q.add_argument('--base', default=(CONFIG / '.swarm_base').read_text().strip() if (CONFIG / '.swarm_base').exists()
                   else 'config/hardware.yaml', help='calibrated config to start from')
    q.add_argument('--drones', type=int, help='2-4: the first N drones of config/fleet.yaml')
    q.add_argument('--tags', help='or exactly these marker IDs, in order, e.g. 0,1,6')
    q.add_argument('--no-ips', action='store_true', help='do not search for IPs')
    q.add_argument('--fresh', action='store_true', help='start again from the base config')
    mission_args(q); q.set_defaults(fn=cmd_setup)
    q = sub.add_parser('ips', help='find the drones\' current IPs by MAC'); q.add_argument('--ip', action='append',
                       help='set one by hand: TAG=IP ( repeatable )'); q.set_defaults(fn=cmd_ips)
    q = sub.add_parser('mission', help='change mission settings only'); mission_args(q); q.set_defaults(fn=cmd_mission)
    sub.add_parser('show', help='print the active config').set_defaults(fn=show)
    sub.add_parser('check', help='config check and link check').set_defaults(fn=cmd_check)
    q = sub.add_parser('start', help='check, then start the container'); q.add_argument('--skip-check', action='store_true')
    q.set_defaults(fn=cmd_start)
    sub.add_parser('stop', help='stop the container').set_defaults(fn=cmd_stop)
    q = sub.add_parser('report', help='stop, then report, plots and zip of the latest run')
    q.add_argument('--run'); q.add_argument('--to', help='folder for the zip ( default: Desktop )')
    q.add_argument('--keep-running', action='store_true'); q.set_defaults(fn=cmd_report)
    sub.add_parser('status', help='container, active config, latest run').set_defaults(fn=cmd_status)
    q = sub.add_parser('camera', help='start the direct camera ( blocks; use a second window )')
    q.add_argument('--camera', default='0'); q.add_argument('--backend', default='msmf'); q.add_argument('--exposure-ms', type=float)
    q.set_defaults(fn=cmd_camera)
    a = p.parse_args(argv)
    os.chdir(ROOT)
    return a.fn(a) or 0


if __name__ == '__main__':
    sys.exit(main())

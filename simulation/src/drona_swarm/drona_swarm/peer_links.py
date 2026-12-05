"""Live table of the peer-to-peer links between drone agents (hybrid architecture).

    ros2 run drona_swarm peer_links

Each row is a LISTENING agent, each column the agent it hears. A cell is how
long ago (ms) the row agent last received a PeerState from the column agent;
'--' means never, 'LOST' means older than that agent's peer timeout. Below the
table: every agent's mode, its intent and its plan clock (the agents agree on
it), and messages received per second on every link.

The numbers come from each agent's own report (/drone_<i>/agent_report), so
this shows what every agent has actually received, not just that topics exist.
"""
import json
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String

MAX_DRONES = 10


def render(reports, rates):
    """Text table from {drone: report} (reports as published by drone_agent)."""
    ids = sorted(reports, key=lambda d: int(d[1:]))
    if not ids:
        return 'No drone agents heard yet. Is the swarm running with architecture:=hybrid?'
    lines = ['Peer-to-peer links: row = listening agent, column = agent heard; '
             'cell = ms since its last message',
             '']
    lines.append('          ' + ''.join(f'{d:>9}' for d in ids))
    for row in ids:
        heard = reports[row].get('heard', {})
        cells = []
        for col in ids:
            if col == row:
                cells.append(f'{"·":>9}')
                continue
            h = heard.get(col)
            if h is None or h.get('age_ms') is None:
                cells.append(f'{"--":>9}')
            elif not h.get('fresh'):
                cells.append(f'{"LOST":>9}')
            else:
                cells.append(f'{h["age_ms"]:>7}ms')
        lines.append(f'{row:>8}  ' + ''.join(cells))
    lines.append('')
    lines.append('messages per second on each link (row hears column):')
    lines.append('          ' + ''.join(f'{d:>9}' for d in ids))
    for row in ids:
        cells = []
        for col in ids:
            rate = rates.get((row, col))
            cells.append(f'{"·":>9}' if col == row else f'{"--":>9}' if rate is None else f'{rate:>9.1f}')
        lines.append(f'{row:>8}  ' + ''.join(cells))
    lines.append('')
    lines.append(f'{"agent":>8}  {"mode":<10} {"intent":<7} {"plan clock":>10}  {"coordinator":<11} lost peers')
    for d in ids:
        r = reports[d]
        clock = r.get('plan_clock')
        lost = ', '.join(f'{p} ({why})' for p, why in (r.get('lost_peers') or {}).items()) or '-'
        lines.append(f'{d:>8}  {str(r.get("mode")):<10} {str(r.get("intent")):<7} '
                     f'{"" if clock is None else f"{clock:.2f} s":>10}  {str(r.get("coordinator")):<11} {lost}')
    return '\n'.join(lines)


class PeerLinks(Node):
    def __init__(self):
        super().__init__('peer_links')
        self.reports, self.received_at = {}, {}
        self.history = {}               # drone -> (monotonic, {peer: messages})
        self.rates = {}
        for i in range(1, MAX_DRONES + 1):
            self.create_subscription(String, f'/drone_{i}/agent_report', self.on_report, 10)
        self.create_timer(0.5, self.show)

    def on_report(self, msg):
        try:
            report = json.loads(msg.data)
        except ValueError:
            return
        d = report.get('drone')
        if not isinstance(d, str):
            return
        t = time.monotonic()
        counts = {p: h.get('messages', 0) for p, h in (report.get('heard') or {}).items()}
        old = self.history.get(d)
        if old is not None and t - old[0] >= 1.0:
            for p, n in counts.items():
                self.rates[(d, p)] = max(0.0, (n - old[1].get(p, 0)) / (t - old[0]))
            self.history[d] = (t, counts)
        elif old is None:
            self.history[d] = (t, counts)
        self.reports[d], self.received_at[d] = report, t

    def show(self):
        t = time.monotonic()
        live = {d: r for d, r in self.reports.items() if t - self.received_at[d] < 2.0}
        silent = sorted(set(self.reports) - set(live))
        text = render(live, self.rates)
        if silent:
            text += '\n\nno report for 2 s (agent stopped?): ' + ', '.join(silent)
        print('\033[2J\033[H' + text, flush=True)


def main():
    rclpy.init()
    node = PeerLinks()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

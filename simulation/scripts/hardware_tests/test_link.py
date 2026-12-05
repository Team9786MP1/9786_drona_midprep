"""link_main must run Drona's unmodified plutonode against the IP in PLUTO_IP (test only)."""
import os, socket, subprocess, sys, threading, time
from pathlib import Path
HERE = Path(__file__).resolve().parent
PKG, IFACES, CUSTOM, PLUTODRONE = sys.argv[1:5]
server = socket.socket(); server.bind(('127.0.0.2', 0)); server.listen(1)
port = server.getsockname()[1]
received = bytearray()
def serve():
    conn, peer = server.accept()
    conn.settimeout(3)
    try:
        while len(received) < 400:
            received.extend(conn.recv(256))
    except OSError:
        pass
    conn.close()
thread = threading.Thread(target=serve, daemon=True); thread.start()
code = f"""
import sys
sys.path[:0] = [{str(HERE)!r}, {PKG!r}, {PLUTODRONE!r}]
import fakeros
fakeros.load_interfaces('drona_interfaces', {IFACES!r}); fakeros.load_interfaces('custom_msgs', {CUSTOM!r})
from drona_swarm.pluto_bridge import link_main
link_main()
"""
env = dict(os.environ, PLUTO_IP='127.0.0.2', PLUTO_PORT=str(port))
process = subprocess.Popen([sys.executable, '-c', code], env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
thread.join(8)
time.sleep(0.3); process.kill(); output = process.communicate()[0]
ok = True
def check(condition, text):
    global ok
    print(f"  {'PASS' if condition else 'FAIL'}  {text}"); ok &= bool(condition)
check(f'plutonode -> 127.0.0.2:{port}' in output and 'Pluto Connected' in output, 'plutonode connected to the address from PLUTO_IP / PLUTO_PORT, not 192.168.4.1')
i = received.find(b'$M<\x10\xc8')
frame = received[i:i + 22] if i >= 0 else b''
channels = [frame[5 + 2 * k] | frame[6 + 2 * k] << 8 for k in range(8)] if len(frame) == 22 else []
checksum = 0
for b in frame[3:21]: checksum ^= b
check(len(frame) == 22 and checksum == frame[21], f'it sends valid MSP_SET_RAW_RC frames ({len(received)} bytes captured)')
check(channels[:4] == [1500, 1500, 1500, 1500], f'stick channels before any command: {channels}')
print(output.strip().splitlines()[-3:] if not ok else '')
sys.exit(0 if ok else 1)

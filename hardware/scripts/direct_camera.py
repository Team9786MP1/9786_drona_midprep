#!/usr/bin/env python3
"""Direct camera capture for local tests: OpenCV on the laptop -> the swarm container, without the browser.

Runs on Windows ( not in Docker: Docker Desktop cannot see a USB webcam ). It sends frames to the same
endpoints the camera page uses ( /api/camera/ticket, /api/camera/frame ), so the tracker, the controller
and the bridge are unchanged. Use it instead of the page's camera, never together with it: two senders
interleave frame numbers and the container rejects frames that look out of order.

Every frame keeps the page's timing rule: its ticket is taken before the frame is captured, so the
container's capture stamp is never later than the real capture and the frame age is never understated.

  pip install opencv-python                 ( once, in the Python you run this with )
  python scripts\\direct_camera.py --list    ( saves camera_index_N.jpg for each camera found )
  python scripts\\direct_camera.py --camera 1 --exposure-ms 4

Keep the camera page open for the overlay, status and buttons, but do not press its Start camera.
Ctrl+C stops sending; during a flight that makes the drones land ( camera lost ), as on the page.
"""
import argparse
import http.client
import json
import math
import socket
import sys
import threading
import time
from urllib.parse import urlparse

import cv2

BACKENDS = {'dshow': cv2.CAP_DSHOW, 'msmf': cv2.CAP_MSMF, 'any': cv2.CAP_ANY}


def exposure_value(ms):
    """DirectShow webcams take exposure as log2 ( seconds ): -8 is 3.9 ms, -7 is 7.8 ms."""
    return float(round(math.log2(ms / 1000.0)))


def classify(error):
    """Short name for a frame the container refused ( its 422 error text )."""
    text = (error or '').lower()
    if 'latency budget' in text:
        return 'late'
    if 'out-of-order' in text:
        return 'order'
    if 'ticket' in text:
        return 'ticket'
    if 'dimensions' in text:
        return 'size'
    return 'other'


class Server:
    """One keep-alive HTTP connection to the container ( one per sending thread )."""

    def __init__(self, url, timeout=2.0):
        u = urlparse(url)
        self.host, self.port, self.timeout = u.hostname, u.port or 80, timeout
        self.conn = None

    def request(self, method, path, body=None, headers=None):
        for attempt in (0, 1):  # the server may close an idle keep-alive connection: reconnect once
            try:
                if self.conn is None:
                    self.conn = http.client.HTTPConnection(self.host, self.port, timeout=self.timeout)
                    self.conn.connect()
                    # A JPEG is several TCP segments: with Nagle the last one waits for an ACK the container
                    # delays, about 40 ms ( seen as upload max 45-52 ms on 30 Nov ).
                    self.conn.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                self.conn.request(method, path, body=body, headers=headers or {})
                r = self.conn.getresponse()
                data = r.read()
                try:
                    payload = json.loads(data) if data else {}
                except ValueError:
                    payload = {'error': data.decode(errors='replace')}
                return r.status, payload
            except (OSError, http.client.HTTPException):
                if self.conn is not None:
                    self.conn.close()
                self.conn = None
                if attempt:
                    raise

    def json_post(self, path, obj):
        return self.request('POST', path, json.dumps(obj).encode(), {'Content-Type': 'application/json'})


class Camera:
    """Reads the camera continuously on its own thread and keeps only the newest frame."""

    def __init__(self, cap, pace=0.0):
        self.cap = cap
        self.pace = pace          # replaying a file: seconds per frame, and loop at its end
        self.cond = threading.Condition()
        self.frame = None
        self.grabbed_at = 0.0
        self.count = 0
        self.taken = 0          # count of the newest frame already handed to a sender
        self.failures = 0
        self.running = True
        self.started = time.monotonic()   # media time origin: X-Media-Time is seconds since this
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def run(self):
        while self.running:
            ok, frame = self.cap.read()
            if self.pace:
                if not ok:
                    self.cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                    continue
                time.sleep(self.pace)
            t = time.monotonic()
            if not ok or frame is None:
                self.failures += 1
                time.sleep(0.01)
                continue
            with self.cond:
                self.frame, self.grabbed_at = frame, t
                self.count += 1
                self.cond.notify_all()

    def next_after(self, t, timeout=0.5):
        """A frame captured after monotonic time t that no other sender has taken, or None."""
        deadline = time.monotonic() + timeout
        with self.cond:
            while self.running:
                if self.frame is not None and self.grabbed_at > t and self.count > self.taken:
                    self.taken = self.count
                    return self.frame, self.count, self.grabbed_at
                left = deadline - time.monotonic()
                if left <= 0:
                    return None
                self.cond.wait(left)
        return None

    def stop(self):
        self.running = False
        with self.cond:
            self.cond.notify_all()


class Stats:
    def __init__(self):
        self.lock = threading.Lock()
        self.reset()

    def reset(self):
        self.sent = self.accepted = self.busy = self.no_frame = self.errors = 0
        self.refused = {}
        self.encode_ms = []
        self.upload_ms = []

    def add(self, **kw):
        with self.lock:
            for k, v in kw.items():
                if k in ('encode_ms', 'upload_ms'):
                    getattr(self, k).append(v)
                elif k == 'refused':
                    self.refused[v] = self.refused.get(v, 0) + 1
                else:
                    setattr(self, k, getattr(self, k) + v)

    def take(self):
        with self.lock:
            snap = (self.sent, self.accepted, dict(self.refused), self.busy, self.no_frame, self.errors,
                    list(self.encode_ms), list(self.upload_ms))
            self.reset()
        return snap


def sender(server_url, camera, stats, args, stop):
    """One frame in flight: ticket -> newest frame captured after it -> JPEG -> upload."""
    server = Server(server_url)
    carried = None  # ( ticket, monotonic time received ) returned with the previous upload
    params = [cv2.IMWRITE_JPEG_QUALITY, args.quality]
    while not stop.is_set():
        try:
            if carried and time.monotonic() - carried[1] < 0.06:
                ticket, ticket_at = carried
            else:
                status, t = server.request('GET', '/api/camera/ticket')
                ticket_at = time.monotonic()
                if status != 200 or not t.get('ticket'):
                    stats.add(busy=1)
                    time.sleep(0.01)
                    continue
                ticket = t
            carried = None
            # Wait for a frame only while the ticket can still be used: the container drops tickets older than
            # its latency budget ( max_age_ms ), and a frame sent on a dropped ticket is refused.
            budget = ticket.get('max_age_ms', 250) / 1000.0 - (time.monotonic() - ticket_at)
            got = camera.next_after(ticket_at, timeout=max(0.02, budget - 0.08))
            if got is None:
                stats.add(no_frame=1)
                continue
            frame, count, grabbed_at = got
            t0 = time.monotonic()
            image = frame if args.color else cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            ok, jpeg = cv2.imencode('.jpg', image, params)
            t1 = time.monotonic()
            if not ok:
                stats.add(errors=1)
                continue
            status, reply = server.request('POST', '/api/camera/frame', jpeg.tobytes(), {
                'Content-Type': 'image/jpeg',
                'X-Capture-Ticket': ticket['ticket'],
                'X-Frame-Sequence': str(count),
                'X-Media-Time': '%.6f' % (grabbed_at - camera.started),
            })
            t2 = time.monotonic()
            stats.add(sent=1, encode_ms=1000 * (t1 - t0), upload_ms=1000 * (t2 - t1))
            if status == 200 and reply.get('ok'):
                stats.add(accepted=1)
                if reply.get('ticket'):
                    carried = (reply['ticket'], t2)
            else:
                kind = classify(reply.get('error'))
                stats.add(refused=kind)
                if kind == 'size' and not stop.is_set():
                    print('Container refused the frame size:', reply.get('error'))
                    stop.set()
        except (OSError, http.client.HTTPException) as exc:
            stats.add(errors=1)
            if not stop.is_set():
                print('connection problem:', exc)
            time.sleep(0.2)


def open_camera(index, backend, width, height, fps, fourcc):
    if isinstance(index, str):   # a video file ( replay / testing ) instead of a camera index
        cap = cv2.VideoCapture(index)
        return cap if cap.isOpened() else None
    cap = cv2.VideoCapture(index, BACKENDS[backend])
    if not cap.isOpened():
        return None
    # Without MJPG a USB 2.0 webcam sends raw YUY2, which fits only ~10 fps at 1280x720 ( 30 Nov: exactly
    # 10.0 fps ). DirectShow drivers differ in whether the format must be set before or after the size, so set
    # it on both sides.
    if fourcc:
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*fourcc))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    if fourcc:
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*fourcc))
    cap.set(cv2.CAP_PROP_FPS, fps)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    return cap


def fourcc_text(cap):
    v = int(cap.get(cv2.CAP_PROP_FOURCC))
    return ''.join(chr((v >> 8 * i) & 0xFF) for i in range(4)) if v > 0 else '?'


def list_cameras(args):
    found = 0
    for i in range(6):
        cap = open_camera(i, args.backend, args.width or 1280, args.height or 720, 30, args.fourcc)
        if cap is None:
            continue
        ok, frame = cap.read()
        if ok and frame is not None:
            name = 'camera_index_%d.jpg' % i
            cv2.imwrite(name, frame)
            print('index %d: %dx%d  saved %s' % (i, frame.shape[1], frame.shape[0], name))
            found += 1
        cap.release()
    print('%d camera(s) found. Open the pictures to see which index is the arena camera.' % found if found
          else 'No camera found: close the camera page and the Windows Camera app, then try again.')


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--url', default='http://localhost:8080')
    p.add_argument('--camera', type=lambda v: int(v) if v.isdigit() else v, default=0,
                   help='camera index ( see --list ), or a video file to replay')
    p.add_argument('--backend', choices=sorted(BACKENDS), default='dshow')
    p.add_argument('--width', type=int, help='default: the container\'s calibrated width')
    p.add_argument('--height', type=int, help='default: the container\'s calibrated height')
    p.add_argument('--fps', type=float, help='default: the container\'s configured fps')
    p.add_argument('--fourcc', default='MJPG', help='camera stream format; MJPG allows 30 fps at 720p ( "" = driver default )')
    p.add_argument('--exposure-ms', type=float, default=0.0, help='manual exposure in ms ( 0 = camera auto )')
    p.add_argument('--exposure-raw', type=float, help='exact CAP_PROP_EXPOSURE value, if --exposure-ms has no effect')
    p.add_argument('--driver-dialog', action='store_true', help='open the camera driver\'s own settings window ( DirectShow )')
    p.add_argument('--inflight', type=int, default=2, choices=(1, 2, 3), help='frames in flight')
    p.add_argument('--quality', type=int, default=85, help='JPEG quality 50-95')
    p.add_argument('--color', action='store_true', help='send colour ( the tracker uses grey; grey is smaller )')
    p.add_argument('--list', action='store_true', help='save one picture per camera index and exit')
    args = p.parse_args()
    args.quality = max(50, min(95, args.quality))

    if args.list:
        list_cameras(args)
        return 0

    server = Server(args.url)
    try:
        status, config = server.request('GET', '/api/camera/config')
    except OSError as exc:
        print('Cannot reach the container at %s ( %s ). Is it running?' % (args.url, exc))
        return 1
    width, height = args.width or config['width'], args.height or config['height']
    fps = args.fps or config.get('fps', 30)

    cap = open_camera(args.camera, args.backend, width, height, fps, args.fourcc)
    if cap is None:
        print('Camera %s did not open. Close the camera page / Windows Camera app, or try --list.' % args.camera)
        return 1
    notes = []
    if args.exposure_ms > 0 or args.exposure_raw is not None:
        value = args.exposure_raw if args.exposure_raw is not None else exposure_value(args.exposure_ms)
        if args.backend == 'dshow':
            cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 0.25)   # DirectShow: 0.25 manual, 0.75 auto
        else:
            cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 1)
        if not cap.set(cv2.CAP_PROP_EXPOSURE, value):
            notes.append('camera refused exposure %s' % value)
    if args.driver_dialog:
        cap.set(cv2.CAP_PROP_SETTINGS, 1)

    ok, frame = cap.read()
    if not ok or frame is None:
        print('Camera opened but gave no picture.')
        return 1
    got = (frame.shape[1], frame.shape[0])
    if got != (config['width'], config['height']):
        print('Camera gives %dx%d but the container is calibrated for %dx%d; frames would be refused.'
              % (got + (config['width'], config['height'])))
        print('Try --backend msmf, or --fourcc "" , or recalibrate at %dx%d.' % got)
        return 1
    reported = {
        'source': 'direct OpenCV ( scripts/direct_camera.py )', 'backend': args.backend,
        'width': got[0], 'height': got[1], 'frameRate': cap.get(cv2.CAP_PROP_FPS), 'fourcc': fourcc_text(cap),
        'autoExposure': cap.get(cv2.CAP_PROP_AUTO_EXPOSURE), 'exposure': cap.get(cv2.CAP_PROP_EXPOSURE),
        'gain': cap.get(cv2.CAP_PROP_GAIN), 'inflight': args.inflight, 'jpegQuality': args.quality,
        'colour': bool(args.color)}
    print('Camera %s: %dx%d, format %s, reported %.1f fps, exposure %s ( auto %s )' % (
        args.camera, got[0], got[1], reported['fourcc'], reported['frameRate'], reported['exposure'],
        reported['autoExposure']))
    for n in notes:
        print('note:', n)

    status, reply = server.json_post('/api/camera/start', {})
    if status != 200:
        print('Container refused a new camera session:', reply.get('error', reply))
        print('It allows that only before flight: restart the container after a landing.')
        return 1
    server.json_post('/api/camera/settings', {'settings': reported, 'notes': notes, 'requested': {
        'width': width, 'height': height, 'fps': fps, 'exposureMs': args.exposure_ms}})

    camera = Camera(cap, pace=1.0 / fps if isinstance(args.camera, str) else 0.0)
    stats, stop = Stats(), threading.Event()
    threads = [threading.Thread(target=sender, args=(args.url, camera, stats, args, stop), daemon=True)
               for _ in range(args.inflight)]
    for t in threads:
        t.start()
    print('Sending to %s with %d frame(s) in flight. Ctrl+C stops.' % (args.url, args.inflight))
    print('cam fps = frames from the camera; sent / ok per second; refused: late / order / ticket / other')

    last_count, last_t = camera.count, time.monotonic()
    try:
        while not stop.is_set():
            time.sleep(1.0)
            now = time.monotonic()
            cam_fps = (camera.count - last_count) / (now - last_t)
            last_count, last_t = camera.count, now
            sent, accepted, refused, busy, no_frame, errors, enc, up = stats.take()
            avg = lambda v: sum(v) / len(v) if v else 0.0
            extra = ''
            if busy or errors:   # no_frame only means a sender renewed an unused ticket: harmless
                extra = '  | ticket busy %d  connection errors %d' % (busy, errors)
            print('%s  cam %4.1f fps | sent %4.1f  ok %4.1f | refused %s | encode %4.1f ms  upload %4.1f ms (max %4.1f)%s' % (
                time.strftime('%H:%M:%S'), cam_fps, sent, accepted,
                ' '.join('%s %d' % kv for kv in sorted(refused.items())) or '0',
                avg(enc), avg(up), max(up) if up else 0.0, extra))
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        camera.stop()
        for t in threads:
            t.join(timeout=1.0)
        camera.thread.join(timeout=1.0)
        cap.release()
        print('Stopped. If the drones were flying, they land because the camera stopped.')
    return 0


if __name__ == '__main__':
    sys.exit(main())

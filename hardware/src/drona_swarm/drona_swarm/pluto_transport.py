"""Bounded MSP-v1 client compatible with Drona's Pluto ROS/PlutoControl wire protocol.

    One socket/parser/deadline per drone. No background replay of expired RC.
    Packet layout is documented in reference/official/Protocol.py.
"""
import functools
import operator
import socket
import struct
import threading
import time


def packet(command, payload=b'', direction=b'<'):
    if not 0 <= command <= 255 or len(payload)>255: raise ValueError('MSP v1 size/command')
    body = bytes((len(payload), command))+payload
    return b'$M'+direction+body+bytes((functools.reduce(operator.xor,body,0),))


class Parser:
    def __init__(self): self.buffer = bytearray()
    def feed(self, data):
        self.buffer.extend(data)
        out=[]
        while len(self.buffer)>=6:
            if self.buffer[:3] not in (b'$M>',b'$M!'):
                del self.buffer[0];continue
            size=self.buffer[3];end=size+6
            if len(self.buffer)<end: break
            frame=bytes(self.buffer[:end]);del self.buffer[:end]
            if functools.reduce(operator.xor,frame[3:-1],0)!=frame[-1] or frame[2]==33:continue
            out.append((frame[4],frame[5:-1]))
        return out


def decode(command, payload, profile):
    if command==3 and len(payload)==3: return {'version':'.'.join(map(str,payload))}
    if command==7 and len(payload)==5:
        try:
            version=payload.decode('ascii')
            if len(version.split('.'))==3 and all(x.isdigit() for x in version.split('.')):
                return {'version':version}
        except UnicodeDecodeError:pass
    if command==101 and len(payload)==11:
        # BOXARM is first in activeBoxIds in the inspected MagisV2 source.
        return {'armed':bool(struct.unpack_from('<I',payload,6)[0]&1)}
    if command==108 and len(payload)==6:
        r,p,y=struct.unpack('<hhh',payload);return {'roll':r/10.,'pitch':p/10.,'yaw':float(y)}
    if command==109 and len(payload)==6:
        z,v=struct.unpack('<ih',payload);return {'alt':z/100.,'vario':v/100.}
    if command==110:
        if profile=='local_v391' and len(payload)==10:
            mv,ma,used,left,soc,warning=struct.unpack('<HHHHBB',payload)
            return {'battery':mv/1000.,'current_a':ma/1000.,'mah_used':used,'soc':soc,'battery_warning':warning}
        if profile=='legacy_div4' and len(payload)==7:
            return {'battery':payload[0]/10.}
    return {}


class PlutoLink:
    def __init__(self, endpoint, cfg):
        self.endpoint=(endpoint['ip'],int(endpoint.get('port',23)))
        self.cfg=cfg;self.lock=threading.Lock();self.stop=threading.Event()
        self.values={};self.received={};self.connected=False;self.error='not connected'
        self.command=None;self.deadline=0.;self.action=0;self.active=False
        self.landing=False;self.fault=None;self.closed_for_flight=False;self.last_sticks=None
        self.thread=threading.Thread(target=self.run,daemon=True);self.thread.start()

    def submit(self, channels, ttl=.20, action=0):
        if len(channels)!=8 or any(not 1000<=v<=2000 for v in channels):raise ValueError('RC bounds')
        with self.lock:
            if self.landing or self.closed_for_flight:return False
            self.command=list(channels);self.deadline=time.monotonic()+min(ttl,.25)
            self.action=action or self.action;self.active=True
        return True

    def land(self, reason):
        with self.lock:
            self.landing=True;self.fault=self.fault or reason

    def snapshot(self):
        with self.lock:
            t=time.monotonic()
            return dict(self.values, connected=self.connected, error=self.error,
                        ages={str(k):t-v for k,v in self.received.items()},
                        fault=self.fault, landing=self.landing, closed_for_flight=self.closed_for_flight,
                        sticks=self.last_sticks)

    def run(self):
        while not self.stop.is_set():
            sock=None
            try:
                sock=socket.create_connection(self.endpoint,timeout=.5);sock.settimeout(.005)
                parser=Parser();last_tx=last_poll=last_land=0.;landing_started=None
                with self.lock:self.connected=True;self.error='';self.received={};self.values={}
                sock.sendall(packet(7)+packet(3))
                while not self.stop.is_set():
                    t=time.monotonic()
                    with self.lock:
                        if self.active and not self.landing and t>self.deadline:
                            self.landing=True;self.fault='controller command expired'
                        landing=self.landing;active=self.active
                        channels=None if self.command is None else list(self.command)
                        action=self.action;self.action=0
                        armed=self.values.get('armed');status_age=t-self.received.get(101,0.)
                    if landing and active:
                        if landing_started is None:
                            # Clear lateral demand once; then never refresh the ARM channel.
                            neutral=[1500,1500,1500,1500,self.cfg['aux1'],1000,self.cfg['aux3'],self.cfg['aux4_armed']]
                            sock.sendall(packet(200,struct.pack('<8H',*neutral)))
                            landing_started=t
                        if t-last_land>.25:
                            width=self.cfg['command_payload_bytes']
                            sock.sendall(packet(217,(2).to_bytes(width,'little')));last_land=t
                        if (armed is False and status_age<.3) or t-landing_started>self.cfg['landing_observe_sec']:
                            with self.lock:self.closed_for_flight=True;self.active=False
                            # No timed disarm. On missing confirmation the RC-loss path still owns landing.
                            break
                    elif active and channels is not None and t-last_tx>=.022:
                        sock.sendall(packet(200,struct.pack('<8H',*channels)));last_tx=t
                        with self.lock:self.last_sticks=dict(zip(('roll','pitch','throttle','yaw','aux1','aux2','aux3','aux4'),channels))
                        if action:sock.sendall(packet(217,int(action).to_bytes(self.cfg['command_payload_bytes'],'little')))
                    elif action:
                        with self.lock:self.action=action
                    if t-last_poll>=.1:
                        sock.sendall(b''.join(packet(n) for n in (101,108,109,110)));last_poll=t
                    try:
                        data=sock.recv(4096)
                        if not data:raise ConnectionError('socket closed')
                    except socket.timeout:data=b''
                    for cmd,payload in parser.feed(data):
                        decoded=decode(cmd,payload,self.cfg['firmware_profile'])
                        if decoded:
                            with self.lock:self.values.update(decoded);self.received[cmd]=time.monotonic()
                    self.stop.wait(.003)
            except (OSError,ValueError) as exc:
                with self.lock:
                    self.error=str(exc)
                    if self.active:self.fault='link lost';self.closed_for_flight=True
            finally:
                if sock:
                    try:sock.close()
                    except OSError:pass
                with self.lock:self.connected=False
            with self.lock:closed=self.closed_for_flight
            if closed:return  # a recovered socket must never re-arm after a flight fault
            self.stop.wait(1.)

    def close(self):
        self.stop.set();self.thread.join(timeout=1.)

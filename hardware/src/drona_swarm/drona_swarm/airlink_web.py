"""Team dashboard plus Airlink browser-camera ingress on the same port 8080."""
import csv
import array
import io
import json
import os
import subprocess
import sys
import threading
import time
import zipfile
from pathlib import Path
from http.server import ThreadingHTTPServer
from urllib.parse import urlparse
import cv2
import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.time import Time
from sensor_msgs.msg import Image, CompressedImage
from std_msgs.msg import String
from std_srvs.srv import Trigger
from drona_interfaces.msg import SwarmReference
from .common import now
from .camera_gate import FrameGate
from .dashboard_server import DashboardNode, make_handler, find_web_root


class AirlinkWeb(DashboardNode):
    def __init__(self):
        super().__init__()
        cv2.setNumThreads(1)
        self.declare_parameter('capture_width',1280);self.declare_parameter('capture_height',720)
        self.declare_parameter('capture_fps',25.0)
        self.capture_fps=float(self.get_parameter('capture_fps').value)
        self.size=(int(self.get_parameter('capture_width').value),int(self.get_parameter('capture_height').value))
        self.gate=FrameGate(float(os.environ.get('AIRLINK_FRAME_MAX_AGE','0.25')));self.frame_lock=threading.Lock();self.pending=None
        self.camera_status={'received':0,'rejected':0,'published':0,'last_frame_at':None,'reason':'waiting for browser camera'}
        self.bridge_status={}
        self.vision_status={};self.browser_settings={}
        self.raw_pub=self.create_publisher(Image,'/camera/image_raw',1)
        # The tracker takes the uploaded JPEG as it is ( ~0.1 MB ): a raw 1280x720 picture is 0.9 MB through DDS,
        # and on 30 Nov the tracker processed 11-13 of the 30 frames a second this node received.
        self.jpeg_pub=self.create_publisher(CompressedImage,'/camera/image_raw/compressed',1)
        self.camera_pub=self.create_publisher(String,'/camera/ingress_status',10)
        self.create_subscription(String,'/swarm/pluto_status',self.on_bridge,10)
        self.create_subscription(String,'/vision/localization_status',self.on_vision,10)
        # Live panels on the front page ( /api/live ): mission reference next to the estimate and telemetry.
        self.reference={};self.reference_t=None;self.export_lock=threading.Lock()
        self.create_subscription(SwarmReference,'/swarm/reference',self.on_reference,10,callback_group=self.cb)
        self.declare_parameter('drone_ips',[''])
        self.declare_parameter('drone_marker_ids',[-1])
        self.drone_ips=[str(v) for v in self.get_parameter('drone_ips').value]
        self.drone_tags=[int(v) for v in self.get_parameter('drone_marker_ids').value]
        self.declare_parameter('safety_box',[1.25,1.25])   # half sizes x, y of the rectangular safety limits
        self.safety_box=[float(v) for v in self.get_parameter('safety_box').value]
        self.declare_parameter('min_battery_v',3.7);self.declare_parameter('expected_fc_version','')
        self.min_battery=float(self.get_parameter('min_battery_v').value)
        self.expected_fc=str(self.get_parameter('expected_fc_version').value)
        self.land_client=self.create_client(Trigger,'/hardware/land',callback_group=self.cb)
        self.hover_client=self.create_client(Trigger,'/hardware/hover_test',callback_group=self.cb)
        self.create_timer(.01,self.publish_camera)
        self.directory=Path(os.environ.get('AIRLINK_RUN_DIR','/data/unassigned'))
        self.directory.mkdir(parents=True,exist_ok=True)
        self.frame_file=(self.directory/'camera_frames.csv').open('w',newline='')
        self.frame_log=csv.writer(self.frame_file)
        self.frame_log.writerow(['sequence','capture_stamp','receive_stamp','latency_bound_s','video_index'])
        # camera.avi only on request ( AIRLINK_RECORD_VIDEO=1 ): encoding every frame on the upload thread costs
        # CPU and disk ( up to 250 MB a run ) and adds frame latency; camera_frames.csv keeps the timing record.
        self.record_video=os.environ.get('AIRLINK_RECORD_VIDEO','0')=='1'
        self.video=None;self.video_index=0;self.max_video_bytes=250*1024*1024

    def on_bridge(self,msg):
        try:self.bridge_status=json.loads(msg.data)
        except ValueError:pass

    def on_vision(self,msg):
        try:self.vision_status=json.loads(msg.data)
        except ValueError:pass

    def on_reference(self,msg):
        ref={r.drone_id:[r.position.x,r.position.y,r.position.z] for r in msg.drones}
        with self.lock:self.reference=ref;self.reference_t=time.monotonic()

    def live(self):
        """One compact sample for the front-page charts: estimate, reference, telemetry, link, battery."""
        with self.lock:
            est=dict(self.estimate or {});est_t=self.estimate_t
            ref=dict(self.reference) if self.reference_t and time.monotonic()-self.reference_t<1. else {}
            status={k:v[0] for k,v in self.status.items()}
            coll=dict(self.collision or {})
        bridge=self.bridge_status or {}
        reports=bridge.get('drones') or {}
        fresh=est_t is not None and time.monotonic()-est_t<1.
        n=max(len(reports),self.num_drones_param or 0,len(est))
        drones=[]
        for i in range(n):
            d=f'd{i+1}';e=est.get(d) if fresh else None;r=reports.get(d) or {}
            ages=r.get('ages') or {}
            tel_age=min((float(a) for k,a in ages.items() if k in ('108','109','110')),default=None)
            drones.append({'id':d,'ip':self.drone_ips[i] if i<len(self.drone_ips) else '',
                           'tag':self.drone_tags[i] if i<len(self.drone_tags) else None,
                           'p':e['p'] if e and e.get('valid') else None,'v':e['v'] if e and e.get('valid') else None,
                           'valid':bool(e and e.get('valid')),'ref':ref.get(d),
                           'roll':r.get('roll'),'pitch':r.get('pitch'),'yaw':r.get('yaw'),'alt':r.get('alt'),
                           'battery':r.get('battery'),'soc':r.get('soc'),'current':r.get('current_a'),
                           'connected':bool(r.get('connected')),'armed':r.get('armed'),'version':r.get('version'),
                           'telemetry_age':tel_age,'error':r.get('error') or '','fault':r.get('fault')})
        mission=status.get('mission') or {};safety=status.get('safety') or {}
        return {'t':time.time(),'stage':bridge.get('stage','NO BRIDGE'),'reason':bridge.get('reason',''),
                'flight_enabled':bridge.get('flight_enabled'),'mission':mission.get('mission'),'phase':mission.get('phase'),
                'safety':safety.get('mode'),'safety_reason':safety.get('reason'),'collision':coll.get('status'),
                'run':self.directory.name,'box':self.safety_box,
                'min_battery':self.min_battery,'expected_fc':self.expected_fc,'drones':drones}

    def export_run(self):
        """Report, plots and logs of this run as one zip ( same scripts as on the laptop ). Not while flying."""
        stage=(self.bridge_status or {}).get('stage','IDLE')
        if stage in ('ARMING','TAKEOFF','FLIGHT','HOVER','LANDING'):
            return 409,{'ok':False,'error':f'export is available after touchdown ( drones are {stage} )'}
        if not (self.directory/'samples.csv').exists():
            return 404,{'ok':False,'error':'no samples.csv in this run yet'}
        if not self.export_lock.acquire(blocking=False):
            return 409,{'ok':False,'error':'an export is already running'}
        try:
            scripts=Path(os.environ.get('AIRLINK_SCRIPTS','/opt/airlink/scripts'))
            notes=[]
            for script in ('flight_report.py','plot_run.py'):
                try:
                    out=subprocess.run([sys.executable,str(scripts/script),str(self.directory)],capture_output=True,text=True,
                                       timeout=120,env=dict(os.environ,MPLBACKEND='Agg'))
                    if out.returncode:
                        tail=(out.stderr or out.stdout).strip().splitlines()
                        notes.append(f'{script}: '+(tail[-1] if tail else 'failed'))
                except (OSError,subprocess.TimeoutExpired) as exc:notes.append(f'{script}: {exc}')
            buf=io.BytesIO()
            with zipfile.ZipFile(buf,'w',zipfile.ZIP_DEFLATED) as z:
                for f in sorted(self.directory.rglob('*')):
                    if f.is_file() and f.name not in ('topics.jsonl','camera.avi') and f.suffix!='.avi':
                        z.write(f,f'{self.directory.name}/{f.relative_to(self.directory)}')
                if notes:z.writestr(f'{self.directory.name}/EXPORT_NOTES.txt','\n'.join(notes)+'\n')
            return 200,buf.getvalue()
        finally:self.export_lock.release()

    def upload(self,data,headers):
        if not 4<=len(data)<=2_000_000:raise ValueError('JPEG must be at most 2 MB')
        seq=int(headers.get('X-Frame-Sequence','-1'));media=float(headers.get('X-Media-Time','nan'))
        # Grey is all the tracker uses: a third of the bytes to decode and to pass through ROS ( 0.9 vs 2.8 MB a frame ).
        frame=cv2.imdecode(np.frombuffer(data,dtype=np.uint8),cv2.IMREAD_GRAYSCALE)
        if frame is None or (frame.shape[1],frame.shape[0])!=self.size:
            raise ValueError('frame dimensions must match calibrated camera resolution')
        stamp,delay=self.gate.accept(headers.get('X-Capture-Ticket',''),seq,media)
        received=now(self)
        with self.frame_lock:
            self.pending=(frame,stamp,data)  # overwrite; never queue a camera backlog
            self.camera_status.update(received=self.camera_status['received']+1,last_frame_at=time.monotonic(),
                                      latency_bound_s=delay,sequence=seq,reason='receiving')
            video_path=self.directory/'camera.avi'
            if self.record_video and (not video_path.exists() or video_path.stat().st_size<self.max_video_bytes):
                if self.video is None:self.video=cv2.VideoWriter(str(video_path),cv2.VideoWriter_fourcc(*'MJPG'),20.,self.size)
                if self.video.isOpened():self.video.write(cv2.cvtColor(frame,cv2.COLOR_GRAY2BGR));self.video_index+=1
            self.frame_log.writerow([seq,stamp,received,delay,self.video_index-1]);self.frame_file.flush()
        out={'ok':True,'latency_bound_s':delay}
        # A fresh ticket with the reply saves the browser one round trip before its next frame. It is issued now,
        # before that frame is captured, so it still bounds the frame's age like a separately fetched ticket.
        try:out['ticket']=self.gate.issue(now(self))
        except ValueError:pass
        return out

    def publish_camera(self):
        with self.frame_lock:pending=self.pending;self.pending=None;status=dict(self.camera_status)
        if pending:
            frame,stamp,data=pending
            if 0<=now(self)-stamp<=self.gate.max_age:   # same budget as the capture gate
                jpeg=CompressedImage();jpeg.header.stamp=Time(seconds=stamp).to_msg();jpeg.header.frame_id='overhead_camera'
                jpeg.format='jpeg';jpeg.data=array.array('B',data)
                self.jpeg_pub.publish(jpeg)
                if self.raw_pub.get_subscription_count()>0:   # only a viewer or recorder asks for raw pictures
                    msg=Image();msg.header=jpeg.header
                    msg.height,msg.width=frame.shape[:2];msg.encoding='mono8';msg.step=msg.width
                    msg.data=array.array('B',frame.tobytes())
                    self.raw_pub.publish(msg)
                with self.frame_lock:self.camera_status['published']+=1;status['published']=self.camera_status['published']
        last=status.pop('last_frame_at')
        status['age_s']=None if last is None else time.monotonic()-last
        self.camera_pub.publish(String(data=json.dumps(status)))

    def close_files(self):
        with self.frame_lock:
            if self.video:self.video.release()
            self.frame_file.close()


def _finite(x):
    """NaN / inf to None so the page always gets valid JSON."""
    if isinstance(x,float):return x if x==x and abs(x)!=float('inf') else None
    if isinstance(x,dict):return {k:_finite(v) for k,v in x.items()}
    if isinstance(x,(list,tuple)):return [_finite(v) for v in x]
    return x


def handler(node,root):
    base=make_handler(node,root)
    class Handler(base):
        def do_GET(self):
            path=urlparse(self.path).path
            if path=='/':return self._send(200,(root/'airlink.html').read_bytes(),'text/html; charset=utf-8')
            if path=='/dashboard':self.path='/index.html';return super().do_GET()
            if path=='/api/camera/ticket':
                try:return self._send(200,json.dumps(node.gate.issue(now(node))))
                except ValueError as exc:return self._send(429,json.dumps({'error':str(exc)}))
            if path=='/api/camera/config':
                return self._send(200,json.dumps({'width':node.size[0],'height':node.size[1],
                                                 'fps':node.capture_fps}))
            if path=='/api/camera/status':
                with node.frame_lock:status=dict(node.camera_status)
                last=status.pop('last_frame_at')
                status['age_s']=None if last is None else time.monotonic()-last
                return self._send(200,json.dumps({'camera':status,'localization':node.vision_status,
                                                 'settings':node.browser_settings}))
            if path=='/api/hardware':return self._send(200,json.dumps(node.bridge_status))
            if path=='/api/live':return self._send(200,json.dumps(_finite(node.live()),allow_nan=False,default=str))
            if path=='/api/run/export':
                code,body=node.export_run()
                if code!=200:return self._send(code,json.dumps(body))
                self.send_response(200);self.send_header('Content-Type','application/zip')
                self.send_header('Content-Disposition',f'attachment; filename="{node.directory.name}.zip"')
                self.send_header('Content-Length',str(len(body)));self.end_headers();self.wfile.write(body);return
            if path=='/healthz':return self._send(200,json.dumps({'ok':True,'camera':node.camera_status}))
            return super().do_GET()

        def do_POST(self):
            path=urlparse(self.path).path
            try:
                length=int(self.headers.get('Content-Length','0'))
                if not 0<=length<=2_000_000:
                    self.close_connection=True;return self._send(413,'request too large','text/plain')
            except ValueError:return self._send(400,'invalid length','text/plain')
            self.connection.settimeout(2.)
            if path=='/api/camera/settings':
                try:
                    settings=json.loads(self.rfile.read(length))
                    if not isinstance(settings,dict):raise ValueError('settings must be an object')
                    node.browser_settings=settings
                    (node.directory/'browser_camera.json').write_text(json.dumps(settings,indent=2,allow_nan=False))
                    return self._send(200,json.dumps({'ok':True}))
                except (ValueError,TypeError):return self._send(400,json.dumps({'ok':False,'error':'invalid camera settings'}))
            if path=='/api/camera/start':
                self.rfile.read(length)
                if node.bridge_status.get('stage','IDLE')!='IDLE':
                    return self._send(409,json.dumps({'ok':False,'error':'camera sessions can restart only before flight'}))
                node.gate=FrameGate(float(os.environ.get('AIRLINK_FRAME_MAX_AGE','0.25')))
                return self._send(200,json.dumps({'ok':True}))
            if path=='/api/camera/frame':
                try:return self._send(200,json.dumps(node.upload(self.rfile.read(length),self.headers)))
                except (ValueError,cv2.error) as exc:
                    with node.frame_lock:
                        node.camera_status['rejected']+=1;node.camera_status['reason']=str(exc)
                    return self._send(422,json.dumps({'ok':False,'error':str(exc)}))
            if path=='/api/hardware/hover':
                self.rfile.read(length)
                if not node.hover_client.service_is_ready():return self._send(503,json.dumps({'ok':False,'message':'hover test service unavailable (bridge not running)'}))
                future=node.hover_client.call_async(Trigger.Request());done=threading.Event();future.add_done_callback(lambda _:done.set())
                if not done.wait(2.):return self._send(504,json.dumps({'ok':False,'message':'hover test response timed out'}))
                response=future.result();return self._send(200,json.dumps({'ok':response.success,'message':response.message}))
            if path=='/api/hardware/land':
                self.rfile.read(length)
                if not node.land_client.service_is_ready():return self._send(503,'landing service unavailable','text/plain')
                future=node.land_client.call_async(Trigger.Request());done=threading.Event();future.add_done_callback(lambda _:done.set())
                if not done.wait(2.):return self._send(504,'landing response timed out','text/plain')
                response=future.result();return self._send(200,json.dumps({'ok':response.success,'message':response.message}))
            return super().do_POST()
    return Handler


def main():
    rclpy.init();node=AirlinkWeb();executor=SingleThreadedExecutor();executor.add_node(node)
    thread=threading.Thread(target=executor.spin,daemon=True);thread.start()
    server=ThreadingHTTPServer((node.host,node.port),handler(node,find_web_root(node)));server.daemon_threads=True
    try:server.serve_forever(poll_interval=.2)
    except KeyboardInterrupt:pass
    finally:
        server.server_close();executor.shutdown();node.close_files();node.destroy_node();rclpy.try_shutdown()

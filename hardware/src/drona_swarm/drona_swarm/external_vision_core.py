"""ROS-independent OpenCV RGB-D frontend and user-supplied localization backend."""
from dataclasses import dataclass
from collections import deque
from .camera_diagnostics import diagnose_camera_streams
import cv2
import numpy as np
from vision_localization.calibration import CameraCalibrator
from vision_localization.pipeline import LocalizationPipeline

HSV_BANDS=(
    ((0,110,65),(12,255,255)),((172,110,65),(179,255,255)),
    ((37,90,65),(88,255,255)),((91,100,60),(134,255,255)),
    ((136,70,65),(176,255,255)))


@dataclass
class PixelMarker:
    drone_id: str
    uv: tuple
    bbox: tuple
    confidence: float


@dataclass
class DepthMarker:
    pixel: PixelMarker
    depth_m: float
    depth_mad: float
    valid_fraction: float
    camera_position: np.ndarray
    map_position: np.ndarray
    confidence: float
    valid: bool
    reason: str


class MarkerDetector:
    """Four unique colour caps; ambiguous same-colour candidates fail closed.

    IDs are visual identities, never bounding-box order or nearest truth.
    Hue intervals are disjoint so touching colours remain separate objects.
    """
    bands = {'d1':[((0,110,65),(10,255,255)),((177,110,65),(179,255,255))],
             'd2':[((37,90,65),(88,255,255))],
             'd3':[((91,100,60),(134,255,255))],
             'd4':[((136,70,65),(176,255,255))]}

    def __init__(self,min_area=8.,max_area=5000.,min_saturation=30):
        self.min_area=float(min_area);self.max_area=float(max_area)
        self.min_saturation=int(min_saturation)
        if not 1<=self.min_saturation<=255:raise ValueError('HSV saturation must be 1..255')

    def detect(self,bgr):
        if bgr.dtype!=np.uint8 or bgr.ndim!=3 or bgr.shape[2]!=3:
            raise ValueError('RGB input must be an 8-bit BGR image')
        hsv=cv2.cvtColor(bgr,cv2.COLOR_BGR2HSV);found=[];reasons=[]
        for drone_id,bands in self.bands.items():
            mask=np.zeros(bgr.shape[:2],np.uint8)
            for lo,hi in bands:
                low=(lo[0],self.min_saturation,lo[2])
                mask|=cv2.inRange(hsv,np.array(low,np.uint8),np.array(hi,np.uint8))
            mask=cv2.morphologyEx(mask,cv2.MORPH_OPEN,np.ones((3,3),np.uint8))
            contours,_=cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
            candidates=[]
            for c in contours:
                a=cv2.contourArea(c);perimeter=cv2.arcLength(c,True)
                if not self.min_area<=a<=self.max_area or perimeter<=0:continue
                x,y,w,h=cv2.boundingRect(c)
                circularity=4*np.pi*a/perimeter**2
                if circularity<.35 or max(w,h)/max(1,min(w,h))>2.8:continue
                m=cv2.moments(c)
                candidates.append(PixelMarker(drone_id,(m['m10']/m['m00'],m['m01']/m['m00']),
                    (x,y,w,h),float(np.clip(circularity,.0,1.))))
            if len(candidates)==1:found.append(candidates[0])
            elif len(candidates)>1:reasons.append(drone_id+': ambiguous marker')
            else:reasons.append(drone_id+': marker missing')
        return found,reasons


def rotation_from_quaternion(x,y,z,w):
    q=np.asarray([x,y,z,w],float)
    if not np.all(np.isfinite(q)) or np.linalg.norm(q)<1e-6:
        raise ValueError('invalid attitude/TF quaternion')
    x,y,z,w=q/np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                     [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                     [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])


def validate_pair(rgb_ts,depth_ts,now_ts,slop=.015,max_age=.15):
    if not np.all(np.isfinite([rgb_ts,depth_ts,now_ts])):return 'invalid timestamp'
    if abs(rgb_ts-depth_ts)>slop+1e-9:return 'RGB/depth sync mismatch'
    if min(now_ts-rgb_ts,now_ts-depth_ts)<-1e-6:return 'future capture'
    if max(now_ts-rgb_ts,now_ts-depth_ts)>max_age:return 'stale capture'
    return ''




class DepthProjector:
    """Registered axial depth -> camera optical point -> supplied map TF.

    marker_offset is the cap centre-to-body displacement in map axes,
    rotated by that drone's independently measured IMU attitude.
    """
    def __init__(self,K,dist,width,height):
        self.K=np.asarray(K,float).reshape(3,3);self.dist=np.asarray(dist,float).reshape(-1)
        self.width=int(width);self.height=int(height)
        if (not np.isfinite(self.K).all() or min(self.K[0,0],self.K[1,1])<=0 or
            self.dist.size not in (4,5,8,12,14) or not np.isfinite(self.dist).all() or
            min(self.width,self.height)<=0):
            raise ValueError('invalid live CameraInfo intrinsics')

    def localize(self,pixel,depth,R,T,marker_offset):
        zero=np.zeros(3)
        def bad(reason,fraction=0.,mad=0.,z=0.):
            return DepthMarker(pixel,z,mad,fraction,zero.copy(),zero.copy(),0.,False,reason)
        if depth.shape!=(self.height,self.width):return bad('depth/CameraInfo dimension mismatch')
        if depth.dtype==np.uint16:depth=depth.astype(np.float32)*.001
        elif not np.issubdtype(depth.dtype,np.floating):return bad('unsupported depth encoding')
        u,v=pixel.uv;x,y,w,h=pixel.bbox
        if not (0<=u<self.width and 0<=v<self.height):return bad('pixel outside image')
        radius=max(2,min(5,int(min(w,h)*.23)))
        uc,vc=int(round(u)),int(round(v))
        x0,x1=max(0,uc-radius),min(self.width,uc+radius+1)
        y0,y1=max(0,vc-radius),min(self.height,vc+radius+1)
        yy,xx=np.mgrid[y0:y1,x0:x1]
        disk=((xx-u)**2+(yy-v)**2<=radius**2)&(xx>=x)&(xx<x+w)&(yy>=y)&(yy<y+h)
        patch=depth[y0:y1,x0:x1];good=disk&np.isfinite(patch)&(patch>.08)&(patch<20.)
        fraction=float(np.count_nonzero(good)/max(1,np.count_nonzero(disk)))
        values=patch[good]
        if len(values)<5 or fraction<.6:return bad('insufficient valid depth',fraction)
        z=float(np.median(values));mad=float(np.median(np.abs(values-z)))
        spread=float(np.percentile(values,90)-np.percentile(values,10))
        if mad>.05 or spread>.12:return bad('mixed surfaces / noisy depth',fraction,mad,z)
        R=np.asarray(R,float).reshape(3,3);T=np.asarray(T,float).reshape(3)
        if not np.isfinite(R).all() or not np.isfinite(T).all() or not np.allclose(R.T@R,np.eye(3),atol=1e-5) or np.linalg.det(R)<.999:
            return bad('invalid camera-to-map TF',fraction,mad,z)
        uv=cv2.undistortPoints(np.array([[[u,v]]],np.float64),self.K,self.dist).reshape(2)
        camera=np.array([uv[0]*z,uv[1]*z,z])
        mapped=R@camera+T-np.asarray(marker_offset,float)
        if not np.isfinite(camera).all() or not np.isfinite(mapped).all():
            return bad('nonfinite deprojection / marker offset',fraction,mad,z)
        score=float(pixel.confidence*fraction*np.exp(-mad/.02))
        return DepthMarker(pixel,z,mad,fraction,camera,mapped,score,True,'')


class CaptureHealth:
    """Capture-time flight readiness with separate wall-clock performance metrics."""
    def __init__(self,min_hz=10.,warmup_s=.5):
        self.min_hz=float(min_hz);self.warmup_s=float(warmup_s)
        if not 8.<=self.min_hz<=30. or self.warmup_s<.5:
            raise ValueError('Capture readiness requires at least 8 Hz and 0.5 s warm-up')
        self.samples=deque(maxlen=90);self.complete_since=None
        self.last_complete=None;self.last_count=0

    def record(self,capture,wall,count,now=None):
        now=float(capture) if now is None else float(now)
        if not np.all(np.isfinite([capture,wall,now])) or not 0<=now-capture<=.15:
            self.complete_since=None;self.last_count=0;return
        if self.samples and capture<=self.samples[-1][0]:return
        self.samples.append((float(capture),float(wall)))
        self.last_count=int(count)
        if count!=4:self.complete_since=None;return
        # Check the oldest trusted observation at the instant the new frame
        # arrives, including latency. A lower rate must never hide stale data.
        if self.last_complete is None or now-self.last_complete>.15+1e-9:
            self.complete_since=capture
        if self.complete_since is None:self.complete_since=capture
        self.last_complete=capture

    @property
    def sim_hz(self):return self._rate(0)
    @property
    def wall_hz(self):return self._rate(1)
    def _rate(self,index):
        if len(self.samples)<2:return 0.
        span=self.samples[-1][index]-self.samples[0][index]
        return (len(self.samples)-1)/span if span>0 else 0.

    def ready(self,now):
        if self.complete_since is None or self.last_complete is None:return False
        span=self.last_complete-self.complete_since
        complete_samples=sum(t>=self.complete_since-1e-9 for t,_ in self.samples)
        consecutive_hz=(complete_samples-1)/span if span>0 else 0.
        return bool(self.last_count==4 and span>=self.warmup_s-1e-6 and
            0<=now-self.last_complete<=.15 and consecutive_hz>=self.min_hz-1e-6)


class MarkerTrackingEngine:
    """Use measured map points and visual IDs with the supplied EKF backend."""
    def __init__(self,cfg,min_capture_hz=10.):
        self.cfg=cfg;self.min_capture_hz=float(min_capture_hz);self.reset()

    def reset(self):
        self.pipe=LocalizationPipeline(self.cfg);self.health=CaptureHealth(min_hz=self.min_capture_hz)
        self.locked=False;self.ever_ready=False;self.phase='WAITING_ID_LOCK'
        self.reason='waiting for all four measured launch-pad markers'
        self.rejected_frames=0;self.quality={};self.last_capture=None;self.preflight_relocks=0

    def ingest(self,measurements,capture,now,wall):
        reason=validate_pair(capture,capture,now)
        if reason or (self.last_capture is not None and capture<=self.last_capture):
            self.rejected_frames+=1;self.reason=reason or 'duplicate / out-of-order capture'
            return self.poll(now)
        self.last_capture=capture
        valid={m.pixel.drone_id:m for m in measurements if m.valid and
            m.pixel.drone_id in ('d1','d2','d3','d4') and
            np.isfinite(m.map_position).all() and np.isfinite(m.confidence) and 0<m.confidence<=1}
        # More than one observation with a visual ID cannot pick a winner.
        for key in list(valid):
            if sum(m.pixel.drone_id==key for m in measurements)>1:del valid[key]
        self.quality.update({k:v.confidence for k,v in valid.items()})
        keys=sorted(valid)
        points=np.array([valid[k].map_position for k in keys],float).reshape(-1,3)
        hints=[int(k[1:])-1 for k in keys]
        # Once any valid state has been exposed to flight control, LOST stays
        # sticky. Before that point, safely reacquire ONLY labelled floor pads.
        if self.locked and not self.ever_ready and any(s.status=='LOST' for s in self.pipe.poll(capture).values()):
            on_pads=(keys==['d1','d2','d3','d4'] and
                np.all(np.linalg.norm(points-self.cfg.start_positions,axis=1)<=self.cfg.gating.lock_max_distance_m))
            if not on_pads:
                self.health.record(capture,wall,0,now=now)
                self.reason='preflight LOST: waiting for all labelled drones at their floor pads'
                return self.poll(now)
            self.pipe=LocalizationPipeline(self.cfg);self.health=CaptureHealth(min_hz=self.min_capture_hz)
            self.locked=False;self.preflight_relocks+=1
        if not self.locked:
            if keys!=['d1','d2','d3','d4']:
                self.health.record(capture,wall,0,now=now);return {}
            if np.any(np.linalg.norm(points-self.cfg.start_positions,axis=1)>self.cfg.gating.lock_max_distance_m):
                self.health.record(capture,wall,0,now=now)
                self.reason='visual IDs must match their configured floor launch pads';return {}
            self.pipe.lock_ids(points,capture);self.locked=True
            self.health.record(capture,wall,4,now=now)
        else:
            self.pipe.process_frame(points,capture,now,marker_ids=hints)
            self.health.record(capture,wall,int(np.count_nonzero(self.pipe.tracker.last_matched)),now=now)
        states=self.poll(now)
        if self.health.ready(now) and all(self.pipe.tracker.last_matched) and all(s.status=='OK' for s in states.values()):
            self.ever_ready=True
        self.reason='' if self.ever_ready else f'warming up: need 0.5 s of four fresh tracks at >={self.min_capture_hz:g} capture Hz'
        return self.poll(now)

    def poll(self,now):
        if not self.locked:return {}
        states=self.pipe.poll(now)
        self.phase=('LOST' if any(s.status=='LOST' for s in states.values()) else
            'WAITING_STABLE_VISION' if not self.ever_ready else
            'DEGRADED' if any(s.status=='DEGRADED' for s in states.values()) else 'TRACKING')
        return states

    def controller_states(self,now):
        states=self.poll(now);out={}
        for i in range(self.cfg.num_drones):
            s=states.get(i);key=f'd{i+1}'
            valid=bool(self.ever_ready and s is not None and s.status!='LOST' and
                       s.time_since_update<=.20 and not s.low_confidence)
            confidence=self.quality.get(key,0.)*max(0.,1-s.time_since_update/.5) if valid else 0.
            out[key]={'p':tuple(s.position) if s else (0.,0.,0.),'v':tuple(s.velocity) if s else (0.,0.,0.),
                      'valid':valid,'confidence':confidence}
        return out


def render_overlays(bgr,depth,measurements,tracked,phase,projected=None,safety_text=''):
    """Draw measurement values and state validity; no invented coordinates."""
    rgb=bgr.copy();h,w=rgb.shape[:2]
    metres=depth.astype(np.float32)*(.001 if depth.dtype==np.uint16 else 1.)
    good=np.isfinite(metres)&(metres>0)
    gray=np.uint8(np.clip((6.-np.nan_to_num(metres,nan=6.,posinf=6.,neginf=6.))/6.,0,1)*255)
    zimage=cv2.applyColorMap(gray,cv2.COLORMAP_TURBO);zimage[~good]=0
    labels=[];by_id={m.pixel.drone_id:m for m in measurements}
    panel_w=min(235,w//2-10);panel_h=min(143,h//2-24)
    font=.39 if w>=500 else .28
    for i,drone_id in enumerate(('d1','d2','d3','d4')):
        m=by_id.get(drone_id);state=tracked.get(drone_id)
        valid=bool(state and state.get('valid',False))
        title=('TRACKED '+state.get('status','') if valid else
            'STALE / no flight' if 'STALE' in phase else
            'MEASURED / no flight' if m and m.valid else 'NO VALID MEASUREMENT')
        lines=[f'{drone_id.upper()} {title}']
        if m:
            lines.append(f'u: {m.pixel.uv[0]:.1f}  v: {m.pixel.uv[1]:.1f}')
            if m.depth_m>0:lines.append(f'Depth: {m.depth_m:.3f} m')
            if m.valid:
                p=state['p'] if valid else m.map_position
                lines.extend([f'X: {p[0]:+.3f} m',f'Y: {p[1]:+.3f} m',f'Z: {p[2]:+.3f} m'])
                score=state.get('confidence',m.confidence) if valid else m.confidence
                lines.append(f'Confidence: {100*score:.0f}%')
            else:lines.append(m.reason[:35])
        else:lines.append('marker missing / occluded')
        labels.extend(lines)
        color=(70,230,90) if valid else ((0,210,255) if m and m.valid else (70,70,255))
        px=6 if i%2==0 else w-panel_w-6
        py=29 if i<2 else h-panel_h-6
        for out in (rgb,zimage):
            roi=out[py:py+panel_h,px:px+panel_w]
            roi[:]=(roi.astype(float)*.15).astype(np.uint8)
            cv2.rectangle(out,(px,py),(px+panel_w,py+panel_h),color,1)
            for j,line in enumerate(lines):
                cv2.putText(out,line,(px+5,py+16+j*17),cv2.FONT_HERSHEY_SIMPLEX,font,color,1,cv2.LINE_AA)
            if m:
                x,y,bw,bh=m.pixel.bbox;u,v=map(lambda q:int(round(q)),m.pixel.uv)
                cv2.rectangle(out,(x,y),(x+bw,y+bh),color,1)
                cv2.circle(out,(u,v),3,color,1)
                cv2.line(out,(px+panel_w//2,py+panel_h//2),(u,v),color,1)
            if projected and drone_id in projected:
                pu,pv=np.rint(projected[drone_id]).astype(int)
                cv2.drawMarker(out,(int(pu),int(pv)),(255,255,255),cv2.MARKER_CROSS,9,1)
    for out in (rgb,zimage):
        cv2.putText(out,phase[:70],(8,20),cv2.FONT_HERSHEY_SIMPLEX,.45,(255,255,255),1,cv2.LINE_AA)
        if safety_text:
            cv2.rectangle(out,(0,h-22),(w,h),(15,15,15),-1)
            cv2.putText(out,safety_text[:100],(8,h-7),cv2.FONT_HERSHEY_SIMPLEX,.40,(0,220,255),1,cv2.LINE_AA)
    return rgb,zimage,labels


@dataclass
class RGBDDetections:
    pixels_uv: np.ndarray
    depths_z: np.ndarray
    points_arena: np.ndarray


class OpenCVRGBDFrontend:
    """Anonymous cap detections. ID comes from launch-pad lock and association.

    Depth must be registered to color. Float depth is metres; uint16 depth
    is millimetres. Marker-to-body correction assumes a level aircraft.
    """
    def __init__(self,calibrator,width,height,marker_height=.1405,min_area=8.,max_detections=32):
        self.calibrator=calibrator
        self.width=int(width);self.height=int(height)
        self.marker_height=float(marker_height)
        self.min_area=float(min_area);self.max_detections=int(max_detections)

    def extract(self,bgr,depth):
        if bgr.shape!=(self.height,self.width,3) or depth.shape!=(self.height,self.width):
            raise ValueError('RGB/depth dimensions must match the live CameraInfo calibration')
        if bgr.dtype!=np.uint8:
            raise ValueError('BGR color image must be uint8')
        if depth.dtype==np.uint16:
            metres=depth.astype(np.float32)*.001
        elif np.issubdtype(depth.dtype,np.floating):
            metres=depth
        else:
            raise ValueError('Depth must be float metres or uint16 millimetres')
        hsv=cv2.cvtColor(bgr,cv2.COLOR_BGR2HSV)
        mask=np.zeros((self.height,self.width),np.uint8)
        for low,high in HSV_BANDS:
            mask=cv2.bitwise_or(mask,cv2.inRange(hsv,np.array(low,np.uint8),np.array(high,np.uint8)))
        mask=cv2.morphologyEx(mask,cv2.MORPH_OPEN,np.ones((3,3),np.uint8))
        contours,_=cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
        uv=[];depths=[]
        for c in sorted(contours,key=cv2.contourArea,reverse=True)[:self.max_detections]:
            area=cv2.contourArea(c)
            if area<self.min_area or area>2000:continue
            moments=cv2.moments(c)
            if moments['m00']<=0:continue
            u=int(round(moments['m10']/moments['m00']))
            v=int(round(moments['m01']/moments['m00']))
            if not (0<=u<self.width and 0<=v<self.height):continue
            y0,y1=max(0,v-2),min(self.height,v+3)
            x0,x1=max(0,u-2),min(self.width,u+3)
            patch=metres[y0:y1,x0:x1]
            good=(mask[y0:y1,x0:x1]>0)&np.isfinite(patch)&(patch>.08)&(patch<20.)
            if not np.any(good):continue
            uv.append((u,v));depths.append(float(np.median(patch[good])))
        pixels=np.asarray(uv,dtype=np.float64).reshape(-1,2)
        depths=np.asarray(depths,dtype=np.float64)
        cam=self.calibrator.deproject_pixels_with_depth(pixels,depths)
        points=self.calibrator.cam_to_arena(cam)
        if len(points):points[:,2]-=self.marker_height
        return RGBDDetections(pixels,depths,points)


class ExternalVisionEngine:
    """Capture-driven fusion plus independent publication-time watchdog."""
    def __init__(self,cfg,marker_height=.1405,min_area=8.):
        self.cfg=cfg;self.marker_height=float(marker_height);self.min_area=float(min_area)
        self.pipe=LocalizationPipeline(cfg)
        self.frontend=None;self.locked=False
        self.phase='WAITING_CAMERA_INFO';self.rejected_frames=0
        self.last_detections=None;self.last_reason='camera calibration not received'

    def configure_camera(self,K,dist,width,height):
        k=np.asarray(K,dtype=np.float64).reshape(3,3)
        d=np.asarray(dist,dtype=np.float64).reshape(-1)
        if (not np.all(np.isfinite(k)) or k[0,0]<=0 or k[1,1]<=0
            or not np.all(np.isfinite(d)) or d.size not in (4,5,8,12,14)
            or int(width)<=0 or int(height)<=0):
            raise ValueError('Invalid live CameraInfo calibration')
        cal=CameraCalibrator(k.copy(),d.copy(),self.cfg.camera.R,self.cfg.camera.T)
        self.frontend=OpenCVRGBDFrontend(cal,width,height,self.marker_height,self.min_area)
        if not self.locked:self.phase='WAITING_ID_LOCK'
        self.last_reason=''

    def ingest(self,bgr,depth,capture_ts,now_ts):
        stale,_=self.pipe.gates.check_staleness(capture_ts,now_ts)
        last=self.pipe.tracker.last_capture_ts
        if stale or (self.locked and last is not None and capture_ts<=last):
            self.rejected_frames+=1;self.last_reason='stale, future, duplicate or out-of-order capture'
            return self.poll(now_ts)
        if self.frontend is None:return {}
        self.last_detections=self.frontend.extract(bgr,depth)
        points=self.last_detections.points_arena
        if not self.locked:
            try:self.pipe.lock_ids(points,capture_ts)
            except ValueError as exc:
                self.last_reason=str(exc);return {}
            self.locked=True
        else:
            self.pipe.process_frame(points,capture_ts,now_ts)
        self.last_reason=''
        return self.poll(now_ts)

    def poll(self,now_ts):
        if not self.locked:return {}
        states=self.pipe.poll(now_ts)
        self.phase='LOST' if any(s.status=='LOST' for s in states.values()) else 'TRACKING'
        return states

    def controller_states(self,now_ts,max_prediction_age=.20):
        states=self.poll(now_ts)
        data={}
        for i in range(self.cfg.num_drones):
            s=states.get(i)
            valid=(s is not None and s.status!='LOST' and
                   s.time_since_update<=max_prediction_age and not s.low_confidence)
            data[f'd{i+1}']={'p':tuple(s.position) if s else (0.,0.,0.),
                            'v':tuple(s.velocity) if s else (0.,0.,0.),
                            'valid':bool(valid),
                            'confidence':(1. if s.status=='OK' else .5) if valid else 0.}
        return data

    def reset(self):
        self.pipe=LocalizationPipeline(self.cfg)
        self.locked=False;self.last_detections=None
        self.phase='WAITING_ID_LOCK' if self.frontend else 'WAITING_CAMERA_INFO'
        self.last_reason='reset: waiting for fresh launch-pad detections'

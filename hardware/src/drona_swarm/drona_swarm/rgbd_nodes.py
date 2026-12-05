"""Independent image detector, depth/TF localizer, tracker and camera overlays.

All measurement stamps are sensor capture times. No node in this module reads
Gazebo truth or odometry. ROS adapters stay thin; image/geometry/filter logic
is exercised independently in external_vision_core.
"""
from collections import Counter,deque
from pathlib import Path
import json
import time
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import QoSProfile,ReliabilityPolicy,HistoryPolicy
from tf2_ros import Buffer,TransformListener,TransformException
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge,CvBridgeError
from message_filters import Subscriber,ApproximateTimeSynchronizer
from sensor_msgs.msg import Image,CameraInfo,Imu
from std_msgs.msg import String
from std_srvs.srv import Trigger,SetBool
from drona_interfaces.msg import (PixelMarker as PixelMsg,PixelDetections,
    DepthMarker as DepthMsg,DepthDetections,SwarmState,SafetyStatus)
from vision_localization.config import load_config
from .external_vision_core import (PixelMarker,DepthMarker,MarkerDetector,
    DepthProjector,MarkerTrackingEngine,rotation_from_quaternion,validate_pair,render_overlays)
from .common import now,timestamp,point,xyz,new_state,state_dict
from .core import IDS
from .onboard_landing import validated_attitude

QOS=QoSProfile(history=HistoryPolicy.KEEP_LAST,depth=2,reliability=ReliabilityPolicy.BEST_EFFORT)


def unpack_pixel(p):return PixelMarker(p.drone_id,(p.u,p.v),(p.x,p.y,p.width,p.height),p.confidence)
def pack_pixel(p):
    out=PixelMsg();out.drone_id=p.drone_id;out.u=float(p.uv[0]);out.v=float(p.uv[1])
    out.x,out.y,out.width,out.height=map(int,p.bbox);out.confidence=float(p.confidence)
    return out
def unpack_depth(m):
    return DepthMarker(unpack_pixel(m.pixel),m.depth_m,m.depth_mad,m.valid_fraction,
        np.array(xyz(m.camera_position)),np.array(xyz(m.map_position)),m.confidence,m.valid,m.reason)
def pack_depth(m):
    out=DepthMsg();out.pixel=pack_pixel(m.pixel);out.depth_m=float(m.depth_m)
    out.depth_mad=float(m.depth_mad);out.valid_fraction=float(m.valid_fraction)
    out.camera_position=point(m.camera_position);out.map_position=point(m.map_position)
    out.confidence=float(m.confidence);out.valid=m.valid;out.reason=m.reason
    return out
def transform_parts(tf):
    q=tf.transform.rotation;t=tf.transform.translation
    return rotation_from_quaternion(q.x,q.y,q.z,q.w),np.array([t.x,t.y,t.z])


class DiagnosticsNode(Node):
    def __init__(self,name,topic):
        super().__init__(name);self.counts=Counter();self.reason='waiting for input'
        self.last_clock=None
        self.diag_pub=self.create_publisher(String,topic,2)
        self.create_timer(1.,self.publish_diagnostics)
        cv2.setNumThreads(1)
    def publish_diagnostics(self):
        t=now(self)
        if self.last_clock is not None and t<self.last_clock-1e-6 and hasattr(self,'last_capture'):
            self.last_capture=None
            for history in getattr(self,'imu',{}).values():history.clear()
            if hasattr(self,'pending_pairs'):self.pending_pairs.clear()
        self.last_clock=t
        self.diag_pub.publish(String(data=json.dumps({'node':self.get_name(),
            'reason':self.reason,'counters':dict(self.counts)},allow_nan=False)))


class DroneDetectionNode(DiagnosticsNode):
    def __init__(self):
        super().__init__('drone_detection_node','/vision/detector_status')
        self.declare_parameter('pixel_min_area',8.)
        self.declare_parameter('marker_min_saturation',30)
        self.detector=MarkerDetector(self.get_parameter('pixel_min_area').value,
            min_saturation=self.get_parameter('marker_min_saturation').value)
        self.bridge=CvBridge();self.pub=self.create_publisher(PixelDetections,'/vision/pixel_detections',QOS)
        self.create_subscription(Image,'/arena/rgbd/image',self.on_rgb,QOS)
    def on_rgb(self,msg):
        self.counts['rgb_received']+=1
        try:
            image=self.bridge.imgmsg_to_cv2(msg,'bgr8');markers,reasons=self.detector.detect(image)
            out=PixelDetections();out.header=msg.header;out.image_width=msg.width;out.image_height=msg.height
            out.detections=[pack_pixel(p) for p in markers];out.diagnostics=reasons
            self.pub.publish(out);self.counts['pixel_frames']+=1
            for p in markers:self.counts[p.drone_id+'_seen']+=1
            self.reason='; '.join(reasons)
        except (ValueError,CvBridgeError,cv2.error) as exc:
            self.counts['decode_errors']+=1;self.reason=str(exc)


class DepthLocalizationNode(DiagnosticsNode):
    def __init__(self):
        super().__init__('depth_localization_node','/vision/depth_status')
        for k,v in [('map_frame','map'),('marker_height',.1405),('sync_slop',.015),('max_age',.15),('imu_slop',.06)]:
            self.declare_parameter(k,v)
        self.map_frame=self.get_parameter('map_frame').value
        self.slop=self.get_parameter('sync_slop').value;self.max_age=self.get_parameter('max_age').value
        self.marker_height=self.get_parameter('marker_height').value
        self.imu_slop=self.get_parameter('imu_slop').value
        self.bridge=CvBridge();self.projector=None;self.info=None;self.last_capture=None
        self.pending_pairs=deque(maxlen=4);self.pair_clock=None
        self.tf=Buffer();self.listener=TransformListener(self.tf,self)
        self.imu={k:deque(maxlen=40) for k in IDS}
        self.pub=self.create_publisher(DepthDetections,'/vision/depth_detections',QOS)
        self.raw_pub=self.create_publisher(SwarmState,'/vision/camera_detections',QOS)
        self.create_subscription(CameraInfo,'/arena/rgbd/camera_info',self.on_info,QOS)
        for i,key in enumerate(IDS,1):
            self.create_subscription(Imu,f'/drone_{i}/imu',lambda m,k=key:self.on_imu(k,m),QOS)
        self.pixels=Subscriber(self,PixelDetections,'/vision/pixel_detections',qos_profile=QOS)
        self.depth=Subscriber(self,Image,'/arena/rgbd/depth_image',qos_profile=QOS)
        self.sync=ApproximateTimeSynchronizer([self.pixels,self.depth],queue_size=3,slop=self.slop)
        self.sync.registerCallback(self.on_pair)
        self.create_timer(.01,self.flush_pending)
        # Observe each receipt on the existing filters. Independent ROS
        # subscriptions would deserialize the same large depth frame twice.
        self.pixels.registerCallback(lambda m:self.counts.update(['pixel_received']))
        self.depth.registerCallback(lambda m:self.counts.update(['depth_received']))
    def on_imu(self,key,msg):
        try:
            stamp=timestamp(msg.header.stamp)
            if not np.isfinite(stamp):raise ValueError('nonfinite IMU timestamp')
            q=msg.orientation
            normalized=validated_attitude((q.x,q.y,q.z,q.w),msg.orientation_covariance)
            R=rotation_from_quaternion(*normalized)
            self.imu[key].append((stamp,R))
        except (ValueError,TypeError,IndexError,AttributeError):
            self.counts['invalid_imu']+=1
            # Retain an invalid sample at its capture time so a nearby older
            # attitude cannot silently make this measurement appear valid.
            try:
                stamp=timestamp(msg.header.stamp)
                if np.isfinite(stamp):self.imu[key].append((stamp,None))
            except (ValueError,TypeError,AttributeError):pass
    def on_info(self,msg):
        try:
            if msg.distortion_model not in ('','plumb_bob','rational_polynomial'):
                raise ValueError('unsupported CameraInfo distortion model')
            self.projector=DepthProjector(msg.k,msg.d if len(msg.d) else np.zeros(5),msg.width,msg.height)
            self.info=msg
        except (ValueError,cv2.error) as exc:self.projector=None;self.reason=str(exc)
    def on_pair(self,pixels,depth,_buffered=False):
        if not _buffered:self.counts['synchronized_pairs']+=1
        capture=timestamp(pixels.header.stamp);dt=timestamp(depth.header.stamp)
        t=now(self)
        if self.pair_clock is not None and t<self.pair_clock-1e-6:
            self.pending_pairs.clear();self.last_capture=None
            for history in self.imu.values():history.clear()
        self.pair_clock=t
        future=max(capture,dt)-t
        if future>1e-6 and future<=.05 and abs(capture-dt)<=self.slop+1e-9:
            if not any(abs(timestamp(p.header.stamp)-capture)<1e-9 for p,_ in self.pending_pairs):
                if len(self.pending_pairs)==self.pending_pairs.maxlen:self.counts['future_buffer_overflow']+=1
                self.pending_pairs.append((pixels,depth));self.counts['future_pairs_buffered']+=1
            self.reason='waiting briefly for simulation clock to reach capture';return
        reason=validate_pair(capture,dt,t,self.slop,self.max_age)
        if self.last_capture is not None and capture<=self.last_capture:reason='duplicate / out-of-order capture'
        if reason:self.counts[reason]+=1;self.reason=reason;return
        self.last_capture=capture
        out=DepthDetections();out.header.stamp=pixels.header.stamp;out.header.frame_id=self.map_frame
        out.optical_frame=pixels.header.frame_id;out.sync_skew_s=float(dt-capture)
        out.diagnostics=list(pixels.diagnostics)
        measurements=[]
        try:
            if self.projector is None:raise ValueError('waiting for valid CameraInfo')
            if not (pixels.header.frame_id==depth.header.frame_id==self.info.header.frame_id):
                raise ValueError('RGB/depth/CameraInfo optical frames differ; registered depth required')
            if (pixels.image_width,pixels.image_height)!=(self.info.width,self.info.height):
                raise ValueError('RGB/CameraInfo resolution mismatch')
            if depth.encoding.upper() not in ('32FC1','16UC1'):raise ValueError('unsupported depth encoding')
            z=self.bridge.imgmsg_to_cv2(depth,'passthrough')
            tf=self.tf.lookup_transform(self.map_frame,pixels.header.frame_id,Time.from_msg(pixels.header.stamp))
            R,T=transform_parts(tf)
            for pmsg in pixels.detections:
                p=unpack_pixel(pmsg)
                history=[item for item in self.imu.get(p.drone_id,[]) if item[0]<=t+1e-9]
                closest=min(history,key=lambda item:abs(item[0]-capture)) if history else None
                if closest is None or closest[1] is None or abs(closest[0]-capture)>self.imu_slop:
                    m=self.projector.localize(p,z,R,T,np.array([0.,0.,self.marker_height]))
                    m.valid=False;m.confidence=0.;m.reason='no capture-aligned IMU for marker/body correction'
                else:m=self.projector.localize(p,z,R,T,closest[1]@np.array([0.,0.,self.marker_height]))
                measurements.append(m)
                if m.valid:self.counts['valid_'+p.drone_id]+=1
                else:self.counts[m.reason]+=1
            self.reason='; '.join(m.reason for m in measurements if not m.valid)
        except (ValueError,cv2.error,CvBridgeError,TransformException) as exc:
            self.reason=str(exc);self.counts['geometry_or_tf_rejections']+=1;out.diagnostics.append(self.reason)
            measurements=[DepthMarker(unpack_pixel(p),0.,0.,0.,np.zeros(3),np.zeros(3),0.,False,self.reason) for p in pixels.detections]
        out.detections=[pack_depth(m) for m in measurements];self.pub.publish(out)
        # Compatibility output is raw MAP-frame measurements, never truth or EKF estimates.
        data={k:{'p':(0.,0.,0.),'valid':False,'confidence':0.} for k in IDS}
        for m in measurements:
            if m.valid:data[m.pixel.drone_id]={'p':m.map_position,'valid':True,'confidence':m.confidence}
        raw=new_state(self,data,self.map_frame);raw.header=out.header;self.raw_pub.publish(raw)

    def flush_pending(self):
        t=now(self)
        if self.pair_clock is not None and t<self.pair_clock-1e-6:
            self.pending_pairs.clear();self.last_capture=None
            for history in self.imu.values():history.clear()
        self.pair_clock=t
        queued=sorted(self.pending_pairs,key=lambda pair:timestamp(pair[0].header.stamp));self.pending_pairs.clear()
        for pixels,depth in queued:
            if max(timestamp(pixels.header.stamp),timestamp(depth.header.stamp))>t+1e-6:
                self.pending_pairs.append((pixels,depth))
            else:self.on_pair(pixels,depth,_buffered=True)


class DroneTrackingNode(Node):
    def __init__(self):
        super().__init__('drone_tracking_node')
        default=Path(get_package_share_directory('drona_swarm'))/'config/vision_localization_indoor.yaml'
        self.declare_parameter('config_file',str(default))
        self.declare_parameter('min_capture_hz',10.)
        self.declare_parameter('output_topic','/swarm/estimated_state')
        cfg=load_config(self.get_parameter('config_file').value)
        if cfg.num_drones!=4:raise ValueError('ROS swarm requires four configured drones')
        self.engine=MarkerTrackingEngine(cfg,min_capture_hz=self.get_parameter('min_capture_hz').value)
        self.last_clock=None;self.forced_dropout=False
        self.pending_frames=deque(maxlen=4);self.future_buffered=0;self.future_overflow=0
        self.states=self.create_publisher(SwarmState,self.get_parameter('output_topic').value,2)
        self.captured=self.create_publisher(SwarmState,'/vision/tracked_state',QOS)
        self.status=self.create_publisher(String,'/vision/localization_status',2)
        self.create_subscription(DepthDetections,'/vision/depth_detections',self.on_frame,QOS)
        self.create_service(Trigger,'/vision/reset_ids',self.reset)
        self.create_service(SetBool,'/sim/set_vision_dropout',self.dropout)
        self.create_timer(.01,self.flush_pending)
        self.create_timer(.02,self.publish_state)
    def on_frame(self,msg,_buffered=False):
        if self.forced_dropout:return
        capture=timestamp(msg.header.stamp);t=now(self)
        if self.last_clock is not None and t<self.last_clock-1e-6:
            self.engine.reset();self.pending_frames.clear()
        self.last_clock=t
        if 1e-6<capture-t<=.05:
            if not any(abs(timestamp(p.header.stamp)-capture)<1e-9 for p in self.pending_frames):
                if len(self.pending_frames)==self.pending_frames.maxlen:self.future_overflow+=1
                self.pending_frames.append(msg);self.future_buffered+=1
            return
        try:
            if msg.header.frame_id!='map':raise ValueError('tracker requires map-frame measurements')
            previous=self.engine.last_capture
            self.engine.ingest([unpack_depth(m) for m in msg.detections],capture,t,time.monotonic())
            if self.engine.last_capture!=capture or (previous is not None and capture<=previous):return
            # Emit state evaluated at the image capture for time-aligned visualization.
            data=self.engine.controller_states(capture)
            output=new_state(self,data);output.header=msg.header;self.captured.publish(output)
        except (ValueError,RuntimeError) as exc:self.engine.reason=str(exc);self.engine.rejected_frames+=1
    def flush_pending(self):
        t=now(self)
        if self.last_clock is not None and t<self.last_clock-1e-6:
            self.engine.reset();self.pending_frames.clear()
        self.last_clock=t
        queued=sorted(self.pending_frames,key=lambda m:timestamp(m.header.stamp));self.pending_frames.clear()
        for msg in queued:
            if timestamp(msg.header.stamp)>t+1e-6:self.pending_frames.append(msg)
            else:self.on_frame(msg,_buffered=True)
    def reset(self,request,response):
        self.engine.reset();self.pending_frames.clear();response.success=True
        response.message='Return drones to their labelled floor pads before ID lock; stable vision required.'
        return response
    def dropout(self,request,response):
        self.forced_dropout=request.data;response.success=True;response.message=f'forced_dropout={request.data}'
        return response
    def publish_state(self):
        t=now(self)
        if self.last_clock is not None and t<self.last_clock-1e-6:
            self.engine.reset();self.pending_frames.clear()
        self.last_clock=t;self.states.publish(new_state(self,self.engine.controller_states(t)))
        rich=self.engine.poll(t);h=self.engine.health
        valid_now=all(d['valid'] for d in self.engine.controller_states(t).values())
        data={'phase':self.engine.phase,'ids_locked':self.engine.locked,'flight_ready':valid_now,
              'ids_were_ready':self.engine.ever_ready,
              'rejected_frames':self.engine.rejected_frames,'reason':self.engine.reason,
              'last_capture_ts':self.engine.last_capture,'capture_hz':h.sim_hz,'wall_hz':h.wall_hz,
              'min_capture_hz':h.min_hz,'preflight_relocks':self.engine.preflight_relocks,
              'future_frames_buffered':self.future_buffered,'future_buffer_overflow':self.future_overflow,
              'complete_markers':h.last_count,
              'tracks':{f'd{i+1}':{'status':s.status,'matched':s.matched,
                  'age_s':s.time_since_update,'low_confidence':s.low_confidence,
                  'nis':float(s.nis) if np.isfinite(s.nis) else None} for i,s in rich.items()}}
        self.status.publish(String(data=json.dumps(data,allow_nan=False)))


class CameraOverlayNode(Node):
    def __init__(self):
        super().__init__('camera_overlay_node');self.bridge=CvBridge();self.info=None
        self.tf=Buffer();self.listener=TransformListener(self.tf,self)
        self.rgb=deque(maxlen=6);self.depth=deque(maxlen=6);self.packets=deque(maxlen=6)
        self.tracked=deque(maxlen=6);self.pixels=deque(maxlen=6);self.phase='WAITING FOR CAMERA / DETECTIONS'
        self.last_rendered=None
        self.safety_text=''
        self.track_health={}
        self.rgb_pub=self.create_publisher(Image,'/vision/debug/image',QOS)
        self.depth_pub=self.create_publisher(Image,'/vision/depth/debug_image',QOS)
        for topic,kind,callback in [('/arena/rgbd/image',Image,self.rgb.append),
            ('/arena/rgbd/depth_image',Image,self.depth.append),
            ('/vision/depth_detections',DepthDetections,self.packets.append),
            ('/vision/pixel_detections',PixelDetections,self.pixels.append),
            ('/vision/tracked_state',SwarmState,self.tracked.append)]:
            self.create_subscription(kind,topic,lambda msg, append=callback: append(msg),QOS)
        self.create_subscription(CameraInfo,'/arena/rgbd/camera_info',self.on_info,QOS)
        self.create_subscription(String,'/vision/localization_status',self.on_status,2)
        self.create_subscription(SafetyStatus,'/swarm/safety_status',self.on_safety,2)
        self.create_timer(.10,self.draw)
    def on_info(self,msg):self.info=msg
    def on_safety(self,msg):
        sep=f'{msg.min_separation:.3f}m' if msg.min_separation>=0 else 'unknown'
        self.safety_text=f'{msg.mode} | separation {sep} | {msg.reason}'
    def on_status(self,msg):
        try:
            d=json.loads(msg.data)
            self.track_health=d.get('tracks',{})
            self.phase=f"{d['phase']} | capture {d['capture_hz']:.1f} Hz | wall {d['wall_hz']:.1f} Hz"
        except (KeyError,ValueError):pass
    def nearest(self,items,t,slop=.015):
        if not items:return None
        item=min(items,key=lambda m:abs(timestamp(m.header.stamp)-t))
        return item if abs(timestamp(item.header.stamp)-t)<=slop else None
    def draw(self):
        if not self.rgb:return
        # Choose a completed fresh capture, rather than drawing today's state
        # on a different image or assuming a fixed one-frame processing delay.
        completed=[];filtered=[]
        for frame in self.rgb:
            capture=timestamp(frame.header.stamp)
            if not 0<=now(self)-capture<=.15:continue
            if self.nearest(self.depth,capture) is not None and self.nearest(self.packets,capture) is not None:
                completed.append(frame)
                if self.nearest(self.tracked,capture,1e-6) is not None:filtered.append(frame)
        rgb=filtered[-1] if filtered else (completed[-1] if completed else self.rgb[-1])
        t=timestamp(rgb.header.stamp)
        render_key=(t,now(self)-t>.15,self.phase,self.safety_text)
        if self.last_rendered==render_key:return
        depth=self.nearest(self.depth,t);packet=self.nearest(self.packets,t);state=self.nearest(self.tracked,t,1e-6)
        try:
            bgr=self.bridge.imgmsg_to_cv2(rgb,'bgr8')
            z=self.bridge.imgmsg_to_cv2(depth,'passthrough') if depth else np.full(bgr.shape[:2],np.nan,np.float32)
            measurements=[unpack_depth(m) for m in packet.detections] if packet else []
            pixels=self.nearest(self.pixels,t)
            if not packet and pixels:
                measurements=[DepthMarker(unpack_pixel(p),0.,0.,0.,np.zeros(3),np.zeros(3),0.,False,
                    'waiting for synchronized depth / TF') for p in pixels.detections]
            tracked=state_dict(state) if state else {};projected={};phase=self.phase
            for key,s in tracked.items():s['status']=self.track_health.get(key,{}).get('status','')
            if depth is None:phase='NO MATCHED DEPTH | '+phase
            if now(self)-t>.15:phase='STALE IMAGE - NO FLIGHT | '+phase;tracked={}
            if self.info is not None and packet:
                tf=self.tf.lookup_transform('map',rgb.header.frame_id,Time.from_msg(rgb.header.stamp))
                R,T=transform_parts(tf)
                for m in measurements:
                    s=tracked.get(m.pixel.drone_id)
                    if not m.valid or not s or not s['valid']:continue
                    offset=R@m.camera_position+T-m.map_position
                    p=R.T@(np.array(s['p'])+offset-T)
                    if p[2]<=0:continue
                    uv,_=cv2.projectPoints(p.reshape(1,1,3),np.zeros(3),np.zeros(3),
                        np.array(self.info.k).reshape(3,3),np.array(self.info.d))
                    projected[m.pixel.drone_id]=uv.reshape(2)
            annotated,depth_view,_=render_overlays(bgr,z,measurements,tracked,phase,projected,self.safety_text)
            for output,pub in [(annotated,self.rgb_pub),(depth_view,self.depth_pub)]:
                # Harmonic ImageDisplay accepts RGB_INT8, not BGR_INT8.
                msg=self.bridge.cv2_to_imgmsg(cv2.cvtColor(output,cv2.COLOR_BGR2RGB),'rgb8')
                msg.header=rgb.header;pub.publish(msg)
            self.last_rendered=render_key
        except TransformException:
            # Raw images still get diagnostic overlays while TF is unavailable.
            annotated,depth_view,_=render_overlays(bgr,z,measurements,{},'TF UNAVAILABLE | '+phase,safety_text=self.safety_text)
            for output,pub in [(annotated,self.rgb_pub),(depth_view,self.depth_pub)]:
                msg=self.bridge.cv2_to_imgmsg(cv2.cvtColor(output,cv2.COLOR_BGR2RGB),'rgb8')
                msg.header=rgb.header;pub.publish(msg)
            self.last_rendered=render_key
        except (ValueError,CvBridgeError,cv2.error) as exc:self.get_logger().warning(str(exc))


def run(kind):
    rclpy.init();node=kind()
    try:rclpy.spin(node)
    finally:node.destroy_node();rclpy.shutdown()
def detection_main():run(DroneDetectionNode)
def depth_main():run(DepthLocalizationNode)
def tracking_main():run(DroneTrackingNode)
def overlay_main():run(CameraOverlayNode)

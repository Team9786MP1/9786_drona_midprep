"""Stamped RGB-D + CameraInfo -> OpenCV -> localization -> swarm controller."""
from pathlib import Path
import json
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,ReliabilityPolicy,HistoryPolicy
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge,CvBridgeError
from message_filters import Subscriber,TimeSynchronizer
from sensor_msgs.msg import Image,CameraInfo
from std_msgs.msg import String
from std_srvs.srv import Trigger,SetBool
from drona_interfaces.msg import SwarmState
from vision_localization.config import load_config
from .external_vision_core import ExternalVisionEngine
from .common import now,timestamp,new_state
from .core import IDS


class ExternalVision(Node):
    def __init__(self):
        super().__init__('external_vision')
        share=Path(get_package_share_directory('drona_swarm'))
        self.declare_parameter('config_file',str(share/'config/vision_localization_indoor.yaml'))
        self.declare_parameter('marker_height',.1405)
        self.declare_parameter('pixel_min_area',8.)
        self.declare_parameter('optical_frame','overhead_rgbd_optical_frame')
        cfg=load_config(self.get_parameter('config_file').value)
        if cfg.num_drones!=len(IDS):
            raise ValueError('This ROS swarm controller requires exactly four configured drones')
        self.engine=ExternalVisionEngine(cfg,
            marker_height=self.get_parameter('marker_height').value,
            min_area=self.get_parameter('pixel_min_area').value)
        self.frame=self.get_parameter('optical_frame').value
        self.bridge=CvBridge();self.forced_dropout=False;self.last_clock=None
        self.state_pub=self.create_publisher(SwarmState,'/swarm/estimated_state',10)
        self.status_pub=self.create_publisher(String,'/vision/localization_status',10)
        qos=QoSProfile(history=HistoryPolicy.KEEP_LAST,depth=3,reliability=ReliabilityPolicy.BEST_EFFORT)
        self.debug_pub=self.create_publisher(Image,'/vision/debug/image',qos)
        self.rgb=Subscriber(self,Image,'/arena/rgbd/image',qos_profile=qos)
        self.depth=Subscriber(self,Image,'/arena/rgbd/depth_image',qos_profile=qos)
        # These two images are generated together by one Gazebo RGB-D sensor.
        # Exact capture stamps avoid combining images from different instants.
        self.sync=TimeSynchronizer([self.rgb,self.depth],queue_size=3)
        self.sync.registerCallback(self.on_pair)
        self.info_sub=self.create_subscription(CameraInfo,'/arena/rgbd/camera_info',self.on_info,qos)
        self.create_service(Trigger,'/vision/reset_ids',self.on_reset)
        self.create_service(SetBool,'/sim/set_vision_dropout',self.on_dropout)
        self.create_timer(.02,self.publish_state)
        self.get_logger().info('Waiting for CameraInfo and fresh detections at all four launch pads')

    def on_info(self,msg):
        try:
            if msg.header.frame_id!=self.frame:
                raise ValueError('CameraInfo optical frame differs from configured extrinsics')
            if msg.distortion_model not in ('','plumb_bob','rational_polynomial'):
                raise ValueError('Unsupported distortion model: '+msg.distortion_model)
            self.engine.configure_camera(np.asarray(msg.k).reshape(3,3),
                np.asarray(msg.d) if len(msg.d) else np.zeros(5),msg.width,msg.height)
        except (ValueError,TypeError) as exc:
            self.engine.frontend=None
            self.engine.last_reason=str(exc)

    def on_pair(self,rgb,depth):
        t=now(self)
        try:
            if rgb.header.frame_id!=self.frame or depth.header.frame_id!=self.frame:
                raise ValueError('RGB and depth must use the configured optical frame')
            if depth.encoding.upper() not in ('32FC1','16UC1'):
                raise ValueError('Depth encoding must be 32FC1 metres or 16UC1 millimetres')
            capture=timestamp(rgb.header.stamp)
            stale,_=self.engine.pipe.gates.check_staleness(capture,t)
            if stale:
                self.engine.rejected_frames+=1
                self.engine.last_reason='stale or future image capture'
                return
            bgr=self.bridge.imgmsg_to_cv2(rgb,desired_encoding='bgr8')
            z=self.bridge.imgmsg_to_cv2(depth,desired_encoding='passthrough')
            if not self.forced_dropout:self.engine.ingest(bgr,z,capture,t)
            if self.debug_pub.get_subscription_count():
                debug=bgr.copy()
                candidates=self.engine.last_detections
                if candidates is not None:
                    for u,v in candidates.pixels_uv:
                        cv2.circle(debug,(int(u),int(v)),7,(0,220,255),1)
                frontend=self.engine.frontend
                if frontend is not None:
                    for i,s in self.engine.poll(t).items():
                        marker=s.position+np.array([0.,0.,self.engine.marker_height])
                        point=frontend.calibrator.arena_to_cam(marker)
                        if point[2]<=0:continue
                        uv,_=cv2.projectPoints(point.reshape(1,1,3),np.zeros(3),np.zeros(3),
                                              frontend.calibrator.K,frontend.calibrator.dist_coeffs)
                        u,v=np.rint(uv.reshape(2)).astype(int)
                        if 0<=u<debug.shape[1] and 0<=v<debug.shape[0]:
                            color=(0,220,0) if s.status=='OK' else (0,0,255)
                            cv2.putText(debug,f'd{i+1} {s.status}',(u+9,v-8),
                                        cv2.FONT_HERSHEY_SIMPLEX,.45,color,1,cv2.LINE_AA)
                cv2.putText(debug,self.engine.phase,(12,25),cv2.FONT_HERSHEY_SIMPLEX,.6,(255,255,255),1)
                message=self.bridge.cv2_to_imgmsg(debug,encoding='bgr8')
                message.header=rgb.header
                self.debug_pub.publish(message)
        except (ValueError,TypeError,cv2.error,CvBridgeError) as exc:
            self.engine.last_reason=str(exc)

    def on_reset(self,request,response):
        self.engine.reset()
        response.success=True
        response.message='ID lock cleared. Fresh detections must match the configured launch pads.'
        return response

    def on_dropout(self,request,response):
        self.forced_dropout=bool(request.data)
        response.success=True;response.message=f'forced_dropout={self.forced_dropout}'
        return response

    def publish_state(self):
        t=now(self)
        if self.last_clock is not None and t<self.last_clock-1e-6:
            self.engine.reset()
        self.last_clock=t
        self.state_pub.publish(new_state(self,self.engine.controller_states(t),frame='map'))
        rich=self.engine.poll(t)
        summary={'phase':self.engine.phase,'ids_locked':self.engine.locked,
                 'last_capture_ts':self.engine.pipe.tracker.last_capture_ts,
                 'rejected_frames':self.engine.rejected_frames,'reason':self.engine.last_reason,
                 'tracks':{f'd{i+1}':{'status':s.status,'matched':s.matched,
                    'matched_in_last_capture':bool(self.engine.pipe.tracker.last_matched[i]),
                    'time_since_update':s.time_since_update,'nis':s.nis,
                    'low_confidence':s.low_confidence} for i,s in rich.items()}}
        self.status_pub.publish(String(data=json.dumps(summary,allow_nan=False)))


def main():
    rclpy.init();node=ExternalVision()
    try:rclpy.spin(node)
    finally:node.destroy_node();rclpy.shutdown()

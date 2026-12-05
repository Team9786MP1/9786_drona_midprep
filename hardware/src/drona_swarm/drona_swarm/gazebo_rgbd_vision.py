"""Experimental overhead RGB-D colour-blob drone localization.

Uses *rendered Gazebo images* and registered depth, not privileged odometry.
Gazebo's camera calibration/extrinsics must be checked before accepting
tracking accuracy figures. For a dependable software-in-the-loop baseline,
select `vision_mode:=emulated` which uses noisy Gazebo odometry as camera data.
"""
from collections import deque
import math
import numpy as np
import cv2
from cv_bridge import CvBridge
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_srvs.srv import SetBool
from drona_interfaces.msg import SwarmState
from .common import new_state, now
from .core import IDS, world_to_camera
from .camera import CAMERA_ORIGIN, CAMERA_YAW
from .gazebo_math import overhead_depth_to_world


# Rotor cover markings in the Gazebo model are red, green, blue, magenta.
HSV_RANGES = (
    ((0,110,65),(12,255,255)),
    ((37,90,65),(88,255,255)),
    ((91,100,60),(134,255,255)),
    ((136,70,65),(176,255,255)),
)


class RGBDVision(Node):
    def __init__(self):
        super().__init__('gazebo_rgbd_vision')
        self.declare_parameter('camera_height', 5.3)
        self.declare_parameter('horizontal_fov', 1.40)
        self.declare_parameter('x_sign', -1.0)
        self.declare_parameter('y_sign', -1.0)
        self.declare_parameter('pixel_min_area', 30.0)
        self.declare_parameter('marker_height', 0.057)
        self.declare_parameter('depth_age_limit', 0.20)
        self.cv=CvBridge()
        self.color=None
        self.depth=None
        self.color_time=-1e9
        self.depth_time=-1e9
        self.forced_dropout=False
        self.pub=self.create_publisher(SwarmState,'/vision/camera_detections',10)
        self.create_subscription(Image,'/arena/rgbd/image',self.on_color,10)
        self.create_subscription(Image,'/arena/rgbd/depth_image',self.on_depth,10)
        self.create_service(SetBool,'/sim/set_vision_dropout',self.on_dropout)
        self.create_timer(0.05,self.detect)

    def on_dropout(self,request,response):
        self.forced_dropout=bool(request.data)
        response.success=True
        response.message=f'forced_dropout={self.forced_dropout}'
        return response

    def on_color(self,msg):
        try:
            self.color=self.cv.imgmsg_to_cv2(msg,desired_encoding='bgr8')
            self.color_time=now(self)
        except Exception as e:
            self.get_logger().warning(f'RGB image conversion error: {e}')

    def on_depth(self,msg):
        try:
            self.depth=self.cv.imgmsg_to_cv2(msg,desired_encoding='passthrough')
            self.depth_time=now(self)
            if self.depth.dtype==np.uint16:
                self.depth=self.depth.astype(np.float32)/1000.0
            else:
                self.depth=self.depth.astype(np.float32)
        except Exception as e:
            self.get_logger().warning(f'Depth image conversion error: {e}')

    def detect(self):
        result={d:{'p':(0.,0.,0.),'v':(0.,0.,0.),'valid':False,'confidence':0.}
                for d in IDS}
        t=now(self)
        if (not self.forced_dropout and self.color is not None and
            self.depth is not None and t-self.color_time<0.2 and
            t-self.depth_time<float(self.get_parameter('depth_age_limit').value) and
            self.color.shape[:2]==self.depth.shape[:2]):
            hsv=cv2.cvtColor(self.color,cv2.COLOR_BGR2HSV)
            height,width=self.color.shape[:2]
            min_area=float(self.get_parameter('pixel_min_area').value)
            for i,ident in enumerate(IDS[:4]):
                low,high=HSV_RANGES[i]
                mask=cv2.inRange(hsv,np.array(low,np.uint8),np.array(high,np.uint8))
                if i==0:  # red spans the HSV wraparound
                    mask=cv2.bitwise_or(mask,cv2.inRange(hsv,
                         np.array((172,110,65),np.uint8),
                         np.array((179,255,255),np.uint8)))
                mask=cv2.morphologyEx(mask,cv2.MORPH_OPEN,
                                      np.ones((3,3),np.uint8))
                contours,_=cv2.findContours(mask,cv2.RETR_EXTERNAL,
                                             cv2.CHAIN_APPROX_SIMPLE)
                if not contours:
                    continue
                candidate=max(contours,key=cv2.contourArea)
                area=cv2.contourArea(candidate)
                if area<min_area:
                    continue
                m=cv2.moments(candidate)
                if m['m00']<=0:
                    continue
                u=int(round(m['m10']/m['m00']))
                v=int(round(m['m01']/m['m00']))
                if not 0<=u<width or not 0<=v<height:
                    continue
                depth_patch=self.depth[max(0,v-2):min(height,v+3),
                                       max(0,u-2):min(width,u+3)]
                good=depth_patch[np.isfinite(depth_patch)&
                                 (depth_patch>0.2)&(depth_patch<8.0)]
                if good.size==0:
                    continue
                depth=float(np.median(good))
                try:
                    world=overhead_depth_to_world(
                        u,v,depth,width,height,
                        horizontal_fov=float(self.get_parameter('horizontal_fov').value),
                        camera_height=float(self.get_parameter('camera_height').value),
                        x_sign=float(self.get_parameter('x_sign').value),
                        y_sign=float(self.get_parameter('y_sign').value))
                except ValueError:
                    continue
                # Visible marker height is model-style dependent.
                marker_height=float(self.get_parameter('marker_height').value)
                body=(world[0],world[1],world[2]-marker_height)
                result[ident]={'p':world_to_camera(body,CAMERA_ORIGIN,CAMERA_YAW),
                               'v':(0.,0.,0.), 'valid':True,
                               'confidence':min(1.0,area/120.)}
        self.pub.publish(new_state(self,result,frame='camera'))


def main():
    rclpy.init()
    node=RGBDVision()
    try:rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()

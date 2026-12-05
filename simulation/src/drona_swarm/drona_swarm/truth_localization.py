"""Explicit, fail-closed simulation-truth control source.

This adapter is for simulation debugging and is not camera localization. It
preserves the truth feed's capture timestamp so republishing never makes an old
position appear fresh. The launch file must select it explicitly.
"""
from copy import deepcopy
import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from drona_interfaces.msg import SwarmState
from .common import new_state, timing_tolerance
from .core import IDS


class TruthLocalization(Node):
    def __init__(self):
        super().__init__('truth_localization')
        self.declare_parameter('output_topic','/swarm/estimated_state')
        self.declare_parameter('max_age',.15)
        self.declare_parameter('publish_rate',50.)
        output_topic=self.get_parameter('output_topic').value
        self.max_age=float(self.get_parameter('max_age').value)
        rate=float(self.get_parameter('publish_rate').value)
        if (not isinstance(output_topic,str) or not output_topic or
                not math.isfinite(self.max_age) or not 0<self.max_age<=.15 or
                not math.isfinite(rate) or not 20<=rate<=50):
            raise ValueError('Invalid truth-localization topic, age or publish rate')
        # The limit itself stays capped at 0.15 s; only the simulation launch
        # widens it, through timing_tolerance.
        self.max_age*=timing_tolerance(self)
        self.max_age_ns=round(self.max_age*1_000_000_000)
        if self.max_age_ns<=0:
            raise ValueError('Truth-localization age must be at least one nanosecond')
        self.sample=None
        self.capture=None
        self.capture_stamp=None
        self.watermark=None
        self.last_clock=None
        self.reason='waiting for truth'
        self.pub=self.create_publisher(SwarmState,output_topic,10)
        self.status_pub=self.create_publisher(String,'/swarm/truth_localization_status',10)
        self.create_subscription(SwarmState,'/sim/truth',self.on_truth,10)
        self.create_timer(1./rate,self.publish)
        self.get_logger().info('simulation_truth is the explicit control localization source')

    def invalidate(self,reason):
        self.sample=None
        self.capture=None
        self.capture_stamp=None
        self.reason=reason
        self.publish_invalid()

    def publish_invalid(self):
        data={d:{'p':(0.,0.,0.),'v':(0.,0.,0.),'valid':False,'confidence':0.}
              for d in IDS}
        self.pub.publish(new_state(self,data,frame='map'))
        self.status_pub.publish(String(data='simulation_truth: '+self.reason))

    def check_clock(self,t):
        rewound=self.last_clock is not None and t<self.last_clock
        self.last_clock=t
        if rewound:
            self.watermark=None
            self.invalidate('clock rewound; waiting for new truth')
        return rewound

    def on_truth(self,msg):
        t=self.get_clock().now().nanoseconds
        if self.check_clock(t):
            return
        try:
            stamp=msg.header.stamp
            sec=int(stamp.sec)
            nanosec=int(stamp.nanosec)
            if (sec!=stamp.sec or nanosec!=stamp.nanosec or
                    not 0<=nanosec<1_000_000_000 or msg.header.frame_id!='map'):
                self.invalidate('invalid frame or timestamp')
                return
            capture=sec*1_000_000_000+nanosec
            if not 0<=t-capture<=self.max_age_ns:
                self.invalidate('truth is future or stale')
                return
            if self.watermark is not None and capture<=self.watermark:
                self.invalidate('truth capture is duplicate or out of order')
                return
            # A newer stamped sensor fault cannot be bypassed by replaying an
            # older valid packet, even if the newer sample's contents are bad.
            self.watermark=capture
            if len(msg.drones)!=len(IDS):
                self.invalidate('truth must contain exactly four drones')
                return
            samples={}
            for drone in msg.drones:
                ident=drone.drone_id
                p=(float(drone.position.x),float(drone.position.y),float(drone.position.z))
                v=(float(drone.velocity.x),float(drone.velocity.y),float(drone.velocity.z))
                confidence=float(drone.confidence)
                if (ident not in IDS or ident in samples or not drone.valid or
                        not all(math.isfinite(x) for x in p+v) or
                        not math.isfinite(confidence) or not 0<=confidence<=1):
                    self.invalidate('truth contains invalid drone data')
                    return
                samples[ident]={'p':p,'v':v,'valid':True,'confidence':confidence}
            if set(samples)!=set(IDS):
                self.invalidate('truth drone IDs do not match')
                return
        except (AttributeError,TypeError,ValueError,OverflowError):
            self.invalidate('malformed truth')
            return
        self.sample=samples
        self.capture=capture
        self.capture_stamp=deepcopy(msg.header.stamp)
        self.reason='valid'

    def publish(self):
        t=self.get_clock().now().nanoseconds
        if self.check_clock(t):
            return
        if self.sample is None:
            self.publish_invalid()
        elif not 0<=t-self.capture<=self.max_age_ns:
            self.invalidate('truth is future or stale')
        else:
            msg=new_state(self,self.sample,frame='map')
            msg.header.stamp=deepcopy(self.capture_stamp)
            self.pub.publish(msg)
            self.status_pub.publish(String(data='simulation_truth: valid'))


def main():
    rclpy.init()
    node=TruthLocalization()
    try:rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()

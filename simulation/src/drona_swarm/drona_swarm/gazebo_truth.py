"""Aggregate source-stamped Gazebo odometry for evaluation / explicit truth mode.

No camera-localization component subscribes to this topic. The aggregate stamp
is the oldest of its four source captures; it is never refreshed at publish time.
"""
from collections import deque
import math
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from drona_interfaces.msg import SwarmState
from .core import IDS
from .common import new_state, now, timestamp, timing_tolerance
from .gazebo_math import rotate_body_to_world


class GazeboTruth(Node):
    def __init__(self):
        super().__init__('gazebo_truth_adapter')
        self.previous={};self.pending={d:deque(maxlen=16) for d in IDS}
        self.last_clock=None;self.last_signature=None
        tolerance=timing_tolerance(self)
        self.max_spread=.05*tolerance;self.max_age=.15*tolerance
        self.pub=self.create_publisher(SwarmState,'/sim/truth',10)
        for i,ident in enumerate(IDS,start=1):
            self.create_subscription(Odometry,f'/gazebo/drone_{i}/odom',
                lambda msg,name=ident:self.receive(name,msg),10)
        self.create_timer(.02,self.publish)

    def receive(self,ident,msg):
        cap=timestamp(msg.header.stamp);t=now(self)
        if not math.isfinite(cap):return
        previous=self.previous.get(ident)
        if previous is not None and cap<previous['capture']-1e-9:return
        p=msg.pose.pose.position;a=msg.pose.pose.orientation;v=msg.twist.twist.linear
        values=(p.x,p.y,p.z,a.x,a.y,a.z,a.w,v.x,v.y,v.z)
        valid=bool(msg.header.frame_id=='map' and all(math.isfinite(x) for x in values))
        try:world_vel=rotate_body_to_world((v.x,v.y,v.z),(a.x,a.y,a.z,a.w)) if valid else (0.,0.,0.)
        except ValueError:valid=False;world_vel=(0.,0.,0.)
        sample={'p':(p.x,p.y,p.z) if valid else (0.,0.,0.),'v':world_vel,'valid':valid,
                'capture':cap,'stamp':msg.header.stamp}
        if cap>t+1e-9:
            # Clock and odometry are separate subscriptions. Buffer briefly;
            # no future-dated value is exposed as a current measurement.
            if cap-t<=.05:self.pending[ident].append(sample)
            return
        self.previous[ident]=sample

    def publish(self):
        t=now(self)
        if self.last_clock is not None and t<self.last_clock-1e-6:
            self.previous.clear();self.last_signature=None
            for q in self.pending.values():q.clear()
        self.last_clock=t
        for ident,q in self.pending.items():
            pending=sorted(q,key=lambda x:x['capture']);q.clear()
            for s in pending:
                if s['capture']>t+1e-9:q.append(s);continue
                if ident not in self.previous or s['capture']>self.previous[ident]['capture']:
                    self.previous[ident]=s
        if set(self.previous)!=set(IDS):return
        oldest=min(self.previous.values(),key=lambda s:s['capture'])
        newest=max(self.previous.values(),key=lambda s:s['capture'])
        # Four asynchronous odometry callbacks do not necessarily describe a
        # coherent swarm snapshot. Fail closed when their spread exceeds 50 ms
        # (times timing_tolerance).
        coherent=newest['capture']-oldest['capture']<=self.max_spread+1e-9
        data={}
        for k,s in self.previous.items():
            valid=bool(coherent and s['valid'] and 0<=t-s['capture']<=self.max_age)
            data[k]={'p':s['p'],'v':s['v'],'confidence':1.0 if valid else 0.,'valid':valid}
        signature=(oldest['capture'],tuple(data[d]['valid'] for d in IDS))
        if signature==self.last_signature:return
        self.last_signature=signature
        result=new_state(self,data,frame='map');result.header.stamp=oldest['stamp']
        self.pub.publish(result)


def main():
    rclpy.init();node=GazeboTruth()
    try:rclpy.spin(node)
    finally:node.destroy_node();rclpy.shutdown()

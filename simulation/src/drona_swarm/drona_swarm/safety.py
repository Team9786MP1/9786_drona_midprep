"""Vision command gate and latched requests to the onboard Gazebo landing path.

This safety supervisor is not a real drone emergency or landing controller.
"""
import math
import rclpy
from rclpy.node import Node
from drona_interfaces.msg import SwarmState, SwarmReference, SwarmCommand, SafetyStatus
from .core import IDS
from .common import (age, now, state_dict, reference_dict, command_dict, new_command,
                     timing_tolerance)
from .safety_math import evaluate_safety


class Safety(Node):
    def __init__(self):
        super().__init__('swarm_safety')
        self.declare_parameter('min_separation',0.50)
        self.declare_parameter('prediction_separation',0.56)
        self.declare_parameter('prediction_sec',0.65)
        self.declare_parameter('recovery_speed',0.22)
        self.declare_parameter('xy_limit',1.26)
        self.declare_parameter('z_limit',3.048)
        # Seconds the swarm hovers on late data before the landing is latched.
        # 0 (hardware) latches at once. The simulation launch sets a short
        # grace, so that a stall of the computer is not read as lost vision.
        self.declare_parameter('loss_grace',0.0)
        self.min_sep=float(self.get_parameter('min_separation').value)
        self.prediction_sep=float(self.get_parameter('prediction_separation').value)
        self.predict_sec=float(self.get_parameter('prediction_sec').value)
        self.recovery_speed=float(self.get_parameter('recovery_speed').value)
        self.xy_limit=float(self.get_parameter('xy_limit').value)
        self.z_limit=float(self.get_parameter('z_limit').value)
        self.loss_grace=float(self.get_parameter('loss_grace').value)
        if not 0.0<=self.loss_grace<=3.0:
            raise ValueError('loss_grace must be between 0 and 3 seconds')
        self.fresh=.25*timing_tolerance(self)
        self.loss_since=None
        self.state=self.request=self.reference=None
        self.flight_seen=False
        self.landing_reason=None
        self.landing_mode=None
        self.pub=self.create_publisher(SwarmCommand,'/swarm/safe_command',10)
        self.status_pub=self.create_publisher(SafetyStatus,'/swarm/safety_status',10)
        self.create_subscription(SwarmState,'/swarm/estimated_state',self.on_state,10)
        self.create_subscription(SwarmCommand,'/swarm/control_request',self.on_request,10)
        self.create_subscription(SwarmReference,'/swarm/reference',self.on_ref,10)
        self.create_timer(0.02,self.update)

    def on_state(self,msg): self.state=msg
    def on_request(self,msg): self.request=msg
    def on_ref(self,msg): self.reference=msg

    def update(self):
        zero={d:(0.,0.,0.) for d in IDS}
        mode='WAITING';reason='waiting for all streams';flagged=[]
        dist=err=-1.;out=zero
        multiple_sources=self.count_publishers('/swarm/estimated_state')>1
        state_fresh=self.state is not None and 0<=age(self,self.state)<self.fresh
        ids_consistent=False
        if state_fresh:
            ids=[item.drone_id for item in self.state.drones]
            ids_consistent=len(ids)==len(IDS) and set(ids)==set(IDS)
        states=state_dict(self.state) if ids_consistent else {}
        flagged=[d for d in IDS if d not in states or not states[d]['valid'] or
                 not math.isfinite(states[d].get('confidence',1.)) or
                 not all(math.isfinite(v) for v in states[d]['p']+states[d]['v'])]
        if multiple_sources:
            flagged=list(IDS)
            mode='HOLD';reason='multiple estimated-state publishers'
        elif state_fresh and not ids_consistent:
            mode='HOLD';reason='missing, duplicate, or unexpected drone IDs'
        state_valid=(not multiple_sources and not flagged and set(states)==set(IDS) and all(
            all(math.isfinite(v) for v in states[d]['p']+states[d]['v']) for d in IDS))
        ready=(not multiple_sources and ids_consistent and self.state is not None and self.request is not None and
               self.reference is not None and
               all(0<=age(self,m)<self.fresh for m in (self.state,self.request,self.reference)))
        late=self.flight_seen and self.landing_reason is None and not (state_valid and ready)
        if not late:
            self.loss_since=None
        elif self.loss_since is None or now(self)<self.loss_since:
            self.loss_since=now(self)
        holding=late and now(self)-self.loss_since<self.loss_grace
        if late and not holding:
            if not state_valid:
                self.landing_mode='TRACKING_LOSS_LAND'
                self.landing_reason=('multiple estimated-state publishers: latched independent IMU/barometer landing requested'
                                     if multiple_sources else
                                     'vision lost: %s without a valid camera position for %.1f s; '
                                     'latched independent IMU/barometer landing requested'
                                     %(', '.join(flagged) or 'no fresh estimate',now(self)-self.loss_since))
            elif not ready:
                self.landing_mode='CONTROL_LOSS_LAND'
                self.landing_reason='control/reference stream lost: latched onboard landing requested'
        if self.landing_reason is not None:
            mode=self.landing_mode;reason=self.landing_reason
        elif holding:
            # Zero velocity for every drone until the data is back.
            mode='HOLD'
            reason=('%s late for %.2f s: hovering (lands after %.1f s)'%(
                'position data' if not state_valid else 'control or reference data',
                now(self)-self.loss_since,self.loss_grace))
        elif ready:
            cmd=command_dict(self.request)
            ref=reference_dict(self.reference)
            mode,reason,out,dist,err=evaluate_safety(
                states,cmd,ref,min_sep=self.min_sep,
                prediction_separation=self.prediction_sep,
                prediction_sec=self.predict_sec,recovery_speed=self.recovery_speed,
                xymax=self.xy_limit,zmax=self.z_limit)
            if state_valid and mode in ('FLIGHT','RECOVERY_DESCEND'):
                self.flight_seen=True
        self.pub.publish(new_command(self,out))
        status=SafetyStatus()
        status.header.stamp=self.get_clock().now().to_msg()
        status.header.frame_id='map'
        status.safe=mode=='FLIGHT'
        status.mode=mode
        status.reason=reason
        status.min_separation=float(dist)
        status.tracking_rmse=float(err)
        status.flagged_ids=flagged
        self.status_pub.publish(status)


def main():
    rclpy.init()
    node=Safety()
    try:rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()

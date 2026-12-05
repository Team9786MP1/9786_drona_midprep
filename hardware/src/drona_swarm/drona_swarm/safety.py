"""Vision command gate and latched requests to the onboard Gazebo landing path.

This safety supervisor is not a real drone emergency or landing controller.
"""
import math
import time
import rclpy
from rclpy.node import Node
from drona_interfaces.msg import SwarmState, SwarmReference, SwarmCommand, SafetyStatus, MissionStatus
from .core import IDS
from .common import age, state_dict, reference_dict, command_dict, new_command
from .safety_math import evaluate_safety, closest_pair, diverge_commands


class Safety(Node):
    def __init__(self):
        super().__init__('swarm_safety')
        self.declare_parameter('min_separation',0.50)
        self.declare_parameter('prediction_separation',0.56)
        self.declare_parameter('prediction_sec',0.65)
        self.declare_parameter('recovery_speed',0.22)
        self.declare_parameter('xy_limit',1.26)
        self.declare_parameter('z_limit',3.048)
        self.declare_parameter('rectangular_limits',[0.0,0.0])
        # Seconds a localization gap may last in flight before the loss landing latches ( 0 = at once ).
        self.declare_parameter('tracking_loss_grace_s',0.0)
        # predict_collisions=False ( hardware ): no predicted-path or present-distance HOLD. Instead, a measured
        # centre-to-centre gap below land_separation lands the whole swarm: first diverge_sec of every close
        # drone flying away from its nearest neighbour at diverge_speed, then the latched landing.
        self.declare_parameter('predict_collisions',True)
        # predict_vertical=False ( hardware ): the 0.65 s look-ahead checks only X and Y; height is held to
        # z_limit by the measured height and its bounded descent, not by a predicted height.
        self.declare_parameter('predict_vertical',True)
        self.declare_parameter('land_separation',0.35)
        self.declare_parameter('diverge_sec',0.6)
        self.declare_parameter('diverge_speed',0.30)
        self.rectangular_limits=list(self.get_parameter('rectangular_limits').value)
        self.min_sep=float(self.get_parameter('min_separation').value)
        self.prediction_sep=float(self.get_parameter('prediction_separation').value)
        self.predict_sec=float(self.get_parameter('prediction_sec').value)
        self.recovery_speed=float(self.get_parameter('recovery_speed').value)
        self.xy_limit=float(self.get_parameter('xy_limit').value)
        self.z_limit=float(self.get_parameter('z_limit').value)
        self.state=self.request=self.reference=None
        self.flight_seen=False
        self.landing_reason=None
        self.loss_grace=float(self.get_parameter('tracking_loss_grace_s').value)
        self.invalid_since=None
        self.landing_mode=None
        self.predict_collisions=bool(self.get_parameter('predict_collisions').value)
        self.predict_vertical=bool(self.get_parameter('predict_vertical').value)
        self.land_sep=float(self.get_parameter('land_separation').value)
        self.diverge_sec=float(self.get_parameter('diverge_sec').value)
        self.diverge_speed=float(self.get_parameter('diverge_speed').value)
        if not (0.10<=self.land_sep<=1.0 and 0.0<=self.diverge_sec<=1.5 and 0.0<self.diverge_speed<=0.40):
            raise ValueError('land_separation must be in [0.10, 1.0] m, diverge_sec in [0, 1.5] s, diverge_speed in (0, 0.40] m/s')
        self.separation_since=None
        self.separation_text=''
        self.pub=self.create_publisher(SwarmCommand,'/swarm/safe_command',10)
        self.status_pub=self.create_publisher(SafetyStatus,'/swarm/safety_status',10)
        self.create_subscription(SwarmState,'/swarm/estimated_state',self.on_state,10)
        self.create_subscription(SwarmCommand,'/swarm/control_request',self.on_request,10)
        self.create_subscription(SwarmReference,'/swarm/reference',self.on_ref,10)
        self.mission_phase='idle'
        self.create_subscription(MissionStatus,'/swarm/mission_status',self.on_mission,10)
        self.create_timer(0.02,self.update)

    def on_state(self,msg): self.state=msg
    def on_request(self,msg): self.request=msg
    def on_ref(self,msg): self.reference=msg
    def on_mission(self,msg): self.mission_phase=msg.phase

    def update(self):
        zero={d:(0.,0.,0.) for d in IDS}
        mode='WAITING';reason='waiting for all streams';flagged=[]
        dist=err=-1.;out=zero
        multiple_sources=self.count_publishers('/swarm/estimated_state')>1
        state_fresh=self.state is not None and 0<=age(self,self.state)<.25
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
               all(0<=age(self,m)<0.25 for m in (self.state,self.request,self.reference)))
        # During the take-off phase the firmware flies a vertical climb from the floor, where the tags are
        # smallest; the bridge lands if vision is gone for 0.6 s there. The latch starts once the climb is over.
        if state_valid:self.invalid_since=None
        elif self.invalid_since is None:self.invalid_since=time.monotonic()
        gap_over=(not state_valid and time.monotonic()-self.invalid_since>self.loss_grace)
        if self.flight_seen and self.landing_reason is None and self.mission_phase!='takeoff':
            if gap_over:
                self.landing_mode='TRACKING_LOSS_LAND'
                self.landing_reason=('multiple estimated-state publishers: latched independent IMU/barometer landing requested'
                                     if multiple_sources else
                                     'vision lost: latched independent IMU/barometer landing requested')
            elif not ready:
                self.landing_mode='CONTROL_LOSS_LAND'
                self.landing_reason='control/reference stream lost: latched onboard landing requested'
        # Separation landing ( only without collision prediction ): measured gap, from take-off on.
        if (not self.predict_collisions and self.landing_reason is None and self.separation_since is None
                and state_valid and self.mission_phase not in ('idle','','landed')):
            pair=closest_pair(states)
            if pair is not None and pair[0]<self.land_sep:
                self.separation_since=time.monotonic()
                self.separation_text=(f'separation {pair[0]:.2f} m < {self.land_sep:.2f} m: {pair[1]} and {pair[2]}')
        diverging=False
        if self.separation_since is not None and self.landing_reason is None:
            if state_valid and time.monotonic()-self.separation_since<self.diverge_sec:
                diverging=True
            else:
                self.landing_mode='SEPARATION_LAND'
                self.landing_reason=self.separation_text+': landing the swarm'
        if self.landing_reason is not None:
            mode=self.landing_mode;reason=self.landing_reason
        elif diverging:
            mode='SEPARATION_DIVERGE';reason=self.separation_text+': moving apart before landing'
            out=diverge_commands(states,self.diverge_speed,zone=max(0.6,2.*self.land_sep))
            pair=closest_pair(states);dist=pair[0] if pair else -1.
        elif ready:
            cmd=command_dict(self.request)
            ref=reference_dict(self.reference)
            mode,reason,out,dist,err=evaluate_safety(
                states,cmd,ref,min_sep=self.min_sep,
                prediction_separation=self.prediction_sep,
                prediction_sec=self.predict_sec,recovery_speed=self.recovery_speed,
                xymax=self.xy_limit,zmax=self.z_limit,predict_collisions=self.predict_collisions,
                predict_vertical=self.predict_vertical)
            if all(self.rectangular_limits):
                from .hardware_envelope import rectangular_problem,rectangular_recovery
                problem=rectangular_problem(states,cmd,ref,self.rectangular_limits,self.predict_sec)
                if problem:
                    # Keep requests that bring the drones back in ( capped ); hold only if they would not.
                    back=(rectangular_recovery(states,cmd,ref,self.rectangular_limits,self.predict_sec,
                                               self.recovery_speed) if mode=='FLIGHT' else None)
                    if back is not None:mode,reason,out='RECOVERY_XY',problem+': steering back toward targets',back
                    else:mode,reason,out='HOLD',problem,zero
            # Latch the loss-landing only once a mission is under way: drones waiting on the floor lose a
            # small tag for a frame now and then, and a latch there blocked every later start.
            if state_valid and mode in ('FLIGHT','RECOVERY_DESCEND','RECOVERY_XY') and self.mission_phase not in ('idle',''):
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

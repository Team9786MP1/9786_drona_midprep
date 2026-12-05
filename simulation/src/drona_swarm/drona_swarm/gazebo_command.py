"""Vision commands and independent onboard landing to Gazebo body commands.

Full attitude comes only from onboard IMU. A preflight-calibrated independent
pressure sensor supports latched vertical landing on lost vision/command
streams. ROS simulation time drives every timeout. Motors are disabled before
first authorization; no motor cutoff is sent after the first enable.
"""
import math
from bisect import insort
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool
from sensor_msgs.msg import Imu, FluidPressure
from drona_interfaces.msg import SwarmCommand, SafetyStatus, AgentCommand
from .core import IDS,clamp_norm
from .common import command_dict,now,age,timestamp,timing_tolerance,xyz
from .gazebo_math import world_velocity_to_body
from .onboard_landing import BarometricLanding, sensor_fresh, validated_attitude


FUTURE_WINDOW=0.05
FUTURE_QUEUE_SIZE=32


class GazeboCommand(Node):
    def __init__(self):
        super().__init__('gazebo_command_adapter')
        self.declare_parameter('max_xy_speed',0.65)
        self.declare_parameter('max_z_speed',0.40)
        self.declare_parameter('command_timeout',0.35)
        self.declare_parameter('imu_timeout',0.35)
        self.declare_parameter('pressure_timeout',0.35)
        self.declare_parameter('landing_speed',0.18)
        # 'swarm': one /swarm/safe_command for every drone (centralized architecture).
        # 'agents': one /drone_<i>/agent_command per drone (hybrid architecture); a drone
        # whose agent goes silent lands on its own, like the firmware on signal loss.
        self.declare_parameter('input_mode','swarm')
        self.input_mode=str(self.get_parameter('input_mode').value)
        if self.input_mode not in ('swarm','agents'):
            raise ValueError("input_mode must be 'swarm' or 'agents'")
        self.agent_cmd={}
        self.max_xy=float(self.get_parameter('max_xy_speed').value)
        self.max_z=float(self.get_parameter('max_z_speed').value)
        self.timeout=float(self.get_parameter('command_timeout').value)
        self.imu_timeout=float(self.get_parameter('imu_timeout').value)
        pressure_timeout=float(self.get_parameter('pressure_timeout').value)
        landing_speed=float(self.get_parameter('landing_speed').value)
        if not (0 < self.imu_timeout <= .35 and 0 < self.timeout <= .5):
            raise ValueError('Invalid command or IMU timeout')
        # The limits above stay capped; only the simulation launch widens them.
        tolerance=timing_tolerance(self)
        self.timeout*=tolerance;self.imu_timeout*=tolerance;pressure_timeout*=tolerance
        self.last_cmd=None
        self.last_imu={}
        self.last_imu_at={}
        self.imu_watermark={}
        self.pressure_watermark={}
        self.pending_imu={d:[] for d in IDS}
        self.pending_pressure={d:[] for d in IDS}
        self.last_clock=None
        self.last_safety=None
        self.last_safety_at=None
        self.landing={d:BarometricLanding(descent_speed=landing_speed,
                         pressure_timeout=pressure_timeout,
                         timeout_cap=.35*tolerance) for d in IDS}
        self.enabled=set()
        # IMPORTANT: never shadow rclpy Node's self.publishers attribute.
        self.cmd_publishers={}
        self.enable_publishers={}
        self.last_enable_at={}
        self.last_disable_at={}
        self.status_pub=self.create_publisher(SafetyStatus,'/swarm/onboard_landing_status',10)
        self.create_subscription(SwarmCommand,'/swarm/safe_command',self.on_command,10)
        self.create_subscription(SafetyStatus,'/swarm/safety_status',self.on_safety,10)
        for i,d in enumerate(IDS,start=1):
            self.cmd_publishers[d]=self.create_publisher(Twist,f'/drone_{i}/cmd_vel',10)
            self.enable_publishers[d]=self.create_publisher(Bool,f'/drone_{i}/enable',10)
            self.create_subscription(Imu,f'/drone_{i}/imu',
                                     lambda m,ident=d:self.on_imu(ident,m),10)
            self.create_subscription(FluidPressure,f'/drone_{i}/air_pressure',
                                     lambda m,ident=d:self.on_pressure(ident,m),10)
            if self.input_mode=='agents':
                self.create_subscription(AgentCommand,f'/drone_{i}/agent_command',
                                         lambda m,ident=d:self.on_agent(ident,m),10)
        self.create_timer(0.02,self.publish)

    def on_command(self,msg):
        self.check_clock(now(self))
        delay=age(self,msg)
        if 0 <= delay<=self.timeout:
            entries=command_dict(msg)
            if set(entries)==set(IDS) and all(all(math.isfinite(a) for a in v)
                                                for v in entries.values()):
                self.last_cmd=msg

    def on_agent(self,ident,msg):
        self.check_clock(now(self))
        if (msg.drone_id==ident and 0<=age(self,msg)<=self.timeout and
                msg.mode in ('IDLE','FLIGHT','HOLD','LAND') and all(math.isfinite(a) for a in xyz(msg.velocity))):
            self.agent_cmd[ident]=msg

    def agent_inputs(self,t,imu_fresh):
        """Per-drone commands and authorization in input_mode 'agents'."""
        cmd,authorized={},{}
        for d in IDS:
            m=self.agent_cmd.get(d)
            fresh=m is not None and 0<=age(self,m)<self.timeout
            ok=imu_fresh[d] and self.landing[d].ready(t)
            if d in self.enabled and (not fresh or m.mode=='LAND' or not ok):
                self.landing[d].start()
            authorized[d]=bool(fresh and m.mode in ('FLIGHT','HOLD') and ok and not self.landing[d].requested)
            cmd[d]=xyz(m.velocity) if authorized[d] else (0.,0.,0.)
        return cmd,authorized

    def check_clock(self,t):
        if self.last_clock is not None and t<self.last_clock:
            self.last_cmd=None
            self.agent_cmd.clear()
            self.last_safety=None
            self.last_safety_at=None
            self.last_imu.clear()
            self.last_imu_at.clear()
            self.imu_watermark.clear()
            self.pressure_watermark.clear()
            for ident in IDS:
                self.pending_imu[ident].clear()
                self.pending_pressure[ident].clear()
                self.landing[ident].reset_clock()
            self.last_enable_at.clear()
            self.last_disable_at.clear()
            if self.enabled:
                self.start_landing()
        self.last_clock=t

    def queue_future(self,queue,stamp,value):
        # Keep the nearest bounded set of future samples in capture order.
        if any(item[0]==stamp for item in queue):
            return
        insort(queue,(stamp,value))
        if len(queue)>FUTURE_QUEUE_SIZE:
            queue.pop()

    def accept_imu(self,ident,stamp,orientation,t):
        if (sensor_fresh(t,stamp,self.imu_timeout) and
                stamp>self.imu_watermark.get(ident,-math.inf)):
            self.last_imu[ident]=orientation
            self.last_imu_at[ident]=stamp
            self.imu_watermark[ident]=stamp

    def accept_pressure(self,ident,stamp,pressure,t):
        if (sensor_fresh(t,stamp,self.landing[ident].pressure_timeout) and
                stamp>self.pressure_watermark.get(ident,-math.inf)):
            if self.landing[ident].observe_pressure(pressure,stamp):
                self.pressure_watermark[ident]=stamp

    def drain_future(self,t):
        for ident in IDS:
            queue=self.pending_imu[ident]
            while queue and round(queue[0][0]*1e9)<=round(t*1e9):
                stamp,value=queue.pop(0)
                self.accept_imu(ident,stamp,value,t)
            queue=self.pending_pressure[ident]
            while queue and round(queue[0][0]*1e9)<=round(t*1e9):
                stamp,value=queue.pop(0)
                self.accept_pressure(ident,stamp,value,t)

    def on_imu(self,ident,msg):
        t=now(self)
        self.check_clock(t)
        self.drain_future(t)
        stamp=timestamp(msg.header.stamp)
        if not math.isfinite(stamp):
            self.last_imu.pop(ident,None)
            self.last_imu_at.pop(ident,None)
            self.pending_imu[ident].clear()
            return
        if stamp<self.imu_watermark.get(ident,-math.inf):
            return
        q=msg.orientation
        try:
            orientation=validated_attitude((q.x,q.y,q.z,q.w),msg.orientation_covariance)
        except ValueError:
            self.last_imu.pop(ident,None)
            self.last_imu_at.pop(ident,None)
            self.pending_imu[ident].clear()
            self.imu_watermark[ident]=stamp
            return
        lead_ns=round(stamp*1e9)-round(t*1e9)
        if lead_ns<=0:
            self.accept_imu(ident,stamp,orientation,t)
        elif lead_ns<=round(FUTURE_WINDOW*1e9):
            self.queue_future(self.pending_imu[ident],stamp,orientation)

    def on_pressure(self,ident,msg):
        t=now(self)
        self.check_clock(t)
        self.drain_future(t)
        stamp=timestamp(msg.header.stamp)
        if not math.isfinite(stamp):
            self.landing[ident].observe_pressure(float('nan'),t)
            self.pending_pressure[ident].clear()
            return
        if stamp<self.pressure_watermark.get(ident,-math.inf):
            return
        pressure=float(msg.fluid_pressure)
        if not math.isfinite(pressure) or not 30000<pressure<120000:
            self.landing[ident].observe_pressure(float('nan'),t)
            self.pending_pressure[ident].clear()
            self.pressure_watermark[ident]=stamp
            return
        lead_ns=round(stamp*1e9)-round(t*1e9)
        if lead_ns<=0:
            self.accept_pressure(ident,stamp,pressure,t)
        elif lead_ns<=round(FUTURE_WINDOW*1e9):
            self.queue_future(self.pending_pressure[ident],stamp,pressure)

    def start_landing(self):
        for helper in self.landing.values():helper.start()

    def on_safety(self,msg):
        self.check_clock(now(self))
        if not 0<=age(self,msg)<self.timeout:
            return
        self.last_safety=msg
        self.last_safety_at=now(self)-age(self,msg)
        if msg.mode in ('TRACKING_LOSS_LAND','CONTROL_LOSS_LAND'):
            self.start_landing()

    def publish(self):
        t=now(self)
        self.check_clock(t)
        self.drain_future(t)
        imu_fresh={d:(d in self.last_imu and
                     sensor_fresh(t,self.last_imu_at[d],self.imu_timeout)) for d in IDS}
        ready=all(imu_fresh[d] and self.landing[d].ready(t) for d in IDS)
        if self.input_mode=='agents':
            cmd,authorized=self.agent_inputs(t,imu_fresh)
        else:
            cmd={d:(0.,0.,0.) for d in IDS}
            command_fresh=self.last_cmd is not None and 0<=age(self,self.last_cmd)<self.timeout
            if command_fresh:
                cmd=command_dict(self.last_cmd)
            safety_fresh=(self.last_safety_at is not None and
                          0<=t-self.last_safety_at<self.timeout)
            if self.enabled and (not command_fresh or not safety_fresh):
                self.start_landing()
            if self.enabled and not ready:
                # Returning sensors must not resume a mission whose independent
                # fallback was unavailable during flight.
                self.start_landing()
            flight_authorized=(safety_fresh and self.last_safety.mode in ('FLIGHT','RECOVERY_DESCEND')
                               and command_fresh and ready)
            authorized={d:flight_authorized for d in IDS}
        modes={}
        for d in IDS:
            # Preflight requires an independent calibrated fallback on all four
            # aircraft. Once enabled, never cut thrust to request a landing.
            # Gazebo's velocity controller is active by default: zero Twist
            # alone can hover above the pad and corrupt ground calibration.
            if (d not in self.enabled and not authorized[d] and
                    t-self.last_disable_at.get(d,-1e9)>=1.0):
                self.enable_publishers[d].publish(Bool(data=False))
                self.last_disable_at[d]=t
            if (imu_fresh[d] and (d in self.enabled or authorized[d]) and
                    t - self.last_enable_at.get(d, -1e9) >= 1.0):
                self.enable_publishers[d].publish(Bool(data=True))
                self.enabled.add(d)
                self.last_enable_at[d] = t
            out=Twist()
            v=cmd[d] if authorized[d] else (0.,0.,0.)
            if self.landing[d].requested:
                if imu_fresh[d] and d in self.enabled:
                    v,modes[d]=self.landing[d].command(t)
                else:
                    self.landing[d].near_floor_since=None
                    v=(0.,0.,0.);modes[d]='LANDING_SENSOR_HOLD'
            if imu_fresh[d]:
                xy=clamp_norm(v[:2],self.max_xy)
                z=max(-self.max_z,min(self.max_z,v[2]))
                try:
                    body=world_velocity_to_body(xy+(z,),self.last_imu[d])
                except ValueError:
                    body=(0.,0.,0.)
                out.linear.x=float(body[0]);out.linear.y=float(body[1]);out.linear.z=float(body[2])
            self.cmd_publishers[d].publish(out)
        status=SafetyStatus()
        status.header.stamp=self.get_clock().now().to_msg()
        status.header.frame_id='map'
        status.safe=bool(ready and not modes)
        problems={}
        for d in IDS:
            reasons=[]
            if d not in self.last_imu_at:
                reasons.append('IMU missing or invalid')
            elif not imu_fresh[d]:
                reasons.append('IMU stale')
            helper=self.landing[d]
            if helper.last_pressure_at is None:
                reasons.append('pressure missing or invalid')
            elif not sensor_fresh(t,helper.last_pressure_at,helper.pressure_timeout):
                reasons.append('pressure stale')
            if helper.ground_pressure is None:
                reasons.append('pressure calibration incomplete')
            if reasons:
                problems[d]=', '.join(reasons)
        if modes:
            status.mode=('LANDING_SENSOR_HOLD' if 'LANDING_SENSOR_HOLD' in modes.values()
                         else 'ONBOARD_LANDED' if all(m=='ONBOARD_LANDED' for m in modes.values())
                         else 'ONBOARD_LANDING')
            status.reason='; '.join(f'{d}: {m}'+
                (f' ({problems[d]})' if d in problems else '')
                for d,m in modes.items())+'; motors remain enabled'
        else:
            status.mode='ONBOARD_READY' if ready else 'ONBOARD_NOT_READY'
            status.reason=('ground pressure calibrated; IMU and pressure fresh' if ready else
                           '; '.join(f'{d}: {problem}' for d,problem in problems.items()))
        status.min_separation=-1.;status.tracking_rmse=-1.
        status.flagged_ids=[d for d in IDS if not imu_fresh[d] or not self.landing[d].ready(t)]
        self.status_pub.publish(status)


def main():
    rclpy.init()
    node=GazeboCommand()
    try:rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()

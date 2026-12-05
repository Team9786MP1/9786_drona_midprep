"""Manually authorized MoM missions: takeoff, stabilize, Y-wave or orbit/Z-wave.

Do not auto-start flight. Requires fresh valid estimates for every drone.
Sim-only model. Ring radius and wave amplitude are ROS parameters that can be
changed during flight; the reference slews to new values at a bounded rate.
"""
import json
import math
import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from drona_interfaces.msg import SwarmState, SwarmReference, MissionStatus, SafetyStatus
from .core import (IDS, MAX_RING_RADIUS, MAX_WAVE_AMPLITUDE, RING_SEPARATION,
                   default_ring_radius, in_arena, land_reference, line_shape,
                   line_circle_reference, min_ring_radius, staged_reference)

KINDS = ('line', 'circle', 'circle_rotating_wave', 'circle_orbit', 'line_circle_wave')

RADIUS_RATE = 0.08      # m/s, radial slew of a live radius change
AMPLITUDE_RATE = 0.05   # m/s, slew of a live amplitude change
from .common import now, age, state_dict, new_reference
from .safety_math import assess_reference_trajectory


class Mission(Node):
    def __init__(self):
        super().__init__('swarm_mission')
        self.declare_parameter('initial_mission', 'line')
        self.declare_parameter('auto_start', False)
        self.declare_parameter('spacing_scale',1.0)
        self.declare_parameter('altitude',1.10)
        self.declare_parameter('preflight_min_separation',.56)
        self.declare_parameter('xy_limit',1.26)
        self.declare_parameter('z_limit',3.048)
        self.declare_parameter('hardware_envelope',[0.0,0.0,0.0])
        self.hardware_envelope=list(self.get_parameter('hardware_envelope').value)
        self.declare_parameter('require_onboard_ready',False)
        self.declare_parameter('circle_radius',-1.0)   # <=0 selects the size-dependent default
        self.declare_parameter('wave_amplitude',0.10)
        self.declare_parameter('wave_period',10.0)
        self.declare_parameter('line_wave_sec',20.0)
        # Hover after take-off and line-to-formation move ( s ). 4 Dec: shorter phases start the circle sooner.
        self.declare_parameter('settle_sec',3.0)
        self.declare_parameter('transition_sec',6.0)
        # Circle angular speed ( rad/s ). 0.2 takes 33 s per turn and looks stationary in a short flight.
        self.declare_parameter('circle_omega',0.20)
        self.circle_omega=float(self.get_parameter('circle_omega').value)
        if not 0.1<=self.circle_omega<=0.4:
            raise ValueError('circle_omega must be in [0.1, 0.4] rad/s')
        self.settle_sec=float(self.get_parameter('settle_sec').value)
        self.transition_sec=float(self.get_parameter('transition_sec').value)
        if not (0.5<=self.settle_sec<=3.0 and 2.0<=self.transition_sec<=6.0):
            raise ValueError('settle_sec must be in [0.5, 3] s and transition_sec in [2, 6] s')
        self.require_onboard_ready=bool(self.get_parameter('require_onboard_ready').value)
        self.spacing_scale=float(self.get_parameter('spacing_scale').value)
        self.altitude=float(self.get_parameter('altitude').value)
        self.preflight_min_separation=float(self.get_parameter('preflight_min_separation').value)
        self.xy_limit=float(self.get_parameter('xy_limit').value)
        self.z_limit=float(self.get_parameter('z_limit').value)
        if not (.8<=self.spacing_scale<=1.0 and .3<=self.altitude<=2.8):
            raise ValueError('Mission spacing_scale or altitude outside supported envelope')
        self.kind=str(self.get_parameter('initial_mission').value)
        if self.kind not in KINDS:
            raise ValueError('initial_mission must be one of '+', '.join(KINDS))
        self.auto_start=bool(self.get_parameter('auto_start').value)
        n=len(IDS)
        self.radius_min=max(0.30,math.ceil(min_ring_radius(n)*100)/100)
        self.radius_max=MAX_RING_RADIUS
        self.radius_default=max(self.radius_min,default_ring_radius(n,self.spacing_scale))
        requested=float(self.get_parameter('circle_radius').value)
        self.radius_target=self.radius_default if requested<=0 else requested
        self.amplitude_target=float(self.get_parameter('wave_amplitude').value)
        self.period_target=float(self.get_parameter('wave_period').value)
        self.line_wave_target=float(self.get_parameter('line_wave_sec').value)
        if not 6.0<=self.line_wave_target<=120.0:
            raise ValueError('line_wave_sec must be between 6 and 120 s')
        self.line_wave=self.line_wave_target
        problem=self.check_geometry(self.radius_target,self.amplitude_target,self.period_target)
        if problem:raise ValueError(problem)
        self.radius=self.radius_target
        self.amplitude=self.amplitude_target
        self.period=self.period_target
        self.radius_rate=0.0
        self.last_tick=None
        self.add_on_set_parameters_callback(self.on_parameters)
        self.config_pub=self.create_publisher(String,'/swarm/mission_config',10)
        self.create_timer(0.5,self.publish_config)
        self.constructed_at=now(self)
        self.last_state=None
        self.last_onboard=None
        self.started_at=None
        self.start_positions=None
        self.start_velocities=None
        self.hold_positions=None
        self.phase='idle'
        self.emergency_landing=False
        self.start_rejection_reason=''
        self.pub=self.create_publisher(SwarmReference,'/swarm/reference',10)
        self.status_pub=self.create_publisher(MissionStatus,'/swarm/mission_status',10)
        self.create_subscription(SwarmState,'/swarm/estimated_state',self.on_state,10)
        self.create_subscription(SafetyStatus,'/swarm/safety_status',self.on_safety,10)
        self.create_subscription(SafetyStatus,'/swarm/onboard_landing_status',self.on_onboard,10)
        self.create_service(SetBool,'/mission/select_circle',self.select)
        self.create_service(Trigger,'/mission/select_orbit',self.select_orbit)
        self.create_service(Trigger,'/mission/select_rotating_circle_wave',self.select_rotating_circle_wave)
        self.create_service(Trigger,'/mission/select_line_circle_wave',self.select_line_circle_wave)
        self.create_service(Trigger,'/mission/start',self.start_service)
        self.create_service(Trigger,'/mission/stop',self.stop_service)
        self.create_service(Trigger,'/mission/land',self.land_service)
        self.create_timer(0.05,self.update)

    def on_state(self,msg):
        self.last_state=msg

    def on_safety(self,msg):
        if (0<=age(self,msg)<.35 and
                msg.mode in ('TRACKING_LOSS_LAND','CONTROL_LOSS_LAND')):
            self.emergency_landing=True
            self.started_at=None
            self.hold_positions=None
            self.phase='emergency_landing'

    def on_onboard(self,msg):
        self.last_onboard=msg
        if (0<=age(self,msg)<.35 and
                msg.mode in ('ONBOARD_LANDING','ONBOARD_LANDED','LANDING_SENSOR_HOLD')):
            self.emergency_landing=True
            self.started_at=None
            self.hold_positions=None
            self.phase='emergency_landing'

    def ready(self):
        if self.count_publishers('/swarm/estimated_state')>1:
            return False
        if self.require_onboard_ready and not (
                self.last_onboard is not None and 0<=age(self,self.last_onboard)<.35 and
                self.last_onboard.mode=='ONBOARD_READY' and self.last_onboard.safe):
            return False
        if self.last_state is None or not (0 <= age(self,self.last_state)<0.25):
            return False
        ids=[item.drone_id for item in self.last_state.drones]
        if len(ids)!=len(IDS) or set(ids)!=set(IDS):
            return False
        s=state_dict(self.last_state)
        return (set(s)==set(IDS) and all(s[d]['valid'] and math.isfinite(s[d].get('confidence',1.)) and all(
            math.isfinite(v) for v in s[d]['p']+s[d]['v']) for d in IDS))

    def start(self):
        if self.started_at is not None or self.phase == 'hold':
            self.start_rejection_reason='mission already active; land and restart for the next attempt'
            return False
        if self.emergency_landing or not self.ready():
            self.start_rejection_reason='landing latched or estimates/onboard readiness unavailable'
            return False
        s=state_dict(self.last_state)
        # Do not authorize takeoff when already outside the flight envelope.
        # Drones on the floor read z within a few cm of 0, either sign: allow the same 0.10 m as the bridge's ground check.
        if any(not in_arena(p['p'],xy=self.xy_limit,zmin=-0.10,zmax=self.z_limit) for p in s.values()):
            self.start_rejection_reason='state outside flight arena'
            return False
        positions=[s[d]['p'] for d in IDS]
        self.radius,self.amplitude,self.period=self.radius_target,self.amplitude_target,self.period_target
        self.line_wave=self.line_wave_target
        accepted,reason=assess_reference_trajectory(
            self.kind,positions,altitude=self.altitude,spacing_scale=self.spacing_scale,
            min_separation=self.preflight_min_separation,xy_limit=self.xy_limit,z_limit=self.z_limit,
            wave_amplitude=self.amplitude,radius=self.radius,wave_period=self.period,
            line_wave_sec=self.line_wave)
        if not accepted:
            self.start_rejection_reason=reason
            return False
        self.start_rejection_reason=''
        self.start_positions=positions
        self.started_at=now(self)
        self.phase='takeoff'
        self.get_logger().info(f'Starting staged {self.kind} mission')
        return True

    def select(self,request,response):
        if self.started_at is not None or self.phase == 'hold':
            response.success=False;response.message='Start rejected: mission already active'
            return response
        self.kind='circle' if request.data else 'line'
        response.success=self.start()
        response.message=('Staged '+self.kind+' mission started' if response.success
                          else 'Start rejected: '+self.start_rejection_reason)
        return response

    def select_orbit(self,request,response):
        if self.started_at is not None or self.phase == 'hold':
            response.success=False;response.message='Start rejected: mission already active'
            return response
        self.kind='circle_orbit'
        response.success=self.start()
        response.message='Orbit-only mission started' if response.success else 'Start rejected: '+self.start_rejection_reason
        return response

    def select_line_circle_wave(self,request,response):
        if self.started_at is not None or self.phase == 'hold':
            response.success=False;response.message='Start rejected: mission already active'
            return response
        self.kind='line_circle_wave'
        response.success=self.start()
        response.message=('Line wave, then circle wave started' if response.success
                          else 'Start rejected: '+self.start_rejection_reason)
        return response

    def select_rotating_circle_wave(self,request,response):
        if self.started_at is not None or self.phase == 'hold':
            response.success=False;response.message='Start rejected: mission already active'
            return response
        # Compatibility service for the original name of MoM Task 2.
        self.kind='circle_rotating_wave'
        response.success=self.start()
        response.message=('Rotating circle+wave started (MoM Task 2)' if response.success
                          else 'Start rejected: '+self.start_rejection_reason)
        return response

    def start_service(self,request,response):
        response.success=self.start()
        response.message='Mission started' if response.success else 'Start rejected: '+self.start_rejection_reason
        return response

    def stop_service(self,request,response):
        if self.emergency_landing:
            response.success=False
            response.message='Onboard landing remains latched until nodes restart after touchdown'
            return response
        if not self.emergency_landing and self.ready():
            s=state_dict(self.last_state)
            self.hold_positions=[s[d]['p'] for d in IDS]
            self.phase='hold'
            self.started_at=None
            response.success=True
            response.message='Hold targets captured; DOES NOT land or disarm'
        else:
            self.phase='idle'
            self.started_at=None
            response.success=False
            response.message='Localization unavailable; safety supervisor will command zero velocities'
        return response

    def land_service(self,request,response):
        if self.emergency_landing or not self.ready():
            response.success=False
            response.message='Cannot generate a feedback landing without valid localization'
            return response
        s=state_dict(self.last_state)
        self.start_positions=[s[d]['p'] for d in IDS]
        self.start_velocities=[s[d]['v'] for d in IDS]
        self.started_at=now(self)
        self.phase='landing'
        response.success=True
        response.message='Controlled descent requested; no motor disarm is performed'
        return response

    # ---------------- live geometry ----------------
    def check_geometry(self,radius,amplitude,period):
        n=len(IDS)
        if not all(math.isfinite(v) for v in (radius,amplitude,period)):
            return 'values must be finite'
        if not self.radius_min-1e-9<=radius<=self.radius_max+1e-9:
            return (f'radius must be between {self.radius_min:.2f} and {self.radius_max:.2f} m for {n} drones '
                    f'(neighbours need at least {RING_SEPARATION:.2f} m)')
        if not 0.0<=amplitude<=MAX_WAVE_AMPLITUDE:
            return f'wave amplitude must be between 0 and {MAX_WAVE_AMPLITUDE:.2f} m'
        if amplitude>=self.altitude-0.10:
            return 'wave amplitude would take the drones too close to the floor'
        if not 4.0<=period<=30.0:
            return 'wave period must be between 4 and 30 s'
        if any(self.hardware_envelope):
            from .hardware_envelope import geometry_error
            from .core import TRANSFER_STAGGER
            problem=geometry_error(radius,amplitude,self.altitude,self.spacing_scale,self.hardware_envelope,n=len(IDS),stagger=TRANSFER_STAGGER)
            if problem:return problem
        return ''

    def on_parameters(self,params):
        values={p.name:p.value for p in params}
        if not {'circle_radius','wave_amplitude','wave_period','line_wave_sec'} & set(values):
            return SetParametersResult(successful=True)
        if 'line_wave_sec' in values:
            try:
                line_wave=float(values['line_wave_sec'])
            except (TypeError,ValueError):
                return SetParametersResult(successful=False,reason='numeric values required')
            if not (math.isfinite(line_wave) and 6.0<=line_wave<=120.0):
                return SetParametersResult(successful=False,reason='line wave time must be between 6 and 120 s')
            if len(values)==1:
                self.line_wave_target=line_wave
                if self.started_at is None:self.line_wave=line_wave
                return SetParametersResult(successful=True)
        try:
            radius=float(values.get('circle_radius',self.radius_target))
            amplitude=float(values.get('wave_amplitude',self.amplitude_target))
            period=float(values.get('wave_period',self.period_target))
        except (TypeError,ValueError):
            return SetParametersResult(successful=False,reason='numeric values required')
        if radius<=0:radius=self.radius_default
        problem=self.check_geometry(radius,amplitude,period)
        if problem:
            return SetParametersResult(successful=False,reason=problem)
        self.radius_target,self.amplitude_target=radius,amplitude
        if 'wave_period' in values:
            self.period_target=period
        if 'line_wave_sec' in values:
            self.line_wave_target=float(values['line_wave_sec'])
            if self.started_at is None:self.line_wave=self.line_wave_target
        flying=self.started_at is not None and self.phase not in ('landing','landed')
        if not flying:
            self.radius,self.amplitude,self.period=radius,amplitude,self.period_target
        self.get_logger().info(f'Geometry target: radius {radius:.2f} m, amplitude {amplitude:.2f} m'
                               +('' if flying else f', period {self.period_target:.1f} s'))
        return SetParametersResult(successful=True)

    def slew_geometry(self):
        t=now(self)
        dt=0.0 if self.last_tick is None else max(0.0,min(0.2,t-self.last_tick))
        self.last_tick=t
        dr=self.radius_target-self.radius
        step=RADIUS_RATE*dt
        if self.phase not in ('circle_wave','rotating_circle_wave','orbit','orbit_ramp'):
            # The approved transition into the ring used the start radius; a new
            # radius is applied gradually once the drones are on the ring.
            self.radius_rate=0.0
        elif abs(dr)<=step:
            self.radius_rate=dr/dt if dt>0 and dr else 0.0
            self.radius=self.radius_target
        else:
            self.radius+=math.copysign(step,dr)
            self.radius_rate=math.copysign(RADIUS_RATE,dr)
        da=self.amplitude_target-self.amplitude
        astep=AMPLITUDE_RATE*dt
        self.amplitude=self.amplitude_target if abs(da)<=astep else self.amplitude+math.copysign(astep,da)

    def publish_config(self):
        n=len(IDS)
        line_spacing=line_shape(n,spacing_scale=self.spacing_scale)[2]
        msg=String()
        msg.data=json.dumps({
            'num_drones':n,'mission':self.kind,'phase':self.phase,
            'radius':{'target':self.radius_target,'current':self.radius,'min':self.radius_min,
                      'max':self.radius_max,'default':self.radius_default},
            'amplitude':{'target':self.amplitude_target,'current':self.amplitude,'min':0.0,
                         'max':MAX_WAVE_AMPLITUDE},
            'period':{'target':self.period_target,'current':self.period,'min':4.0,'max':30.0},
            'line_wave':{'target':self.line_wave_target,'current':self.line_wave,'min':6.0,'max':120.0},
            'line_available':True,'line_rows':1 if n<=5 else 2,
            'line_spacing':line_spacing,'altitude':self.altitude})
        self.config_pub.publish(msg)

    def update(self):
        if (self.auto_start and self.phase=='idle' and
                now(self)-self.constructed_at>2 and self.ready()):
            self.start()
        elapsed=max(0.,now(self)-self.started_at) if self.started_at is not None else 0.
        if self.phase=='hold' and self.hold_positions is not None:
            pos,vel=self.hold_positions,[(0.,0.,0.)]*len(IDS)
        elif self.started_at is not None and self.phase in ('landing','landed'):
            pos,vel,self.phase=land_reference(elapsed,self.start_positions,self.start_velocities)
        elif self.started_at is not None:
            self.slew_geometry()
            if self.kind=='line_circle_wave':
                pos,vel,self.phase=line_circle_reference(
                    elapsed,self.start_positions,altitude=self.altitude,spacing_scale=self.spacing_scale,
                    radius=self.radius,wave_amplitude=self.amplitude,wave_period=self.period,
                    line_wave_sec=self.line_wave)
            else:
                pos,vel,self.phase=staged_reference(self.kind,elapsed,self.start_positions,
                                                   altitude=self.altitude,spacing_scale=self.spacing_scale,
                                                   radius=self.radius,wave_amplitude=self.amplitude,
                                                   wave_period=self.period,settle_sec=self.settle_sec,
                                                   transition_sec=self.transition_sec,omega=self.circle_omega)
            ring_phase=self.phase in ('circle_wave','rotating_circle_wave','orbit','orbit_ramp')
            if self.kind!='line' and ring_phase and abs(self.radius_rate)>0:
                # Feed-forward of the radial motion of a live radius change.
                vel=[(v[0]+self.radius_rate*p[0]/max(math.hypot(p[0],p[1]),1e-6),
                      v[1]+self.radius_rate*p[1]/max(math.hypot(p[0],p[1]),1e-6),v[2])
                     for p,v in zip(pos,vel)]
        else:
            pos,vel=None,None
        if pos is not None:
            self.pub.publish(new_reference(self,self.kind,pos,vel))
        status=MissionStatus()
        status.header.stamp=self.get_clock().now().to_msg()
        status.header.frame_id='map'
        status.phase=self.phase
        status.mission=self.kind
        status.elapsed_sec=float(elapsed)
        status.ready=self.ready()
        status.reason=('latched onboard landing; restart nodes only after checking touchdown' if self.emergency_landing
                       else 'nominal' if status.ready else 'awaiting valid vision')
        self.status_pub.publish(status)


def main():
    rclpy.init()
    node=Mission()
    try:rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()

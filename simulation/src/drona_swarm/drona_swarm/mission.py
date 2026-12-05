"""Manually authorized MoM missions: takeoff, stabilize, Y-wave or orbit/Z-wave.

Do not auto-start flight. Requires fresh valid estimates for every drone.
Sim-only model. Ring radius and wave amplitude are ROS parameters that can be
changed during flight; the reference slews to new values at a bounded rate.

architecture:=hybrid makes this node the coordinator of the drone agents: every
command (start, stop, land) becomes a MissionPlan on /swarm/mission_plan,
republished at 5 Hz as a heartbeat. The agents fly the plan themselves and keep
flying it if this node stops. A start needs every agent to report READY, and the
formation geometry cannot be changed in flight (every agent must compute the same
reference from the plan).
"""
import json
import math
import time
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from drona_interfaces.msg import (SwarmState, SwarmReference, MissionStatus, SafetyStatus,
                                  MissionPlan, PeerState)
FLOOR_TOLERANCE = 0.10    # m below z = 0 accepted at the start (camera height error on the floor)
from .core import (IDS, WAVE_PERIOD, MAX_RING_RADIUS, MAX_WAVE_AMPLITUDE, RING_SEPARATION,
                   default_ring_radius, in_arena, land_reference, line_shape,
                   line_circle_reference, min_ring_radius, staged_reference)

KINDS = ('line', 'circle', 'circle_rotating_wave', 'circle_orbit', 'line_circle_wave')

RADIUS_RATE = 0.08      # m/s, radial slew of a live radius change
AMPLITUDE_RATE = 0.05   # m/s, slew of a live amplitude change
from .common import now, age, state_dict, new_reference, timing_tolerance, point, vector

PEER_QOS = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
PLAN_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL)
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
        self.declare_parameter('require_onboard_ready',False)
        self.declare_parameter('circle_radius',-1.0)   # <=0 selects the size-dependent default
        self.declare_parameter('wave_amplitude',0.10)
        self.declare_parameter('wave_period',WAVE_PERIOD)
        self.declare_parameter('line_wave_sec',20.0)
        self.declare_parameter('architecture','central')     # central | hybrid
        self.declare_parameter('agent_timeout',1.0)
        self.architecture=str(self.get_parameter('architecture').value)
        if self.architecture not in ('central','hybrid'):
            raise ValueError("architecture must be 'central' or 'hybrid'")
        self.hybrid=self.architecture=='hybrid'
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
        tolerance=timing_tolerance(self)
        self.state_fresh=.25*tolerance;self.status_fresh=.35*tolerance
        self.start_rejection_reason=''
        # Hybrid coordinator state. Plan ids start from the clock so that a
        # restarted coordinator never reuses an id the agents have already flown.
        self.agent_timeout=float(self.get_parameter('agent_timeout').value)*tolerance
        self.agents={}
        self.plan_id=(int(time.time())%100000)*1000
        self.plan=None
        self.plan_pub=self.create_publisher(MissionPlan,'/swarm/mission_plan',PLAN_QOS)
        if self.hybrid:
            self.create_subscription(PeerState,'/swarm/peer_state',self.on_peer,PEER_QOS)
            self.create_timer(0.2,self.publish_plan)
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
        if (0<=age(self,msg)<self.status_fresh and
                msg.mode in ('TRACKING_LOSS_LAND','CONTROL_LOSS_LAND')):
            self.emergency_landing=True
            self.started_at=None
            self.hold_positions=None
            self.phase='emergency_landing'

    def on_onboard(self,msg):
        self.last_onboard=msg
        if self.hybrid:
            return     # the agents decide on landings; see agent_summary()
        if (0<=age(self,msg)<self.status_fresh and
                msg.mode in ('ONBOARD_LANDING','ONBOARD_LANDED','LANDING_SENSOR_HOLD')):
            self.emergency_landing=True
            self.started_at=None
            self.hold_positions=None
            self.phase='emergency_landing'

    # ---------------- hybrid coordinator ----------------
    def on_peer(self,msg):
        self.agents[msg.drone_id]=(msg,now(self))

    def live_agents(self):
        t=now(self)
        return {d:m for d,(m,at) in self.agents.items() if d in IDS and 0<=t-at<self.agent_timeout}

    def agents_ready(self):
        live=self.live_agents()
        waiting=[d for d in IDS if d not in live or live[d].mode!='READY']
        return not waiting,waiting

    def set_plan(self,command,positions,velocities,start_time):
        self.plan_id+=1
        self.plan={'plan_id':self.plan_id,'command':command,'kind':self.kind,'start_time':float(start_time),
                   'positions':[tuple(map(float,p)) for p in positions],
                   'velocities':[tuple(map(float,v)) for v in velocities]}
        self.get_logger().info(f'Plan {self.plan_id}: {command}'+(f' {self.kind}' if command=='FLY' else ''))
        self.publish_plan()

    def publish_plan(self):
        msg=MissionPlan()
        msg.header.stamp=self.get_clock().now().to_msg()
        msg.header.frame_id='map'
        msg.drone_ids=list(IDS)
        msg.altitude,msg.spacing_scale=float(self.altitude),float(self.spacing_scale)
        msg.radius,msg.wave_amplitude=float(self.radius),float(self.amplitude)
        msg.wave_period,msg.line_wave_sec=float(self.period),float(self.line_wave)
        if self.plan is None:
            msg.plan_id,msg.command,msg.kind=0,'IDLE',self.kind
            msg.start_positions=[point((0.,0.,0.)) for _ in IDS]
            msg.start_velocities=[vector((0.,0.,0.)) for _ in IDS]
        else:
            msg.plan_id,msg.command,msg.kind=self.plan['plan_id'],self.plan['command'],self.plan['kind']
            msg.start_time=self.plan['start_time']
            msg.start_positions=[point(p) for p in self.plan['positions']]
            msg.start_velocities=[vector(v) for v in self.plan['velocities']]
        self.plan_pub.publish(msg)

    def agent_summary(self):
        """Follow what the agents decided: a swarm LAND or an emergency landing
        ends the mission; a swarm HOLD shows as hold. Returns a status text."""
        live=self.live_agents()
        if self.plan is None:
            return 'agents: '+', '.join(f'{d} {live[d].mode}' if d in live else f'{d} silent' for d in IDS)
        mine={d:m for d,m in live.items() if m.plan_id==self.plan['plan_id']}
        emergency=[d for d,m in mine.items() if m.mode=='EMERGENCY' or m.intent=='LAND']
        holding=[d for d,m in mine.items() if m.intent=='HOLD']
        if emergency and not self.emergency_landing and self.phase not in ('idle','landed'):
            self.emergency_landing=True
            self.started_at=None
            self.hold_positions=None
            self.phase='emergency_landing'
            self.get_logger().error('Agents are landing: '+'; '.join(f'{d}: {mine[d].reason}' for d in emergency))
        elif (holding and not self.emergency_landing and self.phase not in ('hold','landing','landed')
              and self.plan['command']=='FLY'):
            self.hold_positions=[(live[d].position.x,live[d].position.y,live[d].position.z)
                                 if d in live else (0.,0.,0.) for d in IDS]
            self.phase='hold'
            self.started_at=None
            self.get_logger().warn('Agents latched HOLD: '+mine[holding[0]].reason+
                                   ' (land with /mission/land)')
        return 'agents: '+', '.join(f'{d} {live[d].mode}' if d in live else f'{d} silent' for d in IDS)

    def agent_clock(self):
        """Average shared plan clock of the agents flying the current FLY plan."""
        if self.plan is None or self.plan['command']!='FLY':
            return None
        clocks=[m.plan_clock for m in self.live_agents().values()
                if m.plan_id==self.plan['plan_id'] and m.mode=='FLYING']
        return sum(clocks)/len(clocks) if clocks else None

    def ready(self):
        if self.count_publishers('/swarm/estimated_state')>1:
            return False
        if self.hybrid and not self.agents_ready()[0]:
            return False
        if self.require_onboard_ready and not (
                self.last_onboard is not None and 0<=age(self,self.last_onboard)<self.status_fresh and
                self.last_onboard.mode=='ONBOARD_READY' and self.last_onboard.safe):
            return False
        if self.last_state is None or not (0 <= age(self,self.last_state)<self.state_fresh):
            return False
        ids=[item.drone_id for item in self.last_state.drones]
        if len(ids)!=len(IDS) or set(ids)!=set(IDS):
            return False
        s=state_dict(self.last_state)
        return (set(s)==set(IDS) and all(s[d]['valid'] and math.isfinite(s[d].get('confidence',1.)) and all(
            math.isfinite(v) for v in s[d]['p']+s[d]['v']) for d in IDS))

    def start(self):
        if self.hybrid and not self.emergency_landing:
            ok,waiting=self.agents_ready()
            if not ok:
                self.start_rejection_reason='drone agents not READY: '+', '.join(waiting)
                return False
        if self.emergency_landing or not self.ready():
            self.start_rejection_reason='landing latched or estimates/onboard readiness unavailable'
            return False
        s=state_dict(self.last_state)
        # Do not authorize takeoff when already outside the flight envelope.
        # A drone standing on the floor may read a few cm below zero: a camera
        # measures height least well, WhyCon (height from the ring's size) most of
        # all. Down to FLOOR_TOLERANCE is accepted, as the drone agents do.
        outside=[d for d in IDS if not in_arena(s[d]['p'],xy=self.xy_limit,zmin=-FLOOR_TOLERANCE,zmax=self.z_limit)]
        if outside:
            self.start_rejection_reason='state outside flight arena: '+', '.join(
                '%s at (%.2f, %.2f, %.2f)'%((d,)+tuple(s[d]['p'])) for d in outside)+(
                ' (a drone on the floor must read above z = -%.2f m)'%FLOOR_TOLERANCE
                if any(s[d]['p'][2]<-FLOOR_TOLERANCE for d in outside) else '')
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
        if self.hybrid:
            self.set_plan('FLY',positions,[(0.,0.,0.)]*len(IDS),self.started_at)
        return True

    def select(self,request,response):
        self.kind='circle' if request.data else 'line'
        response.success=self.start()
        response.message=('Staged '+self.kind+' mission started' if response.success
                          else 'Start rejected: '+self.start_rejection_reason)
        return response

    def select_orbit(self,request,response):
        self.kind='circle_orbit'
        response.success=self.start()
        response.message='Orbit-only mission started' if response.success else 'Start rejected: '+self.start_rejection_reason
        return response

    def select_line_circle_wave(self,request,response):
        self.kind='line_circle_wave'
        response.success=self.start()
        response.message=('Line wave, then circle wave started' if response.success
                          else 'Start rejected: '+self.start_rejection_reason)
        return response

    def select_rotating_circle_wave(self,request,response):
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
        if self.hybrid and not self.emergency_landing and self.fresh_state():
            s=state_dict(self.last_state)
            self.hold_positions=[s[d]['p'] for d in IDS]
            self.phase='hold'
            self.started_at=None
            self.set_plan('HOLD',self.hold_positions,[(0.,0.,0.)]*len(IDS),now(self))
            response.success=True
            response.message='HOLD plan sent to the agents; DOES NOT land or disarm'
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

    def fresh_state(self):
        return (self.last_state is not None and 0<=age(self,self.last_state)<self.state_fresh and
                set(state_dict(self.last_state))==set(IDS))

    def land_service(self,request,response):
        if self.hybrid and not self.emergency_landing and self.fresh_state():
            # Agents that already landed or are in an emergency ignore the plan.
            s=state_dict(self.last_state)
            self.start_positions=[s[d]['p'] for d in IDS]
            self.start_velocities=[s[d]['v'] if s[d]['valid'] else (0.,0.,0.) for d in IDS]
            self.started_at=now(self)
            self.phase='landing'
            self.set_plan('LAND',self.start_positions,self.start_velocities,self.started_at)
            response.success=True
            response.message='LAND plan sent to the agents'
            return response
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
        return ''

    def on_parameters(self,params):
        values={p.name:p.value for p in params}
        if not {'circle_radius','wave_amplitude','wave_period','line_wave_sec'} & set(values):
            return SetParametersResult(successful=True)
        if self.hybrid and self.started_at is not None and self.phase not in ('landed',):
            return SetParametersResult(successful=False,reason='hybrid architecture: the formation '
                                       'geometry is fixed in the plan the agents are flying; change it on the ground')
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
        summary=self.agent_summary() if self.hybrid else ''
        elapsed=max(0.,now(self)-self.started_at) if self.started_at is not None else 0.
        if self.hybrid and self.started_at is not None and self.phase not in ('landing','landed'):
            clock=self.agent_clock()
            if clock is not None:
                elapsed=max(0.,clock)       # the agents' shared plan clock (it slows while a drone lags)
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
                                                   wave_period=self.period)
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
        if self.hybrid:
            status.reason+='; '+summary
        self.status_pub.publish(status)


def main():
    rclpy.init()
    node=Mission()
    try:rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()

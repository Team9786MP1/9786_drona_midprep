"""Team velocity commands -> bounded RC, with per-drone transport watchdogs."""
import json
import math
import os
import time
from pathlib import Path
import yaml
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger
from drona_interfaces.msg import SwarmState, SwarmCommand, SafetyStatus, MissionStatus
from .core import IDS
from .common import age, state_dict, command_dict
from .airlink_core import validate_config, VelocityRC, HoverTest
from .pluto_transport import PlutoLink


class PlutoBridge(Node):
    def __init__(self):
        super().__init__('pluto_bridge')
        self.declare_parameter('config_file','/config/hardware.yaml')
        self.cfg=yaml.safe_load(Path(self.get_parameter('config_file').value).read_text())
        self.c=self.cfg['bridge']
        errors=validate_config(self.cfg)
        if errors:raise ValueError('; '.join(errors))
        self.flight_enabled=os.environ.get('AIRLINK_ENABLE_FLIGHT','0')=='1'
        self.links={d:PlutoLink(e,self.c) for d,e in zip(IDS,self.cfg['drones'])} if os.environ.get('AIRLINK_LINKS','1')=='1' else {}
        self.loops={d:VelocityRC(self.c,e['arm_yaw_deg']) for d,e in zip(IDS,self.cfg['drones'])}
        self.estimate=self.command=self.safety=self.mission=None
        self.stage='IDLE';self.reason='not started';self.started=None;self.last=time.monotonic()
        self.saw_armed=set();self.baro_zero={};self.ground={};self.ready_since=None
        self.yaws={};self.yaw_received=0.;self.hover=None;self.arm_next=None;self.last_good={};self.hold_since=None
        self.create_subscription(String,'/vision/drone_yaw',self.on_yaw,10)
        self.state_pub=self.create_publisher(String,'/swarm/pluto_status',10)
        self.onboard_pub=self.create_publisher(SafetyStatus,'/swarm/onboard_landing_status',10)
        for typ,topic,key in ((SwarmState,'/swarm/estimated_state','estimate'),
                              (SwarmCommand,'/swarm/safe_command','command'),
                              (SafetyStatus,'/swarm/safety_status','safety'),
                              (MissionStatus,'/swarm/mission_status','mission')):
            self.create_subscription(typ,topic,lambda m,k=key:setattr(self,k,m),10)
        self.create_service(Trigger,'/hardware/land',self.on_land)
        self.create_service(Trigger,'/hardware/hover_test',self.on_hover)
        self.create_timer(.02,self.tick)

    def fresh(self,msg,timeout=.25):return msg is not None and 0<=age(self,msg)<=timeout

    def on_yaw(self,msg):
        try:
            values=json.loads(msg.data)
            if set(values)==set(IDS) and all(math.isfinite(float(v)) for v in values.values()):
                self.yaws=values;self.yaw_received=time.monotonic()
        except (ValueError,TypeError):pass

    def vision_each(self):
        """Per-drone valid camera states ( a drone may be missing )."""
        if not self.fresh(self.estimate,float(self.c.get('vision_max_age_s',.35))) or self.count_publishers('/swarm/estimated_state')!=1:return {}
        return {d:s for d,s in state_dict(self.estimate).items()
                if s['valid'] and s['confidence']>=self.c['min_confidence'] and all(math.isfinite(x) for x in s['p']+s['v'])}

    def vision(self):
        if not self.fresh(self.estimate,float(self.c.get('vision_max_age_s',.35))) or self.count_publishers('/swarm/estimated_state')!=1:return {}
        ids=[x.drone_id for x in self.estimate.drones]
        states=state_dict(self.estimate)
        if len(ids)!=len(IDS) or set(ids)!=set(IDS):return {}
        if not all(s['valid'] and s['confidence']>=self.c['min_confidence'] and all(math.isfinite(x) for x in s['p']+s['v']) for s in states.values()):return {}
        return states

    def link_problem(self,reports):
        if set(reports)!=set(IDS):return 'hardware links are disabled'
        for d,r in reports.items():
            if not r['connected'] or r['fault']:return f'{d}: {r["fault"] or r["error"]}'
            if r.get('version')!=self.c['expected_fc_version']:return f'{d}: firmware version mismatch or missing'
            # telemetry_max_age_s ( default 0.5 ): a Wi-Fi pause longer than this lands both drones. The firmware's own
            # link-loss landing is at ~2.5 s, so up to ~1.0 s keeps a margin ( 1 Dec: a d2 pause ended a flight ).
            limit=float(self.c.get('telemetry_max_age_s',.5))
            if any(r['ages'].get(str(cmd),999)>limit for cmd in (101,108,109,110)):return f'{d}: telemetry stale'
            if r.get('battery',0)<self.c['min_battery_v']:return f'{d}: battery below configured limit'
        return ''

    def land(self,reason):
        if self.stage in ('LANDING','LANDED'):return
        if self.started is None:
            self.reason='landing requested before flight';return
        self.stage='LANDING';self.reason=reason
        for link in self.links.values():link.land(reason)

    def on_land(self,request,response):
        self.land('operator onboard landing request')
        response.success=self.started is not None
        response.message=self.reason
        return response

    def begin_arming(self,t,after):
        """ARM switch off first: the firmware enables OK_TO_ARM only after it sees the switch off, and a
        previous run leaves the switch on in its RC hold. Then centred sticks, ARM on and the take-off
        command ( takeOff ( ) arms and sets its goal only with the throttle stick centred )."""
        self.stage='ARMING';self.arm_next=after;self.started=t;self.reason='arming: ARM switch off'

    def arming_tick(self,t,problem):
        if problem:self.land(problem);return
        off=[1500,1500,1300,1500,self.c['aux1'],1000,self.c['aux3'],1000]
        if t-self.started<.6:
            for l in self.links.values():l.submit(off)
            return
        if self.arm_next=='TAKEOFF':
            # A landing request or a stale stream during the 0.6 s ARM-off phase must cancel, not take off.
            if not all(self.fresh(m,.30) for m in (self.command,self.safety,self.mission)):
                self.land('arming cancelled: control/safety/mission stream stale');return
            if self.mission.phase!='takeoff':
                self.land('arming cancelled: mission phase '+str(self.mission.phase));return
            if self.safety.mode not in ('FLIGHT','HOLD','WAITING'):
                self.land('arming cancelled: safety '+self.safety.mode);return
        for l in self.links.values():
            l.submit([1500,1500,1500,1500,self.c['aux1'],1000,self.c['aux3'],self.c['aux4_armed']],action=1)
        self.stage=self.arm_next;self.started=t
        self.reason='hover test: firmware take-off' if self.stage=='HOVER' else 'firmware takeoff'

    def heights(self):
        """Height above the floor per drone: vision when that drone is tracked, else barometer."""
        seen={}
        if self.fresh(self.estimate):
            for d,s in state_dict(self.estimate).items():
                if s['valid'] and s['confidence']>=self.c['min_confidence'] and math.isfinite(s['p'][2]):seen[d]=s['p'][2]
        out={}
        for d,l in self.links.items():
            r=l.snapshot()
            # The firmware zeroes its altitude at the arming edge; a pre-arm reading drifts ( 0.3 m seen ) and
            # subtracting it would read low and climb high. Raw is exact after arming, else it reads high: safe.
            alt=r.get('alt')
            out[d]=seen.get(d,alt if alt is not None and math.isfinite(alt) else None)
        return out

    def on_hover(self,request,response):
        """Operator hover test: no camera, calibration or heading checks; drone links must be healthy."""
        reports={d:l.snapshot() for d,l in self.links.items()}
        problem=self.link_problem(reports)
        if self.stage!='IDLE':problem='only from IDLE; restart the application after a flight'
        elif not self.flight_enabled:problem='start the application with AIRLINK_ENABLE_FLIGHT=1'
        elif any(r.get('armed') for r in reports.values()):problem='a drone is already armed'
        elif any(abs(r.get(k,99))>12 for r in reports.values() for k in ('roll','pitch')):problem='ground attitude exceeds 12 degrees'
        if problem:
            response.success=False;response.message='Hover test rejected: '+problem;return response
        t=time.monotonic()
        self.hover=HoverTest(float(self.c.get('hover_alt_m',1.0)),float(self.c.get('hover_hold_sec',5.0)),
                             float(self.c['takeoff_settle_sec']))
        self.begin_arming(t,'HOVER')
        response.success=True
        response.message='Hover test started: take-off, %.2f m, hold %.0f s, land'%(self.hover.target,self.hover.hold_s)
        return response

    def tick(self):
        t=time.monotonic();dt=min(.05,max(0.,t-self.last));self.last=t
        reports={d:l.snapshot() for d,l in self.links.items()}
        states=self.vision();problem=self.link_problem(reports)
        ready=(not problem and bool(states) and not validate_config(self.cfg,flight=True) and self.flight_enabled)
        if self.stage=='IDLE':
            # On the floor the tags are smallest and a single missed frame drops a drone for a moment; the
            # ready window counts a drone as seen if it was tracked within the last 0.6 s. Flight stages
            # keep the strict per-tick vision check.
            for d,s in self.vision_each().items():self.last_good[d]=(t,s)
            recent={d:s for d,(seen,s) in self.last_good.items() if t-seen<=.6}
            states=recent if set(recent)==set(IDS) else {}
            ready=(not problem and bool(states) and not validate_config(self.cfg,flight=True) and self.flight_enabled)
            if self.c.get('arm_yaw_source')=='vision' and (set(self.yaws)!=set(IDS) or t-self.yaw_received>float(self.c.get('heading_max_age_s',.5))):
                ready=False;problem='waiting for fresh marker headings for every drone'
            if any(r.get('armed') for r in reports.values()):ready=False;problem='a drone is already armed; inspect and restart after landing'
            if states and any(abs(s['p'][2]-self.c['ground_body_z_m'])>.10 for s in states.values()):ready=False;problem='drones are not at the configured ground height'
            if any(abs(r.get(k,99))>12 for r in reports.values() for k in ('roll','pitch')):ready=False;problem='ground attitude exceeds 12 degrees'
            if not problem and not states:problem='camera estimate stale or a drone not tracked ( vision )'
            self.ready_since=(self.ready_since or t) if ready else None
            ready=ready and t-self.ready_since>=1.
            self.reason=problem or ('ready; awaiting explicit mission start' if ready else
                'checks passing; must hold 1 s before ready' if self.ready_since else 'calibration/firmware verification or flight enable incomplete')
            if ready and self.fresh(self.mission,.35) and self.mission.phase=='takeoff':
                self.ground={d:s['p'][2] for d,s in states.items()}
                for d in self.links:
                    if self.c.get('arm_yaw_source')=='vision':self.loops[d].yaw=float(self.yaws[d])
                self.begin_arming(t,'TAKEOFF')
        elif self.stage=='ARMING':
            self.arming_tick(t,problem)
        elif self.stage in ('TAKEOFF','FLIGHT'):
            elapsed=t-self.started
            fresh_now=self.vision_each()
            if self.stage=='TAKEOFF':
                # The firmware flies the vertical take-off itself; a camera gap while the motors spin up must not
                # abort it ( 30 Nov: a 0.6 s window landed both before lift-off ). Allow takeoff_vision_grace_s.
                for d,s in fresh_now.items():self.last_good[d]=(t,s)
                grace=float(self.c.get('takeoff_vision_grace_s',1.5))
                recent={d:s for d,(seen,s) in self.last_good.items() if t-seen<=grace}
                states=recent if set(recent)==set(IDS) else {}
            else:
                # flight_vision_grace_s ( default 0 ): a short tracking gap in flight ( one drone missed for a few
                # frames ) is flown through on centred sticks - the firmware holds attitude and altitude - instead of
                # landing both drones at once ( 1 Dec: four flights ended this way ). Longer gaps still land.
                for d,s in fresh_now.items():self.last_good[d]=(t,s)
                grace=float(self.c.get('flight_vision_grace_s',0.))
                if grace>0:
                    recent={d:s for d,(seen,s) in self.last_good.items() if t-seen<=grace}
                    states=recent if set(recent)==set(IDS) else {}
            hold_ok=self.stage=='TAKEOFF' and self.safety is not None and self.safety.mode in ('HOLD','WAITING')
            # Only a localization gap gets the grace; boundary, separation or any other hold lands at once.
            if (self.stage=='FLIGHT' and self.safety is not None and self.safety.mode=='HOLD'
                    and self.safety.reason=='stale or invalid localization'):
                self.hold_since=self.hold_since or t
                hold_ok=t-self.hold_since<=float(self.c.get('flight_vision_grace_s',0.))
            else:self.hold_since=None
            for d,r in reports.items():
                if r.get('armed'):self.saw_armed.add(d)
            unexpected=[d for d in self.saw_armed if not reports[d].get('armed')]
            if problem:self.land(problem)
            elif unexpected:self.land('unexpected onboard disarm: '+','.join(unexpected))
            elif not states:self.land('vision invalid or stale')
            elif not all(self.fresh(m,.30) for m in (self.command,self.safety,self.mission)):self.land('control/safety/mission stream stale')
            elif self.mission.phase in ('landing','landed','emergency_landing'):self.land('mission landing requested')
            # SEPARATION_DIVERGE: two drones closer than collision.land_distance fly apart for diverge_sec
            # ( /swarm/safe_command carries the diverging velocities ); then SEPARATION_LAND lands here.
            elif self.safety.mode not in ('FLIGHT','RECOVERY_DESCEND','RECOVERY_XY','SEPARATION_DIVERGE') and not hold_ok:
                self.land('safety: '+self.safety.reason)
            elif elapsed>self.c['max_flight_sec']:self.land('configured flight duration reached')
            elif elapsed>2. and len(self.saw_armed)!=len(IDS):self.land('not all drones confirmed armed')
            elif elapsed>self.c['takeoff_settle_sec'] and any(states[d]['p'][2]-self.ground[d]<.15 for d in IDS):self.land('takeoff climb not confirmed')
            else:
                commands=command_dict(self.command)
                ids=[d.drone_id for d in self.command.drones]
                if len(ids)!=len(IDS) or set(ids)!=set(IDS) or not all(math.isfinite(v) for a in commands.values() for v in a):
                    self.land('invalid command identities or nonfinite velocity')
                else:
                    if elapsed>=self.c['takeoff_settle_sec']:self.stage='FLIGHT'
                    for d,l in self.links.items():
                        if self.stage=='TAKEOFF':
                            # Firmware owns takeoff throttle until its profiled goal has settled. Without XY
                            # correction a Pluto drifts 0.2-0.5 m/s for those seconds and leaves a small arena
                            # ( 30 Nov ): once a drone is tracked and clear of the floor, the velocity loop
                            # steers roll / pitch while throttle and yaw stay centred for the firmware.
                            rc=[1500,1500,1500,1500,self.c['aux1'],1000,self.c['aux3'],self.c['aux4_armed']]
                            # XY correction only from a current camera state, never from the grace-window copy.
                            # takeoff_xy_hold_after_s / _min_height_m ( default 1.0 s / 0.12 m ): earlier catches the
                            # drift that starts at lift-off; too low risks acting while a leg still touches the floor.
                            if (self.c.get('takeoff_xy_hold',True)
                                    and elapsed>=float(self.c.get('takeoff_xy_hold_after_s',1.0)) and d in fresh_now
                                    and fresh_now[d]['p'][2]-self.ground.get(d,0.)>=float(self.c.get('takeoff_xy_hold_min_height_m',.12))):
                                vx,vy,_=commands[d]
                                xy=self.loops[d].update((vx,vy,0.),fresh_now[d]['v'],dt)
                                rc[0],rc[1]=xy[0],xy[1]
                        elif d in fresh_now:rc=self.loops[d].update(commands[d],fresh_now[d]['v'],dt)
                        # Camera gap inside flight_vision_grace_s: keep the learned XY trim, throttle centred
                        # ( centred sticks let a drone needing trim slide away, 4 Dec ).
                        else:rc=self.loops[d].hold(dt)
                        l.submit(rc)
        elif self.stage=='HOVER':
            elapsed=t-self.started
            for d,r in reports.items():
                if r.get('armed'):self.saw_armed.add(d)
            unexpected=[d for d in self.saw_armed if not reports[d].get('armed')]
            if problem:self.land(problem)
            elif unexpected:self.land('unexpected onboard disarm: '+','.join(unexpected))
            elif elapsed>self.c['max_flight_sec']:self.land('configured flight duration reached')
            elif elapsed>2. and len(self.saw_armed)!=len(IDS):self.land('not all drones confirmed armed')
            else:
                rates,phase,why=self.hover.step(t,self.heights());self.reason=why
                if phase=='land':self.land(why)
                else:
                    for d,l in self.links.items():
                        if phase=='takeoff':rc=[1500,1500,1500,1500,self.c['aux1'],1000,self.c['aux3'],self.c['aux4_armed']]
                        else:rc=self.loops[d].update((0.,0.,rates[d]),(0.,0.,0.),dt)
                        l.submit(rc)
        if self.stage=='LANDING':
            if reports and all(r.get('armed') is False and r['ages'].get('101',999)<.5 for r in reports.values()):
                self.stage='LANDED';self.reason='disarmed state confirmed; restart nodes for next run'
        mode=('ONBOARD_LANDED' if self.stage=='LANDED' else 'ONBOARD_LANDING' if self.stage=='LANDING' else
              'ONBOARD_HOVER_TEST' if self.stage=='HOVER' or (self.stage=='ARMING' and self.arm_next=='HOVER') else
              'ONBOARD_READY' if ready or self.stage in ('ARMING','TAKEOFF','FLIGHT') else 'ONBOARD_NOT_READY')
        status=SafetyStatus();status.header.stamp=self.get_clock().now().to_msg();status.header.frame_id='map'
        status.mode=mode;status.safe=mode=='ONBOARD_READY';status.reason=self.reason
        self.onboard_pub.publish(status)
        for d,r in reports.items():r.update(state=self.stage,link='connected' if r['connected'] else 'lost')
        self.state_pub.publish(String(data=json.dumps({'stage':self.stage,'reason':self.reason,'drones':reports,
                              'emergency':self.reason if self.stage=='LANDING' else '',
                              'flight_enabled':self.flight_enabled},allow_nan=False)))

    def destroy_node(self):
        for link in self.links.values():link.close()
        super().destroy_node()


def main():
    rclpy.init();node=PlutoBridge()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:node.destroy_node();rclpy.try_shutdown()

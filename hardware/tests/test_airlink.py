"""Regression tests for failure cases found in the hardware review."""
import ast
import csv
import importlib.util
import json
import math
import os
import struct
import sys
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/drona_swarm'))
from drona_swarm.camera_gate import FrameGate
from drona_swarm.airlink_core import validate_config, throttle_for_velocity, VelocityRC
from drona_swarm import pluto_transport as msp
from drona_swarm.core import IDS, spawn_positions, line_layout, staged_reference, line_circle_reference
from drona_swarm.safety_math import assess_reference_trajectory
import yaml


def pure_module(filename):
    path=ROOT/'src/drona_swarm/drona_swarm'/filename
    text=path.read_text().split('import rclpy')[0]
    ns={};exec(compile(text,str(path),'exec'),ns);return ns


class ConfigAndControlTests(unittest.TestCase):
    def setUp(self):self.cfg=yaml.safe_load((ROOT/'config/hardware.yaml').read_text())
    def test_preview_config_valid_flight_blocked(self):
        self.assertEqual(validate_config(self.cfg),[])
        self.assertIn('firmware_verified is not confirmed',validate_config(self.cfg,True))
    def test_climb_mapping_matches_integer_firmware(self):
        for wanted in (.02,.10,.20,.30,-.03,-.15,-.25):
            rc=throttle_for_velocity(wanted,self.cfg['bridge']);d=rc-1500
            rate=int((abs(d)-40)*(40 if d>0 else 30)/460)/100
            actual=math.copysign(rate,d)
            self.assertLessEqual(abs(actual-wanted),.01001)
        self.assertEqual(throttle_for_velocity(0,self.cfg['bridge']),1500)
    def test_velocity_limits_and_headings(self):
        c=self.cfg['bridge'];a=VelocityRC(c,0);b=VelocityRC(c,90)
        for _ in range(100):
            x=a.update((.2,0,0),(0,0,0),.02);y=b.update((.2,0,0),(0,0,0),.02)
        self.assertGreater(x[1],1500);self.assertEqual(x[0],1500)
        self.assertGreater(y[0],1500)
        for _ in range(100):rc=a.update((100,-100,100),(0,0,0),.02)
        self.assertTrue(all(1350<=v<=1650 for v in rc[:2]))
    def test_team_trajectories_keep_geometry(self):
        initial=spawn_positions(4,z=0.)
        for kind in ('line','circle','line_circle_wave'):
            ok,reason=assess_reference_trajectory(kind,initial)
            self.assertTrue(ok,reason)
            f=(lambda t:line_circle_reference(t,initial)) if kind=='line_circle_wave' else (lambda t:staged_reference(kind,t,initial))
            for t in (0.,6.,15.,25.,55.):
                p,v,phase=f(t);self.assertEqual(len(p),4)
                self.assertTrue(all(math.isfinite(x) for a in p+v for x in a))
    def test_sandbox_mission_entries_and_camera_volume(self):
        m=self.cfg['mission'];p=self.cfg['positioning']
        initial=line_layout(4,spacing_scale=m['spacing_scale'],altitude=.03)
        params={k:m[k] for k in ('altitude','spacing_scale','wave_amplitude','wave_period','line_wave_sec')}
        params['radius']=m['circle_radius']
        for kind in ('line','circle','circle_orbit','line_circle_wave'):
            ok,why=assess_reference_trajectory(kind,initial,min_separation=self.cfg["collision"]["warning_distance"],**params)
            self.assertTrue(ok,(kind,why))
            for step in range(900):
                t=step*.1
                if kind=='line_circle_wave':points,_,_=line_circle_reference(t,initial,**params)
                else:points,_,_=staged_reference(kind,t,initial,**{k:v for k,v in params.items() if k!='line_wave_sec'})
                self.assertTrue(all(abs(x)<=p['envelope_x'] and abs(y)<=p['envelope_y'] and 0<=z<=p['envelope_z_max'] for x,y,z in points))
    def test_radius_changes_cannot_escape_checked_volume(self):
        from drona_swarm.hardware_envelope import geometry_error,rectangular_problem
        self.assertEqual(geometry_error(.5,.1,.6,.8,(1.1,.62,.9)),'')
        self.assertTrue(geometry_error(.7,.1,.6,.8,(1.1,.62,.9)))
        self.assertTrue(geometry_error(.5,.1,.9,.8,(1.1,.62,.9)))
        self.assertTrue(rectangular_problem({'d1':{'p':(0,.8,.6),'v':(0,.4,0)}},{},{},(1.2116,.9068),.65))
    def test_legacy_low_rate_pulses_and_local_profile_remain_distinct(self):
        c=dict(self.cfg['bridge'],firmware_profile='legacy_div4')
        loop=VelocityRC(c,0);travel=0.
        for _ in range(1000):
            d=loop.update((0,0,.02),(0,0,0),.02)[2]-1500
            travel+=(int(d/4)/100 if abs(d)>40 else 0.)*.02
        self.assertLess(abs(travel-.4),.025)
    def test_direct_device_mode_rejected(self):
        self.cfg['positioning']['capture_source']='0'
        self.assertIn('direct webcam capture is unavailable on Airlink',validate_config(self.cfg))


class FrameTests(unittest.TestCase):
    def test_sandbox_coverage_requires_lower_altitude(self):
        import numpy as np
        ns=pure_module('positioning_adapter.py')
        K=ns['nominal_c920'](1280,720);R,T=ns['downward_pose'](2.7432,'x')
        low=ns['coverage_report'](K,np.zeros(5),R,T,(1280,720),.08,.03,(1.1,.62),.9,22.)
        high=ns['coverage_report'](K,np.zeros(5),R,T,(1280,720),.08,.03,(1.1,.62),1.2,22.)
        self.assertTrue(low['ok'],low)
        self.assertFalse(high['ok'])
    def test_gate_holds_unused_tickets_from_two_workers(self):
        # two workers at 30 fps, each discarding a carried ticket: ~8 unused tickets inside 0.25 s
        g=FrameGate(.25)
        for i in range(10):g.issue(100.+i*.02,1.+i*.02)
        with self.assertRaises(ValueError):
            for i in range(20):g.issue(200.,1.2)

    def test_ticket_replay_expiry_and_source_sequence(self):
        g=FrameGate(.18);ticket=g.issue(100.,1.)
        stamp,age=g.accept(ticket['ticket'],1,.04,1.1);self.assertEqual(stamp,100.)
        with self.assertRaises(ValueError):g.accept(ticket['ticket'],2,.08,1.11)
        old=g.issue(100.2,1.2)
        with self.assertRaises(ValueError):g.accept(old['ticket'],2,.08,2.)
        duplicate=g.issue(101.,2.)
        with self.assertRaises(ValueError):g.accept(duplicate['ticket'],1,.04,2.01)
    def test_old_ros_timestamp_is_rejected(self):
        tree=ast.parse((ROOT/'src/drona_swarm/drona_swarm/positioning_adapter.py').read_text())
        cls=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='PositioningAdapter')
        fn=next(n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name=='capture_time')
        ns={};exec(compile(ast.Module(body=[fn],type_ignores=[]),'capture_time','exec'),ns)
        from types import SimpleNamespace
        node=SimpleNamespace(p={'max_stamp_age_s':.2})
        self.assertIsNone(ns['capture_time'](node,90.,100.))
        self.assertIsNone(ns['capture_time'](node,101.,100.))
        self.assertEqual(ns['capture_time'](node,99.9,100.),99.9)
    def test_tracking_locks_and_expires(self):
        ns=pure_module('positioning_adapter.py');track=ns['DroneTrack'](ns['TRACK_DEFAULTS'])
        for i in range(4):track.measure((0.,0.,1.),10.+i*.04)
        bounds=((-1.5,1.5),(-1.5,1.5),(-.1,3.05))
        self.assertTrue(track.state(10.14,bounds)['valid'])
        self.assertFalse(track.state(10.4,bounds)['valid'])
    def test_aruco_projected_position(self):
        import cv2,numpy as np
        ns=pure_module('positioning_adapter.py')
        e=ns['ArucoLocalizer'](['d1'],[0],.08,marker_height=0.)
        K=np.array([[900.,0,640],[0,900.,360],[0,0,1.]])
        e.set_intrinsics(K,np.zeros(5));e.set_extrinsics(np.diag([1.,-1.,-1.]),[0.,0.,3.])
        quad,_=cv2.projectPoints(e.object_points,np.array([math.pi,.01,0.]),np.array([.2,-.1,2.]),K,np.zeros(5))
        e.detect=lambda gray:([quad.reshape(1,4,2)],np.array([[0]]))
        for i in range(4):e.process(np.zeros((720,1280),np.uint8),10+i*.04)
        state=e.states(10.14)['d1'];self.assertTrue(state['valid'])
        self.assertLess(math.dist(state['p'],(.2,.1,1.)),.01)


class TransportTests(unittest.TestCase):
    def test_fragmented_checksum_and_signed_values(self):
        data=msp.packet(108,struct.pack('<hhh',-120,45,-90),b'>');parser=msp.Parser()
        self.assertEqual(parser.feed(data[:4]),[])
        frames=parser.feed(data[4:]);self.assertEqual(msp.decode(*frames[0],'local_v391')['roll'],-12.)
        bad=bytearray(data);bad[-1]^=1;self.assertEqual(parser.feed(bad),[])
        self.assertEqual(len(parser.feed(data+data)),2)
    def test_battery_layouts_do_not_get_confused(self):
        p=struct.pack('<HHHHBB',4012,300,50,500,90,0)
        self.assertEqual(msp.decode(110,p,'local_v391')['battery'],4.012)
        self.assertEqual(msp.decode(110,p,'legacy_div4'),{})
        self.assertEqual(msp.decode(7,b'3.9.1','local_v391')['version'],'3.9.1')
    def test_expired_command_stops_rc_replay(self):
        class Sock:
            def __init__(self):self.sent=[]
            def settimeout(self,*a):pass
            def sendall(self,data):self.sent.append(data)
            def recv(self,n):raise msp.socket.timeout()
            def close(self):pass
        sock=Sock();cfg=yaml.safe_load((ROOT/'config/hardware.yaml').read_text())['bridge']
        with patch.object(msp.socket,'create_connection',return_value=sock):
            link=msp.PlutoLink({'ip':'127.0.0.1'},cfg)
            link.submit([1500,1500,1500,1500,1500,1000,1500,1500],ttl=.05)
            time.sleep(.18);link.close()
        frames=[(d[4],d[5:-1]) for d in sock.sent if len(d)>=6 and d[4] in (200,217)]
        land=next(i for i,f in enumerate(frames) if f==(217,b'\x02\x00'))
        self.assertFalse(any(cmd==200 for cmd,p in frames[land+1:]))
        self.assertTrue(link.snapshot()['landing'])


class LoggingTests(unittest.TestCase):
    def test_mission_grouping_and_metrics(self):
        ns=pure_module('flight_logger.py')
        with tempfile.TemporaryDirectory() as tmp:
            r=ns['Recorder'](tmp,'hardware',['d1'])
            ref={'d1':{'p':(0.,0.,1.),'v':(1.,0.,0.)}}
            est={'d1':{'p':(-.1,0.,1.),'v':(1.,0.,0.),'valid':True}}
            for i,name in enumerate(('line','circle')):r.sample(i,name,'wave',ref,est,{},{},'FLIGHT','ONBOARD_READY',{})
            self.assertEqual(len(r.summary()['phases']),2)
            self.assertAlmostEqual(r.summary()['overall']['d1']['rmse_3d_m'],.1)
            r.close();self.assertTrue((Path(tmp)/'summary.json').is_file())


if __name__=='__main__':unittest.main()


def test_hover_test_sequence():
    from drona_swarm.airlink_core import HoverTest
    h = HoverTest(target_m=1.0, hold_s=5.0, settle_s=5.0)
    rates, phase, _ = h.step(0.0, {'d1': 0.0, 'd2': 0.0})
    assert phase == 'takeoff' and rates == {'d1': 0.0, 'd2': 0.0}
    rates, phase, _ = h.step(5.1, {'d1': 0.6, 'd2': None})
    assert phase == 'climb' and 0.0 < rates['d1'] <= 0.25 and rates['d2'] == 0.0
    rates, phase, _ = h.step(6.0, {'d1': 1.02, 'd2': 0.98})
    assert phase == 'hold' and rates == {'d1': 0.0, 'd2': 0.0}
    _, phase, _ = h.step(10.9, {'d1': 1.0, 'd2': 1.0})
    assert phase == 'hold'
    _, phase, why = h.step(11.1, {'d1': 1.0, 'd2': 1.0})
    assert phase == 'land' and why == 'hover test complete'


def test_hover_test_ceiling_and_timeout():
    from drona_swarm.airlink_core import HoverTest
    h = HoverTest(target_m=1.0, hold_s=5.0, settle_s=1.0, climb_timeout_s=3.0)
    h.step(0.0, {'d1': 0.0})
    _, phase, _ = h.step(1.5, {'d1': 0.5})
    assert phase == 'climb'
    _, phase, _ = h.step(5.0, {'d1': 0.7})
    assert phase == 'hold'                       # climb timed out: hold where it is
    _, phase, why = HoverTest(1.0, 5.0, 1.0).step(0.0, {'d1': 1.40})
    assert phase == 'land' and 'ceiling' in why
    rates, _, _ = HoverTest(1.0, 5.0, 0.0).step(0.0, {'d1': 1.2})
    assert rates['d1'] < 0                        # above target: descend


def test_takeoff_frame_has_centred_throttle():
    # Firmware 3.9.1 takeOff ( ) sets its climb goal only with the throttle stick centred: an armed drone
    # that receives the take-off with throttle 1300 ends the take-off with no goal and idles on the floor.
    src = (ROOT / 'src/drona_swarm/drona_swarm/pluto_bridge.py').read_text()
    takeoff = "l.submit([1500,1500,1500,1500,self.c['aux1'],1000,self.c['aux3'],self.c['aux4_armed']],action=1)"
    assert src.count(takeoff) == 1 and src.count('action=1') == 1     # one shared arming path
    # ARM switch shown off first, or OK_TO_ARM is never re-enabled after a previous run
    assert "off=[1500,1500,1300,1500,self.c['aux1'],1000,self.c['aux3'],1000]" in src
    assert src.index('off=[') < src.index(takeoff)


def test_camera_video_is_opt_in():
    src = (ROOT / 'src/drona_swarm/drona_swarm/airlink_web.py').read_text()
    assert "os.environ.get('AIRLINK_RECORD_VIDEO','0')=='1'" in src
    assert 'if self.record_video and' in src


def test_floor_heights_slightly_below_zero_are_inside_the_arena():
    from drona_swarm.core import in_arena
    from drona_swarm.safety_math import GROUND_TOLERANCE_M
    assert in_arena((0.3, 0.0, -0.02), xy=0.8, zmin=GROUND_TOLERANCE_M, zmax=1.05)
    assert not in_arena((0.3, 0.0, -0.2), xy=0.8, zmin=GROUND_TOLERANCE_M, zmax=1.05)


def test_start_geometry_from_floor_heights_below_zero():
    from drona_swarm import safety_math as sm
    init = [(-0.32, -0.01, -0.02), (0.32, 0.01, -0.01)][:len(sm.IDS)] + [(0.0, 0.5, 0.0), (0.0, -0.5, 0.0)][:max(0, len(sm.IDS) - 2)]
    ok, why = sm.verify_reference_numerically(
        'line', init, altitude=0.8, spacing_scale=0.8, min_separation=0.3, xy_limit=0.8, z_limit=1.05,
        wave_amplitude=0.1, radius=0.45, wave_period=10.0, line_wave_sec=20.0)
    assert ok or 'leave the flight arena' not in why, why


def test_two_frames_in_flight_through_the_gate():
    from drona_swarm.camera_gate import FrameGate
    g = FrameGate(max_age=0.25)
    a = g.issue(10.0, monotonic=100.00)['ticket']
    b = g.issue(10.05, monotonic=100.05)['ticket']           # second worker, ticket before its frame
    assert g.accept(a, 1, 1.0, monotonic=100.20)[0] == 10.0   # 0.20 s: inside the 0.25 s budget
    assert g.accept(b, 2, 1.033, monotonic=100.24)[0] == 10.05
    c = g.issue(10.3, monotonic=100.30)['ticket']             # ticket returned with a reply
    try:
        g.accept(c, 2, 1.033, monotonic=100.35)               # overtaken frame: rejected, not queued
        assert False
    except ValueError as exc:
        assert 'out-of-order' in str(exc)


class DirectCameraTest(unittest.TestCase):
    """scripts/direct_camera.py: helpers that turn camera settings and container replies into numbers / labels."""
    def setUp(self):
        path=Path(__file__).resolve().parents[1]/'scripts'/'direct_camera.py'
        spec=importlib.util.spec_from_file_location('direct_camera',path)
        self.dc=importlib.util.module_from_spec(spec);spec.loader.exec_module(self.dc)

    def test_exposure_is_log2_seconds(self):
        self.assertEqual(self.dc.exposure_value(4.),-8.)     # 3.9 ms
        self.assertEqual(self.dc.exposure_value(8.),-7.)
        self.assertEqual(self.dc.exposure_value(15.6),-6.)

    def test_refusals_are_named(self):
        c=self.dc.classify
        self.assertEqual(c('frame exceeded capture latency budget'),'late')
        self.assertEqual(c('duplicate or out-of-order browser video frame'),'order')
        self.assertEqual(c('unknown or replayed capture ticket'),'ticket')
        self.assertEqual(c('frame dimensions must match calibrated camera resolution'),'size')
        self.assertEqual(c(None),'other')


class RectangularRecoveryTest(unittest.TestCase):
    """A drone drifting toward the arena edge keeps a request that brings it back ( 1 Dec take-off )."""
    def setUp(self):
        from drona_swarm.hardware_envelope import rectangular_problem,rectangular_recovery
        self.problem,self.recover=rectangular_problem,rectangular_recovery
        self.lim=(0.8,0.55)

    def test_drift_toward_edge_keeps_return_request(self):
        st={'d1':{'p':(-.34,.36,.14),'v':(0.,.44,0.)}}
        ref={'d1':{'p':(-.31,.05,.15)}}
        cmd={'d1':(0.03,-0.25,0.1)}
        self.assertTrue(self.problem(st,cmd,ref,self.lim,.65))
        back=self.recover(st,cmd,ref,self.lim,.65,.22)
        self.assertIsNotNone(back)
        self.assertLess(back['d1'][1],0.)                       # still pulls back toward y +0.05
        self.assertLessEqual(math.hypot(*back['d1'][:2]),.22+1e-9)

    def test_request_that_goes_further_out_holds(self):
        st={'d1':{'p':(0.,.50,.5),'v':(0.,.3,0.)}}
        ref={'d1':{'p':(0.,.05,.8)}}
        self.assertIsNone(self.recover(st,{'d1':(0.,.2,0.)},ref,self.lim,.65,.22))

    def test_far_outside_or_target_outside_holds(self):
        ref={'d1':{'p':(0.,0.,.8)}}
        self.assertIsNone(self.recover({'d1':{'p':(0.,.70,.5),'v':(0.,0.,0.)}},{'d1':(0.,-.2,0.)},ref,self.lim,.65,.22))
        self.assertIsNone(self.recover({'d1':{'p':(0.,.3,.5),'v':(0.,0.,0.)}},{'d1':(0.,-.2,0.)},
                                       {'d1':{'p':(0.,.60,.8)}},self.lim,.65,.22))


class SeparationLandingTest(unittest.TestCase):
    """2 Dec: predicted-path checks off on hardware; a measured gap below land_distance lands the swarm."""
    def setUp(self):
        from drona_swarm.safety_math import evaluate_safety,closest_pair,diverge_commands
        self.evaluate,self.closest,self.diverge=evaluate_safety,closest_pair,diverge_commands
        xs=[-.6,-.2,.2,.6]
        self.states={d:{'p':(xs[i],0.,.8),'v':(0.,0.,0.),'valid':True,'confidence':1.} for i,d in enumerate(IDS)}
        self.ref={d:{'p':self.states[d]['p']} for d in IDS}
        self.cmd={d:(0.,0.,0.) for d in IDS}

    def closing(self):
        st={d:dict(s) for d,s in self.states.items()}
        st[IDS[0]]['v']=(.4,0.,0.);st[IDS[1]]['v']=(-.4,0.,0.)      # 0.4 m apart, closing at 0.8 m/s
        return st

    def test_prediction_on_still_holds_closing_pair(self):
        mode,reason,*_=self.evaluate(self.closing(),self.cmd,self.ref,min_sep=.35,prediction_separation=.35,
                                     prediction_sec=.65,xymax=.95,zmax=1.25)
        self.assertEqual(mode,'HOLD');self.assertIn('separation',reason)

    def test_prediction_off_flies_closing_pair(self):
        mode,reason,*_=self.evaluate(self.closing(),self.cmd,self.ref,min_sep=.35,prediction_separation=.35,
                                     prediction_sec=.65,xymax=.95,zmax=1.25,predict_collisions=False)
        self.assertEqual((mode,reason),('FLIGHT','nominal'))

    def test_prediction_off_ignores_present_gap_too(self):
        st={d:dict(s) for d,s in self.states.items()}
        st[IDS[1]]['p']=(-.35,0.,.8)                                  # 0.25 m from the first drone
        mode,*_=self.evaluate(st,self.cmd,self.ref,min_sep=.35,prediction_separation=.35,
                              prediction_sec=.65,xymax=.95,zmax=1.25,predict_collisions=False)
        self.assertEqual(mode,'FLIGHT')

    def test_closest_pair(self):
        st={d:dict(s) for d,s in self.states.items()}
        st[IDS[1]]['p']=(-.45,0.,.8)
        dist,a,b=self.closest(st)
        self.assertAlmostEqual(dist,.15);self.assertEqual((a,b),(IDS[0],IDS[1]))

    def test_diverge_moves_close_pair_apart_and_holds_the_rest(self):
        st={d:dict(s) for d,s in self.states.items()}
        st[IDS[1]]['p']=(-.45,.05,.8)
        out=self.diverge(st,.3,zone=.3)
        a,b=out[IDS[0]],out[IDS[1]]
        self.assertAlmostEqual(math.hypot(a[0],a[1]),.3);self.assertAlmostEqual(math.hypot(b[0],b[1]),.3)
        self.assertLess(a[0],0.);self.assertGreater(b[0],0.)          # apart along the line joining them
        self.assertEqual((a[2],b[2]),(0.,0.))
        for d in IDS[2:]:self.assertEqual(out[d],(0.,0.,0.))
        # same XY point: the pair splits instead of getting one command
        st[IDS[1]]['p']=(-.6,0.,.9)
        out=self.diverge(st,.3,zone=.3)
        self.assertNotEqual(out[IDS[0]][0],out[IDS[1]][0])

    def test_config_validation(self):
        cfg=yaml.safe_load((ROOT/'config/hardware.yaml').read_text())
        cfg['collision']['land_distance']=.05
        self.assertTrue(any('land_distance' in e for e in validate_config(cfg)))
        cfg['collision']['land_distance']=.20
        self.assertFalse(any('land_distance' in e for e in validate_config(cfg)))


class VerticalLookAheadTest(unittest.TestCase):
    """4 Dec: a noisy camera height ( 1.035 m, 0.41 m/s ) predicted 1.30 m > z_limit and landed a hovering swarm."""
    def setUp(self):
        from drona_swarm.safety_math import evaluate_safety
        self.evaluate=evaluate_safety
        xs=[-.6,-.2,.2,.6]
        self.states={d:{'p':(xs[i],0.,.8),'v':(0.,0.,0.),'valid':True,'confidence':1.} for i,d in enumerate(IDS)}
        self.states[IDS[-1]]={'p':(xs[-1],0.,1.035),'v':(0.,0.,.41),'valid':True,'confidence':1.}
        self.ref={d:{'p':(xs[i],0.,.8)} for i,d in enumerate(IDS)}
        self.cmd={d:(0.,0.,0.) for d in IDS}
        self.kw=dict(min_sep=.35,prediction_separation=.35,prediction_sec=.65,xymax=1.25,zmax=1.25,predict_collisions=False)

    def test_vertical_look_ahead_on_holds(self):
        mode,reason,*_=self.evaluate(self.states,self.cmd,self.ref,**self.kw)
        self.assertEqual((mode,reason),('HOLD','predicted boundary violation'))

    def test_vertical_look_ahead_off_flies(self):
        mode,reason,*_=self.evaluate(self.states,self.cmd,self.ref,predict_vertical=False,**self.kw)
        self.assertEqual((mode,reason),('FLIGHT','nominal'))

    def test_xy_look_ahead_still_holds(self):
        st={d:dict(s) for d,s in self.states.items()}
        st[IDS[0]]={'p':(-1.1,0.,.8),'v':(-.4,0.,0.),'valid':True,'confidence':1.}   # 1.36 m in 0.65 s
        mode,reason,*_=self.evaluate(st,self.cmd,self.ref,predict_vertical=False,**self.kw)
        self.assertEqual((mode,reason),('HOLD','predicted boundary violation'))

    def test_measured_height_above_limit_still_descends(self):
        st={d:dict(s) for d,s in self.states.items()}
        st[IDS[-1]]={'p':(.6,0.,1.30),'v':(0.,0.,0.),'valid':True,'confidence':1.}
        mode,_,out,*_=self.evaluate(st,self.cmd,self.ref,predict_vertical=False,**self.kw)
        self.assertEqual(mode,'RECOVERY_DESCEND');self.assertLess(out[IDS[-1]][2],0.)

    def test_launch_passes_it_off(self):
        text=(ROOT/'src/drona_swarm/launch/hardware.launch.py').read_text()
        self.assertIn("'predict_vertical':bool(c.pop('predict_vertical',False))",text)


class ShortPhasesTest(unittest.TestCase):
    """4 Dec: mission.settle_sec / transition_sec shorten the hover and the formation move."""
    def test_circle_starts_sooner(self):
        from drona_swarm.core import staged_reference, line_layout
        init=list(line_layout(len(IDS),spacing_scale=.8,altitude=0.))
        kw=dict(altitude=.8,spacing_scale=.8,radius=.43,wave_amplitude=0.,wave_period=10.)
        self.assertEqual(staged_reference('circle',10.5,init,**kw)[2],'formation')
        self.assertEqual(staged_reference('circle',10.5,init,settle_sec=1.,transition_sec=3.,**kw)[2],'circle_wave')

    def test_config_bounds(self):
        cfg=yaml.safe_load((ROOT/'config/hardware.yaml').read_text())
        cfg['mission'].update(settle_sec=1.,transition_sec=3.)
        self.assertFalse(any('settle_sec' in e for e in validate_config(cfg)))
        cfg['mission']['transition_sec']=1.
        self.assertTrue(any('settle_sec' in e for e in validate_config(cfg)))

    def test_mission_node_passes_them(self):
        text=(ROOT/'src/drona_swarm/drona_swarm/mission.py').read_text()
        self.assertIn('settle_sec=self.settle_sec',text);self.assertIn('transition_sec=self.transition_sec',text)


class CircleSpeedAndTrimHoldTest(unittest.TestCase):
    """4 Dec 11:57: mission.circle_omega sets the turn rate; a drone the camera loses keeps its trim."""
    def test_omega_changes_only_the_circle(self):
        from drona_swarm.core import staged_reference, line_layout
        init=list(line_layout(len(IDS),spacing_scale=.8,altitude=0.))
        kw=dict(altitude=.8,spacing_scale=.8,radius=.43,wave_amplitude=0.,wave_period=10.,settle_sec=1.,transition_sec=3.)
        def swept(om,t):
            a=staged_reference('circle',10.,init,omega=om,**kw)[0][0]
            b=staged_reference('circle',t,init,omega=om,**kw)[0][0]
            return math.atan2(a[0]*b[1]-a[1]*b[0],a[0]*b[0]+a[1]*b[1])
        t=10.+8.
        a2=swept(.2,t); a3=swept(.3,t)
        self.assertAlmostEqual(a3/a2,1.5,places=3)
        line=lambda om:staged_reference('line',t,init,omega=om,**kw)[0]
        self.assertEqual(line(.2),line(.3))

    def test_config_bounds(self):
        cfg=yaml.safe_load((ROOT/'config/hardware.yaml').read_text())
        cfg['mission']['circle_omega']=.3;cfg['bridge']['flight_vision_grace_s']=1.
        self.assertFalse(any('circle_omega' in e or 'flight_vision_grace' in e for e in validate_config(cfg)))
        cfg['mission']['circle_omega']=.6;cfg['bridge']['flight_vision_grace_s']=2.
        errs=validate_config(cfg)
        self.assertTrue(any('circle_omega' in e for e in errs));self.assertTrue(any('flight_vision_grace' in e for e in errs))

    def test_mission_node_passes_omega(self):
        text=(ROOT/'src/drona_swarm/drona_swarm/mission.py').read_text()
        self.assertIn('omega=self.circle_omega',text)

    def test_hold_flies_the_trim_only(self):
        cfg=yaml.safe_load((ROOT/'config/hardware.yaml').read_text())['bridge']
        loop=VelocityRC(cfg,0.)
        self.assertEqual(loop.hold(.05)[:4],[1500,1500,1500,1500])
        for _ in range(400):loop.update((0.,0.,0.),(.1,.1,0.),.05)   # steady drift: the integral builds a trim
        trim=list(loop.integral)
        self.assertTrue(all(abs(v)>0 for v in trim))
        for _ in range(20):rc=loop.hold(.05)
        self.assertEqual(loop.integral,trim)
        self.assertNotEqual(rc[:2],[1500,1500]);self.assertEqual(rc[2],1500)
        level=VelocityRC(cfg,0.);level.integral=trim;level.last=[0.,0.]
        for _ in range(20):ref=level.update((0.,0.,0.),(0.,0.,0.),.05)
        self.assertEqual(rc[:2],ref[:2])

    def test_bridge_uses_hold_for_a_lost_drone(self):
        text=(ROOT/'src/drona_swarm/drona_swarm/pluto_bridge.py').read_text()
        self.assertIn("else:rc=self.loops[d].hold(dt)",text)


class MirrorXTest(unittest.TestCase):
    """mission.mirror_x: the hardware launch sets DRONA_MIRROR_X=1 and every formation slot flips in X."""
    def slots(self, mirror):
        import subprocess, sys, json, os
        code = ('import json; from drona_swarm.core import formation, line_layout; '
                'print(json.dumps([formation("line", altitude=.8), formation("circle", altitude=.8, radius_override=.43), '
                'line_layout(4, spacing_scale=.8)]))')
        env = dict(os.environ, DRONA_NUM_DRONES='4', DRONA_MIRROR_X='1' if mirror else '0',
                   PYTHONPATH=str(ROOT / 'src' / 'drona_swarm'))
        return json.loads(subprocess.check_output([sys.executable, '-c', code], env=env))

    def test_slots_flip_in_x_only(self):
        plain, mirrored = self.slots(False), self.slots(True)
        for a_set, b_set in zip(plain, mirrored):
            for a, b in zip(a_set, b_set):
                self.assertAlmostEqual(b[0], -a[0]); self.assertAlmostEqual(b[1], a[1]); self.assertAlmostEqual(b[2], a[2])
        self.assertGreater(mirrored[0][0][0], 0.9)      # d1 at the +X end of the line
        self.assertLess(mirrored[0][3][0], -0.9)        # d4 at the -X end


class LiveFrontPageTest(unittest.TestCase):
    """Live charts, telemetry, battery and link status on the Airlink front page ( not a separate link )."""
    def test_front_page_has_the_live_panels(self):
        page=(ROOT/'src/drona_swarm/web/airlink.html').read_text()
        for needle in ('id="live"',"fetch('/api/live'","'/api/run/export'",'data-kind="top"','data-kind="pos"',
                       'data-kind="vel"','data-kind="att"','data-kind="bat"','id="lvCsv"','id="lvPngAll"'):
            self.assertIn(needle,page)
        self.assertLess(page.index('id="live"'),page.index('<video id="preview"'))

    def test_launch_passes_ips_tags_box_and_battery_limit(self):
        text=(ROOT/'src/drona_swarm/launch/hardware.launch.py').read_text()
        for key in ("'drone_ips'","'drone_marker_ids'","'safety_box'","'min_battery_v'","'expected_fc_version'"):
            self.assertIn(key,text)

    def test_live_sample_and_export_guard(self):
        # airlink_web imports ROS: run it in a child process with ROS stubbed, so this test runs anywhere.
        import subprocess, sys, textwrap, tempfile
        code=textwrap.dedent('''
            import sys, types, time, threading, json
            from unittest import mock
            from pathlib import Path
            for m in ['rclpy','rclpy.node','rclpy.executors','rclpy.time','rclpy.qos','rclpy.callback_groups','rclpy.parameter',
                      'sensor_msgs','sensor_msgs.msg','std_msgs','std_msgs.msg','std_srvs','std_srvs.srv','nav_msgs','nav_msgs.msg',
                      'drona_interfaces','drona_interfaces.msg','rcl_interfaces','rcl_interfaces.srv','rcl_interfaces.msg',
                      'cv_bridge','geometry_msgs','geometry_msgs.msg','builtin_interfaces','builtin_interfaces.msg']:
                sys.modules[m]=mock.MagicMock()
            sys.modules['rclpy.node'].Node=type('Node',(),{})
            sys.path.insert(0,sys.argv[1])
            import drona_swarm.airlink_web as aw
            s=types.SimpleNamespace(lock=threading.Lock(),export_lock=threading.Lock(),num_drones_param=2,
                estimate={'d1':{'p':[.4,.1,.8],'v':[.1,0.,0.],'valid':True},'d2':{'p':[float('nan'),0,0],'v':[0,0,0],'valid':False}},
                estimate_t=time.monotonic(),reference={'d1':[.43,0,.8]},reference_t=time.monotonic(),
                status={'mission':({'mission':'circle','phase':'circle_wave'},0)},collision={},
                bridge_status={'stage':'FLIGHT','drones':{'d1':{'roll':1.5,'pitch':-2.,'yaw':194.,'battery':4.1,'connected':True,
                               'version':'3.9.1','ages':{'108':.05}},'d2':{'connected':False}}},
                drone_ips=['10.0.0.1','10.0.0.2'],drone_tags=[0,1],safety_box=[1.25,.75],min_battery=3.7,expected_fc='3.9.1',
                directory=Path(sys.argv[2]))
            out=aw._finite(aw.AirlinkWeb.live(s));json.dumps(out,allow_nan=False)
            d1,d2=out['drones']
            assert d1['p']==[.4,.1,.8] and d1['ref']==[.43,0,.8] and d1['battery']==4.1 and d1['ip']=='10.0.0.1' and d1['tag']==0
            assert d1['telemetry_age']==.05 and d1['connected'] and d2['p'] is None and not d2['connected']
            assert aw.AirlinkWeb.export_run(s)[0]==409          # never while flying
            s.bridge_status['stage']='LANDED'
            assert aw.AirlinkWeb.export_run(s)[0]==404          # no samples.csv yet
            print('ok')
        ''')
        with tempfile.TemporaryDirectory() as tmp:
            r=subprocess.run([sys.executable,'-c',code,str(ROOT/'src/drona_swarm'),tmp],capture_output=True,text=True,timeout=60)
        self.assertEqual(r.stdout.strip(),'ok',r.stderr[-2000:])

    def test_plot_run_writes_attitude_figures(self):
        import csv, subprocess, sys, tempfile
        with tempfile.TemporaryDirectory() as tmp:
            run=Path(tmp)/'hardware_test'
            run.mkdir()
            with open(run/'events.csv','w',newline='') as fh:
                w=csv.writer(fh);w.writerow(['time','t_rel','source','category','subject','value','detail'])
                w.writerow([0,1.0,'hardware','bridge_state','d1','TAKEOFF',''])
                w.writerow([0,6.0,'hardware','bridge_state','d1','LANDED',''])
            cols=['t_rel','drone_id','phase','bridge_state','valid','err_xy','err_z','min_separation_m']+[f'{a}_{k}' for a in ('ref','est') for k in ('x','y','z','vx','vy','vz')]+['tel_roll','tel_pitch','tel_yaw','tel_battery']
            with open(run/'samples.csv','w',newline='') as fh:
                w=csv.DictWriter(fh,fieldnames=cols);w.writeheader()
                for i in range(100):
                    t=1+i*.05
                    for d,sx in (('d1',.4),('d2',-.4)):
                        row={c:0 for c in cols};row.update(t_rel=t,drone_id=d,phase='takeoff',bridge_state='FLIGHT',valid=1,err_xy=.05,err_z=.02,
                            min_separation_m=.8,ref_x=sx,est_x=sx,ref_z=.5,est_z=.5,tel_roll=1.,tel_pitch=-1.,tel_yaw=190,tel_battery=4.1)
                        w.writerow(row)
            r=subprocess.run([sys.executable,str(ROOT/'scripts/plot_run.py'),str(run)],capture_output=True,text=True,timeout=120,
                             env=dict(os.environ,MPLBACKEND='Agg'))
            self.assertEqual(r.returncode,0,r.stderr[-2000:])
            self.assertTrue((run/'plots/attitude_d1.png').exists() and (run/'plots/attitude_d2.png').exists())


class SwarmCtlTest(unittest.TestCase):
    """scripts/swarm_ctl.py: evaluation command set ( drones, IPs by MAC, mission, checks, docker )."""
    def _ctl(self):
        spec=importlib.util.spec_from_file_location('swarm_ctl',ROOT/'scripts/swarm_ctl.py')
        mod=importlib.util.module_from_spec(spec);spec.loader.exec_module(mod);return mod

    def test_arp_parsing_and_mac_matching(self):
        from unittest import mock
        ctl=self._ctl()
        win=('Interface: 192.168.137.1 --- 0x12\n  Internet Address      Physical Address      Type\n'
             '  192.168.137.211       2c-f4-32-51-af-30     dynamic\n  192.168.137.217       a4-cf-12-11-e1-a6     dynamic\n'
             '  192.168.137.255       ff-ff-ff-ff-ff-ff     static\n')
        with mock.patch.object(ctl.subprocess,'run',return_value=mock.Mock(stdout=win)),mock.patch.object(ctl.os,'name','nt'):
            table=ctl.arp_table()
        self.assertEqual(table,{'192.168.137.211':'2c:f4:32:51:af:30','192.168.137.217':'a4:cf:12:11:e1:a6'})
        self.assertTrue(ctl.mac_matches({'mac':'2C-F4-32-51-AF-30'},'2c:f4:32:51:af:30'))
        self.assertTrue(ctl.mac_matches({'name':'ESP_11E1A6','mac':''},'a4:cf:12:11:e1:a6'))
        self.assertFalse(ctl.mac_matches({'name':'ESP_11E1A6','mac':''},'2c:f4:32:51:af:30'))

    def test_setup_and_mission_write_active_config_only(self):
        import shutil, subprocess, tempfile
        with tempfile.TemporaryDirectory() as tmp:
            for d in ('scripts','src'):shutil.copytree(ROOT/d,Path(tmp)/d,ignore=shutil.ignore_patterns('__pycache__'))
            (Path(tmp)/'config').mkdir()
            base=yaml.safe_load((ROOT/'config/hardware.yaml').read_text())
            base['drones']=[dict(ip=f'10.0.0.{i+1}',port=23,marker_id=t,arm_yaw_deg=0.) for i,t in enumerate((0,1,6,3))]
            (Path(tmp)/'config/base.yaml').write_text(yaml.safe_dump(base,sort_keys=False))
            shutil.copy(ROOT/'config/fleet.yaml',Path(tmp)/'config/fleet.yaml')
            ctl=[sys.executable,str(Path(tmp)/'scripts/swarm_ctl.py')]
            r=subprocess.run(ctl+['setup','--base','config/base.yaml','--drones','2','--no-ips','--mission','circle','--omega','0.3'],
                             capture_output=True,text=True,timeout=120)
            self.assertIn('Wrote config/active.yaml',r.stdout,r.stderr)
            act=yaml.safe_load((Path(tmp)/'config/active.yaml').read_text())
            self.assertEqual([d['marker_id'] for d in act['drones']],[0,1])
            self.assertEqual(act['mission']['initial_mission'],'circle');self.assertEqual(act['mission']['circle_omega'],.3)
            r=subprocess.run(ctl+['setup','--tags','0,1,6','--no-ips'],capture_output=True,text=True,timeout=120)
            act=yaml.safe_load((Path(tmp)/'config/active.yaml').read_text())
            self.assertEqual([(d['marker_id'],d['ip']) for d in act['drones']],[(0,'10.0.0.1'),(1,'10.0.0.2'),(6,'10.0.0.3')])
            self.assertEqual(act['mission']['circle_omega'],.3)        # earlier mission choices kept
            subprocess.run(ctl+['mission','--mission','line','--altitude','0.7'],capture_output=True,text=True,timeout=120)
            act=yaml.safe_load((Path(tmp)/'config/active.yaml').read_text())
            self.assertEqual((act['mission']['initial_mission'],act['mission']['altitude']),('line',.7))
            self.assertEqual(yaml.safe_load((Path(tmp)/'config/base.yaml').read_text()),base)   # base untouched

    def test_start_runs_the_container_on_the_active_config(self):
        from unittest import mock
        ctl=self._ctl()
        calls=[]
        def fake_run(cmd,*a,**k):
            calls.append(cmd);return mock.Mock(returncode=0,stdout='',stderr='')
        with mock.patch.object(ctl.subprocess,'run',side_effect=fake_run),mock.patch.object(ctl.time,'sleep'):
            ctl.cmd_start(mock.Mock(skip_check=True,image='swarm-airlink:test'))
        run=[c for c in calls if c[:2]==['docker','run']][0]
        self.assertIn('AIRLINK_CONFIG=/config/active.yaml',run);self.assertIn('AIRLINK_ENABLE_FLIGHT=1',run)
        self.assertEqual(run[-1],'swarm-airlink:test')

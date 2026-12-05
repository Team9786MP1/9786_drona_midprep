#!/usr/bin/env bash
set -euo pipefail
# Runs only inside the built ROS image. No network links and no flight enable.
export AIRLINK_LINKS=0 AIRLINK_ENABLE_FLIGHT=0
python3 - <<'PY'
import json,os,signal,subprocess,tempfile,time,urllib.request,urllib.error
from pathlib import Path
import cv2,numpy as np,yaml,rclpy
from drona_interfaces.msg import SwarmState
with tempfile.TemporaryDirectory() as tmp:
    os.environ['AIRLINK_RUN_DIR']=tmp
    cfg=yaml.safe_load(Path('/opt/airlink/config/hardware.yaml').read_text())
    cfg['positioning'].update(camera_matrix=[900.,0.,640.,0.,900.,360.,0.,0.,1.],distortion=[0.,0.,0.,0.,0.],
                              camera_R=[1.,0.,0.,0.,-1.,0.,0.,0.,-1.],camera_T=[0.,0.,3.],floor_marker_ids=[-1],envelope_y=0.6,marker_size_m=0.08)
    config=Path(tmp)/'hardware.yaml';config.write_text(yaml.safe_dump(cfg))
    log=open(Path(tmp)/'launch.log','w+')
    p=subprocess.Popen(['ros2','launch','drona_swarm','hardware.launch.py','config:='+str(config)],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    rclpy.init();observer=rclpy.create_node('airlink_smoke_observer');seen=[]
    observer.create_subscription(SwarmState,'/swarm/estimated_state',lambda m:seen.append(m),10)
    try:
        for _ in range(60):
            if p.poll() is not None:raise RuntimeError('launch exited')
            try:
                with urllib.request.urlopen('http://localhost:8080/healthz',timeout=.3) as r:assert json.load(r)['ok']
                break
            except OSError:time.sleep(.2)
        else:raise RuntimeError('web server failed to start')
        page=urllib.request.urlopen('http://localhost:8080').read().decode()
        assert 'getUserMedia' in page and '/api/camera/frame' in page
        camera_config=json.load(urllib.request.urlopen('http://localhost:8080/api/camera/config'))
        assert camera_config['width']==1280 and camera_config['height']==720
        required={'pluto_bridge','positioning_adapter','swarm_mission','swarm_controller','swarm_safety','flight_logger','swarm_dashboard'}
        until=time.monotonic()+8.
        while time.monotonic()<until:
            rclpy.spin_once(observer,timeout_sec=.05)
            if required.issubset(set(observer.get_node_names())):break
        else:raise AssertionError(('ROS discovery incomplete',required-set(observer.get_node_names())))
        req=urllib.request.Request('http://localhost:8080/api/service',data=b'{"action":"line_wave"}',headers={'Content-Type':'application/json'})
        result=json.load(urllib.request.urlopen(req,timeout=3))
        assert result.get('ok') is False or result.get('success') is False,result
        assert 'Start rejected' in result.get('message',''),result
        image=np.full((720,1280),255,np.uint8);dictionary=cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        for mid,x in zip([int(d["marker_id"]) for d in cfg["drones"]],(208,496,784,1072)):
            marker=cv2.aruco.drawMarker(dictionary,mid,30) if not hasattr(cv2.aruco,'generateImageMarker') else cv2.aruco.generateImageMarker(dictionary,mid,30)
            image[345:375,x-15:x+15]=marker
        jpeg=cv2.imencode('.jpg',image)[1].tobytes()
        carried=None
        for sequence in range(30):
            # Use the ticket returned with the last upload, as the page does; fetch one only when there is none.
            ticket=carried or json.load(urllib.request.urlopen('http://localhost:8080/api/camera/ticket'))
            req=urllib.request.Request('http://localhost:8080/api/camera/frame',data=jpeg,headers={
                'Content-Type':'image/jpeg','X-Capture-Ticket':ticket['ticket'],
                'X-Frame-Sequence':str(sequence),'X-Media-Time':str(sequence*.05)})
            reply=json.load(urllib.request.urlopen(req));assert reply['ok']
            carried=reply.get('ticket')   # the reply carries the same dict as /api/camera/ticket
            until=time.monotonic()+.05
            while time.monotonic()<until:rclpy.spin_once(observer,timeout_sec=.01)
        if not any(len(m.drones)==4 and all(d.valid for d in m.drones) for m in seen):
            print('observed states',len(seen),'last',str(seen[-1]) if seen else None)
            raw=Path(tmp)/'topics.jsonl'
            if raw.exists():
                entries=[json.loads(x) for x in raw.read_text().splitlines() if x.strip()]
                for topic in ('/vision/localization_status','/camera/ingress_status'):
                    print(topic,[x for x in entries if x['topic']==topic][-2:])
            raise AssertionError('synthetic markers never locked')
        until=time.monotonic()+.5
        while time.monotonic()<until:rclpy.spin_once(observer,timeout_sec=.01)
        assert seen and all(not d.valid for d in seen[-1].drones),'camera loss did not invalidate tracks'
        try:urllib.request.urlopen(req)
        except urllib.error.HTTPError as e:assert e.code==422
        else:raise AssertionError('capture ticket replay accepted')
        status=json.load(urllib.request.urlopen('http://localhost:8080/api/camera/status'))
        assert 'localization' in status and status['camera']['received']>=12
        print('ROS launch, browser page/config, HTTP camera -> four valid tracks -> dropout, replay rejection, and unready start rejection: PASS')
    except Exception:
        log.flush();log.seek(0);print(log.read());raise
    finally:
        observer.destroy_node();rclpy.try_shutdown()
        os.killpg(p.pid,signal.SIGINT)
        try:p.wait(timeout=8)
        except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGTERM);p.wait(timeout=5)
PY

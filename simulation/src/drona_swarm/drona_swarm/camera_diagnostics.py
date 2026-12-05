"""Dependency-free classification of measured camera-pipeline boundaries."""

def diagnose_camera_streams(streams,localization):
    """Classify observed boundaries; topic advertisements alone prove no data.

    Returns diagnostics only. This function never enables motors or flight.
    """
    stages=[]
    def require(key,code):
        s=streams.get(key,{})
        problem=(code+'_NO_PUBLISHER' if not s.get('publishers',0) else
                 code+'_NO_DATA' if s.get('received',0)<2 else None)
        stages.append({'stage':key,'status':problem or 'DATA_RECEIVED'})
        return problem
    def result(problem):
        return {'pipeline_status':'BLOCKED' if problem else 'READY',
                'first_blocker':problem,'stages':stages}
    clock=streams.get('clock',{})
    if clock.get('received',0)<2 or clock.get('last_stamp',0)<=clock.get('first_stamp',0):
        return result('CLOCK_NOT_ADVANCING')
    for key,code in [('rgb','RAW_RGB'),('depth','RAW_DEPTH'),('info','CAMERA_INFO')]:
        problem=require(key,code)
        if problem:return result(problem)
    rgb,depth,info=(streams[k] for k in ('rgb','depth','info'))
    if len({(s.get('width'),s.get('height'),s.get('frame_id')) for s in (rgb,depth,info)})!=1:
        return result('UNREGISTERED_OR_MISMATCHED_CAMERA_STREAMS')
    if rgb.get('matched_pairs',0)<2:return result('RGB_DEPTH_NOT_SYNCHRONIZED')
    if max(rgb.get('last_capture_age_s',float('inf')),depth.get('last_capture_age_s',float('inf')))>.15:
        return result('RAW_IMAGES_STALE')
    for key,code in [('pixels','PIXEL_DETECTOR'),('measurements','DEPTH_LOCALIZER')]:
        problem=require(key,code)
        if problem:return result(problem)
    if not streams['pixels'].get('all_four_valid'):return result('FOUR_MARKERS_NOT_VISIBLE')
    if not streams['measurements'].get('all_four_valid'):return result('FOUR_VALID_DEPTH_TF_MEASUREMENTS_MISSING')
    problem=require('estimated','TRACKER')
    if problem:return result(problem)
    if not 0<=streams['estimated'].get('last_capture_age_s',float('inf'))<=.25:
        return result('TRACKER_STATE_STALE')
    if localization.get('phase')=='LOST':return result('TRACKER_LOST')
    if not localization.get('flight_ready') or not streams['estimated'].get('all_four_valid'):
        return result('TRACKER_NOT_READY')
    for key,code in [('annotated_rgb','ANNOTATED_RGB'),('annotated_depth','ANNOTATED_DEPTH')]:
        problem=require(key,code)
        if problem:return result(problem)
        if streams[key].get('encoding')!='rgb8':return result('GAZEBO_DISPLAY_ENCODING')
        if not 0<=streams[key].get('last_capture_age_s',float('inf'))<=.15:return result(code+'_STALE')
    return result(None)


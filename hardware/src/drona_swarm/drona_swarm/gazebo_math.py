"""ROS-independent transforms, camera projection and validity logic.

Gazebo multicopter native Twist control is expressed in the body frame.
These conversions rotate world-frame swarm commands using the vehicle yaw.
"""
import math
import xml.etree.ElementTree as ET


def camera_mount_pose(sdf_path):
    """Derive map<-optical from the actual static SDF model/link/sensor poses.

    This small world uses parent-relative six-value RPY poses. Named SDF
    frame graphs and moving mounts need their own TF broadcaster instead of
    guessing a transform here.
    """
    world=ET.parse(sdf_path).find('world');candidates=[]
    for model in world.findall('model'):
        for link in model.findall('link'):
            for sensor in link.findall("sensor[@type='rgbd_camera']"):
                candidates.append((model,link,sensor))
    if len(candidates)!=1:raise ValueError('Expected exactly one RGB-D sensor in the indoor world')
    model,link,sensor=candidates[0]
    if model.findtext('static','false').lower() not in ('true','1'):
        raise ValueError('Moving camera needs a dynamic TF broadcaster')
    def multiply(a,b):
        x,y,z,w=a;X,Y,Z,W=b
        return (w*X+x*W+y*Z-z*Y,w*Y-x*Z+y*W+z*X,
                w*Z+x*Y-y*X+z*W,w*W-x*X-y*Y-z*Z)
    position=(0.,0.,0.);orientation=(0.,0.,0.,1.)
    for parent in (model,link,sensor):
        pose=parent.find('pose')
        if pose is None:continue
        if pose.get('relative_to') or pose.get('rotation_format','euler_rpy')!='euler_rpy':
            raise ValueError('Explicit SDF frame/rotation format needs a TF broadcaster')
        values=tuple(map(float,pose.text.split()))
        if len(values)!=6 or not all(map(math.isfinite,values)):raise ValueError('Invalid camera pose')
        xyz=values[:3];r,p,y=values[3:]
        if pose.get('degrees','false').lower() in ('true','1'):r,p,y=map(math.radians,(r,p,y))
        cr,sr=math.cos(r/2),math.sin(r/2);cp,sp=math.cos(p/2),math.sin(p/2)
        cy,sy=math.cos(y/2),math.sin(y/2)
        q=(sr*cp*cy-cr*sp*sy,cr*sp*cy+sr*cp*sy,cr*cp*sy-sr*sp*cy,cr*cp*cy+sr*sp*sy)
        offset=rotate_body_to_world(xyz,orientation)
        position=tuple(a+b for a,b in zip(position,offset))
        orientation=multiply(orientation,q)
    # Gazebo rendering camera +X forward, +Y left, +Z up -> optical axes.
    optical=multiply(orientation,(-.5,.5,-.5,.5))
    frame=sensor.findtext('camera/optical_frame_id')
    if not frame:raise ValueError('Camera must specify an optical_frame_id')
    return position,normalized_quaternion(*optical),frame


def normalized_quaternion(x, y, z, w):
    n = math.sqrt(x*x+y*y+z*z+w*w)
    if n < 1e-9:
        raise ValueError('Invalid zero quaternion')
    return (x/n, y/n, z/n, w/n)


def yaw_from_quaternion(x, y, z, w):
    x, y, z, w = normalized_quaternion(x, y, z, w)
    return math.atan2(2.0*(w*z+x*y), 1.0-2.0*(y*y+z*z))


def rotate_body_to_world(v, q):
    x, y, z, w = normalized_quaternion(*q)
    # Euler-Rodrigues rotation; accurate even during roll/pitch excursions.
    tx = 2.0*(y*v[2]-z*v[1])
    ty = 2.0*(z*v[0]-x*v[2])
    tz = 2.0*(x*v[1]-y*v[0])
    return (v[0]+w*tx+y*tz-z*ty,
            v[1]+w*ty+z*tx-x*tz,
            v[2]+w*tz+x*ty-y*tx)


def world_velocity_to_body(v,q):
    """Full 3D world-to-body inverse quaternion rotation (incl. pitch/roll)."""
    x,y,z,w=normalized_quaternion(*q)
    return rotate_body_to_world(v,(-x,-y,-z,w))


def world_velocity_to_body_yaw(v, q):
    """Projection to yaw-aligned body commands for Gazebo's velocity plugin."""
    yaw = yaw_from_quaternion(*q)
    c, s = math.cos(yaw), math.sin(yaw)
    return (c*v[0]+s*v[1], -s*v[0]+c*v[1], v[2])


def overhead_depth_to_world(u, v, depth, width, height,
                            horizontal_fov=1.4, camera_height=5.3,
                            x_sign=-1.0, y_sign=-1.0):
    """Approximate pinhole RGBD unprojection of the downward Gazebo camera.

    Expected optical axes with SDF camera pitch=+90 degrees: image-right maps
    to negative world Y and image-down maps to negative world X. Verify on
    the installed Gazebo build using known-world markers; signs are adjustable.
    """
    if not (math.isfinite(depth) and 0.15 < depth < camera_height + 0.1):
        raise ValueError('Invalid depth')
    fx = 0.5*width / math.tan(horizontal_fov/2.0)
    fy = fx  # square pixels
    return (x_sign * (v-(height-1)/2.0) * depth/fy,
            y_sign * (u-(width-1)/2.0) * depth/fx,
            camera_height-depth)

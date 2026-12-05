"""Derive an N-drone Gazebo world and bridge config from the installed 4-drone files.

The original indoor world is never modified. For N != 4 the generated copy
  * keeps every non-drone model (room, markers, overhead RGB-D camera),
  * clones the last drone model to drone_5..drone_N (all names, plugin
    namespaces and sensor topics renamed), or removes drones above N,
  * places every drone on a ground ring whose angular order matches
    core.ring_angles(), so the formation transition never crosses paths,
  * optionally adds a perspective camera so the dashboard has a 3D view,
  * optionally (aruco=...) rebuilds the scene the hardware flies in: an ArUco
    tag (or, with marker_type 'whycon', a WhyCon ring) on every drone, drones
    on the hardware launch pads, and one overhead RGB camera with the field of
    view of a placeholder 70-degree webcam in place of the RGB-D camera.
The bridge config is rebuilt from the drone_1 entries of the original file.

ROS-independent: usable from launch files and testable offline.
"""
import copy
import math
import re
import xml.etree.ElementTree as ET
from pathlib import Path

from .core import MAX_DRONES, MIN_DRONES, line_layout, spawn_positions

PALETTE = ((0.95, 0.10, 0.10), (0.10, 0.85, 0.20), (0.10, 0.30, 1.00), (0.95, 0.10, 0.90),
           (1.00, 0.60, 0.05), (0.05, 0.85, 0.85), (0.60, 0.25, 0.95), (0.95, 0.95, 0.20),
           (0.55, 0.35, 0.15), (0.95, 0.95, 0.95))
ID_VISUAL = re.compile(r'(plutox_id|marker|aruco|apriltag|tag_|identifier)', re.I)
DRONE_NAME = re.compile(r'^drone_(\d+)$')
PERSPECTIVE_TOPIC = '/arena/perspective/image'
ARUCO_IMAGE_TOPIC = '/arena/c920/image'
ARUCO_INFO_TOPIC = '/arena/c920/camera_info'
ARUCO_PLATE_TOP = 0.1400         # top of the white plate above the drone model origin, m
ARUCO_LAYER = 0.0010             # the black square and the white cells are each this thick
ARUCO_MARKER_HEIGHT = ARUCO_PLATE_TOP + ARUCO_LAYER   # top of the black square: value for marker_height_m
ARUCO_BORDER_RATIO = 0.20        # white border / tag side (the detector needs 0.15 or more)
WHYCON_MARGIN_RATIO = 0.25       # white margin around the black ring / ring diameter


def _rename(element, old, new):
    pattern = re.compile(r'(?<![A-Za-z0-9_])' + re.escape(old) + r'(?!\d)')
    for node in element.iter():
        for key, value in list(node.attrib.items()):
            node.set(key, pattern.sub(new, value))
        if node.text:
            node.text = pattern.sub(new, node.text)


def _drone_models(world):
    found = {}
    for model in world.findall('model'):
        m = DRONE_NAME.match(model.get('name', ''))
        if m:
            found[int(m.group(1))] = model
    if not found:
        raise ValueError('No drone_<n> models found in the source world')
    return found


def _pose(model):
    pose = model.find('pose')
    values = [0.0]*6
    if pose is not None and pose.text:
        parts = [float(v) for v in pose.text.split()]
        values[:len(parts)] = parts[:6]
    return pose, values


def _set_pose(model, xyz, yaw=0.0):
    pose, values = _pose(model)
    if pose is None:
        pose = ET.Element('pose')
        model.insert(0, pose)
    pose.attrib.pop('relative_to', None)
    pose.text = f'{xyz[0]:.6f} {xyz[1]:.6f} {xyz[2]:.6f} 0 0 {yaw:.6f}'


def _recolour_ids(model, number):
    """Replace marker/ID visuals in a cloned drone with a plain coloured disc.

    Clones must not carry another drone's unique vision marker.
    """
    body = model.find('link')
    removed_pose = None
    for link in model.findall('link'):
        for visual in list(link.findall('visual')):
            if ID_VISUAL.search(visual.get('name', '')):
                if removed_pose is None and visual.find('pose') is not None:
                    removed_pose = visual.find('pose').text
                    body = link
                link.remove(visual)
    if body is None:
        return
    rgb = PALETTE[(number-1) % len(PALETTE)]
    vis = ET.SubElement(body, 'visual', name=f'plutox_id_{number}')
    ET.SubElement(vis, 'pose').text = removed_pose or '0 0 0.136 0 0 0'
    cyl = ET.SubElement(ET.SubElement(vis, 'geometry'), 'cylinder')
    ET.SubElement(cyl, 'radius').text = '0.075'
    ET.SubElement(cyl, 'length').text = '0.009'
    mat = ET.SubElement(vis, 'material')
    colour = ' '.join(f'{c:.3f}' for c in rgb) + ' 1'
    ET.SubElement(mat, 'ambient').text = colour
    ET.SubElement(mat, 'diffuse').text = colour


def _perspective_camera(world, topic=PERSPECTIVE_TOPIC, position=(-1.35, -1.35, 2.9),
                        target=(0.0, 0.0, 0.9)):
    if world.find("model[@name='perspective_camera_rig']") is not None:
        return
    dx, dy, dz = (t - p for t, p in zip(target, position))
    yaw = math.atan2(dy, dx)
    pitch = math.atan2(-dz, math.hypot(dx, dy))  # positive pitch looks down in Gazebo
    rig = ET.SubElement(world, 'model', name='perspective_camera_rig')
    ET.SubElement(rig, 'static').text = 'true'
    ET.SubElement(rig, 'pose').text = (f'{position[0]} {position[1]} {position[2]} '
                                       f'0 {pitch:.6f} {yaw:.6f}')
    link = ET.SubElement(rig, 'link', name='rig_link')
    sensor = ET.SubElement(link, 'sensor', name='perspective_camera', type='camera')
    ET.SubElement(sensor, 'always_on').text = 'true'
    ET.SubElement(sensor, 'update_rate').text = '10'
    ET.SubElement(sensor, 'topic').text = topic
    cam = ET.SubElement(sensor, 'camera')
    ET.SubElement(cam, 'horizontal_fov').text = '1.70'
    image = ET.SubElement(cam, 'image')
    ET.SubElement(image, 'width').text = '640'
    ET.SubElement(image, 'height').text = '480'
    ET.SubElement(image, 'format').text = 'R8G8B8'
    clip = ET.SubElement(cam, 'clip')
    ET.SubElement(clip, 'near').text = '0.1'
    ET.SubElement(clip, 'far').text = '30'


def aruco_cells(dictionary_name, marker_id):
    """Cells of an ArUco tag, black border included: rows top to bottom, True = white."""
    import cv2
    aruco = cv2.aruco
    if not hasattr(aruco, dictionary_name):
        raise ValueError('Unknown ArUco dictionary: ' + dictionary_name)
    code = getattr(aruco, dictionary_name)
    dictionary = (aruco.getPredefinedDictionary(code) if hasattr(aruco, 'getPredefinedDictionary')
                  else aruco.Dictionary_get(code))
    side = int(dictionary.markerSize) + 2            # one pixel per cell
    image = (aruco.generateImageMarker(dictionary, int(marker_id), side)
             if hasattr(aruco, 'generateImageMarker') else aruco.drawMarker(dictionary, int(marker_id), side))
    return [[bool(image[r][c] > 127) for c in range(side)] for r in range(side)]


def _flat_box(link, name, xyz, size, grey):
    visual = ET.SubElement(link, 'visual', name=name)
    ET.SubElement(visual, 'pose').text = f'{xyz[0]:.6f} {xyz[1]:.6f} {xyz[2]:.6f} 0 0 0'
    ET.SubElement(visual, 'cast_shadows').text = 'false'
    ET.SubElement(ET.SubElement(ET.SubElement(visual, 'geometry'), 'box'), 'size').text = (
        f'{size[0]:.6f} {size[1]:.6f} {size[2]:.6f}')
    material = ET.SubElement(visual, 'material')
    colour = f'{grey:.3f} {grey:.3f} {grey:.3f} 1'
    ET.SubElement(material, 'ambient').text = colour
    ET.SubElement(material, 'diffuse').text = colour
    ET.SubElement(material, 'specular').text = '0 0 0 1'       # matte: no glare under the lights


def _aruco_tag(model, number, cells, size, border_ratio=ARUCO_BORDER_RATIO):
    """Replace a drone's identification visual with an ArUco tag made of plain boxes.

    No texture is used, so nothing depends on how a renderer maps an image
    onto a face. Three layers: a white plate (the tag's white border), one
    black square the size of the tag, and the white cells on top of it, so the
    outline the detector measures is a single clean edge. The tag's top edge
    faces the drone's nose (model +X), which is marker_yaw_offset_deg = 90 in
    the positioning adapter. Seen from above with +X up, +Y is to the left,
    hence the sign of y below.
    """
    body = model.find('link')
    for link in model.findall('link'):
        for visual in list(link.findall('visual')):
            if ID_VISUAL.search(visual.get('name', '')):
                link.remove(visual)
                body = link
    count = len(cells)
    cell = size/count
    plate = size*(1 + 2*border_ratio)
    _flat_box(body, f'aruco_plate_{number}', (0, 0, ARUCO_PLATE_TOP - 0.001), (plate, plate, 0.002), 0.92)
    _flat_box(body, f'aruco_black_{number}', (0, 0, ARUCO_PLATE_TOP + ARUCO_LAYER/2), (size, size, ARUCO_LAYER), 0.02)
    for r, row in enumerate(cells):
        c = 0
        while c < count:
            if not row[c]:
                c += 1
                continue
            start = c
            while c < count and row[c]:
                c += 1
            _flat_box(body, f'aruco_cell_{number}_{r}_{start}',
                      ((count/2 - r - 0.5)*cell, (count/2 - (start + c)/2)*cell,
                       ARUCO_PLATE_TOP + 1.5*ARUCO_LAYER),
                      (cell, (c - start)*cell, ARUCO_LAYER), 0.92)


def _flat_disc(link, name, xyz, radius, length, grey):
    visual = ET.SubElement(link, 'visual', name=name)
    ET.SubElement(visual, 'pose').text = f'{xyz[0]:.6f} {xyz[1]:.6f} {xyz[2]:.6f} 0 0 0'
    ET.SubElement(visual, 'cast_shadows').text = 'false'
    cylinder = ET.SubElement(ET.SubElement(visual, 'geometry'), 'cylinder')
    ET.SubElement(cylinder, 'radius').text = f'{radius:.6f}'
    ET.SubElement(cylinder, 'length').text = f'{length:.6f}'
    material = ET.SubElement(visual, 'material')
    colour = f'{grey:.3f} {grey:.3f} {grey:.3f} 1'
    ET.SubElement(material, 'ambient').text = colour
    ET.SubElement(material, 'diffuse').text = colour
    ET.SubElement(material, 'specular').text = '0 0 0 1'


def _whycon_marker(model, number, outer, inner, margin_ratio=WHYCON_MARGIN_RATIO):
    """Replace a drone's identification visual with a WhyCon marker.

    The printed marker: a black ring of diameter `outer` with a white disc of
    diameter `inner` in its centre, on a white square margin. Built from plain
    shapes like the ArUco tag: white plate, black disc, white disc on top. The
    top of the black disc is at ARUCO_MARKER_HEIGHT, the height the adapter is
    given, so both marker types sit at the same place on the model. WhyCon
    carries no identity: every drone gets the same marker.
    """
    if not 0.0 < inner < outer:
        raise ValueError('WhyCon inner diameter must be between 0 and the outer diameter')
    body = model.find('link')
    for link in model.findall('link'):
        for visual in list(link.findall('visual')):
            if ID_VISUAL.search(visual.get('name', '')):
                link.remove(visual)
                body = link
    plate = outer*(1 + 2*margin_ratio)
    _flat_box(body, f'whycon_plate_{number}', (0, 0, ARUCO_PLATE_TOP - 0.001), (plate, plate, 0.002), 0.92)
    _flat_disc(body, f'whycon_ring_{number}', (0, 0, ARUCO_PLATE_TOP + ARUCO_LAYER/2), outer/2, ARUCO_LAYER, 0.02)
    _flat_disc(body, f'whycon_centre_{number}', (0, 0, ARUCO_PLATE_TOP + 1.5*ARUCO_LAYER), inner/2, ARUCO_LAYER, 0.92)


def camera_rpy_from_R(R):
    """Gazebo roll, pitch, yaw of a camera link from the adapter's camera_R.

    camera_R has the optical axes (x right, y down, z forward) as columns, in
    the map frame. A Gazebo camera looks along its link +X with +Y to the left
    and +Z up, so link X = optical z, link Y = -optical x, link Z = -optical y.
    """
    R = [[float(R[3*i + j]) for j in range(3)] for i in range(3)] if len(R) == 9 else R
    M = [[R[i][2], -R[i][0], -R[i][1]] for i in range(3)]
    sine = max(-1.0, min(1.0, -M[2][0]))
    pitch = math.asin(sine)
    if abs(sine) < 1 - 1e-9:
        return math.atan2(M[2][1], M[2][2]), pitch, math.atan2(M[1][0], M[0][0])
    # Looking straight down or up: roll and yaw turn about the same axis.
    return 0.0, pitch, math.atan2(-M[0][1], M[1][1])


def _overhead_rgb_camera(world, *, xyz, rpy, width, height, hfov, rate):
    for model in world.findall("model[@name='overhead_c920']"):
        world.remove(model)
    rig = ET.SubElement(world, 'model', name='overhead_c920')
    ET.SubElement(rig, 'static').text = 'true'
    ET.SubElement(rig, 'pose').text = (f'{xyz[0]:.6f} {xyz[1]:.6f} {xyz[2]:.6f} '
                                       f'{rpy[0]:.9f} {rpy[1]:.9f} {rpy[2]:.9f}')
    link = ET.SubElement(rig, 'link', name='camera_link')
    housing = ET.SubElement(link, 'visual', name='housing')          # behind the lens, out of view
    ET.SubElement(housing, 'pose').text = '-0.03 0 0 0 0 0'
    ET.SubElement(ET.SubElement(ET.SubElement(housing, 'geometry'), 'box'), 'size').text = '0.03 0.094 0.029'
    material = ET.SubElement(housing, 'material')
    ET.SubElement(material, 'ambient').text = '0.05 0.05 0.06 1'
    ET.SubElement(material, 'diffuse').text = '0.05 0.05 0.06 1'
    sensor = ET.SubElement(link, 'sensor', name='overhead_c920_sensor', type='camera')
    ET.SubElement(sensor, 'always_on').text = 'true'
    ET.SubElement(sensor, 'update_rate').text = f'{rate:g}'
    ET.SubElement(sensor, 'visualize').text = 'false'
    ET.SubElement(sensor, 'topic').text = ARUCO_IMAGE_TOPIC
    cam = ET.SubElement(sensor, 'camera')
    ET.SubElement(cam, 'horizontal_fov').text = f'{hfov:.9f}'
    ET.SubElement(cam, 'camera_info_topic').text = ARUCO_INFO_TOPIC
    image = ET.SubElement(cam, 'image')
    ET.SubElement(image, 'width').text = str(int(width))
    ET.SubElement(image, 'height').text = str(int(height))
    ET.SubElement(image, 'format').text = 'R8G8B8'
    clip = ET.SubElement(cam, 'clip')
    ET.SubElement(clip, 'near').text = '0.05'
    ET.SubElement(clip, 'far').text = '20'


def build_world(source, num_drones, out, *, perspective=True, aruco=None):
    """aruco, when given, is a dict:
        marker_size [m], camera_xyz, camera_R (9 values, the adapter's convention),
        width, height [px], focal [px]; optional dictionary, marker_ids,
        spacing_scale, rate [Hz], keep_rgbd, real_time_factor,
        marker_type ('aruco' or 'whycon'), whycon_outer / whycon_inner [m].
    """
    if not MIN_DRONES <= num_drones <= MAX_DRONES:
        raise ValueError(f'num_drones must be between {MIN_DRONES} and {MAX_DRONES}')
    tree = ET.parse(source)
    world = tree.getroot().find('world')
    if world is None:
        raise ValueError(f'{source} has no <world>')
    drones = _drone_models(world)
    template_no = max(drones)
    template = drones[template_no]
    ground_z = _pose(template)[1][2]
    children = list(world)
    insert_at = max(children.index(m) for m in drones.values()) + 1
    for k, model in drones.items():
        if k > num_drones:
            world.remove(model)
            insert_at -= 1
    for k in range(1, num_drones + 1):
        if k not in drones:
            clone = copy.deepcopy(template)
            _rename(clone, f'drone_{template_no}', f'drone_{k}')
            _recolour_ids(clone, k)
            world.insert(insert_at, clone)
            insert_at += 1
            drones[k] = clone
    if num_drones != 4:
        for k, xyz in enumerate(spawn_positions(num_drones, ground_z), start=1):
            _set_pose(drones[k], xyz)
    if aruco:
        kind = aruco.get('marker_type', 'aruco')
        if kind == 'whycon':
            for k in range(1, num_drones + 1):
                _whycon_marker(drones[k], k, float(aruco['whycon_outer']), float(aruco['whycon_inner']))
        elif kind == 'aruco':
            ids = list(aruco.get('marker_ids') or range(num_drones))
            if len(ids) < num_drones or len(set(ids[:num_drones])) != num_drones:
                raise ValueError('aruco marker_ids needs one different id per drone')
            dictionary = aruco.get('dictionary', 'DICT_4X4_50')
            for k in range(1, num_drones + 1):
                _aruco_tag(drones[k], k, aruco_cells(dictionary, ids[k - 1]), float(aruco['marker_size']))
        else:
            raise ValueError("marker_type must be 'aruco' or 'whycon'")
        # The pads of the hardware flight: the line slots at the mission's spacing.
        pads = line_layout(num_drones, spacing_scale=float(aruco.get('spacing_scale', 1.0)), altitude=ground_z)
        for k, xyz in enumerate(pads, start=1):
            _set_pose(drones[k], xyz)
        width, height = int(aruco['width']), int(aruco['height'])
        _overhead_rgb_camera(world, xyz=aruco['camera_xyz'], rpy=camera_rpy_from_R(aruco['camera_R']),
                             width=width, height=height,
                             hfov=2*math.atan(width/(2*float(aruco['focal']))),
                             rate=float(aruco.get('rate', 30.0)))
        speed = float(aruco.get('real_time_factor', 1.0))
        if not 0.01 <= speed <= 1.0:
            raise ValueError('real_time_factor must be between 0.01 and 1')
        for physics in world.findall('physics'):
            # Slower than real time gives a slow computer the time to render every camera frame.
            factor = physics.find('real_time_factor')
            if factor is None:
                factor = ET.SubElement(physics, 'real_time_factor')
            factor.text = f'{speed:g}'
        if not aruco.get('keep_rgbd', False):
            # One rendering camera less: nothing reads the RGB-D stream in this mode.
            for model in world.findall('model'):
                if any(link.find("sensor[@type='rgbd_camera']") is not None for link in model.findall('link')):
                    world.remove(model)
    if perspective:
        _perspective_camera(world)
    ET.indent(tree, space='  ')
    Path(out).parent.mkdir(parents=True, exist_ok=True)
    tree.write(out, encoding='utf-8', xml_declaration=True)
    return out


def build_bridge(source_yaml, num_drones, out, *, perspective=True, aruco=False):
    import yaml
    entries = yaml.safe_load(Path(source_yaml).read_text()) or []
    drone_any = re.compile(r'drone_\d+(?!\d)')
    template = [e for e in entries if any('drone_1' == m for m in
                                          re.findall(r'drone_\d+', str(e.get('ros_topic_name', ''))
                                                     + str(e.get('gz_topic_name', ''))))]
    if not template:
        raise ValueError(f'No drone_1 entries in {source_yaml}')
    others = [e for e in entries if not drone_any.search(str(e.get('ros_topic_name', ''))
                                                         + str(e.get('gz_topic_name', '')))]
    result = [others[0]] if others and others[0].get('ros_topic_name') == '/clock' else []
    rest = others[1:] if result else others
    for k in range(1, num_drones + 1):
        for e in template:
            item = dict(e)
            for key in ('ros_topic_name', 'gz_topic_name'):
                item[key] = re.sub(r'drone_1(?!\d)', f'drone_{k}', item[key])
            result.append(item)
    result.extend(rest)
    if perspective and not any(e.get('ros_topic_name') == PERSPECTIVE_TOPIC for e in result):
        result.append(dict(ros_topic_name=PERSPECTIVE_TOPIC, gz_topic_name=PERSPECTIVE_TOPIC,
                           ros_type_name='sensor_msgs/msg/Image', gz_type_name='gz.msgs.Image',
                           direction='GZ_TO_ROS', lazy=False, publisher_queue=2,
                           subscriber_queue=2, qos_profile='SENSOR_DATA'))
    if aruco:
        for topic, ros_type, gz_type in ((ARUCO_IMAGE_TOPIC, 'sensor_msgs/msg/Image', 'gz.msgs.Image'),
                                         (ARUCO_INFO_TOPIC, 'sensor_msgs/msg/CameraInfo', 'gz.msgs.CameraInfo')):
            if not any(e.get('ros_topic_name') == topic for e in result):
                result.append(dict(ros_topic_name=topic, gz_topic_name=topic, ros_type_name=ros_type,
                                   gz_type_name=gz_type, direction='GZ_TO_ROS', lazy=False,
                                   publisher_queue=2, subscriber_queue=2, qos_profile='SENSOR_DATA'))
    Path(out).parent.mkdir(parents=True, exist_ok=True)
    Path(out).write_text(f'# Generated for {num_drones} drones by drona_swarm.world_builder\n'
                         + yaml.safe_dump(result, sort_keys=False))
    return out

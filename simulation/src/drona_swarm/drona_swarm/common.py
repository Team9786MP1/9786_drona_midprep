"""ROS message conversions shared by simulation nodes."""
from geometry_msgs.msg import Point, Vector3
from drona_interfaces.msg import (DroneState, SwarmState, DroneCommand,
                                  SwarmCommand, DroneReference, SwarmReference)
from .core import IDS


def xyz(msg):
    return (float(msg.x), float(msg.y), float(msg.z))


def point(p):
    return Point(x=float(p[0]), y=float(p[1]), z=float(p[2]))


def vector(p):
    return Vector3(x=float(p[0]), y=float(p[1]), z=float(p[2]))


def timestamp(stamp):
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def now(node):
    return node.get_clock().now().nanoseconds * 1e-9


def age(node, msg):
    return now(node) - timestamp(msg.header.stamp)


def timing_tolerance(node):
    """Factor on the data-freshness limits of a node. Simulation only.

    1.0 keeps the strict limits and is what the hardware launch uses. The
    simulation launch passes a larger value: Gazebo's clock keeps running while
    a busy computer delivers a message late, so a short stall of the computer
    would otherwise read as lost data and latch a landing.
    """
    node.declare_parameter('timing_tolerance', 1.0)
    value = float(node.get_parameter('timing_tolerance').value)
    if not 1.0 <= value <= 5.0:          # also rejects NaN
        raise ValueError('timing_tolerance must be between 1.0 and 5.0')
    return value


def new_state(node, data, frame='map'):
    msg = SwarmState()
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.header.frame_id = frame
    for drone_id in IDS:
        item = data[drone_id]
        d = DroneState()
        d.drone_id = drone_id
        d.position = point(item['p'])
        d.velocity = vector(item.get('v', (0., 0., 0.)))
        d.valid = bool(item.get('valid', True))
        d.confidence = float(item.get('confidence', 1.0))
        msg.drones.append(d)
    return msg


def new_reference(node, kind, positions, velocities):
    msg = SwarmReference()
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.header.frame_id = 'map'
    msg.mission = kind
    for drone_id, p, v in zip(IDS, positions, velocities):
        item = DroneReference()
        item.drone_id = drone_id
        item.position = point(p)
        item.velocity = vector(v)
        msg.drones.append(item)
    return msg


def new_command(node, commands):
    msg = SwarmCommand()
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.header.frame_id = 'map'
    for drone_id in IDS:
        item = DroneCommand()
        item.drone_id = drone_id
        item.velocity = vector(commands.get(drone_id, (0., 0., 0.)))
        msg.drones.append(item)
    return msg


def state_dict(msg):
    return {d.drone_id: {'p': xyz(d.position), 'v': xyz(d.velocity),
                         'valid': d.valid, 'confidence': d.confidence}
            for d in msg.drones}


def reference_dict(msg):
    return {d.drone_id: {'p': xyz(d.position), 'v': xyz(d.velocity)}
            for d in msg.drones}


def command_dict(msg):
    return {d.drone_id: xyz(d.velocity) for d in msg.drones}

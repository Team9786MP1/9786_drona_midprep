"""World-frame position/velocity tracking with vertical and acceleration limits."""
import rclpy
from rclpy.node import Node
from drona_interfaces.msg import SwarmState, SwarmReference, SwarmCommand
from .core import IDS, control_velocity_limited, slew_velocity
from .common import now, age, state_dict, reference_dict, new_command, timing_tolerance


class Controller(Node):
    def __init__(self):
        super().__init__('swarm_controller')
        for key,val in [('kp_xy',1.2),('kd_xy',0.4),('kp_z',1.0),
                        ('kd_z',0.30),('max_xy_speed',0.60),
                        ('max_z_speed',0.38),('max_acceleration',0.70)]:
            self.declare_parameter(key,val)
        self.gains={k:float(self.get_parameter(k).value) for k in
                    ('kp_xy','kd_xy','kp_z','kd_z','max_xy_speed','max_z_speed','max_acceleration')}
        self.estimate=None
        self.reference=None
        self.prev={d:(0.,0.,0.) for d in IDS}
        self.last_t=None
        self.fresh=0.25*timing_tolerance(self)
        self.pub=self.create_publisher(SwarmCommand,'/swarm/control_request',10)
        self.create_subscription(SwarmState,'/swarm/estimated_state',self.on_estimate,10)
        self.create_subscription(SwarmReference,'/swarm/reference',self.on_reference,10)
        self.create_timer(0.02,self.update)

    def on_estimate(self,msg): self.estimate=msg
    def on_reference(self,msg): self.reference=msg

    def update(self):
        t=now(self)
        dt=min(0.05,max(0.0,t-self.last_t)) if self.last_t is not None else 0.02
        self.last_t=t
        command={d:(0.,0.,0.) for d in IDS}
        if (self.estimate is not None and self.reference is not None and
                0 <= age(self,self.estimate)<self.fresh and
                0 <= age(self,self.reference)<self.fresh):
            states=state_dict(self.estimate)
            refs=reference_dict(self.reference)
            if set(states)==set(IDS) and set(refs)==set(IDS):
                g=self.gains
                for d in IDS:
                    if states[d]['valid']:
                        want=control_velocity_limited(refs[d]['p'],refs[d]['v'],
                              states[d]['p'],states[d]['v'],g['kp_xy'],g['kd_xy'],
                              g['kp_z'],g['kd_z'],g['max_xy_speed'],g['max_z_speed'])
                        command[d]=slew_velocity(self.prev[d],want,
                                                 g['max_acceleration']*dt)
        self.prev=command.copy()
        self.pub.publish(new_command(self,command))


def main():
    rclpy.init()
    node=Controller()
    try:rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()

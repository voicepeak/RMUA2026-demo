"""Own the joint probe's ROS publisher and VEL control authority."""
import time

from control.control_authority.graph_monitor import GraphMonitor
from interfaces.contracts import Metadata


VEL_ACCELERATION = 4


def velocity_message(rospy, msg_class, stamp, sequence, values, *, acceleration=VEL_ACCELERATION, stop=False):
    msg = msg_class()
    msg.header.stamp = rospy.Time.from_sec(stamp)
    msg.header.seq = sequence
    msg.vx, msg.vy, msg.vz, msg.yawRate = values
    msg.va, msg.stop = acceleration, int(stop)
    return msg


class VelOutput:
    def __init__(self, rospy, msg_class, publisher, monitor, *, acceleration=VEL_ACCELERATION):
        self.rospy = rospy
        self.msg_class = msg_class
        self.publisher = publisher
        self.monitor = monitor
        self.acceleration = acceleration

    @classmethod
    def open(cls, stack, rospy, audit_graph, *, acceleration=VEL_ACCELERATION):
        from airsim_ros.msg import VelCmd
        from control.control_authority.lease import ControlLease

        stack.enter_context(ControlLease(rospy.get_param("/run_id"), "VEL"))
        publisher = rospy.Publisher("/airsim_node/drone_1/vel_body_cmd", VelCmd, queue_size=1)
        stack.callback(publisher.unregister)
        deadline = time.monotonic() + 2
        while not publisher.get_num_connections() and time.monotonic() < deadline:
            time.sleep(.01)
        if not publisher.get_num_connections():
            raise RuntimeError("NO_VEL_SUBSCRIBER")
        monitor = GraphMonitor(lambda: audit_graph(True))
        stack.callback(monitor.close)
        monitor.start()
        return cls(rospy, VelCmd, publisher, monitor, acceleration=acceleration)

    def check(self):
        self.monitor.check()

    def publish(self, source: Metadata, sequence, values, *, stop=False):
        message = velocity_message(self.rospy, self.msg_class, source.stamp, sequence, values,
                                   acceleration=self.acceleration, stop=stop)
        self.check()
        self.publisher.publish(message)

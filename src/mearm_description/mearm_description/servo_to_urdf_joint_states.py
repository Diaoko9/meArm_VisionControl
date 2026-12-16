#!/usr/bin/env python3
"""Convert MeArm *servo* joint states into *URDF* joint states.

The hardware driver publishes /joint_states with names base/shoulder/elbow/gripper and
positions = servo angle in radians (90 deg = centre). The MeArm is a parallel-linkage arm:
the elbow servo sets the forearm's ABSOLUTE angle and a passive linkage keeps the gripper
level, so the URDF (a serial chain) needs:

    base_yaw_joint   = base - 90deg
    shoulder_joint   = shoulder
    elbow_joint      = (elbow - 90deg) - shoulder
    wrist_joint      = -(elbow - 90deg)
    finger_left_joint = (gripper_closed - gripper) * finger_gain   (finger_right mimics it)

These are exactly the conventions of mearm_control's FK/IK, so the URDF tcp_link coincides
with /mearm/tip_position.
"""
import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

from mearm_description.servo_math import URDF_JOINTS, servo_to_urdf, trims_from_params


class ServoToUrdf(Node):
    def __init__(self):
        super().__init__('servo_to_urdf_joint_states')
        self.declare_parameter('input_topic', '/joint_states')
        self.declare_parameter('output_topic', '/mearm/urdf_joint_states')
        self.declare_parameter('gripper_closed_deg', 25.0)   # servo angle when jaws are closed
        self.declare_parameter('finger_gain', 1.0)            # jaw rad per servo rad (tune on the real arm)
        self.declare_parameter('finger_max_deg', 30.0)

        self.closed = math.radians(self.get_parameter('gripper_closed_deg').value)
        self.gain = float(self.get_parameter('finger_gain').value)
        self.fmax = math.radians(self.get_parameter('finger_max_deg').value)
        self.trims = trims_from_params(self)   # = home_*_deg - 90 of mearm_kinematics (set by the launch files)

        self.pub = self.create_publisher(JointState, self.get_parameter('output_topic').value, 10)
        self.sub = self.create_subscription(
            JointState, self.get_parameter('input_topic').value, self.cb, 10)
        self.get_logger().info('servo -> URDF joint state converter ready')

    def cb(self, msg: JointState):
        q = dict(zip(msg.name, msg.position))
        if not {'base', 'shoulder', 'elbow'} <= q.keys():
            return  # not a servo-space message (e.g. our own output on a shared topic)
        out = JointState()
        out.header.stamp = msg.header.stamp
        out.name = URDF_JOINTS
        out.position = servo_to_urdf(q['base'], q['shoulder'], q['elbow'], q.get('gripper', self.closed),
                                     self.closed, self.gain, self.fmax, self.trims)
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = ServoToUrdf()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Make Gazebo look exactly like the real MeArm hardware driver.

  sub /mearm/joint_commands     Float64MultiArray [base, shoulder, elbow, gripper, (duration s)] servo deg
      -> clamps like hardware_driver_node, samples the same raised-cosine profile and sends a
         JointTrajectory (URDF space, incl. passive wrist + mirrored jaw) to /arm_controller/joint_trajectory
  sub /mearm/urdf_joint_states  (from joint_state_broadcaster)
      -> pub /joint_states in SERVO space (names base/shoulder/elbow/gripper, radians)

So kinematics_solver, the PLC bridge, the target_xyz CLI and future vision nodes run unchanged
against Gazebo, the mock driver or the real Raspberry Pi.
"""
import math

import rclpy
from builtin_interfaces.msg import Duration
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from mearm_description.servo_math import (SERVO_JOINTS, URDF_JOINTS, servo_to_urdf, trims_from_params,
                                          urdf_to_servo)


class GzServoBridge(Node):
    def __init__(self):
        super().__init__('mearm_hardware_driver')   # same name -> same params as the real driver
        for name, val in [('home_base_deg', 90.0), ('home_shoulder_deg', 90.0),
                          ('home_elbow_deg', 90.0), ('home_gripper_deg', 12.5),
                          ('min_arm_deg', 15.0), ('max_arm_deg', 165.0),
                          ('min_gripper_deg', 0.0), ('max_gripper_deg', 25.0),
                          ('finger_gain', 1.0), ('trajectory_points', 25)]:
            self.declare_parameter(name, val)
        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.limits = {'base': (0.0, 180.0),
                       'shoulder': (p('min_arm_deg'), p('max_arm_deg')),
                       'elbow': (p('min_arm_deg'), p('max_arm_deg')),
                       'gripper': (p('min_gripper_deg'), p('max_gripper_deg'))}
        self.closed = math.radians(p('max_gripper_deg'))
        self.gain = float(p('finger_gain'))
        self.npts = int(p('trajectory_points'))
        self.trims = trims_from_params(self)
        self.current = [p('home_base_deg'), p('home_shoulder_deg'), p('home_elbow_deg'), p('home_gripper_deg')]

        self.traj_pub = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
        self.state_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.create_subscription(Float64MultiArray, '/mearm/joint_commands', self.cmd_cb, 10)
        self.create_subscription(JointState, '/mearm/urdf_joint_states', self.state_cb, 10)
        self.get_logger().info('Gazebo servo bridge ready (acts as mearm_hardware_driver)')

    def clamp(self, j, v):
        lo, hi = self.limits[j]
        c = max(lo, min(hi, float(v)))
        if abs(c - float(v)) > 1e-6:
            self.get_logger().warn(f'{j}: {float(v):.1f} deg clamped to {c:.1f} deg')
        return c

    def cmd_cb(self, msg):
        if len(msg.data) < 4:
            return
        dur = msg.data[4] if len(msg.data) >= 5 and msg.data[4] > 0.1 else 1.5
        target = [self.clamp(j, msg.data[i]) for i, j in enumerate(SERVO_JOINTS)]
        start = list(self.current)
        traj = JointTrajectory()
        traj.joint_names = URDF_JOINTS
        for k in range(1, self.npts + 1):
            s = (1.0 - math.cos(math.pi * k / self.npts)) / 2.0     # same profile as the real driver
            deg = [a + (b - a) * s for a, b in zip(start, target)]
            pt = JointTrajectoryPoint()
            pt.positions = servo_to_urdf(*[math.radians(d) for d in deg], self.closed, self.gain,
                                         trims=self.trims)
            t = dur * k / self.npts
            pt.time_from_start = Duration(sec=int(t), nanosec=int((t % 1.0) * 1e9))
            traj.points.append(pt)
        self.traj_pub.publish(traj)
        self.get_logger().info(
            f'[gz] -> Base:{target[0]:.1f} Shld:{target[1]:.1f} Elbw:{target[2]:.1f} Grip:{target[3]:.1f} ({dur:.1f}s)')

    def state_cb(self, msg):
        q = dict(zip(msg.name, msg.position))
        if not set(URDF_JOINTS[:4]) <= q.keys():
            return
        servo = urdf_to_servo(q, self.closed, self.gain, self.trims)
        self.current = [math.degrees(v) for v in servo]
        js = JointState()
        js.header.stamp = msg.header.stamp
        js.header.frame_id = 'base_link'
        js.name = SERVO_JOINTS
        js.position = servo
        self.state_pub.publish(js)


def main(args=None):
    rclpy.init(args=args)
    node = GzServoBridge()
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

#!/usr/bin/env python3
"""Drop-in software replacement for mearm_control/hardware_driver_node (no pigpio, no servos).

Same node name, parameters, topics and motion profile (50 Hz raised-cosine interpolation,
same joint clamps), so the whole stack - kinematics_solver, PLC bridge, target_xyz CLI, a
future vision node - can be tested on a laptop and then run unchanged on the Raspberry Pi.

  sub: /mearm/joint_commands  Float64MultiArray [base, shoulder, elbow, gripper, (duration s)]  (deg)
  pub: /joint_states          JointState (servo angles in rad, names base/shoulder/elbow/gripper)
"""
import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray


class MockHardwareDriver(Node):
    def __init__(self):
        super().__init__('mearm_hardware_driver')
        for name, val in [('home_base_deg', 90.0), ('home_shoulder_deg', 90.0),
                          ('home_elbow_deg', 90.0), ('home_gripper_deg', 12.5),
                          ('min_arm_deg', 15.0), ('max_arm_deg', 165.0),
                          ('min_gripper_deg', 0.0), ('max_gripper_deg', 25.0)]:
            self.declare_parameter(name, val)
        p = lambda n: float(self.get_parameter(n).value)  # noqa: E731

        self.joint_names = ['base', 'shoulder', 'elbow', 'gripper']
        self.limits = {
            'base': (0.0, 180.0),
            'shoulder': (p('min_arm_deg'), p('max_arm_deg')),
            'elbow': (p('min_arm_deg'), p('max_arm_deg')),
            'gripper': (p('min_gripper_deg'), p('max_gripper_deg')),
        }
        self.current = {'base': p('home_base_deg'), 'shoulder': p('home_shoulder_deg'),
                        'elbow': p('home_elbow_deg'), 'gripper': p('home_gripper_deg')}
        self.start = dict(self.current)
        self.target = dict(self.current)
        self.rate_hz = 50.0
        self.moving = False
        self.step = 0
        self.total = 1

        self.create_subscription(Float64MultiArray, '/mearm/joint_commands', self.cmd_cb, 10)
        self.pub = self.create_publisher(JointState, '/joint_states', 10)
        self.create_timer(1.0 / self.rate_hz, self.loop)
        self.get_logger().info('MOCK hardware driver started (no servos are moved)')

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
        self.start = dict(self.current)
        for i, j in enumerate(self.joint_names):
            self.target[j] = self.clamp(j, msg.data[i])
        self.total = max(1, int(dur * self.rate_hz))
        self.step = 0
        self.moving = True
        t = self.target
        self.get_logger().info(
            f"[mock] -> Base:{t['base']:.1f} Shld:{t['shoulder']:.1f} "
            f"Elbw:{t['elbow']:.1f} Grip:{t['gripper']:.1f} ({dur:.1f}s)")

    def loop(self):
        if self.moving:
            self.step += 1
            s = (1.0 - math.cos(math.pi * self.step / self.total)) / 2.0
            for j in self.joint_names:
                self.current[j] = self.start[j] + (self.target[j] - self.start[j]) * s
            if self.step >= self.total:
                self.moving = False
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.header.frame_id = 'base_link'
        js.name = self.joint_names
        js.position = [math.radians(self.current[j]) for j in self.joint_names]
        self.pub.publish(js)


def main(args=None):
    rclpy.init(args=args)
    node = MockHardwareDriver()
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

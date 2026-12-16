#!/usr/bin/env python3
import math
import pigpio
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import JointState

class HardwareDriverNode(Node):
    def __init__(self):
        super().__init__('mearm_hardware_driver')

        self.declare_parameter('home_base_deg', 90.0)
        self.declare_parameter('home_shoulder_deg', 90.0)
        self.declare_parameter('home_elbow_deg', 90.0)
        self.declare_parameter('home_gripper_deg', 12.5)
        self.declare_parameter('min_arm_deg', 15.0)
        self.declare_parameter('max_arm_deg', 165.0)
        self.declare_parameter('min_gripper_deg', 0.0)
        self.declare_parameter('max_gripper_deg', 25.0)

        self.pi = pigpio.pi()
        if not self.pi.connected:
            raise RuntimeError("pigpiod not running! Check: systemctl status pigpiod")

        self.joint_names = ['base', 'shoulder', 'elbow', 'gripper']
        self.pins = {'base': 18, 'shoulder': 23, 'elbow': 24, 'gripper': 25}

        min_arm = self.get_parameter('min_arm_deg').value
        max_arm = self.get_parameter('max_arm_deg').value
        min_grp = self.get_parameter('min_gripper_deg').value
        max_grp = self.get_parameter('max_gripper_deg').value

        self.limits = {
            'base': (0.0, 180.0),
            'shoulder': (min_arm, max_arm),
            'elbow': (min_arm, max_arm),
            'gripper': (min_grp, max_grp)
        }

        self.current_angles = {
            'base': self.get_parameter('home_base_deg').value,
            'shoulder': self.get_parameter('home_shoulder_deg').value,
            'elbow': self.get_parameter('home_elbow_deg').value,
            'gripper': self.get_parameter('home_gripper_deg').value
        }
        self.start_angles = self.current_angles.copy()
        self.target_angles = self.current_angles.copy()

        self.rate_hz = 50.0
        self.is_moving = False
        self.current_step = 0
        self.total_steps = 1
        self.settle_ticks = 50

        self.cmd_sub = self.create_subscription(
            Float64MultiArray, '/mearm/joint_commands', self.cmd_callback, 10
        )
        self.state_pub = self.create_publisher(JointState, '/joint_states', 10)

        for j in self.joint_names:
            self.write_servo(j, self.current_angles[j])

        self.timer = self.create_timer(1.0 / self.rate_hz, self.control_loop)
        self.get_logger().info("Hardware Driver Node Started (50Hz DMA S-Curve active).")

    def clamp(self, joint: str, val: float) -> float:
        lo, hi = self.limits[joint]
        return max(lo, min(hi, float(val)))

    def write_servo(self, joint: str, angle: float):
        c = self.clamp(joint, angle)
        pw = int(500.0 + (c / 180.0) * 2000.0)
        self.pi.set_servo_pulsewidth(self.pins[joint], pw)

    def cmd_callback(self, msg: Float64MultiArray):
        if len(msg.data) < 4:
            return
        dur = msg.data[4] if len(msg.data) >= 5 and msg.data[4] > 0.1 else 1.5
        self.start_angles = self.current_angles.copy()
        for i, j in enumerate(self.joint_names):
            self.target_angles[j] = self.clamp(j, msg.data[i])
        self.total_steps = max(1, int(dur * self.rate_hz))
        self.current_step = 0
        self.is_moving = True
        self.get_logger().info(
            f"Moving -> Base:{self.target_angles['base']:.1f}°, Shld:{self.target_angles['shoulder']:.1f}°, "
            f"Elbw:{self.target_angles['elbow']:.1f}°, Grip:{self.target_angles['gripper']:.1f}° ({dur:.1f}s)"
        )

    def control_loop(self):
        if self.is_moving:
            self.current_step += 1
            s = (1.0 - math.cos(math.pi * (self.current_step / self.total_steps))) / 2.0
            for j in self.joint_names:
                ang = self.start_angles[j] + (self.target_angles[j] - self.start_angles[j]) * s
                self.current_angles[j] = ang
                self.write_servo(j, ang)
            if self.current_step >= self.total_steps:
                self.is_moving = False
                self.settle_ticks = 10
        elif self.settle_ticks > 0:
            self.settle_ticks -= 1
            if self.settle_ticks == 0:
                self.pi.set_servo_pulsewidth(self.pins['base'], 0)
                self.pi.set_servo_pulsewidth(self.pins['gripper'], 0)

        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.header.frame_id = 'base_link'
        js.name = self.joint_names
        js.position = [math.radians(self.current_angles[j]) for j in self.joint_names]
        self.state_pub.publish(js)

    def shutdown(self):
        for p in self.pins.values():
            self.pi.set_servo_pulsewidth(p, 0)
        self.pi.stop()

def main(args=None):
    rclpy.init(args=args)
    node = HardwareDriverNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

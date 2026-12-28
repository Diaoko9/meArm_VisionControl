#!/usr/bin/env python3
import math

from geometry_msgs.msg import PointStamped
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray


class KinematicsNode(Node):
    def __init__(self):
        super().__init__('mearm_kinematics')

        self.declare_parameter('L0', 68.0)
        self.declare_parameter('L1', 80.0)
        self.declare_parameter('L2', 80.0)
        self.declare_parameter('L3', 58.0)
        self.declare_parameter('home_base_deg', 90.0)
        self.declare_parameter('home_shoulder_deg', 90.0)
        self.declare_parameter('home_elbow_deg', 90.0)
        self.declare_parameter('min_base_deg', 0.0)
        self.declare_parameter('max_base_deg', 180.0)
        self.declare_parameter('min_shoulder_deg', 45.0)
        self.declare_parameter('max_shoulder_deg', 120.0)
        self.declare_parameter('min_elbow_deg', 25.0)
        self.declare_parameter('max_elbow_deg', 120.0)
        self.declare_parameter('invert_shoulder', True)

        self.current_gripper = 90.0

        self.state_sub = self.create_subscription(JointState, '/joint_states', self.state_cb, 10)
        self.xyz_sub = self.create_subscription(
            Float64MultiArray, '/mearm/target_xyz', self.xyz_cb, 10
        )
        self.tip_pub = self.create_publisher(PointStamped, '/mearm/tip_position', 10)
        self.joint_pub = self.create_publisher(Float64MultiArray, '/mearm/joint_commands', 10)

        self.get_logger().info(
            'Kinematics Node Started (FK -> /mearm/tip_position | IK <- /mearm/target_xyz).'
        )

    def get_links(self):
        return (
            self.get_parameter('L0').value,
            self.get_parameter('L1').value,
            self.get_parameter('L2').value,
            self.get_parameter('L3').value,
        )

    def state_cb(self, msg: JointState):
        L0, L1, L2, L3 = self.get_links()
        rad = dict(zip(msg.name, msg.position))
        self.current_gripper = math.degrees(rad.get('gripper', math.pi / 2))

        th_b = rad.get('base', math.pi / 2)
        raw_s = rad.get('shoulder', math.pi / 2)
        th_s = (math.pi - raw_s) if self.get_parameter('invert_shoulder').value else raw_s
        th_e = rad.get('elbow', math.pi / 2) - (math.pi / 2)

        r = L1 * math.cos(th_s) + L2 * math.cos(th_e) + L3
        pt = PointStamped()
        pt.header = msg.header
        pt.point.x = float(r * math.cos(th_b))
        pt.point.y = float(r * math.sin(th_b))
        pt.point.z = float(L0 + L1 * math.sin(th_s) + L2 * math.sin(th_e))
        self.tip_pub.publish(pt)

    def xyz_cb(self, msg: Float64MultiArray):
        if len(msg.data) < 3:
            return
        x, y, z = float(msg.data[0]), float(msg.data[1]), float(msg.data[2])
        grip = float(msg.data[3]) if len(msg.data) >= 4 else self.current_gripper
        dur = float(msg.data[4]) if len(msg.data) >= 5 else 1.8

        L0, L1, L2, L3 = self.get_links()
        base_deg = math.degrees(math.atan2(y, x))
        r_w = math.hypot(x, y) - L3
        z_w = z - L0
        D = math.hypot(r_w, z_w)

        if r_w < 5.0 or D > (L1 + L2 - 1.0) or D < 20.0:
            self.get_logger().error(
                f'[IK Out of Reach] XYZ({x:.0f},{y:.0f},{z:.0f}) -> '
                f'D={D:.1f}mm (Max={L1 + L2:.0f}mm)'
            )
            return

        alpha1 = math.atan2(z_w, r_w)
        c_a2 = max(-1.0, min(1.0, (L1**2 + D**2 - L2**2) / (2.0 * L1 * D)))
        c_b = max(-1.0, min(1.0, (L1**2 + L2**2 - D**2) / (2.0 * L1 * L2)))

        shld_geom_deg = math.degrees(alpha1 + math.acos(c_a2))
        if self.get_parameter('invert_shoulder').value:
            shld_deg = 180.0 - shld_geom_deg
        else:
            shld_deg = shld_geom_deg
        elbw_deg = math.degrees((alpha1 + math.acos(c_a2)) - (math.pi - math.acos(c_b))) + 90.0

        # Apply Home Trim
        base_deg += (self.get_parameter('home_base_deg').value - 90.0)
        shld_deg += (self.get_parameter('home_shoulder_deg').value - 90.0)
        elbw_deg += (self.get_parameter('home_elbow_deg').value - 90.0)

        b_min = float(self.get_parameter('min_base_deg').value)
        b_max = float(self.get_parameter('max_base_deg').value)
        s_min = float(self.get_parameter('min_shoulder_deg').value)
        s_max = float(self.get_parameter('max_shoulder_deg').value)
        e_min = float(self.get_parameter('min_elbow_deg').value)
        e_max = float(self.get_parameter('max_elbow_deg').value)

        if not (b_min <= base_deg <= b_max):
            self.get_logger().error(
                f'[IK Joint Limit] XYZ({x:.0f},{y:.0f},{z:.0f}) requires '
                f'Base={base_deg:.1f}° outside [{b_min:.0f}..{b_max:.0f}°]'
            )
            return
        if not (s_min <= shld_deg <= s_max) or not (e_min <= elbw_deg <= e_max):
            self.get_logger().error(
                f'[IK Joint Limit] XYZ({x:.0f},{y:.0f},{z:.0f}) requires '
                f'Shld={shld_deg:.1f}° [{s_min:.0f}..{s_max:.0f}°], '
                f'Elbw={elbw_deg:.1f}° [{e_min:.0f}..{e_max:.0f}°]'
            )
            return

        cmd = Float64MultiArray()
        cmd.data = [float(base_deg), float(shld_deg), float(elbw_deg), float(grip), float(dur)]
        self.joint_pub.publish(cmd)
        self.get_logger().info(
            f'[IK Solved] XYZ({x:.0f}, {y:.0f}, {z:.0f}mm) -> '
            f'Base:{base_deg:.1f}°, Shld:{shld_deg:.1f}°, Elbw:{elbw_deg:.1f}°'
        )


def main(args=None):
    rclpy.init(args=args)
    node = KinematicsNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

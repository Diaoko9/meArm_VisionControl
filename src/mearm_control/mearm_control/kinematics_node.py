#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PointStamped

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
        self.declare_parameter('min_arm_deg', 15.0)
        self.declare_parameter('max_arm_deg', 165.0)

        self.current_gripper = 12.5

        self.state_sub = self.create_subscription(JointState, '/joint_states', self.state_cb, 10)
        self.xyz_sub   = self.create_subscription(Float64MultiArray, '/mearm/target_xyz', self.xyz_cb, 10)
        self.tip_pub   = self.create_publisher(PointStamped, '/mearm/tip_position', 10)
        self.joint_pub = self.create_publisher(Float64MultiArray, '/mearm/joint_commands', 10)

        self.get_logger().info("Kinematics Node Started (FK -> /mearm/tip_position | IK <- /mearm/target_xyz).")

    def get_links(self):
        return (
            self.get_parameter('L0').value,
            self.get_parameter('L1').value,
            self.get_parameter('L2').value,
            self.get_parameter('L3').value
        )

    def trims_rad(self):
        """Servo zero-offset trims (home_*_deg - 90) in radians."""
        return (
            math.radians(self.get_parameter('home_base_deg').value - 90.0),
            math.radians(self.get_parameter('home_shoulder_deg').value - 90.0),
            math.radians(self.get_parameter('home_elbow_deg').value - 90.0),
        )

    def state_cb(self, msg: JointState):
        L0, L1, L2, L3 = self.get_links()
        rad = dict(zip(msg.name, msg.position))
        self.current_gripper = math.degrees(rad.get('gripper', 0.218))
        tb, ts, te = self.trims_rad()

        # Remove the same trim that xyz_cb adds, so FK and IK are exact inverses.
        th_b = rad.get('base', math.pi / 2) - tb
        th_s = rad.get('shoulder', math.pi / 2) - ts
        th_e = rad.get('elbow', math.pi / 2) - te - (math.pi / 2)

        r = L1 * math.cos(th_s) + L2 * math.cos(th_e) + L3
        pt = PointStamped()
        pt.header = msg.header
        pt.point.x = float(r * math.cos(th_b))
        pt.point.y = float(r * math.sin(th_b))
        pt.point.z = float(L0 + L1 * math.sin(th_s) + L2 * math.sin(th_e))
        self.tip_pub.publish(pt)

    def solve_ik(self, x: float, y: float, z: float):
        """Elbow-up IK. Returns (ok, (base, shoulder, elbow) servo deg incl. trim, reason)."""
        L0, L1, L2, L3 = self.get_links()
        lo = self.get_parameter('min_arm_deg').value
        hi = self.get_parameter('max_arm_deg').value

        base_deg = math.degrees(math.atan2(y, x))
        r_w = math.hypot(x, y) - L3
        z_w = z - L0
        D = math.hypot(r_w, z_w)

        if r_w < 5.0:
            return False, None, f"too close to the base tower (r_wrist={r_w:.1f}mm)"
        if D > (L1 + L2 - 1.0) or D < 20.0:
            return False, None, f"out of reach: D={D:.1f}mm, allowed [20..{L1 + L2 - 1.0:.0f}mm]"

        alpha1 = math.atan2(z_w, r_w)
        c_a2 = max(-1.0, min(1.0, (L1**2 + D**2 - L2**2) / (2.0 * L1 * D)))
        c_b = max(-1.0, min(1.0, (L1**2 + L2**2 - D**2) / (2.0 * L1 * L2)))
        shld_deg = math.degrees(alpha1 + math.acos(c_a2))
        elbw_deg = math.degrees((alpha1 + math.acos(c_a2)) - (math.pi - math.acos(c_b))) + 90.0

        # Apply servo zero-offset trim
        base_deg += (self.get_parameter('home_base_deg').value - 90.0)
        shld_deg += (self.get_parameter('home_shoulder_deg').value - 90.0)
        elbw_deg += (self.get_parameter('home_elbow_deg').value - 90.0)

        if not (0.0 <= base_deg <= 180.0):
            return False, None, f"base={base_deg:.1f} deg outside 0..180 (target behind the arm)"
        if not (lo <= shld_deg <= hi) or not (lo <= elbw_deg <= hi):
            return False, None, (f"Shld={shld_deg:.1f} / Elbw={elbw_deg:.1f} deg outside servo limits "
                                 f"[{lo:.0f}..{hi:.0f}]")
        return True, (base_deg, shld_deg, elbw_deg), "OK"

    def xyz_cb(self, msg: Float64MultiArray):
        if len(msg.data) < 3:
            return
        x, y, z = float(msg.data[0]), float(msg.data[1]), float(msg.data[2])
        grip = float(msg.data[3]) if len(msg.data) >= 4 else self.current_gripper
        dur  = float(msg.data[4]) if len(msg.data) >= 5 else 1.8

        ok, angles, reason = self.solve_ik(x, y, z)
        if not ok:
            # Never forward an unreachable pose: the driver would silently clamp it
            # and the arm would stop somewhere else without any error.
            self.get_logger().error(f"[IK Rejected] XYZ({x:.0f},{y:.0f},{z:.0f}mm): {reason}")
            return
        base_deg, shld_deg, elbw_deg = angles

        cmd = Float64MultiArray()
        cmd.data = [float(base_deg), float(shld_deg), float(elbw_deg), float(grip), float(dur)]
        self.joint_pub.publish(cmd)
        self.get_logger().info(
            f"[IK Solved] XYZ({x:.0f}, {y:.0f}, {z:.0f}mm) -> Base:{base_deg:.1f}°, Shld:{shld_deg:.1f}°, Elbw:{elbw_deg:.1f}°"
        )

def main(args=None):
    rclpy.init(args=args)
    node = KinematicsNode()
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

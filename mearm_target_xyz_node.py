#!/usr/bin/env python3
import math
import threading
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from geometry_msgs.msg import PointStamped

class MeArmTargetXyzNode(Node):
    def __init__(self):
        super().__init__('mearm_target_xyz_node')

        # 1. Calibrated Physical Link Lengths (mm)
        self.L0 = 52.0   # Desk to Shoulder pivot screw center (mm)
        self.L1 = 80.0   # Shoulder screw to Elbow screw (mm)
        self.L2 = 80.0   # Elbow screw to Wrist screw (mm)
        self.L3 = 38.0   # Wrist screw to Gripper jaw pinch center (mm)

        # 2. Servo Spline Zero-Offset Trim (Degrees)
        self.base_offset_deg = 0.0
        self.shld_offset_deg = 0.0
        self.elbw_offset_deg = 0.0

        # Widened safe mechanical limits so Elbow can reach down to Z=20mm on the desk
        self.limits = {
            'base': (0.0, 180.0),
            'shoulder': (15.0, 165.0),
            'elbow': (15.0, 165.0),
            'gripper': (0.0, 25.0)
        }

        self.last_gripper = 25.0  # Closed pointer mode for calibration
        self.default_duration = 1.8
        self.live_tip = (0.0, 118.0, 132.0)

        self.joint_pub = self.create_publisher(Float64MultiArray, '/mearm/joint_commands', 10)
        self.xyz_sub = self.create_subscription(Float64MultiArray, '/mearm/target_xyz', self.xyz_topic_callback, 10)
        self.tip_sub = self.create_subscription(PointStamped, '/mearm/tip_position', self.tip_callback, 10)

        self.get_logger().info("MeArm Target XYZ + Calibration Node Ready! (Limits: 15°..165°)")

    def tip_callback(self, msg: PointStamped):
        self.live_tip = (msg.point.x, msg.point.y, msg.point.z)

    def solve_ik(self, x: float, y: float, z: float):
        base_rad = math.atan2(y, x)
        base_deg = math.degrees(base_rad) + self.base_offset_deg
        if not (self.limits['base'][0] <= base_deg <= self.limits['base'][1]):
            return False, None, f"Base angle {base_deg:.1f}° out of range [0..180°]"

        r_total = math.hypot(x, y)
        r_w = r_total - self.L3
        z_w = z - self.L0

        if r_w < 5.0:
            return False, None, f"Target too close to base tower (r_w={r_w:.1f}mm)"

        D = math.hypot(r_w, z_w)
        max_reach = self.L1 + self.L2 - 1.0
        if D > max_reach or D < 25.0:
            return False, None, f"Distance D={D:.1f}mm outside reach [25..{max_reach:.0f}mm]"

        alpha1 = math.atan2(z_w, r_w)
        cos_alpha2 = max(-1.0, min(1.0, (self.L1**2 + D**2 - self.L2**2) / (2.0 * self.L1 * D)))
        cos_beta   = max(-1.0, min(1.0, (self.L1**2 + self.L2**2 - D**2) / (2.0 * self.L1 * self.L2)))

        alpha2 = math.acos(cos_alpha2)
        beta   = math.acos(cos_beta)

        th_shld_rad = alpha1 + alpha2
        th_elbw_horiz_rad = th_shld_rad - (math.pi - beta)

        shld_deg = math.degrees(th_shld_rad) + self.shld_offset_deg
        elbw_deg = math.degrees(th_elbw_horiz_rad) + 90.0 + self.elbw_offset_deg

        sh_min, sh_max = self.limits['shoulder']
        el_min, el_max = self.limits['elbow']
        if not (sh_min <= shld_deg <= sh_max) or not (el_min <= elbw_deg <= el_max):
            return False, None, f"Angles (Shld={shld_deg:.1f}°, Elbw={elbw_deg:.1f}°) exceed limits [{sh_min}..{sh_max}°]"

        return True, (base_deg, shld_deg, elbw_deg), f"r_w={r_w:.1f}mm, z_w={z_w:.1f}mm, D={D:.1f}mm"

    def execute_xyz_move(self, x: float, y: float, z: float, grip: float, duration: float):
        grip = max(0.0, min(25.0, float(grip)))
        duration = max(0.3, float(duration))

        ok, angles, info = self.solve_ik(x, y, z)
        if not ok:
            self.get_logger().error(f"[IK REJECTED] {info}")
            return False

        base_d, shld_d, elbw_d = angles
        self.last_gripper = grip

        cmd = Float64MultiArray()
        cmd.data = [float(base_d), float(shld_d), float(elbw_d), float(grip), float(duration)]
        self.joint_pub.publish(cmd)

        self.get_logger().info(
            f"[IK MOVE] Target({x:.1f}, {y:.1f}, {z:.1f}mm) -> "
            f"Base:{base_d:.1f}°, Shld:{shld_d:.1f}°, Elbw:{elbw_d:.1f}°, Grip:{grip:.1f}° [{info}]"
        )
        return True

    def xyz_topic_callback(self, msg: Float64MultiArray):
        if len(msg.data) >= 3:
            grip = msg.data[3] if len(msg.data) >= 4 else self.last_gripper
            dur  = msg.data[4] if len(msg.data) >= 5 else self.default_duration
            self.execute_xyz_move(msg.data[0], msg.data[1], msg.data[2], grip, dur)


def interactive_cli_loop(node: MeArmTargetXyzNode):
    print("\n" + "="*72)
    print("  MeArm V3.0 IK Desk Calibration & 3-Point Validator (Steps 2.1 & 2.4)")
    print("="*72)
    print("  3-Point Validation Shortcuts:")
    print("    pt1               -> Move to Test Point 1: Center (X=0,   Y=135, Z=30mm)")
    print("    pt2               -> Move to Test Point 2: Right  (X=60,  Y=120, Z=30mm)")
    print("    pt3               -> Move to Test Point 3: Left   (X=-60, Y=120, Z=30mm)")
    print("    home              -> Move to Home Pose (90°, 90°, 90°)")
    print("  Live Calibration Commands:")
    print("    show              -> Print current L0..L3 and angle offsets")
    print("    set L0 54.5       -> Update link length (L0, L1, L2, or L3 in mm)")
    print("    off shld -3.0     -> Add angular trim to base, shld, or elbw (deg)")
    print("="*72 + "\n")

    last_target = (0.0, 135.0, 30.0)

    while rclpy.ok():
        try:
            line = input("Calibrate/XYZ >> ").strip()
            if not line:
                continue
            low = line.lower()
            if low in ('q', 'quit', 'exit'):
                rclpy.shutdown()
                break
            if low == 'home':
                cmd = Float64MultiArray(data=[90.0 + node.base_offset_deg, 90.0 + node.shld_offset_deg, 90.0 + node.elbw_offset_deg, 12.5, 1.8])
                node.joint_pub.publish(cmd)
                continue
            if low == 'pt1':
                last_target = (0.0, 135.0, 30.0)
                node.execute_xyz_move(*last_target, 25.0, 2.0)
                continue
            if low == 'pt2':
                last_target = (60.0, 120.0, 30.0)
                node.execute_xyz_move(*last_target, 25.0, 2.0)
                continue
            if low == 'pt3':
                last_target = (-60.0, 120.0, 30.0)
                node.execute_xyz_move(*last_target, 25.0, 2.0)
                continue
            if low == 'show':
                print(f"  [Links]   L0={node.L0:.1f}mm, L1={node.L1:.1f}mm, L2={node.L2:.1f}mm, L3={node.L3:.1f}mm")
                print(f"  [Offsets] base={node.base_offset_deg:+.1f}°, shld={node.shld_offset_deg:+.1f}°, elbw={node.elbw_offset_deg:+.1f}°")
                continue
            if low.startswith('set '):
                _, param, val = low.split()
                setattr(node, param.upper(), float(val))
                print(f"  -> Updated {param.upper()} = {float(val):.1f}mm. Re-moving to {last_target}...")
                node.execute_xyz_move(*last_target, 25.0, 1.2)
                continue
            if low.startswith('off '):
                _, joint, val = low.split()
                attr = f"{joint[:4]}_offset_deg"
                if hasattr(node, attr):
                    setattr(node, attr, float(val))
                    print(f"  -> Updated {attr} = {float(val):+.1f}°. Re-moving to {last_target}...")
                    node.execute_xyz_move(*last_target, 25.0, 1.2)
                continue

            parts = [float(p) for p in low.replace(',', ' ').split()]
            if len(parts) >= 3:
                last_target = (parts[0], parts[1], parts[2])
                grip = parts[3] if len(parts) >= 4 else node.last_gripper
                dur  = parts[4] if len(parts) >= 5 else node.default_duration
                node.execute_xyz_move(parts[0], parts[1], parts[2], grip, dur)

        except Exception as e:
            print(f"  [!] Input error: {e}")


def main(args=None):
    rclpy.init(args=args)
    node = MeArmTargetXyzNode()
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()
    try:
        interactive_cli_loop(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
EOF

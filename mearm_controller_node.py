#!/usr/bin/env python3
import math
import pigpio
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PointStamped

class MeArmControllerNode(Node):
    def __init__(self):
        super().__init__('mearm_controller_node')

        # 1. Connect to pigpiod DMA daemon
        self.pi = pigpio.pi()
        if not self.pi.connected:
            self.get_logger().error("Cannot connect to pigpiod! Make sure pigpiod.service is active.")
            raise RuntimeError("pigpiod not running")

        # 2. Hardware Pin Mapping & Calibrated Mechanical Limits (Degrees)
        self.joint_names = ['base', 'shoulder', 'elbow', 'gripper']
        self.pins = {
            'base': 18,      # Physical Pin 12
            'shoulder': 23,  # Physical Pin 16
            'elbow': 24,     # Physical Pin 18
            'gripper': 25    # Physical Pin 22
        }
        self.limits = {
            'base': (0.0, 180.0),
            'shoulder': (15.0, 165.0),
            'elbow': (15.0, 165.0),
            'gripper': (0.0, 25.0)   # Calibrated: 0 = Open, 25 = Closed
        }

        # 3. MeArm Link Lengths in millimeters (Update in Step 2.1 with your caliper!)
        self.L0 = 52.0   # Base height from desk to Shoulder pivot (mm)
        self.L1 = 80.0   # Upper arm length: Shoulder to Elbow (mm)
        self.L2 = 80.0   # Forearm length: Elbow to Wrist (mm)
        self.L3 = 38.0   # Gripper offset: Wrist to Jaw center (mm)

        self.min_pw = 500.0
        self.max_pw = 2500.0
        self.rate_hz = 50.0
        self.dt = 1.0 / self.rate_hz

        # 4. Initial Safe Home Pose (X=0.0mm, Y=118.0mm, Z=132.0mm)
        self.current_angles = {'base': 90.0, 'shoulder': 90.0, 'elbow': 90.0, 'gripper': 12.5}
        self.start_angles = self.current_angles.copy()
        self.target_angles = self.current_angles.copy()

        self.is_moving = False
        self.current_step = 0
        self.total_steps = 1
        self.settle_ticks = 0

        # 5. ROS 2 Subscribers & Publishers
        self.cmd_sub = self.create_subscription(
            Float64MultiArray,
            '/mearm/joint_commands',
            self.joint_command_callback,
            10
        )
        # Format: [x_mm, y_mm, z_mm, (optional) gripper_deg, (optional) duration_sec]
        self.xyz_sub = self.create_subscription(
            Float64MultiArray,
            '/mearm/target_xyz',
            self.xyz_command_callback,
            10
        )
        # Standard PointStamped subscriber for OpenCV / RViz integration
        self.point_sub = self.create_subscription(
            PointStamped,
            '/mearm/target_point',
            self.point_command_callback,
            10
        )

        self.state_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.tip_pub = self.create_publisher(PointStamped, '/mearm/tip_position', 10)

        # Initialize hardware to Home Pose
        self.get_logger().info("Initializing MeArm to Home Pose (X=0, Y=118, Z=132 mm)...")
        for j in self.joint_names:
            self.write_servo(j, self.current_angles[j])

        self.settle_ticks = 50

        # 6. Start 50 Hz Real-Time Control Loop Timer (20 ms)
        self.timer = self.create_timer(self.dt, self.control_loop_callback)
        self.get_logger().info("MeArm Node Ready! Listening on /mearm/target_xyz & /mearm/joint_commands")

    def clamp_angle(self, joint: str, angle: float) -> float:
        low, high = self.limits[joint]
        return max(low, min(high, float(angle)))

    def write_servo(self, joint: str, angle: float):
        clamped = self.clamp_angle(joint, angle)
        pw = int(self.min_pw + (clamped / 180.0) * (self.max_pw - self.min_pw))
        self.pi.set_servo_pulsewidth(self.pins[joint], pw)

    def detach_idle_joints(self):
        self.pi.set_servo_pulsewidth(self.pins['base'], 0)
        self.pi.set_servo_pulsewidth(self.pins['gripper'], 0)

    def compute_forward_kinematics(self):
        """Convert current joint angles (deg) to 3D gripper tip coordinates (X, Y, Z in mm)."""
        th_base = math.radians(self.current_angles['base'])
        th_shld = math.radians(self.current_angles['shoulder'])
        th_elbw = math.radians(self.current_angles['elbow'] - 90.0)

        r = self.L1 * math.cos(th_shld) + self.L2 * math.cos(th_elbw) + self.L3
        x = r * math.cos(th_base)
        y = r * math.sin(th_base)
        z = self.L0 + self.L1 * math.sin(th_shld) + self.L2 * math.sin(th_elbw)
        return x, y, z

    def compute_inverse_kinematics(self, x: float, y: float, z: float):
        """
        Solve geometric Inverse Kinematics for target (x, y, z) in mm.
        Returns (success: bool, (base_deg, shoulder_deg, elbow_deg), message: str).
        """
        # 1. Base rotation angle
        base_rad = math.atan2(y, x)
        base_deg = math.degrees(base_rad)
        if base_deg < 0.0 or base_deg > 180.0:
            return False, None, f"Target (X={x:.1f}, Y={y:.1f}) requires base={base_deg:.1f}° (outside 0°..180° front workspace)"

        # 2. Radial and vertical distance from Shoulder pivot to Wrist pivot
        r_total = math.hypot(x, y)
        r_w = r_total - self.L3
        z_w = z - self.L0

        if r_w < 5.0:
            return False, None, f"Target too close to central tower (r_wrist={r_w:.1f}mm)"

        D = math.hypot(r_w, z_w)
        max_reach = self.L1 + self.L2 - 1.0  # 1mm safety margin from full singularity
        min_reach = abs(self.L1 - self.L2) + 25.0

        if D > max_reach or D < min_reach:
            return False, None, f"Target distance D={D:.1f}mm is outside reach envelope [{min_reach:.0f}..{max_reach:.0f}mm]"

        # 3. Law of Cosines for 2-link planar triangle (L1, L2, D)
        alpha1 = math.atan2(z_w, r_w)
        cos_alpha2 = (self.L1**2 + D**2 - self.L2**2) / (2.0 * self.L1 * D)
        cos_beta   = (self.L1**2 + self.L2**2 - D**2) / (2.0 * self.L1 * self.L2)

        # Clamp for floating-point safety
        cos_alpha2 = max(-1.0, min(1.0, cos_alpha2))
        cos_beta   = max(-1.0, min(1.0, cos_beta))

        alpha2 = math.acos(cos_alpha2)
        beta   = math.acos(cos_beta)

        # Elbow-up solution (standard for table-top pick and place)
        th_shld_rad = alpha1 + alpha2
        th_elbw_horiz_rad = th_shld_rad - (math.pi - beta)

        shoulder_deg = math.degrees(th_shld_rad)
        elbow_deg    = math.degrees(th_elbw_horiz_rad) + 90.0

        # Check mechanical joint limits
        sh_min, sh_max = self.limits['shoulder']
        el_min, el_max = self.limits['elbow']
        if not (sh_min <= shoulder_deg <= sh_max) or not (el_min <= elbow_deg <= el_max):
            return False, None, (
                f"IK solution (Shld={shoulder_deg:.1f}°, Elbw={elbow_deg:.1f}°) exceeds safe servo limits "
                f"[Shld:{sh_min}..{sh_max}°, Elbw:{el_min}..{el_max}°]"
            )

        return True, (base_deg, shoulder_deg, elbow_deg), "OK"

    def start_trajectory(self, base_d: float, shld_d: float, elbw_d: float, grip_d: float, duration: float):
        self.start_angles = self.current_angles.copy()
        self.target_angles['base']     = self.clamp_angle('base', base_d)
        self.target_angles['shoulder'] = self.clamp_angle('shoulder', shld_d)
        self.target_angles['elbow']    = self.clamp_angle('elbow', elbw_d)
        self.target_angles['gripper']  = self.clamp_angle('gripper', grip_d)

        self.total_steps = max(1, int(duration * self.rate_hz))
        self.current_step = 0
        self.is_moving = True

    def joint_command_callback(self, msg: Float64MultiArray):
        if len(msg.data) < 4:
            self.get_logger().warn("Expected [base, shoulder, elbow, gripper, (optional) duration]")
            return
        duration = msg.data[4] if len(msg.data) >= 5 and msg.data[4] > 0.05 else 1.5
        self.start_trajectory(msg.data[0], msg.data[1], msg.data[2], msg.data[3], duration)
        self.get_logger().info(
            f"[Joint Cmd] -> Base:{self.target_angles['base']:.1f}°, Shld:{self.target_angles['shoulder']:.1f}°, "
            f"Elbw:{self.target_angles['elbow']:.1f}°, Grip:{self.target_angles['gripper']:.1f}° ({duration:.2f}s)"
        )

    def xyz_command_callback(self, msg: Float64MultiArray):
        if len(msg.data) < 3:
            self.get_logger().warn("Expected [x_mm, y_mm, z_mm, (optional) gripper_deg, (optional) duration_sec]")
            return

        x, y, z = float(msg.data[0]), float(msg.data[1]), float(msg.data[2])
        grip_d   = float(msg.data[3]) if len(msg.data) >= 4 else self.current_angles['gripper']
        duration = float(msg.data[4]) if len(msg.data) >= 5 and msg.data[4] > 0.05 else 1.5

        ok, angles, reason = self.compute_inverse_kinematics(x, y, z)
        if not ok:
            self.get_logger().error(f"[IK Rejected] {reason}")
            return

        base_d, shld_d, elbw_d = angles
        self.start_trajectory(base_d, shld_d, elbw_d, grip_d, duration)
        self.get_logger().info(
            f"[IK Cmd] Target (X={x:.1f}, Y={y:.1f}, Z={z:.1f}mm) -> "
            f"Base:{base_d:.1f}°, Shld:{shld_d:.1f}°, Elbw:{elbw_d:.1f}°, Grip:{grip_d:.1f}° ({duration:.2f}s)"
        )

    def point_command_callback(self, msg: PointStamped):
        ok, angles, reason = self.compute_inverse_kinematics(msg.point.x, msg.point.y, msg.point.z)
        if not ok:
            self.get_logger().error(f"[PointStamped IK Rejected] {reason}")
            return
        base_d, shld_d, elbw_d = angles
        self.start_trajectory(base_d, shld_d, elbw_d, self.current_angles['gripper'], 1.5)
        self.get_logger().info(
            f"[Point Cmd] (X={msg.point.x:.1f}, Y={msg.point.y:.1f}, Z={msg.point.z:.1f}mm) -> "
            f"Base:{base_d:.1f}°, Shld:{shld_d:.1f}°, Elbw:{elbw_d:.1f}°"
        )

    def control_loop_callback(self):
        if self.is_moving:
            self.current_step += 1
            progress = float(self.current_step) / self.total_steps
            smooth_factor = (1.0 - math.cos(math.pi * progress)) / 2.0

            for j in self.joint_names:
                s = self.start_angles[j]
                t = self.target_angles[j]
                interp = s + (t - s) * smooth_factor
                self.current_angles[j] = interp
                self.write_servo(j, interp)

            if self.current_step >= self.total_steps:
                self.is_moving = False
                self.settle_ticks = int(0.2 * self.rate_hz)

        elif self.settle_ticks > 0:
            self.settle_ticks -= 1
            if self.settle_ticks == 0:
                self.detach_idle_joints()

        now_msg = self.get_clock().now().to_msg()

        # Publish /joint_states
        js = JointState()
        js.header.stamp = now_msg
        js.header.frame_id = 'base_link'
        js.name = self.joint_names
        js.position = [math.radians(self.current_angles[j]) for j in self.joint_names]
        self.state_pub.publish(js)

        # Publish /mearm/tip_position (Forward Kinematics verification)
        x_mm, y_mm, z_mm = self.compute_forward_kinematics()
        pt = PointStamped()
        pt.header.stamp = now_msg
        pt.header.frame_id = 'base_link'
        pt.point.x = float(x_mm)
        pt.point.y = float(y_mm)
        pt.point.z = float(z_mm)
        self.tip_pub.publish(pt)

    def shutdown_servos(self):
        self.get_logger().info("Releasing all servos...")
        for pin in self.pins.values():
            self.pi.set_servo_pulsewidth(pin, 0)
        self.pi.stop()


def main(args=None):
    rclpy.init(args=args)
    node = MeArmControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown_servos()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

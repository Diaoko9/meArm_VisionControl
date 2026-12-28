#!/usr/bin/env python3
import math
import readline  # noqa: F401 - enables arrow-key command history in input()
import sys
import threading
import time

from geometry_msgs.msg import PointStamped
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String


HELP_BANNER = """
========================================================================
  MeArm v3.0 Interactive CLI Commander
========================================================================
  3D Cartesian Orders (/mearm/target_xyz, in mm):
    X Y Z [grip] [dur]     -> Move tip to (X, Y, Z) mm  (e.g. 0 135 75)
    xyz X Y Z [grip] [dur] -> Same as above             (e.g. xyz 50 130 90 180 2.0)
    dx / dy / dz <mm>      -> Relative jog from current tip (e.g. dz -15)

  Joint Angle Orders (Base:0..180, Shld:45..120, Elbw:25..120, Grip:90..180):
    j B S E [grip] [dur]   -> Move Base, Shoulder, Elbow (e.g. j 90 105 75)
    base / shld / elbw <d> -> Move single joint (deg)    (e.g. base 120)
    grip <90..180>         -> Set gripper angle (deg)    (e.g. grip 135)

  Quick Shortcuts:
    home  (h)              -> Return to Home pose (90°, 90°, 90°, 90.0°)
    open  (o)              -> Open gripper  (90.0°)
    close (c)              -> Close gripper (180.0°)
    cam   (obj)            -> Show live C270 camera detected object XYZ & color
    pick  [color|stop]     -> Pick detected object (e.g. pick, pick red, pick stop)
    cal1..cal4             -> Point closed tip at the 4 camera calibration corners
    pt1 / pt2 / pt3        -> Desk test points: Center / Right / Left
    dur <sec>              -> Set default move duration (current default: 1.8s)
    pos   (p / status)     -> Show live /joint_states & /mearm/tip_position
    help  (?)              -> Show this menu
    quit  (q / exit)       -> Exit commander
========================================================================
"""


class CliCommanderNode(Node):
    """Interactive terminal commander for MeArm v3 XYZ and joint control."""

    def __init__(self):
        super().__init__('mearm_cli_commander')

        self.declare_parameter('home_base_deg', 90.0)
        self.declare_parameter('home_shoulder_deg', 90.0)
        self.declare_parameter('home_elbow_deg', 90.0)
        self.declare_parameter('home_gripper_deg', 90.0)
        self.declare_parameter('open_gripper_deg', 90.0)
        self.declare_parameter('close_gripper_deg', 180.0)
        self.declare_parameter('default_duration', 1.8)

        self.home_joints = [
            float(self.get_parameter('home_base_deg').value),
            float(self.get_parameter('home_shoulder_deg').value),
            float(self.get_parameter('home_elbow_deg').value),
            float(self.get_parameter('home_gripper_deg').value),
        ]
        self.open_deg = float(self.get_parameter('open_gripper_deg').value)
        self.close_deg = float(self.get_parameter('close_gripper_deg').value)
        self.default_dur = float(self.get_parameter('default_duration').value)

        self._lock = threading.Lock()
        self.live_joints = list(self.home_joints)
        self.live_xyz = [0.0, 138.0, 148.0]
        self.have_state = False
        self.have_tip = False
        self.det_xyz = None
        self.det_color = 'none'
        self.det_time = 0.0

        self.xyz_pub = self.create_publisher(Float64MultiArray, '/mearm/target_xyz', 10)
        self.joint_pub = self.create_publisher(Float64MultiArray, '/mearm/joint_commands', 10)
        self.pick_pub = self.create_publisher(String, '/mearm/pick_trigger', 10)

        self.state_sub = self.create_subscription(
            JointState, '/joint_states', self._state_cb, 10
        )
        self.tip_sub = self.create_subscription(
            PointStamped, '/mearm/tip_position', self._tip_cb, 10
        )
        self.obj_sub = self.create_subscription(
            PointStamped, '/mearm/detected_object', self._obj_cb, 10
        )
        self.col_sub = self.create_subscription(
            String, '/mearm/detected_color', self._col_cb, 10
        )

    def _state_cb(self, msg: JointState):
        rad = dict(zip(msg.name, msg.position))
        with self._lock:
            self.live_joints = [
                math.degrees(rad.get('base', math.radians(self.live_joints[0]))),
                math.degrees(rad.get('shoulder', math.radians(self.live_joints[1]))),
                math.degrees(rad.get('elbow', math.radians(self.live_joints[2]))),
                math.degrees(rad.get('gripper', math.radians(self.live_joints[3]))),
            ]
            self.have_state = True

    def _tip_cb(self, msg: PointStamped):
        with self._lock:
            self.live_xyz = [float(msg.point.x), float(msg.point.y), float(msg.point.z)]
            self.have_tip = True

    def _obj_cb(self, msg: PointStamped):
        with self._lock:
            self.det_xyz = [float(msg.point.x), float(msg.point.y), float(msg.point.z)]
            self.det_time = time.monotonic()

    def _col_cb(self, msg: String):
        with self._lock:
            self.det_color = msg.data.strip()

    def print_camera_detection(self):
        with self._lock:
            d_xyz = list(self.det_xyz) if self.det_xyz is not None else None
            d_col = self.det_color
            age = time.monotonic() - self.det_time if self.det_time > 0 else 999.0
        if d_xyz is None or age > 2.0:
            print('  [CAMERA] No active object detected in workspace right now.')
        else:
            print(
                f'  [CAMERA] {d_col.upper()} object at '
                f'X={d_xyz[0]:.1f}, Y={d_xyz[1]:.1f}, Z={d_xyz[2]:.1f} mm ({age:.1f}s ago)'
            )

    def get_snapshot(self):
        with self._lock:
            return list(self.live_joints), list(self.live_xyz), self.have_state, self.have_tip

    def send_xyz(self, x: float, y: float, z: float, grip=None, dur=None):
        joints, _, _, _ = self.get_snapshot()
        g = float(joints[3] if grip is None else grip)
        d = float(self.default_dur if dur is None else dur)
        msg = Float64MultiArray()
        msg.data = [float(x), float(y), float(z), g, max(0.2, d)]
        self.xyz_pub.publish(msg)
        print(
            f'  -> [XYZ Order] X={x:.1f}, Y={y:.1f}, Z={z:.1f} mm | '
            f'Grip={g:.1f}° | Dur={max(0.2, d):.2f}s'
        )

    def send_joints(self, base: float, shld: float, elbw: float, grip=None, dur=None):
        joints, _, _, _ = self.get_snapshot()
        g = float(joints[3] if grip is None else grip)
        d = float(self.default_dur if dur is None else dur)
        msg = Float64MultiArray()
        msg.data = [float(base), float(shld), float(elbw), g, max(0.2, d)]
        self.joint_pub.publish(msg)
        print(
            f'  -> [Joint Order] Base={base:.1f}°, Shld={shld:.1f}°, Elbw={elbw:.1f}°, '
            f'Grip={g:.1f}° | Dur={max(0.2, d):.2f}s'
        )

    def print_status(self):
        joints, xyz, has_js, has_tip = self.get_snapshot()
        src = 'LIVE' if (has_js or has_tip) else 'DEFAULT (waiting for driver)'
        print(
            f'  [{src}] Tip XYZ: ({xyz[0]:.1f}, {xyz[1]:.1f}, {xyz[2]:.1f}) mm  |  '
            f'Joints: Base={joints[0]:.1f}°, Shld={joints[1]:.1f}°, '
            f'Elbw={joints[2]:.1f}°, Grip={joints[3]:.1f}°'
        )

    def execute_line(self, line: str) -> bool:
        """Parse and execute one CLI line. Returns False if user requested exit."""
        cleaned = line.replace(',', ' ').strip()
        if not cleaned:
            return True

        tokens = cleaned.split()
        cmd = tokens[0].lower()
        args = tokens[1:]

        if cmd in ('q', 'quit', 'exit'):
            return False

        if cmd in ('help', '?'):
            print(HELP_BANNER)
            return True

        if cmd in ('pos', 'p', 'status', 's'):
            self.print_status()
            return True

        if cmd in ('cam', 'obj'):
            self.print_camera_detection()
            return True

        if cmd == 'pick':
            arg = args[0].lower() if args else 'any'
            tmsg = String()
            tmsg.data = arg
            self.pick_pub.publish(tmsg)
            print(f"  -> [Pick Trigger] Sent '{arg}' to /mearm/pick_trigger")
            return True

        if cmd in ('home', 'h'):
            dur = float(args[0]) if args else self.default_dur
            b, s, e, g = self.home_joints
            self.send_joints(b, s, e, g, dur)
            return True

        if cmd in ('open', 'o'):
            dur = float(args[0]) if args else 0.6
            joints, _, _, _ = self.get_snapshot()
            self.send_joints(joints[0], joints[1], joints[2], self.open_deg, dur)
            return True

        if cmd in ('close', 'c'):
            dur = float(args[0]) if args else 0.6
            joints, _, _, _ = self.get_snapshot()
            self.send_joints(joints[0], joints[1], joints[2], self.close_deg, dur)
            return True

        cal_corners = {
            'cal1': (-55.0, 140.0, 80.0),
            'cal2': (55.0, 140.0, 80.0),
            'cal3': (55.0, 95.0, 80.0),
            'cal4': (-55.0, 95.0, 80.0),
        }
        if cmd in cal_corners:
            cx, cy, cz = cal_corners[cmd]
            self.send_xyz(cx, cy, cz, grip=self.close_deg, dur=2.0)
            return True

        if cmd == 'pt1':
            self.send_xyz(0.0, 120.0, 80.0)
            return True
        if cmd == 'pt2':
            self.send_xyz(55.0, 115.0, 80.0)
            return True
        if cmd == 'pt3':
            self.send_xyz(-55.0, 115.0, 80.0)
            return True

        if cmd in ('dur', 'speed') and len(args) == 1:
            self.default_dur = max(0.2, float(args[0]))
            print(f'  -> Default move duration set to {self.default_dur:.2f}s')
            return True

        if cmd in ('dx', 'dy', 'dz') and len(args) >= 1:
            delta = float(args[0])
            dur = float(args[1]) if len(args) >= 2 else 1.0
            _, xyz, _, _ = self.get_snapshot()
            axis_idx = {'dx': 0, 'dy': 1, 'dz': 2}[cmd]
            xyz[axis_idx] += delta
            self.send_xyz(xyz[0], xyz[1], xyz[2], dur=dur)
            return True

        single_joint_map = {
            'base': 0, 'b': 0,
            'shld': 1, 'shoulder': 1,
            'elbw': 2, 'elbow': 2, 'e': 2,
            'grip': 3, 'gripper': 3, 'g': 3,
        }
        if cmd in single_joint_map and len(args) >= 1:
            val = float(args[0])
            idx = single_joint_map[cmd]
            dur = float(args[1]) if len(args) >= 2 else (0.6 if idx == 3 else self.default_dur)
            joints, _, _, _ = self.get_snapshot()
            joints[idx] = val
            self.send_joints(joints[0], joints[1], joints[2], joints[3], dur)
            return True

        if cmd in ('j', 'joint', 'joints') and len(args) >= 3:
            nums = [float(a) for a in args]
            grip = nums[3] if len(nums) >= 4 else None
            dur = nums[4] if len(nums) >= 5 else None
            self.send_joints(nums[0], nums[1], nums[2], grip, dur)
            return True

        if cmd == 'xyz' and len(args) >= 3:
            nums = [float(a) for a in args]
            grip = nums[3] if len(nums) >= 4 else None
            dur = nums[4] if len(nums) >= 5 else None
            self.send_xyz(nums[0], nums[1], nums[2], grip, dur)
            return True

        # Bare numeric input: "X Y Z [grip] [dur]"
        try:
            nums = [float(t) for t in tokens]
        except ValueError:
            print(f"  [!] Unknown command '{line}'. Type 'help' for available commands.")
            return True

        if len(nums) >= 3:
            grip = nums[3] if len(nums) >= 4 else None
            dur = nums[4] if len(nums) >= 5 else None
            self.send_xyz(nums[0], nums[1], nums[2], grip, dur)
        else:
            print('  [!] Enter at least 3 numbers for XYZ (e.g. 0 150 60) or type help.')
        return True


def _spin_node(node: Node):
    try:
        rclpy.spin(node)
    except (ExternalShutdownException, rclpy.exceptions.ROSInterruptException):
        pass


def main(args=None):
    rclpy.init(args=args)
    node = CliCommanderNode()

    spin_thread = threading.Thread(target=_spin_node, args=(node,), daemon=True)
    spin_thread.start()

    # Wait briefly for initial /joint_states & /mearm/tip_position discovery
    t_wait = time.monotonic() + 0.4
    while time.monotonic() < t_wait:
        _, _, has_js, has_tip = node.get_snapshot()
        if has_js and has_tip:
            break
        time.sleep(0.05)

    cli_args = remove_ros_args(args=sys.argv)[1:]
    try:
        if cli_args:
            node.execute_line(' '.join(cli_args))
            time.sleep(0.15)
        else:
            print(HELP_BANNER)
            node.print_status()
            print()
            while rclpy.ok():
                try:
                    line = input('MeArm >> ')
                except EOFError:
                    print()
                    break
                try:
                    if not node.execute_line(line):
                        break
                except ValueError as exc:
                    print(f'  [!] Invalid number: {exc}')
    except KeyboardInterrupt:
        print('\nCommander closed.')
    finally:
        if rclpy.ok():
            rclpy.shutdown()
        spin_thread.join(timeout=1.0)
        node.destroy_node()


if __name__ == '__main__':
    main()

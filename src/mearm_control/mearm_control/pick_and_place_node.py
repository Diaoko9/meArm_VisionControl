#!/usr/bin/env python3
from collections import deque
import math
import time

from geometry_msgs.msg import PointStamped
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray, String


class PickAndPlaceNode(Node):
    """Non-blocking pick-and-place state machine driven by camera_driver detections."""

    def __init__(self):
        super().__init__('mearm_pick_and_place')

        self.declare_parameter('auto_pick', False)
        self.declare_parameter('sort_by_color', False)
        self.declare_parameter('approach_offset_z_mm', 35.0)
        self.declare_parameter('open_gripper_deg', 90.0)
        self.declare_parameter('close_gripper_deg', 180.0)
        self.declare_parameter('home_joints_deg', [90.0, 90.0, 90.0, 90.0])
        self.declare_parameter('place_xyz_mm', [85.0, 100.0, 80.0])
        self.declare_parameter('place_left_xyz_mm', [-85.0, 100.0, 80.0])
        self.declare_parameter('stability_samples', 3)
        self.declare_parameter('stability_tol_mm', 8.0)
        self.declare_parameter('L0', 68.0)
        self.declare_parameter('L1', 80.0)
        self.declare_parameter('L2', 80.0)
        self.declare_parameter('L3', 58.0)
        self.declare_parameter('min_base_deg', 0.0)
        self.declare_parameter('max_base_deg', 180.0)
        self.declare_parameter('min_shoulder_deg', 45.0)
        self.declare_parameter('max_shoulder_deg', 120.0)
        self.declare_parameter('min_elbow_deg', 25.0)
        self.declare_parameter('max_elbow_deg', 120.0)
        self.declare_parameter('invert_shoulder', True)

        self.auto_pick = bool(self.get_parameter('auto_pick').value)
        self.sort_by_color = bool(self.get_parameter('sort_by_color').value)
        self.approach_dz = float(self.get_parameter('approach_offset_z_mm').value)
        self.open_deg = float(self.get_parameter('open_gripper_deg').value)
        self.close_deg = float(self.get_parameter('close_gripper_deg').value)
        self.home_joints = [float(v) for v in self.get_parameter('home_joints_deg').value]
        self.place_xyz = [float(v) for v in self.get_parameter('place_xyz_mm').value]
        self.place_left_xyz = [float(v) for v in self.get_parameter('place_left_xyz_mm').value]
        self.req_samples = max(1, int(self.get_parameter('stability_samples').value))
        self.stab_tol_mm = float(self.get_parameter('stability_tol_mm').value)
        self.L0 = float(self.get_parameter('L0').value)
        self.L1 = float(self.get_parameter('L1').value)
        self.L2 = float(self.get_parameter('L2').value)
        self.L3 = float(self.get_parameter('L3').value)
        self.b_lim = (
            float(self.get_parameter('min_base_deg').value),
            float(self.get_parameter('max_base_deg').value),
        )
        self.s_lim = (
            float(self.get_parameter('min_shoulder_deg').value),
            float(self.get_parameter('max_shoulder_deg').value),
        )
        self.e_lim = (
            float(self.get_parameter('min_elbow_deg').value),
            float(self.get_parameter('max_elbow_deg').value),
        )
        self.invert_shoulder = bool(self.get_parameter('invert_shoulder').value)

        self._history = deque(maxlen=self.req_samples)
        self._latest_color = 'unknown'
        self._pending_trigger = False
        self._requested_color = 'any'

        self._steps = []
        self._step_idx = 0
        self._next_step_t = 0.0
        self._busy = False
        self._cooldown_until = 0.0

        self.xyz_pub = self.create_publisher(Float64MultiArray, '/mearm/target_xyz', 10)
        self.joint_pub = self.create_publisher(Float64MultiArray, '/mearm/joint_commands', 10)
        self.color_filter_pub = self.create_publisher(String, '/mearm/target_color', 10)

        self.obj_sub = self.create_subscription(
            PointStamped, '/mearm/detected_object', self._obj_cb, 10
        )
        self.col_sub = self.create_subscription(
            String, '/mearm/detected_color', self._color_cb, 10
        )
        self.trig_sub = self.create_subscription(
            String, '/mearm/pick_trigger', self._trigger_cb, 10
        )

        self.timer = self.create_timer(0.05, self._tick)
        self.get_logger().info(
            f'Pick-and-Place Node ready (auto_pick={self.auto_pick}, '
            f'place={self.place_xyz} mm). Send /mearm/pick_trigger or "pick" in cli_commander.'
        )

    def _color_cb(self, msg: String):
        self._latest_color = msg.data.strip().lower()

    def _obj_cb(self, msg: PointStamped):
        if self._busy or time.monotonic() < self._cooldown_until:
            return
        self._history.append(
            (time.monotonic(), msg.point.x, msg.point.y, msg.point.z, self._latest_color)
        )

    def _trigger_cb(self, msg: String):
        cmd = msg.data.strip().lower()
        if cmd == 'stop':
            self.auto_pick = False
            self._pending_trigger = False
            self._busy = False
            self._steps.clear()
            self.get_logger().info('Pick-and-place stopped.')
            return
        if cmd == 'auto_on':
            self.auto_pick = True
            self.get_logger().info('Autonomous continuous pick-and-place ENABLED.')
            return
        if cmd == 'auto_off':
            self.auto_pick = False
            self.get_logger().info('Autonomous continuous pick-and-place DISABLED.')
            return

        req_col = 'any' if cmd in ('', 'any', 'once', 'pick') else cmd
        self._requested_color = req_col
        self._history.clear()
        self._pending_trigger = True

        cmsg = String()
        cmsg.data = req_col
        self.color_filter_pub.publish(cmsg)
        self.get_logger().info(f'Pick requested (target color: {req_col}). Waiting for lock...')

    def _get_stable_target(self):
        if len(self._history) < self.req_samples:
            return None
        now = time.monotonic()
        if now - self._history[-1][0] > 0.8:
            return None

        xs = [h[1] for h in self._history]
        ys = [h[2] for h in self._history]
        zs = [h[3] for h in self._history]
        col = self._history[-1][4]

        if self._requested_color != 'any' and col != self._requested_color:
            return None

        mean_x = sum(xs) / len(xs)
        mean_y = sum(ys) / len(ys)
        mean_z = sum(zs) / len(zs)
        max_spread = max(
            math.hypot(x - mean_x, y - mean_y) for x, y in zip(xs, ys)
        )
        if max_spread > self.stab_tol_mm:
            return None
        return (mean_x, mean_y, mean_z, col)

    def _send_xyz(self, x: float, y: float, z: float, grip: float, dur: float):
        msg = Float64MultiArray()
        msg.data = [float(x), float(y), float(z), float(grip), float(dur)]
        self.xyz_pub.publish(msg)

    def _send_home(self, grip: float, dur: float):
        msg = Float64MultiArray()
        b, s, e, _ = self.home_joints
        msg.data = [b, s, e, float(grip), float(dur)]
        self.joint_pub.publish(msg)

    def _check_ik_reachable(self, x: float, y: float, z: float):
        base_deg = math.degrees(math.atan2(y, x))
        r_w = math.hypot(x, y) - self.L3
        z_w = z - self.L0
        dist = math.hypot(r_w, z_w)
        if r_w < 5.0 or dist > (self.L1 + self.L2 - 1.0) or dist < 20.0:
            return False, f'dist={dist:.1f}mm out of reach'
        a1 = math.atan2(z_w, r_w)
        ca2 = max(-1.0, min(1.0, (self.L1**2 + dist**2 - self.L2**2) / (2.0 * self.L1 * dist)))
        cb = max(-1.0, min(1.0, (self.L1**2 + self.L2**2 - dist**2) / (2.0 * self.L1 * self.L2)))
        s_geom = math.degrees(a1 + math.acos(ca2))
        shld = (180.0 - s_geom) if self.invert_shoulder else s_geom
        elbw = math.degrees(math.radians(s_geom) - (math.pi - math.acos(cb))) + 90.0
        if not (self.b_lim[0] <= base_deg <= self.b_lim[1]):
            return False, f'Base={base_deg:.1f}° outside {self.b_lim}'
        if not (self.s_lim[0] <= shld <= self.s_lim[1]):
            return False, f'Shld={shld:.1f}° outside {self.s_lim}'
        if not (self.e_lim[0] <= elbw <= self.e_lim[1]):
            return False, f'Elbw={elbw:.1f}° outside {self.e_lim}'
        return True, f'Base={base_deg:.1f}°, Shld={shld:.1f}°, Elbw={elbw:.1f}°'

    def _build_sequence(self, px: float, py: float, pz: float, color: str):
        safe_pick_z = pz + self.approach_dz
        drop = (
            self.place_left_xyz
            if (self.sort_by_color and color in ('blue', 'green'))
            else self.place_xyz
        )
        dx, dy, dz = drop
        safe_place_z = dz + self.approach_dz

        return [
            ('Open gripper at Home', 0.6, lambda: self._send_home(self.open_deg, 0.5)),
            (f'Approach above object ({px:.0f}, {py:.0f}, {safe_pick_z:.0f}mm)', 1.8,
             lambda: self._send_xyz(px, py, safe_pick_z, self.open_deg, 1.6)),
            (f'Descend to grasp ({px:.0f}, {py:.0f}, {pz:.0f}mm)', 1.3,
             lambda: self._send_xyz(px, py, pz, self.open_deg, 1.1)),
            ('Close gripper on object', 0.9,
             lambda: self._send_xyz(px, py, pz, self.close_deg, 0.6)),
            ('Lift object vertically', 1.3,
             lambda: self._send_xyz(px, py, safe_pick_z, self.close_deg, 1.1)),
            (f'Carry above place zone ({dx:.0f}, {dy:.0f}, {safe_place_z:.0f}mm)', 1.9,
             lambda: self._send_xyz(dx, dy, safe_place_z, self.close_deg, 1.7)),
            (f'Lower into place zone ({dx:.0f}, {dy:.0f}, {dz:.0f}mm)', 1.3,
             lambda: self._send_xyz(dx, dy, dz, self.close_deg, 1.1)),
            ('Release object', 0.8,
             lambda: self._send_xyz(dx, dy, dz, self.open_deg, 0.5)),
            ('Retract above place zone', 1.2,
             lambda: self._send_xyz(dx, dy, safe_place_z, self.open_deg, 1.0)),
            ('Return to Home pose', 1.8,
             lambda: self._send_home(self.home_joints[3], 1.6)),
        ]

    def _tick(self):
        now = time.monotonic()

        if self._busy:
            if now >= self._next_step_t:
                if self._step_idx >= len(self._steps):
                    self._busy = False
                    self._history.clear()
                    self._cooldown_until = now + 1.0
                    self.get_logger().info('Pick-and-place cycle completed!')
                    return
                label, wait_s, action_fn = self._steps[self._step_idx]
                self.get_logger().info(
                    f'[Step {self._step_idx + 1}/{len(self._steps)}] {label}'
                )
                action_fn()
                self._next_step_t = now + wait_s
                self._step_idx += 1
            return

        if not (self._pending_trigger or self.auto_pick):
            return
        if now < self._cooldown_until:
            return

        target = self._get_stable_target()
        if target is None:
            return

        px, py, pz, col = target
        ok_pick, info_pick = self._check_ik_reachable(px, py, pz)
        ok_app, info_app = self._check_ik_reachable(px, py, pz + self.approach_dz)
        if not ok_pick or not ok_app:
            reason = info_pick if not ok_pick else f'approach: {info_app}'
            self.get_logger().warn(
                f'[Pick Rejected] {col.upper()} at ({px:.1f}, {py:.1f}, {pz:.1f}mm) '
                f'is unreachable ({reason}). Move object inside calibrated yellow box.'
            )
            self._pending_trigger = False
            self._history.clear()
            return

        self._pending_trigger = False
        self._busy = True
        self._steps = self._build_sequence(px, py, pz, col)
        self._step_idx = 0
        self._next_step_t = now
        self.get_logger().info(
            f'Locked {col.upper()} object at ({px:.1f}, {py:.1f}, {pz:.1f} mm) '
            f'[{info_pick}] -> starting pick!'
        )


def main(args=None):
    rclpy.init(args=args)
    node = PickAndPlaceNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

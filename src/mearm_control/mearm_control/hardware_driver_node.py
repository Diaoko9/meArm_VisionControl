#!/usr/bin/env python3
import math
import threading
import time

import pigpio
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray


class HardwareDriverNode(Node):
    """High-resolution minimum-jerk servo driver for MeArm via pigpiod DMA."""

    def __init__(self):
        super().__init__('mearm_hardware_driver')

        self.declare_parameter('home_base_deg', 90.0)
        self.declare_parameter('home_shoulder_deg', 90.0)
        self.declare_parameter('home_elbow_deg', 90.0)
        self.declare_parameter('home_gripper_deg', 90.0)
        self.declare_parameter('min_base_deg', 0.0)
        self.declare_parameter('max_base_deg', 180.0)
        self.declare_parameter('min_shoulder_deg', 45.0)
        self.declare_parameter('max_shoulder_deg', 120.0)
        self.declare_parameter('min_elbow_deg', 25.0)
        self.declare_parameter('max_elbow_deg', 120.0)
        self.declare_parameter('min_gripper_deg', 90.0)
        self.declare_parameter('max_gripper_deg', 180.0)
        self.declare_parameter('min_pulse_us', 500.0)
        self.declare_parameter('max_pulse_us', 2500.0)
        self.declare_parameter('control_rate_hz', 200.0)
        self.declare_parameter('state_publish_rate_hz', 25.0)
        self.declare_parameter('max_speed_deg_per_sec', 90.0)
        self.declare_parameter('min_pw_step_us', 1)
        self.declare_parameter('settle_time_sec', 0.25)
        self.declare_parameter('detach_idle_joints', True)

        self.pi = pigpio.pi()
        if not self.pi.connected:
            raise RuntimeError(
                'pigpiod not running! Run with 1us/2us DMA resolution: sudo pigpiod -s 2'
            )

        self.joint_names = ['base', 'shoulder', 'elbow', 'gripper']
        self.pins = {'base': 18, 'shoulder': 23, 'elbow': 24, 'gripper': 25}

        min_base = float(self.get_parameter('min_base_deg').value)
        max_base = float(self.get_parameter('max_base_deg').value)
        min_shld = float(self.get_parameter('min_shoulder_deg').value)
        max_shld = float(self.get_parameter('max_shoulder_deg').value)
        min_elbw = float(self.get_parameter('min_elbow_deg').value)
        max_elbw = float(self.get_parameter('max_elbow_deg').value)
        min_grp = float(self.get_parameter('min_gripper_deg').value)
        max_grp = float(self.get_parameter('max_gripper_deg').value)

        self.min_pw = float(self.get_parameter('min_pulse_us').value)
        self.max_pw = float(self.get_parameter('max_pulse_us').value)
        self.control_rate_hz = max(50.0, float(self.get_parameter('control_rate_hz').value))
        self.state_rate_hz = max(1.0, float(self.get_parameter('state_publish_rate_hz').value))
        self.max_speed_deg_s = max(5.0, float(self.get_parameter('max_speed_deg_per_sec').value))
        self.min_pw_step_us = max(1, int(self.get_parameter('min_pw_step_us').value))
        self.settle_time_sec = max(0.0, float(self.get_parameter('settle_time_sec').value))
        self.detach_idle = bool(self.get_parameter('detach_idle_joints').value)

        self.limits = {
            'base': (min_base, max_base),
            'shoulder': (min_shld, max_shld),
            'elbow': (min_elbw, max_elbw),
            'gripper': (min_grp, max_grp),
        }

        self.lock = threading.Lock()
        self.current_angles = {
            'base': self.clamp('base', self.get_parameter('home_base_deg').value),
            'shoulder': self.clamp('shoulder', self.get_parameter('home_shoulder_deg').value),
            'elbow': self.clamp('elbow', self.get_parameter('home_elbow_deg').value),
            'gripper': self.clamp('gripper', self.get_parameter('home_gripper_deg').value),
        }
        self.current_vel = {j: 0.0 for j in self.joint_names}
        self.current_acc = {j: 0.0 for j in self.joint_names}
        self.target_angles = self.current_angles.copy()
        self.poly_coeffs = {j: (self.current_angles[j], 0.0, 0.0, 0.0, 0.0, 0.0)
                            for j in self.joint_names}
        self.active_joints = set()
        self.last_sent_pw = {j: None for j in self.joint_names}

        self.is_moving = False
        self.move_start_t = 0.0
        self.move_duration = 1.0
        self.settle_deadline = time.monotonic() + 1.0

        self.cmd_sub = self.create_subscription(
            Float64MultiArray, '/mearm/joint_commands', self.cmd_callback, 10
        )
        self.state_pub = self.create_publisher(JointState, '/joint_states', 10)

        # Stagger initial servo engagement slightly to prevent power-rail brownout jitter
        for j in self.joint_names:
            self._write_servo_locked(j, self.current_angles[j], force=True)
            time.sleep(0.08)

        self._running = True
        self._ctrl_thread = threading.Thread(target=self._control_loop_worker, daemon=True)
        self._ctrl_thread.start()

        self.state_timer = self.create_timer(1.0 / self.state_rate_hz, self.publish_joint_states)
        self.get_logger().info(
            f'Hardware Driver Started ({self.control_rate_hz:.0f}Hz Minimum-Jerk quintic loop, '
            f'state pub {self.state_rate_hz:.0f}Hz).'
        )

    def clamp(self, joint: str, val: float) -> float:
        lo, hi = self.limits[joint]
        return max(lo, min(hi, float(val)))

    def angle_to_pw(self, joint: str, angle: float) -> int:
        c = self.clamp(joint, angle)
        pw = self.min_pw + (c / 180.0) * (self.max_pw - self.min_pw)
        return int(round(pw))

    def _write_servo_locked(self, joint: str, angle: float, force: bool = False):
        pw = self.angle_to_pw(joint, angle)
        prev = self.last_sent_pw[joint]
        if not force and prev is not None and prev != 0:
            if abs(pw - prev) < self.min_pw_step_us:
                return
        if pw != prev:
            self.pi.set_servo_pulsewidth(self.pins[joint], pw)
            self.last_sent_pw[joint] = pw

    def _detach_joint_locked(self, joint: str):
        if self.last_sent_pw[joint] != 0:
            self.pi.set_servo_pulsewidth(self.pins[joint], 0)
            self.last_sent_pw[joint] = 0

    @staticmethod
    def _quintic_coeffs(p0: float, v0: float, a0: float, p1: float, T: float):
        """Compute C2-continuous quintic polynomial coefficients over tau in [0, 1]."""
        c0 = p0
        c1 = v0 * T
        c2 = 0.5 * a0 * (T * T)
        dp = p1 - p0
        c3 = 10.0 * dp - 6.0 * c1 - 3.0 * c2
        c4 = -15.0 * dp + 8.0 * c1 + 3.0 * c2
        c5 = 6.0 * dp - 3.0 * c1 - c2
        return (c0, c1, c2, c3, c4, c5)

    def cmd_callback(self, msg: Float64MultiArray):
        if len(msg.data) < 4:
            return

        req_dur = float(msg.data[4]) if len(msg.data) >= 5 and msg.data[4] > 0.05 else 1.5
        new_targets = {
            j: self.clamp(j, msg.data[i]) for i, j in enumerate(self.joint_names)
        }

        with self.lock:
            max_delta = max(
                abs(new_targets[j] - self.current_angles[j]) for j in self.joint_names
            )
            # Peak velocity of a rest-to-rest quintic move is 1.875 * delta / T.
            # Enforce max_speed_deg_s so aggressive commands don't cause servo overshoot/chatter.
            min_safe_dur = (1.875 * max_delta) / self.max_speed_deg_s
            dur = max(0.15, req_dur, min_safe_dur)

            active = set()
            for j in self.joint_names:
                p0 = self.current_angles[j]
                v0 = self.current_vel[j]
                a0 = self.current_acc[j]
                p1 = new_targets[j]
                self.target_angles[j] = p1
                self.poly_coeffs[j] = self._quintic_coeffs(p0, v0, a0, p1, dur)
                if abs(p1 - p0) > 0.02 or abs(v0) > 0.05:
                    active.add(j)

            self.active_joints = active
            if active:
                self.move_start_t = time.monotonic()
                self.move_duration = dur
                self.is_moving = True
                self.settle_deadline = 0.0

        self.get_logger().info(
            f'Moving -> Base:{new_targets["base"]:.1f}°, Shld:{new_targets["shoulder"]:.1f}°, '
            f'Elbw:{new_targets["elbow"]:.1f}°, Grip:{new_targets["gripper"]:.1f}° ({dur:.2f}s)'
        )

    def _control_loop_worker(self):
        dt = 1.0 / self.control_rate_hz
        next_wake = time.monotonic()

        while self._running:
            now = time.monotonic()
            with self.lock:
                if self.is_moving:
                    T = self.move_duration
                    elapsed = now - self.move_start_t
                    if elapsed >= T:
                        for j in self.joint_names:
                            self.current_angles[j] = self.target_angles[j]
                            self.current_vel[j] = 0.0
                            self.current_acc[j] = 0.0
                            if j in self.active_joints:
                                self._write_servo_locked(j, self.target_angles[j], force=True)
                        self.is_moving = False
                        self.active_joints.clear()
                        if self.detach_idle:
                            self.settle_deadline = now + self.settle_time_sec
                    else:
                        tau = max(0.0, elapsed / T)
                        tau2 = tau * tau
                        tau3 = tau2 * tau
                        tau4 = tau3 * tau
                        tau5 = tau4 * tau
                        inv_T = 1.0 / T
                        inv_T2 = inv_T * inv_T

                        for j in self.joint_names:
                            c0, c1, c2, c3, c4, c5 = self.poly_coeffs[j]
                            pos = c0 + c1 * tau + c2 * tau2 + c3 * tau3 + c4 * tau4 + c5 * tau5
                            dp_dtau = (
                                c1 + 2.0 * c2 * tau + 3.0 * c3 * tau2
                                + 4.0 * c4 * tau3 + 5.0 * c5 * tau4
                            )
                            d2p_dtau2 = (
                                2.0 * c2 + 6.0 * c3 * tau
                                + 12.0 * c4 * tau2 + 20.0 * c5 * tau3
                            )
                            self.current_angles[j] = pos
                            self.current_vel[j] = dp_dtau * inv_T
                            self.current_acc[j] = d2p_dtau2 * inv_T2
                            if j in self.active_joints:
                                self._write_servo_locked(j, pos, force=False)

                elif (
                    self.detach_idle
                    and self.settle_deadline > 0.0
                    and now >= self.settle_deadline
                ):
                    self._detach_joint_locked('base')
                    self._detach_joint_locked('gripper')
                    self.settle_deadline = 0.0

            next_wake += dt
            sleep_s = next_wake - time.monotonic()
            if sleep_s > 0.0:
                time.sleep(sleep_s)
            else:
                next_wake = time.monotonic()

    def publish_joint_states(self):
        with self.lock:
            positions = [math.radians(self.current_angles[j]) for j in self.joint_names]

        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.header.frame_id = 'base_link'
        js.name = self.joint_names
        js.position = positions
        self.state_pub.publish(js)

    def shutdown(self):
        self._running = False
        if hasattr(self, '_ctrl_thread') and self._ctrl_thread.is_alive():
            self._ctrl_thread.join(timeout=0.5)
        with self.lock:
            for j in self.joint_names:
                self._detach_joint_locked(j)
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

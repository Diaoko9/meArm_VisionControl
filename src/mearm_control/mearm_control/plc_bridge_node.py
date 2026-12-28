#!/usr/bin/env python3
import math
import struct
import time

from geometry_msgs.msg import PointStamped
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String

try:
    import snap7
    SNAP7_AVAILABLE = True
except ImportError:
    SNAP7_AVAILABLE = False

COLOR_TO_ID = {'none': 0, 'red': 1, 'green': 2, 'blue': 3, 'yellow': 4}
ID_TO_COLOR = {0: 'any', 1: 'red', 2: 'green', 3: 'blue', 4: 'yellow'}


class MeArmPlcBridgeNode(Node):
    """Cyclic ROS 2 <-> Siemens S7-1200 DB100 bridge via Snap7 (ISO-on-TCP port 102)."""

    def __init__(self):
        super().__init__('mearm_plc_bridge')

        self.declare_parameter('plc_ip', '192.168.0.1')
        self.declare_parameter('plc_rack', 0)
        self.declare_parameter('plc_slot', 1)
        self.declare_parameter('db_number', 100)
        self.declare_parameter('sync_rate_hz', 10.0)
        self.declare_parameter('sim_mode', False)
        self.declare_parameter('home_joints_deg', [90.0, 90.0, 90.0, 90.0])
        self.declare_parameter('open_gripper_deg', 90.0)
        self.declare_parameter('close_gripper_deg', 180.0)

        self.plc_ip = str(self.get_parameter('plc_ip').value)
        self.rack = int(self.get_parameter('plc_rack').value)
        self.slot = int(self.get_parameter('plc_slot').value)
        self.db_num = int(self.get_parameter('db_number').value)
        self.sync_rate_hz = max(1.0, float(self.get_parameter('sync_rate_hz').value))
        self.sim_mode = bool(self.get_parameter('sim_mode').value)
        self.home_joints = [float(v) for v in self.get_parameter('home_joints_deg').value]
        self.open_deg = float(self.get_parameter('open_gripper_deg').value)
        self.close_deg = float(self.get_parameter('close_gripper_deg').value)

        # Live ROS telemetry caches
        self.act_xyz = [0.0, 138.0, 148.0]
        self.act_deg = list(self.home_joints)
        self.cam_xyz = [0.0, 0.0, 0.0]
        self.cam_color_id = 0
        self.cam_last_t = 0.0
        self.heartbeat = 0

        # Edge-detection memory for Byte 0 control bits
        self._last_byte0 = 0
        self._next_reconnect_t = 0.0

        # 80-byte virtual DB100 for offline simulation & testing
        self.virtual_db = bytearray(80)
        struct.pack_into(
            '>ffffffff', self.virtual_db, 32,
            0.0, 120.0, 80.0, 90.0, 90.0, 90.0, 90.0, 1.5
        )

        self.plc = None
        if not self.sim_mode:
            if not SNAP7_AVAILABLE:
                raise RuntimeError(
                    'python-snap7 not installed! Run: '
                    'pip3 install python-snap7 --break-system-packages'
                )
            self.plc = snap7.client.Client()
            self._try_connect_plc()
        else:
            self.get_logger().info(
                f'Running in VIRTUAL PLC DB{self.db_num} mode (sim_mode=True). '
                'Send test commands via /plc/sim_hmi_cmd.'
            )

        # Subscribers (ROS 2 -> PLC telemetry)
        self.state_sub = self.create_subscription(
            JointState, '/joint_states', self._joint_state_cb, 10
        )
        self.tip_sub = self.create_subscription(
            PointStamped, '/mearm/tip_position', self._tip_pos_cb, 10
        )
        self.obj_sub = self.create_subscription(
            PointStamped, '/mearm/detected_object', self._obj_cb, 10
        )
        self.col_sub = self.create_subscription(
            String, '/mearm/detected_color', self._col_cb, 10
        )
        self.sim_hmi_sub = self.create_subscription(
            Float64MultiArray, '/plc/sim_hmi_cmd', self._sim_hmi_cb, 10
        )

        # Publishers (PLC -> ROS 2 orders)
        self.xyz_pub = self.create_publisher(Float64MultiArray, '/mearm/target_xyz', 10)
        self.joint_pub = self.create_publisher(Float64MultiArray, '/mearm/joint_commands', 10)
        self.pick_pub = self.create_publisher(String, '/mearm/pick_trigger', 10)

        self.timer = self.create_timer(1.0 / self.sync_rate_hz, self._plc_sync_cycle)
        self.get_logger().info(
            f'PLC Bridge Active [S7-1200 {self.plc_ip} DB{self.db_num} '
            f'@ {self.sync_rate_hz:.0f}Hz, sim_mode={self.sim_mode}]'
        )

    def _try_connect_plc(self):
        now = time.monotonic()
        if now < self._next_reconnect_t:
            return False
        try:
            if self.plc.get_connected():
                return True
            self.plc.connect(self.plc_ip, self.rack, self.slot)
            self.get_logger().info(
                f'Connected to Siemens S7-1200 at {self.plc_ip} '
                f'(Rack {self.rack}, Slot {self.slot})'
            )
            return True
        except Exception as exc:
            self._next_reconnect_t = now + 3.0
            self.get_logger().warn(
                f'PLC connect failed ({self.plc_ip}): {exc} — retrying in 3s'
            )
            return False

    def _joint_state_cb(self, msg: JointState):
        rad = dict(zip(msg.name, msg.position))
        self.act_deg = [
            math.degrees(rad.get('base', math.pi / 2)),
            math.degrees(rad.get('shoulder', math.pi / 2)),
            math.degrees(rad.get('elbow', math.pi / 2)),
            math.degrees(rad.get('gripper', math.pi / 2)),
        ]

    def _tip_pos_cb(self, msg: PointStamped):
        self.act_xyz = [float(msg.point.x), float(msg.point.y), float(msg.point.z)]

    def _obj_cb(self, msg: PointStamped):
        self.cam_xyz = [float(msg.point.x), float(msg.point.y), float(msg.point.z)]
        self.cam_last_t = time.monotonic()

    def _col_cb(self, msg: String):
        self.cam_color_id = COLOR_TO_ID.get(msg.data.strip().lower(), 0)

    def _sim_hmi_cb(self, msg: Float64MultiArray):
        """Simulate HMI writes to virtual DB100: [manual, use_xyz, exec, v1, v2, v3, grip, dur]."""
        if len(msg.data) < 8:
            self.get_logger().warn(
                'Expected 8 floats: [manual, use_xyz, exec, v1, v2, v3, grip, dur]'
            )
            return
        b0 = (
            (1 if int(msg.data[0]) else 0)
            | ((1 if int(msg.data[1]) else 0) << 1)
            | ((1 if int(msg.data[2]) else 0) << 2)
        )
        self.virtual_db[0] = b0
        if int(msg.data[1]):
            struct.pack_into('>fff', self.virtual_db, 32, msg.data[3], msg.data[4], msg.data[5])
        else:
            struct.pack_into('>fff', self.virtual_db, 44, msg.data[3], msg.data[4], msg.data[5])
        struct.pack_into('>ff', self.virtual_db, 56, msg.data[6], msg.data[7])

    def _plc_sync_cycle(self):
        self.heartbeat = (self.heartbeat + 1) % 32767
        obj_fresh = (time.monotonic() - self.cam_last_t) < 1.5
        status_byte = 0x01 | (0x02 if obj_fresh else 0x00)

        # Bytes 1..31: Status_Bits (1B) + Heartbeat (INT16) + 7x REAL (28B) = 31 bytes
        telemetry_bytes = struct.pack(
            '>Bhfffffff',
            status_byte,
            self.heartbeat,
            self.act_xyz[0], self.act_xyz[1], self.act_xyz[2],
            self.act_deg[0], self.act_deg[1], self.act_deg[2], self.act_deg[3],
        )
        # Bytes 64..77: Cam_Obj_X/Y/Z (3x REAL) + Cam_Obj_Color_ID (INT16) = 14 bytes
        cam_bytes = struct.pack(
            '>fffh',
            self.cam_xyz[0] if obj_fresh else 0.0,
            self.cam_xyz[1] if obj_fresh else 0.0,
            self.cam_xyz[2] if obj_fresh else 0.0,
            self.cam_color_id if obj_fresh else 0,
        )

        if self.sim_mode:
            self.virtual_db[1:32] = telemetry_bytes
            self.virtual_db[64:78] = cam_bytes
            db_snap = bytes(self.virtual_db)
        else:
            if not self._try_connect_plc():
                return
            try:
                # Never overwrite Byte 0 (PLC/HMI owns Byte 0)
                self.plc.db_write(self.db_num, 1, telemetry_bytes)
                if self.cam_last_t > 0.0:
                    self.plc.db_write(self.db_num, 64, cam_bytes)
                db_snap = bytes(self.plc.db_read(self.db_num, 0, 80))
            except Exception as exc:
                self.get_logger().error(f'PLC R/W error: {exc}')
                try:
                    self.plc.disconnect()
                except Exception:
                    pass
                self._next_reconnect_t = time.monotonic() + 3.0
                return

        byte0 = db_snap[0]
        rising = byte0 & (~self._last_byte0)

        mode_manual = bool(byte0 & 0x01)
        cmd_use_xyz = bool(byte0 & 0x02)

        # Rising edge: Execute_Move (DBX0.2)
        if mode_manual and (rising & 0x04):
            cx, cy, cz, cb, cs, ce, cg, cdur = struct.unpack('>ffffffff', db_snap[32:64])
            cdur = max(0.3, cdur)
            msg = Float64MultiArray()
            if cmd_use_xyz:
                msg.data = [cx, cy, cz, cg, cdur]
                self.xyz_pub.publish(msg)
                self.get_logger().info(
                    f'[PLC -> XYZ] ({cx:.1f}, {cy:.1f}, {cz:.1f}mm) Grip={cg:.1f}° ({cdur:.1f}s)'
                )
            else:
                msg.data = [cb, cs, ce, cg, cdur]
                self.joint_pub.publish(msg)
                self.get_logger().info(
                    f'[PLC -> Joints] B={cb:.1f}°, S={cs:.1f}°, E={ce:.1f}°, '
                    f'G={cg:.1f}° ({cdur:.1f}s)'
                )

        # Rising edge: Cmd_Home (DBX0.3)
        if rising & 0x08:
            b, s, e, g = self.home_joints
            self.joint_pub.publish(Float64MultiArray(data=[b, s, e, g, 1.8]))
            self.get_logger().info('[PLC -> HOME] Returning to Home pose')

        # Rising edge: Cmd_Pick_Start (DBX0.4)
        if rising & 0x10:
            color_id = struct.unpack('>h', db_snap[78:80])[0]
            color_str = ID_TO_COLOR.get(color_id, 'any')
            self.pick_pub.publish(String(data=color_str))
            self.get_logger().info(f'[PLC -> PICK] Triggered pick (color={color_str})')

        # Rising edge: Cmd_Stop (DBX0.5)
        if rising & 0x20:
            self.pick_pub.publish(String(data='stop'))
            self.get_logger().warn('[PLC -> STOP] Pick-and-place stopped by PLC')

        # Rising edge: Cmd_Grip_Open (DBX0.6) / Cmd_Grip_Close (DBX0.7)
        if rising & 0x40:
            self.joint_pub.publish(
                Float64MultiArray(
                    data=[self.act_deg[0], self.act_deg[1], self.act_deg[2], self.open_deg, 0.6]
                )
            )
            self.get_logger().info('[PLC -> GRIP OPEN]')
        elif rising & 0x80:
            self.joint_pub.publish(
                Float64MultiArray(
                    data=[self.act_deg[0], self.act_deg[1], self.act_deg[2], self.close_deg, 0.6]
                )
            )
            self.get_logger().info('[PLC -> GRIP CLOSE]')

        if self.sim_mode and (byte0 & 0xFC):
            # Auto-clear one-shot trigger bits in virtual simulation
            self.virtual_db[0] &= 0x03
            byte0 &= 0x03

        self._last_byte0 = byte0

    def shutdown(self):
        if self.plc is not None:
            try:
                if self.plc.get_connected():
                    self.plc.disconnect()
                self.plc.destroy()
            except Exception:
                pass


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = MeArmPlcBridgeNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.shutdown()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

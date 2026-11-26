#!/usr/bin/env python3
import math
import struct
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PointStamped

try:
    import snap7
    SNAP7_AVAILABLE = True
except ImportError:
    SNAP7_AVAILABLE = False


class MeArmPlcBridgeNode(Node):
    def __init__(self):
        super().__init__('mearm_plc_bridge_node')

        # Declare configurable ROS 2 parameters
        self.declare_parameter('plc_ip', '192.168.0.1')
        self.declare_parameter('plc_rack', 0)
        self.declare_parameter('plc_slot', 1)     # S7-1200/1500 = Slot 1, S7-300/400 = Slot 2
        self.declare_parameter('db_number', 100)  # DB100
        self.declare_parameter('sim_mode', True)  # Set False when connected to real PLC

        self.plc_ip   = self.get_parameter('plc_ip').value
        self.rack     = self.get_parameter('plc_rack').value
        self.slot     = self.get_parameter('plc_slot').value
        self.db_num   = self.get_parameter('db_number').value
        self.sim_mode = self.get_parameter('sim_mode').value

        # Internal telemetry cache from ROS 2 topics
        self.act_xyz = [0.0, 118.0, 132.0]
        self.act_deg = [90.0, 90.0, 90.0, 12.5]
        self.heartbeat = 0
        self.last_exec_bit = False

        # Virtual 64-byte DB100 buffer for offline simulation & testing
        self.virtual_db = bytearray(64)
        # Initialize default HMI setpoints in virtual DB: X=0, Y=140, Z=50, Base=90, Shld=90, Elbw=90, Grip=0, Dur=1.5s
        struct.pack_into('>ffffffff', self.virtual_db, 32, 0.0, 140.0, 50.0, 90.0, 90.0, 90.0, 0.0, 1.5)

        # 1. Connect to Siemens PLC if not in simulation mode
        self.plc = None
        if not self.sim_mode:
            if not SNAP7_AVAILABLE:
                raise RuntimeError("python-snap7 not installed! Run: pip3 install python-snap7 --break-system-packages")
            self.plc = snap7.client.Client()
            self.connect_plc()
        else:
            self.get_logger().info("Running in VIRTUAL PLC DB100 Mode (sim_mode=True). Use /plc/sim_hmi_cmd to test!")

        # 2. ROS 2 Subscribers (Feedback from MeArm Controller)
        self.state_sub = self.create_subscription(JointState, '/joint_states', self.joint_state_cb, 10)
        self.tip_sub   = self.create_subscription(PointStamped, '/mearm/tip_position', self.tip_pos_cb, 10)

        # Helper subscriber to simulate WinCC HMI writes when testing without a physical PLC:
        # Format: [mode_manual(0/1), use_xyz(0/1), execute_trigger(0/1), val1, val2, val3, grip_deg, duration_s]
        self.sim_hmi_sub = self.create_subscription(
            Float64MultiArray, '/plc/sim_hmi_cmd', self.sim_hmi_callback, 10
        )

        # 3. ROS 2 Publishers (Commands to MeArm Controller when PLC is in Manual Mode)
        self.xyz_pub   = self.create_publisher(Float64MultiArray, '/mearm/target_xyz', 10)
        self.joint_pub = self.create_publisher(Float64MultiArray, '/mearm/joint_commands', 10)

        # 4. 10 Hz PLC Cyclic Synchronization Timer (100 ms = OB35 equivalent)
        self.timer = self.create_timer(0.1, self.plc_sync_cycle)
        self.get_logger().info(f"PLC Bridge Active [DB{self.db_num} @ 10Hz] <-> ROS 2 (/mearm/target_xyz & /joint_states)")

    def connect_plc(self):
        try:
            self.plc.connect(self.plc_ip, self.rack, self.slot)
            self.get_logger().info(f"Connected to Siemens PLC at {self.plc_ip} (Rack {self.rack}, Slot {self.slot})")
        except Exception as e:
            self.get_logger().error(f"PLC Connection failed: {e}")

    def joint_state_cb(self, msg: JointState):
        rad = dict(zip(msg.name, msg.position))
        self.act_deg = [
            math.degrees(rad.get('base', math.pi / 2)),
            math.degrees(rad.get('shoulder', math.pi / 2)),
            math.degrees(rad.get('elbow', math.pi / 2)),
            math.degrees(rad.get('gripper', 0.218))
        ]

    def tip_pos_cb(self, msg: PointStamped):
        self.act_xyz = [msg.point.x, msg.point.y, msg.point.z]

    def sim_hmi_callback(self, msg: Float64MultiArray):
        """Allows simulating HMI writes to DB100 from ROS 2 CLI when sim_mode=True."""
        if len(msg.data) < 8:
            self.get_logger().warn("Expected 8 values: [manual_bit, xyz_bit, exec_bit, v1, v2, v3, grip, dur]")
            return
        manual_bit = bool(int(msg.data[0]))
        xyz_bit    = bool(int(msg.data[1]))
        exec_bit   = bool(int(msg.data[2]))

        # Write control bits into Byte 0 of virtual DB100
        byte0 = (1 if manual_bit else 0) | ((1 if xyz_bit else 0) << 1) | ((1 if exec_bit else 0) << 2)
        self.virtual_db[0] = byte0

        if xyz_bit:
            # Write Cmd_X, Cmd_Y, Cmd_Z (DBD32..40), Cmd_Grip (DBD56), Cmd_Duration (DBD60)
            struct.pack_into('>fff', self.virtual_db, 32, msg.data[3], msg.data[4], msg.data[5])
        else:
            # Write Cmd_Base, Cmd_Shld, Cmd_Elbw (DBD44..52)
            struct.pack_into('>fff', self.virtual_db, 44, msg.data[3], msg.data[4], msg.data[5])

        struct.pack_into('>ff', self.virtual_db, 56, msg.data[6], msg.data[7])

    def plc_sync_cycle(self):
        self.heartbeat = (self.heartbeat + 1) % 32767

        # --- PART 1: PACK & WRITE LIVE TELEMETRY TO PLC (Bytes 2..31 of DB100) ---
        # Format '>hfffffff': 1x INT16 (Heartbeat) + 7x REAL (X, Y, Z, Base, Shld, Elbw, Grip) = 30 bytes
        telemetry_bytes = struct.pack(
            '>hfffffff',
            self.heartbeat,
            self.act_xyz[0], self.act_xyz[1], self.act_xyz[2],
            self.act_deg[0], self.act_deg[1], self.act_deg[2], self.act_deg[3]
        )

        if self.sim_mode:
            self.virtual_db[2:32] = telemetry_bytes
            db_snapshot = bytes(self.virtual_db)
        else:
            if not self.plc.get_connected():
                self.connect_plc()
                return
            try:
                self.plc.db_write(self.db_num, 2, telemetry_bytes)
                db_snapshot = self.plc.db_read(self.db_num, 0, 64)
            except Exception as e:
                self.get_logger().error(f"PLC R/W Error: {e}")
                return

        # --- PART 2: READ PLC CONTROL BITS & HMI SETPOINTS (Bytes 0 & 32..63) ---
        byte0 = db_snapshot[0]
        mode_manual  = bool(byte0 & 0x01)  # DBX0.0: 1 = Manual (HMI), 0 = Auto
        cmd_use_xyz  = bool(byte0 & 0x02)  # DBX0.1: 1 = XYZ mode, 0 = Joint Angle mode
        execute_move = bool(byte0 & 0x04)  # DBX0.2: Rising-edge trigger

        # Detect Rising Edge (0 -> 1) on Execute_Move while in Manual Mode
        if mode_manual and execute_move and not self.last_exec_bit:
            cmd_x, cmd_y, cmd_z, cmd_base, cmd_shld, cmd_elbw, cmd_grip, cmd_dur = struct.unpack(
                '>ffffffff', db_snapshot[32:64]
            )
            cmd_dur = max(0.3, cmd_dur)

            out_msg = Float64MultiArray()
            if cmd_use_xyz:
                out_msg.data = [float(cmd_x), float(cmd_y), float(cmd_z), float(cmd_grip), float(cmd_dur)]
                self.xyz_pub.publish(out_msg)
                self.get_logger().info(
                    f"[PLC MANUAL -> /mearm/target_xyz] X={cmd_x:.1f}, Y={cmd_y:.1f}, Z={cmd_z:.1f}mm, "
                    f"Grip={cmd_grip:.1f}° ({cmd_dur:.1f}s)"
                )
            else:
                out_msg.data = [float(cmd_base), float(cmd_shld), float(cmd_elbw), float(cmd_grip), float(cmd_dur)]
                self.joint_pub.publish(out_msg)
                self.get_logger().info(
                    f"[PLC MANUAL -> /mearm/joint_commands] Base={cmd_base:.1f}°, Shld={cmd_shld:.1f}°, "
                    f"Elbw={cmd_elbw:.1f}°, Grip={cmd_grip:.1f}° ({cmd_dur:.1f}s)"
                )

            # Auto-reset virtual execute bit in sim mode after latching
            if self.sim_mode:
                self.virtual_db[0] &= ~0x04
                execute_move = False

        self.last_exec_bit = execute_move


def main(args=None):
    rclpy.init(args=args)
    node = MeArmPlcBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

#!/usr/bin/env python3
import math
import sys
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PointStamped

class MeArmPositionMonitor(Node):
    def __init__(self):
        super().__init__('mearm_position_monitor')

        self.latest_xyz = (0.0, 0.0, 0.0)
        self.tick = 0

        self.state_sub = self.create_subscription(
            JointState,
            '/joint_states',
            self.state_callback,
            10
        )
        self.tip_sub = self.create_subscription(
            PointStamped,
            '/mearm/tip_position',
            self.tip_callback,
            10
        )
        print("\nListening to /joint_states & /mearm/tip_position... (Press Ctrl+C to exit)\n")

    def tip_callback(self, msg: PointStamped):
        self.latest_xyz = (msg.point.x, msg.point.y, msg.point.z)

    def state_callback(self, msg: JointState):
        self.tick += 1
        if self.tick % 5 != 0:
            return

        rad = dict(zip(msg.name, msg.position))
        deg = {k: math.degrees(v) for k, v in rad.items()}
        pw  = {k: int(500 + (d / 180.0) * 2000) for k, d in deg.items()}
        x, y, z = self.latest_xyz

        status = (
            f"\r[JOINTS] Base:{deg['base']:5.1f}° ({pw['base']}us) | "
            f"Shld:{deg['shoulder']:5.1f}° | Elbw:{deg['elbow']:5.1f}° | "
            f"Grip:{deg['gripper']:4.1f}°  ||  "
            f"[PointStamped] X:{x:6.1f}mm  Y:{y:6.1f}mm  Z:{z:6.1f}mm   "
        )
        sys.stdout.write(status)
        sys.stdout.flush()

def main(args=None):
    rclpy.init(args=args)
    node = MeArmPositionMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print("\nMonitor stopped.")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

# mearm_visionControl

Modular **ROS 2 Jazzy** control stack for a 4-DOF **MeArm V3.0** robotic arm running on a **Raspberry Pi 4** with Ubuntu Server 24.04 (`PREEMPT_RT`), featuring smooth 50 Hz S-Curve motion profiling, analytical Forward/Inverse Kinematics, and planned **OpenCV** visual servoing and **Siemens PLC** integration.

---

## System Architecture

The controller separates real-time hardware actuation from kinematic calculations using standard ROS 2 topics and YAML parameters:

```text
[OpenCV Vision / PLC Bridge / CLI]
               │
               ▼  /mearm/target_xyz (Float64MultiArray: [x, y, z, grip, dur])
     ┌───────────────────┐
     │  kinematics_node  │ ──► /mearm/tip_position (PointStamped: FK in mm)
     └───────────────────┘
               │
               ▼  /mearm/joint_commands (Float64MultiArray: [base, shld, elbw, grip, dur])
   ┌───────────────────────┐
   │  hardware_driver_node │ ──► /joint_states (JointState: radians) ──► [RViz2]
   └───────────────────────┘
               │
               ▼  50 Hz Hardware DMA PWM (pigpiod)
     [MeArm V3.0 Servos]

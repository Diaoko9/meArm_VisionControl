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
```

---

## Packages

| Package | Role |
|---|---|
| `src/mearm_control` | Real hardware driver (pigpio, 50 Hz raised-cosine motion) and analytical IK/FK (`kinematics_solver`) |
| `src/mearm_description` | URDF and meshes generated from the official MeArm V3 laser-cut DXF, RViz, mock driver, Gazebo Harmonic simulation |

The root-level `*_node.py` / `smooth_*.py` / `hold_*.py` scripts are the original stand-alone bring-up and calibration tools.

## Quick start (ROS 2 Jazzy)

```bash
colcon build --symlink-install && source install/setup.bash

ros2 launch mearm_description display.launch.py                      # model + joint sliders
ros2 launch mearm_description bringup.launch.py                      # full stack, simulated servos
ros2 launch mearm_description gazebo.launch.py                       # Gazebo Harmonic physics
ros2 launch mearm_description bringup.launch.py use_mock:=false rviz:=false   # Raspberry Pi, real servos

ros2 topic pub --once /mearm/target_xyz std_msgs/msg/Float64MultiArray "{data: [40.0, 90.0, 110.0, 12.5, 2.0]}"
```

All three back-ends (mock / Gazebo / real) use the same topics, so higher-level nodes (PLC bridge, vision) run unchanged on all of them.

Unreachable targets are rejected by `kinematics_solver` with an `[IK Rejected]` error. They are not silently clamped.

**Calibration:** measure `L0` (desk → shoulder pivot) and `L3` (wrist pivot → jaw centre) on the real arm and set them in `src/mearm_control/config/mearm_params.yaml`. `L1 = L2 = 80 mm` come from the DXF. See `src/mearm_description/README.md` for details.


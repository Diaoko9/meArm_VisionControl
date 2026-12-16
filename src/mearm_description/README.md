# mearm_description

URDF, 3D meshes, RViz setup, a mock hardware driver and a Gazebo Harmonic simulation for the **MeArm V3.0**.

> For the overall architecture, conventions, calibration procedure and roadmap, see the [repository README](../../README.md).

The meshes are generated from the official laser-cut file `MeArmV3.dxf`
([github.com/mearm/mearm](https://github.com/mearm/mearm), CC BY-SA 3.0) by extruding every part
to 3 mm acrylic. Masses and inertias are computed from those meshes (acrylic 1190 kg/m³, plus 9 g per servo).

## What's inside

| Path | Content |
|---|---|
| `urdf/mearm.urdf.xacro` | Robot model. Args `L0 L1 L2 L3` in metres |
| `meshes/visual/*.stl` | One mesh per link, in metres, already positioned in the link frame |
| `meshes/parts/*.stl` | All 39 laser-cut parts as separate 3 mm solids (mm, centred) for FreeCAD / 3D printing |
| `mearm_description/servo_to_urdf_joint_states.py` | Servo angles → URDF joint angles (parallel-linkage maths) |
| `mearm_description/mock_hardware_node.py` | Software copy of `hardware_driver_node` with no pigpio and no servos |
| `launch/display.launch.py` | URDF + joint sliders + RViz |
| `launch/bringup.launch.py` | Driver (mock or real) + `kinematics_solver` + TF + RViz |
| `launch/gazebo.launch.py` | Gazebo Harmonic + ros2_control, desk world with 3 test cubes |
| `mearm_description/gz_servo_bridge.py` | Makes Gazebo behave like the real driver (servo-space topics) |
| `mearm_description/servo_math.py` | Shared servo ↔ URDF conversion (incl. servo trims) |

## Conventions (identical to `mearm_control`)

- `base_link`: on the desk under the base axis. **X = right, Y = forward, Z = up** (same frame as `/mearm/tip_position`).
- Servo → URDF joint mapping (all angles in degrees):
  - `base_yaw_joint = base − 90`
  - `shoulder_joint = shoulder`
  - `elbow_joint = (elbow − 90) − shoulder`: the elbow servo sets the forearm's *absolute* angle.
  - `wrist_joint = −(elbow − 90)`: the passive linkage keeps the gripper level.
- `tcp_link` = jaw centre. It was checked against `MeArmControllerNode.compute_forward_kinematics` on 1000 random poses: max error 1e-13 mm.

## Link lengths

- `L1 = L2 = 80.0 mm` were measured from the DXF (pivot-hole spacing of the arm links).
- `L0` (desk → shoulder pivot) and `L3` (wrist pivot → jaw centre) depend on how the arm was assembled.
  **Measure them on the real robot** and write them into `mearm_control/config/mearm_params.yaml`. `bringup.launch.py` reads them from there, so IK and URDF always match.

## Build & run

```bash
sudo apt install ros-jazzy-xacro ros-jazzy-robot-state-publisher ros-jazzy-joint-state-publisher-gui ros-jazzy-rviz2
cd <repo root> && colcon build --symlink-install && source install/setup.bash

# 1) look at the model, move joints with sliders
ros2 launch mearm_description display.launch.py

# 2) whole stack on the laptop, simulated servos
ros2 launch mearm_description bringup.launch.py
ros2 topic pub --once /mearm/target_xyz std_msgs/msg/Float64MultiArray "{data: [0.0, 135.0, 30.0, 25.0, 2.0]}"

# 3) physics simulation in Gazebo Harmonic (same topics as the real robot)
sudo apt install ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-ros2-controllers
ros2 launch mearm_description gazebo.launch.py            # gui:=false for headless
ros2 topic pub --once /mearm/target_xyz std_msgs/msg/Float64MultiArray "{data: [40.0, 90.0, 110.0, 12.5, 2.0]}"

# 4) on the Raspberry Pi with real servos (headless), RViz on the laptop
ros2 launch mearm_description bringup.launch.py use_mock:=false rviz:=false        # on the Pi
rviz2 -d $(ros2 pkg prefix mearm_description)/share/mearm_description/rviz/mearm.rviz  # on the laptop
```

The Pi and the laptop need the same `ROS_DOMAIN_ID` and must be on the same network.

In RViz, the yellow dot is the controller's own FK (`/mearm/tip_position`) and the red sphere is the URDF `tcp_link`. They should sit on top of each other.

## One interface, three back-ends

Every back-end speaks the same servo-space topics, so `kinematics_solver`, the PLC bridge, the
target_xyz CLI and the future vision node never know which one is running:

| | `/mearm/joint_commands` → | → `/joint_states` (servo names) |
|---|---|---|
| `bringup.launch.py` (default) | `mock_hardware` | instant software model |
| `gazebo.launch.py` | `gz_servo_bridge` → `arm_controller` (JTC) | physics, via joint_state_broadcaster |
| `bringup.launch.py use_mock:=false` | `mearm_control/hardware_driver` (pigpio) | real servos |

Servo trims (`home_*_deg` of `mearm_kinematics` ≠ 90) are passed to the URDF side by the launch files,
so the 3D model keeps matching the controller after you calibrate.

## Tested

The package was built and run with ROS 2 Jazzy:
- `bringup.launch.py`: TCP = controller FK = target for reachable points, both with and without trims.
- `gazebo.launch.py gui:=false` (Gazebo 8.10): both controllers activate, and the TCP lands on target for 5 test points.

The Gazebo GUI and RViz windows were not opened in that test environment (no display).

## Known approximations

- Kinematics are exact. The **visual** placement of the plates is approximate: the main links, side plates, gripper mount and jaws are placed on their real pivot holes, but the small parallel-linkage parts are not drawn.
- `finger_gain` (servo angle → jaw angle) is a guess. Tune it on the real gripper.
- `wrist_joint` and `finger_right_joint` are passive or coupled on the real arm. In Gazebo they are position-commanded by `gz_servo_bridge` with the same maths, so the simulated linkage moves like the real one.

# MeArm v3.0 — ROS 2 Control, Vision Pick-and-Place & Siemens S7-1200 PLC

Modular **ROS 2 Jazzy** robotics package ([src/mearm_control](src/mearm_control)) for controlling a **MeArm v3.0** 4-DOF robot arm on a **Raspberry Pi 4** with smooth 200 Hz minimum-jerk trajectories, a 3D URDF digital twin (RViz2 / Foxglove Studio), Logitech C270 angled-view HSV pick-and-place vision, and Siemens **S7-1200 PLC** (`DB100`) synchronization via Snap7.

---

## System Architecture

```text
[ PC / Operator Station (Linux or Win11) ]
  ├── RViz2 (display.launch.py) or Foxglove Studio (ws://<raspi-ip>:8765)
  ├── Logitech C270 Vision & Pick-and-Place (vision.launch.py)
  └── Interactive CLI Commander (cli_commander)
        ▲ ROS 2 DDS / Foxglove WebSocket
        │
[ Raspberry Pi 4 (ROS 2 Jazzy + pigpiod) ] ◀── Snap7 (DB100) ──▶ [ Siemens S7-1200 PLC ]
  ├── hardware_driver   (200 Hz C² quintic minimum-jerk DMA servo driver)
  ├── kinematics_solver (FK -> /mearm/tip_position | IK <- /mearm/target_xyz)
  ├── plc_bridge        (10 Hz cyclic S7-1200 DB100 sync)
  ├── robot_state_publisher (MeArm v3 pantograph URDF)
  └── foxglove_bridge   (WebSocket port 8765)
```

---

## Package Structure (`src/mearm_control`)

- **`mearm_control/hardware_driver_node.py`** (`hardware_driver`): 200 Hz monotonic-clock quintic trajectory generator driving 4 servos via `pigpiod` DMA (BCM GPIO `18, 23, 24, 25`).
- **`mearm_control/kinematics_node.py`** (`kinematics_solver`): Analytical FK/IK with `invert_shoulder` support and per-joint limit enforcement (`Base: 0–180°`, `Shoulder: 45–120°`, `Elbow: 25–120°`, `Gripper: 90–180°`).
- **`mearm_control/cli_commander_node.py`** (`cli_commander`): Interactive terminal commander (`XYZ`, `dx/dy/dz`, `j B S E`, `home`, `open`/`close`, `cal1`–`cal4`, `cam`, `pick`).
- **`mearm_control/camera_driver_node.py`** (`camera_driver`): Logitech C270 V4L2 MJPG auto-discovery driver, 4-point angled-view homography, strict calibrated ROI masking, HSV color detection, and 3D RViz markers.
- **`mearm_control/pick_and_place_node.py`** (`pick_and_place`): 10-step non-blocking pick-and-place state machine with IK reachability pre-check.
- **`mearm_control/plc_bridge_node.py`** (`plc_bridge`): Cyclic Snap7 bridge for Siemens S7-1200 `DB100` (with offline `sim_mode`).
- **`urdf/mearm_v3.urdf.xacro` & `urdf/mearm_v3.urdf`**: Parametric MeArm v3 URDF modeling the parallel 4-bar pantograph linkage via `<mimic>` joints.
- **`plc/DB100_MeArm.db`**: Ready-to-import Siemens TIA Portal V21 External Source file for `DB100`.
- **Root directory `.py` files**: Standalone hardware/servo test scripts used during initial bring-up.

---

## Quick Start

### 1. Build (Raspberry Pi 4 & PC)
```bash
colcon build --packages-select mearm_control
source install/setup.bash
```

### 2. Raspberry Pi 4 — Run High-Resolution `pigpiod` & Robot Stack
```bash
# Enable 1–2 us DMA PWM resolution on Raspberry Pi 4
sudo killall pigpiod 2>/dev/null || true
sudo pigpiod -l -s 2

# Launch robot + Foxglove WebSocket (:8765) + Siemens S7-1200 PLC bridge
ros2 launch mearm_control mearm.launch.py use_foxglove:=true use_plc:=true plc_ip:=192.168.0.1
```

### 3. PC — Live RViz2 Digital Twin, Vision & CLI Commander
```bash
# Live RViz2 mirroring Raspi 4 /joint_states (add gui:=true for offline sliders)
ros2 launch mearm_control display.launch.py

# Logitech C270 vision & pick-and-place (add calibrate_gui:=true to re-click 4 desk corners)
ros2 launch mearm_control vision.launch.py

# Interactive CLI commander
ros2 run mearm_control cli_commander
```

### 4. Siemens TIA Portal V21 Setup
1. Import `src/mearm_control/plc/DB100_MeArm.db` under **External source files → Generate blocks from source** and assign number **100** (`DB100`, non-optimized).
2. Enable **Permit access with PUT/GET communication** in CPU Protection & Security settings.

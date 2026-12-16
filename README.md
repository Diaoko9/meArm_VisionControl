# mearm_visionControl

A modular **ROS 2 Jazzy** control stack for the 4-DOF **MeArm V3.0** robot arm. The arm is cut from 3 mm acrylic, driven by four 9 g hobby servos and controlled from a **Raspberry Pi 4** running Ubuntu Server 24.04 (`PREEMPT_RT`).

Features:
- 50 Hz smooth (raised-cosine) motion profiling
- analytical forward/inverse kinematics
- a URDF model generated from the official laser-cut files
- a laptop simulation (mock driver or **Gazebo Harmonic**)
- a **Siemens S7 PLC** bridge (snap7)
- planned: **OpenCV** visual servoing (camera-guided pick & place)

> **Status (Dec 2026):** the kinematics, simulation and 3D model are done and tested in software. The physical arm has been built in plexiglass. **Next:** calibrate the real arm against the model, then start the vision work. See [Roadmap](#10-roadmap--what-to-do-next).

---

## Table of contents

1. [What was added in this round](#1-what-was-added-in-this-round)
2. [Repository layout](#2-repository-layout)
3. [System architecture](#3-system-architecture)
4. [Conventions: frames, units, topics](#4-conventions-frames-units-topics)
5. [Kinematic model](#5-kinematic-model)
6. [Getting started](#6-getting-started)
7. [Calibrating the real arm](#7-calibrating-the-real-arm)
8. [PLC interface (DB100)](#8-plc-interface-db100)
9. [Verification and known issues](#9-verification-and-known-issues)
10. [Roadmap: what to do next](#10-roadmap--what-to-do-next)
11. [Credits and licences](#11-credits-and-licences)

---

## 1. What was added in this round

Everything below is on branch `feat/urdf-gazebo-sim`.

| # | What | Where | Why it matters |
|---|---|---|---|
| 1 | **3D model of every laser-cut part.** The official `MeArmV3.dxf` was converted into 39 solid 3 mm parts (STL). | `src/mearm_description/meshes/parts/` | Open them in FreeCAD, print them, or design new parts against them (camera mount, base). |
| 2 | **URDF / xacro robot model** with real masses and inertias | `src/mearm_description/urdf/` | Visualisation in RViz, physics in Gazebo, and later MoveIt or collision checking. |
| 3 | **Servo → URDF converter.** Handles the parallel-linkage maths and servo trims. | `src/mearm_description/mearm_description/servo_to_urdf_joint_states.py`, `servo_math.py` | The 3D model follows the real (or simulated) servos. |
| 4 | **Mock hardware driver.** A software copy of the pigpio driver. | `src/mearm_description/mearm_description/mock_hardware_node.py` | Develop and test the whole stack on a laptop with no Pi and no servos. |
| 5 | **Gazebo Harmonic simulation.** Uses ros2_control and a desk world with 3 test cubes. | `src/mearm_description/launch/gazebo.launch.py`, `urdf/mearm.gazebo.xacro`, `config/`, `worlds/` | Physics simulation that speaks the same topics as the real robot. |
| 6 | **Launch files** for model view, full stack and Gazebo | `src/mearm_description/launch/` | One command per scenario. |
| 7 | **Regeneration tools.** Scripts that turn the DXF into meshes and the URDF, plus an FK self-test. | `src/mearm_description/tools/` | If a part is changed, the model can be rebuilt automatically. |
| 8 | **Bug fix in `kinematics_node`.** Unreachable targets are now rejected (`[IK Rejected]`). Before, the driver silently clamped them and the arm stopped up to ~12 mm off target. FK and IK now treat servo trims the same way. | `src/mearm_control/mearm_control/kinematics_node.py` | Without this, pick & place accuracy fails without any error message. |

Key measurements taken from the DXF: **L1 = L2 = 80.0 mm**. This is the pivot-hole spacing of the upper arm, the forearm and all parallel links. The forearm also has a 35 mm rear lever.

---

## 2. Repository layout

```text
meArm_VisionControl/
├── README.md                         ← this file
├── docs/
│   └── FREECAD_TO_URDF.md            ← how to build an accurate FreeCAD assembly and plug it into the URDF
├── src/                              ← ROS 2 workspace sources (build with colcon from the repo root)
│   ├── mearm_control/                ← REAL ROBOT: driver + kinematics (ament_python)
│   │   ├── mearm_control/
│   │   │   ├── hardware_driver_node.py   pigpio DMA PWM, 50 Hz raised-cosine interpolation, joint clamps
│   │   │   └── kinematics_node.py        IK: /mearm/target_xyz → /mearm/joint_commands ; FK: /joint_states → /mearm/tip_position
│   │   ├── config/mearm_params.yaml      ★ single source of truth: link lengths, servo trims, joint limits
│   │   └── launch/mearm.launch.py        driver + kinematics only (real robot, no URDF)
│   │
│   └── mearm_description/            ← MODEL + SIMULATION (ament_python)
│       ├── urdf/
│       │   ├── mearm.urdf.xacro          robot model (args: L0 L1 L2 L3 in metres, sim_gazebo)
│       │   └── mearm.gazebo.xacro        ros2_control + gz plugin, included only when sim_gazebo:=true
│       ├── meshes/
│       │   ├── visual/*.stl              7 link meshes (metres, already placed in the link frames)
│       │   └── parts/*.stl               39 individual laser-cut parts (mm, centred) – for CAD / printing
│       ├── mearm_description/
│       │   ├── servo_math.py             servo ↔ URDF joint conversion (shared)
│       │   ├── servo_to_urdf_joint_states.py
│       │   ├── mock_hardware_node.py     software driver (no hardware)
│       │   └── gz_servo_bridge.py        makes Gazebo look like the real driver
│       ├── launch/
│       │   ├── display.launch.py         model + joint sliders + RViz
│       │   ├── bringup.launch.py         driver (mock|real) + kinematics + TF + RViz
│       │   └── gazebo.launch.py          Gazebo Harmonic + controllers + kinematics + TF + RViz
│       ├── config/gz_controllers.yaml    ros2_control controllers for Gazebo
│       ├── worlds/mearm_desk.sdf         desk plane + red/green/blue 20 mm cubes
│       ├── rviz/mearm.rviz               RViz layout (robot, TF, controller FK point)
│       ├── tools/                        DXF → meshes → URDF pipeline + FK self-test (see tools/README.md)
│       └── README.md                     package-level details
│
├── mearm_controller_node.py          ← LEGACY all-in-one node (driver + IK + FK in one file)
├── mearm_target_xyz_node.py          ← interactive IK / calibration CLI (pt1/pt2/pt3, set L0, off shld …)
├── mearm_plc_bridge_node.py          ← Siemens S7 bridge (snap7), virtual-DB sim mode
├── mearm_monitor_node.py             ← terminal monitor of joints + tip position
├── smooth_*.py, hold_*.py, test_pulse.py   ← early single-servo / multi-servo bring-up tests
```

The root-level scripts are stand-alone. They are not part of a ROS package, so run them with `python3 <file>.py`. See [Known issues](#9-verification-and-known-issues) for how they relate to the packages.

---

## 3. System architecture

```text
 [ Vision (planned) ]   [ PLC bridge ]   [ CLI / ros2 topic pub ]
            │                 │                    │
            └────────────┬────┴────────────────────┘
                         ▼  /mearm/target_xyz      Float64MultiArray [x, y, z, grip°, dur s]   (mm)
               ┌────────────────────────┐
               │ kinematics_solver      │──► /mearm/tip_position   PointStamped (FK, mm)
               │ (mearm_control)        │
               └────────────────────────┘
                         │  /mearm/joint_commands  Float64MultiArray [base°, shld°, elbw°, grip°, dur s]
                         ▼
     ┌──────────────── ONE of three interchangeable back-ends ────────────────┐
     │  hardware_driver (real servos, Pi)  │  mock_hardware  │  gz_servo_bridge → Gazebo  │
     └─────────────────────────────────────────────────────────────────────────┘
                         │  /joint_states          JointState, SERVO space (base/shoulder/elbow/gripper, rad)
                         ▼
               ┌────────────────────────┐
               │ servo_to_urdf          │──► /mearm/urdf_joint_states  (URDF joint names)
               └────────────────────────┘                 │
                                                          ▼
                                         robot_state_publisher ──► /tf ──► RViz
```

**Design principle: one interface, three back-ends.** Everything above the dashed box sees the same topics whether the arm is simulated or real:

| Launch | Back-end | Use it for |
|---|---|---|
| `bringup.launch.py` (default) | `mock_hardware`: instant, ideal motion | Developing logic, IK and the PLC bridge on a laptop |
| `gazebo.launch.py` | `gz_servo_bridge` → `arm_controller` (JointTrajectoryController) | Physics, contacts with objects, a simulated camera (planned) |
| `bringup.launch.py use_mock:=false` | `mearm_control/hardware_driver` (pigpio) | The real arm on the Raspberry Pi |

---

## 4. Conventions: frames, units, topics

**Frame `base_link`** sits on the desk, directly under the base rotation axis.
- **X** points to the right, **Y** forward (away from the base, the direction the arm faces at base = 90°), **Z** up.
- Note: this is *not* REP-103 (x-forward). It is the convention the original FK/IK code uses, and it was kept everywhere so that `/mearm/tip_position` and the URDF `tcp_link` coincide.

**Units**

| Quantity | Unit |
|---|---|
| Positions on ROS topics (`target_xyz`, `tip_position`) | mm |
| Joint commands (`joint_commands`) | servo degrees |
| `/joint_states` | servo angle in radians (π/2 = servo centre) |
| URDF / TF | metres, radians (ROS standard) |
| Params `L0..L3` in `mearm_params.yaml` | mm (the launch files convert them to metres for the URDF) |

**Servo angle → URDF joint mapping.** The MeArm is a parallel-linkage arm, explained in §5.

| URDF joint | Formula (degrees) |
|---|---|
| `base_yaw_joint` | base − 90 |
| `shoulder_joint` | shoulder |
| `elbow_joint` | (elbow − 90) − shoulder |
| `wrist_joint` (passive on the real arm) | −(elbow − 90) |
| `finger_left_joint` / `finger_right_joint` | ±(25 − gripper) × `finger_gain` |

Servo trims (`home_*_deg − 90` in the `mearm_kinematics` section) are subtracted first. The launch files pass them automatically.

**Topics**

| Topic | Type | Direction / meaning |
|---|---|---|
| `/mearm/target_xyz` | `std_msgs/Float64MultiArray` | `[x, y, z, (grip°), (dur s)]` → IK |
| `/mearm/joint_commands` | `std_msgs/Float64MultiArray` | `[base, shoulder, elbow, gripper, (dur s)]` in servo degrees → driver |
| `/joint_states` | `sensor_msgs/JointState` | servo space, published by the driver/back-end |
| `/mearm/tip_position` | `geometry_msgs/PointStamped` | FK of the current pose, mm, frame `base_link` |
| `/mearm/urdf_joint_states` | `sensor_msgs/JointState` | URDF space, for `robot_state_publisher` |
| `/arm_controller/joint_trajectory` | `trajectory_msgs/JointTrajectory` | Gazebo only |

---

## 5. Kinematic model

**Why the elbow is special.** On the MeArm, the elbow servo sits at the base and drives the forearm through a parallelogram linkage, using the 35 mm rear lever on the forearm. As a result:
- the elbow servo sets the forearm's **absolute** angle above the horizontal, not its angle relative to the upper arm;
- a second parallelogram keeps the gripper **level** at all times.

The arm therefore behaves like a planar 2-link arm with a horizontal end-effector, rotated by the base.

**Forward kinematics** (θ in radians, trims already removed):

```
θb = base,   θs = shoulder,   θe = elbow − 90°        (θe = forearm angle above horizontal)
r  = L1·cos θs + L2·cos θe + L3
x  = r·cos θb
y  = r·sin θb
z  = L0 + L1·sin θs + L2·sin θe
```

**Inverse kinematics** (elbow-up solution, as implemented in `kinematics_node.solve_ik`):

```
θb = atan2(y, x)                          must be in [0°, 180°] (front half-plane)
r_w = √(x² + y²) − L3,   z_w = z − L0,   D = √(r_w² + z_w²)      (wrist pivot in the arm plane)
α1 = atan2(z_w, r_w)
α2 = acos((L1² + D² − L2²) / (2·L1·D))
β  = acos((L1² + L2² − D²) / (2·L1·L2))
θs = α1 + α2
θe = θs − (π − β)          → elbow servo = θe + 90°
```

**Reachability.** A target is rejected if:
- `D > L1 + L2 − 1 mm`,
- `D < 20 mm`,
- `r_w < 5 mm`, or
- the shoulder or elbow servo angle falls outside `[min_arm_deg, max_arm_deg]` (default 15°–165°).

Because the elbow servo cannot go below 15° (θe ≥ −75°), **low targets close to the base are often unreachable**. For example, with L0 = 68 and L3 = 58, the point (0, 135, 30) needs an elbow angle of 6.2° and is rejected. Points that work with the default parameters: (40, 90, 110), (0, 138, 148) = home, (60, 110, 60), (−50, 100, 80), (0, 150, 40).

**Link lengths**

| Symbol | Meaning | Value | Source |
|---|---|---|---|
| L0 | desk → shoulder pivot | 68 mm (yaml) | **must be measured on the built arm** |
| L1 | shoulder → elbow pivot | 80.0 mm | DXF hole spacing |
| L2 | elbow → wrist pivot | 80.0 mm | DXF hole spacing |
| L3 | wrist pivot → jaw centre | 58 mm (yaml) | **must be measured on the built arm** |

The legacy root scripts still use L0 = 52 and L3 = 38. Only `mearm_params.yaml` is authoritative.

---

## 6. Getting started

### 6.1 Prerequisites

| Machine | OS | Install |
|---|---|---|
| Laptop (development, simulation) | Ubuntu 24.04 + ROS 2 Jazzy desktop | `sudo apt install ros-jazzy-xacro ros-jazzy-robot-state-publisher ros-jazzy-joint-state-publisher-gui ros-jazzy-rviz2` |
| Laptop, for Gazebo | same | `sudo apt install ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-ros2-controllers` |
| Raspberry Pi 4 | Ubuntu Server 24.04, ROS 2 Jazzy base | `pigpio` Python module + `pigpiod` service running, plus `ros-jazzy-xacro ros-jazzy-robot-state-publisher` |
| PLC bridge (optional) | either | `pip3 install python-snap7 --break-system-packages` |

### 6.2 Build

```bash
cd ~/meArm_VisionControl            # repository root = colcon workspace root
colcon build --symlink-install
source install/setup.bash
```

### 6.3 Run: four scenarios

```bash
# A) Look at the model and move joints with sliders (no control stack)
ros2 launch mearm_description display.launch.py

# B) Full stack on the laptop with simulated servos
ros2 launch mearm_description bringup.launch.py

# C) Gazebo Harmonic physics simulation (gui:=false → headless)
ros2 launch mearm_description gazebo.launch.py

# D) Real robot: on the Pi (headless) …
ros2 launch mearm_description bringup.launch.py use_mock:=false rviz:=false
#    … and on the laptop, same network and same ROS_DOMAIN_ID:
rviz2 -d $(ros2 pkg prefix mearm_description)/share/mearm_description/rviz/mearm.rviz
```

### 6.4 Commanding the arm

```bash
# Cartesian target: x y z [mm], gripper [deg, 0 = open … 25 = closed], duration [s]
ros2 topic pub --once /mearm/target_xyz std_msgs/msg/Float64MultiArray "{data: [40.0, 90.0, 110.0, 12.5, 2.0]}"

# Joint target in servo degrees: base shoulder elbow gripper duration
ros2 topic pub --once /mearm/joint_commands std_msgs/msg/Float64MultiArray "{data: [90.0, 90.0, 90.0, 12.5, 1.5]}"

# Where is the gripper?
ros2 topic echo /mearm/tip_position
```

In RViz, the **yellow dot** is the controller's own FK (`/mearm/tip_position`) and the **red sphere** is the URDF `tcp_link`. They must coincide. If they don't, the parameters are inconsistent.

---

## 7. Calibrating the real arm

Do this once on the built plexiglass arm before any vision work. Calibration errors cannot be corrected later in the vision pipeline.

### 7.0 Before (or right after) assembly: centre the servos

The official manual (page 4) insists on this: **set every servo to its centre position *before* fitting the horn and assembling the arm.** If you skip it, the joint limits and the IK no longer match the real arm, and you have to take parts off again later.

**Why it matters here:** the whole software stack assumes that a servo command of **90° (1500 µs)** puts each joint in its reference pose:

| Joint | Servo command | Expected physical pose (manual p. 4) |
|---|---|---|
| base | 90° | arm points straight forward (+Y) |
| shoulder | 90° | upper arm **vertical** (horn vertical) |
| elbow | 90° | forearm **horizontal** (horn vertical) |
| gripper | 25° | jaws just **closed** (calibrated range: 0° = open … 25° = closed) |

**How to centre the servos with the existing code** (Raspberry Pi, `pigpiod` running, horns removed):

```bash
ros2 run mearm_control hardware_driver
```

At start-up the driver drives every servo to its home pose (90 / 90 / 90, gripper 12.5°). Then:
1. Fit the shoulder and elbow horns **vertical** and the base horn as shown on manual p. 4. Use the spline position closest to the picture.
2. For the gripper, move the jaws to *closed*, then fit the horn while the servo is at 25°. You can send it there with `ros2 topic pub --once /mearm/joint_commands std_msgs/msg/Float64MultiArray "{data: [90, 90, 90, 25, 1.0]}"`.
3. The driver cuts the PWM of the base and gripper after each move (anti-jitter). The servo stays where it was, so it can still be fitted afterwards.

**Already assembled without centring?** You don't have to take the arm apart. Measure the error and store it as a **trim** instead:
1. Command `[90, 90, 90, 12.5]`.
2. For each joint, find the servo angle that gives the expected pose from the table above. For example, if the upper arm is only vertical at 93°, then `home_shoulder_deg: 93.0`.
3. Write the values into `mearm_kinematics` in `mearm_params.yaml`. The IK, FK and URDF all apply the trim automatically.
4. A spline step on the horn is about 10–15°. If a trim comes out larger than ~10°, it is better to refit the horn one tooth over.

**Check the direction of rotation too.** The FK/IK assumes the directions below. A servo mounted mirrored inverts its direction, and a trim cannot fix that.

| Command | Expected motion |
|---|---|
| base 90° → 120° | arm turns towards the **left** (counter-clockwise seen from above) |
| shoulder 90° → 110° | upper arm tilts **backwards** (away from the gripper) |
| elbow 90° → 110° | forearm tip moves **up** |
| gripper 25° → 0° | jaws **open** |

If one of these moves the wrong way, write it down and report it. It then needs a direction (sign) parameter in the driver/IK rather than a trim.

### 7.1 Calibration steps

1. **Servo centres (trim).** Command `[90, 90, 90, 12.5]`. If a joint is not geometrically at its nominal angle, find the servo angle that *is*, for example shoulder vertical at 93°. Write it into `mearm_kinematics/home_shoulder_deg`, and do the same for base and elbow. The launch files pass the trim to the URDF side automatically.
2. **L0.** Measure from the desk to the centre of the shoulder pivot screw with a caliper.
3. **L3.** Measure from the centre of the wrist pivot to the point between the jaws where you want to grasp.
4. Enter both in `src/mearm_control/config/mearm_params.yaml` (mm) and rebuild. With `--symlink-install`, a restart is enough.
5. **Check.** Put a ruler or grid paper on the desk and command a few reachable points, for example (0, 150, 40), (60, 110, 60) and (−50, 100, 80). Compare where the jaw centre actually lands. `mearm_target_xyz_node.py` has an interactive mode for this (`set L0 …`, `off shld …`), but it keeps its own copy of the parameters, so copy the final values into the yaml.
6. **Gripper.** Tune `finger_gain` (servo angle → jaw angle) in `servo_to_urdf` so the RViz jaws match the real ones.

---

## 8. PLC interface (DB100)

`mearm_plc_bridge_node.py` syncs a 64-byte data block with an S7-1200/1500 at 10 Hz. With `sim_mode:=True` it uses a virtual DB, and you can test it via `/plc/sim_hmi_cmd`.

| Offset | Type | Name | Direction |
|---|---|---|---|
| DBX0.0 | BOOL | Mode_Manual (1 = HMI controls the arm) | PLC → ROS |
| DBX0.1 | BOOL | Cmd_Use_XYZ (1 = Cartesian, 0 = joint) | PLC → ROS |
| DBX0.2 | BOOL | Execute_Move (rising edge) | PLC → ROS |
| DBW2 | INT | Heartbeat | ROS → PLC |
| DBD4 … DBD28 | REAL ×7 | Act_X, Act_Y, Act_Z, Act_Base, Act_Shld, Act_Elbw, Act_Grip | ROS → PLC |
| DBD32 … DBD60 | REAL ×8 | Cmd_X, Cmd_Y, Cmd_Z, Cmd_Base, Cmd_Shld, Cmd_Elbw, Cmd_Grip, Cmd_Duration | PLC → ROS |

Byte order is big-endian (S7 native). Because the bridge only publishes `/mearm/target_xyz` or `/mearm/joint_commands`, it works unchanged with the mock driver, with Gazebo and with the real arm.

---

## 9. Verification and known issues

### What has been verified (ROS 2 Jazzy, in software)

- URDF FK equals the controller FK formula on 1000 random poses. Maximum error is 1·10⁻¹³ mm, and the gripper stays level in every pose. Re-run with `src/mearm_description/tools/verify_fk.py`.
- `bringup.launch.py` end-to-end, with and without servo trims: target = controller FK = URDF TCP, with 0.000 mm difference. Unreachable targets are rejected with a message.
- `gazebo.launch.py gui:=false` (Gazebo 8.10): both controllers activate and the TCP lands on target for 5 test points.
- **Not yet verified:** the Gazebo and RViz GUIs (the test machine had no display), and everything on the real Pi with real servos.

### Known issues and technical debt

| Issue | Impact | Suggested fix |
|---|---|---|
| Two parallel architectures: `mearm_controller_node.py` (root, all-in-one) vs `mearm_control` (driver + kinematics) | Running both moves the arm twice | Use the packages. Treat the root node as legacy, or delete it. |
| `mearm_target_xyz_node.py` also subscribes to `/mearm/target_xyz` and publishes joint commands | Duplicate commands when it runs together with `kinematics_solver` | Turn it into a pure CLI that only *publishes* `target_xyz`. |
| Root scripts use L0 = 52 / L3 = 38, the yaml uses 68 / 58 | Inconsistent poses | Calibrate (§7) and keep values only in the yaml. |
| PLC bridge, monitor and CLI are not inside a ROS package | No `ros2 run`, no launch integration | Move them into `mearm_control` (or a new `mearm_apps`). |
| `smooth_multiAxis.py` drives the gripper to 65–105° (calibrated range is 0–25°) | Can stall or strain the gripper servo | Fix the values or delete the old test. |
| `smoth_single.py` duplicates `smooth_single.py` (typo, 300 Hz) | Clutter | Delete it. |
| Mixed `lgpio` / `pigpio` test scripts | Confusing | Standardise on pigpio, which is what the driver uses. |
| Visual meshes are approximate: main links, side plates, gripper mount and jaws are placed on their real pivots, but the small linkage parts are not drawn | Cosmetic only, kinematics are exact | Assemble properly in FreeCAD and export link meshes, following [docs/FREECAD_TO_URDF.md](docs/FREECAD_TO_URDF.md). |
| `finger_gain` is a guess | RViz jaw opening is not exact | Tune it (§7.6). |

---

## 10. Roadmap: what to do next

### Phase 1: Calibrate and consolidate (short)
- [ ] Check servo centring and rotation directions (§7.0), then calibrate L0, L3, the servo trims and the gripper (§7.1)
- [ ] Build the FreeCAD assembly of the real arm and replace the approximate meshes ([guide](docs/FREECAD_TO_URDF.md))
- [ ] Run `bringup.launch.py use_mock:=false` on the Pi and confirm that RViz on the laptop mirrors the real arm
- [ ] Clean up the legacy root scripts (see the table above) and move the PLC bridge, monitor and CLI into a package
- [ ] Merge `feat/urdf-gazebo-sim` into `main`

### Phase 2: Vision (the main goal of the project)
1. **Simulated camera first.** Add a fixed overhead RGB camera to `worlds/mearm_desk.sdf` and bridge it to `/camera/image_raw` with `ros_gz_bridge`. The detector can then be developed against the three cubes without hardware.
2. **Detection node** (`mearm_vision` package, OpenCV + `cv_bridge`). Start with HSV colour segmentation of the cubes and compute the image centroid of each blob. ArUco markers are a more robust alternative.
3. **Camera calibration.** Intrinsics with `camera_calibration` and a checkerboard. Extrinsics (camera → `base_link`) with an ArUco board placed at a known position on the desk. A fixed camera looking at a flat desk only needs a **pixel → desk-plane homography**, which is the simplest correct solution.
4. **Publish targets.** Convert pixels to (x, y) on the desk in mm, add the grasp height z, and publish on `/mearm/target_xyz`.
5. **Pick-and-place state machine:** approach above the object, descend, close the gripper, lift, move to the drop zone, open. A small Python state machine or `py_trees` is enough. Test in Gazebo, then on the real arm.
6. Later: closed-loop **visual servoing** (correct the target from the observed gripper position) instead of one-shot open-loop moves.

### Phase 3: Industrial integration
- [ ] Test the PLC bridge against **PLCSIM Advanced** or a real S7-1200 (`sim_mode:=False`)
- [ ] TIA Portal project with the DB100 layout from §8 and a WinCC HMI screen
- [ ] Vision → PLC handshake: the PLC requests "pick colour X", ROS reports done or failed

### Phase 4: Engineering quality (optional, good learning value)
- **Tests and CI:** pytest for `servo_math` and IK, `colcon test`, a GitHub Actions workflow that builds the workspace and runs `tools/verify_fk.py`.
- **ros2_control on the real robot:** replace the custom driver with a `hardware_interface::SystemInterface` (pigpio). Real and Gazebo would then share one controller stack.
- **MoveIt 2:** motion planning with collision objects. The URDF is already suitable. A custom IK plugin would be needed because of the parallel linkage.
- **Electronics (KiCad):** the official `ServoPCB.kicad_pcb` only distributes power. A small HAT with a PCA9685 PWM driver and a separate 5–6 V regulator would remove servo jitter and brown-outs caused by the Pi supply.
- **Mechanics (FreeCAD):** an accurate assembly of the real arm (see [docs/FREECAD_TO_URDF.md](docs/FREECAD_TO_URDF.md)), a camera mount, and a rigid base plate that fixes the camera ↔ arm geometry.

---

## 11. Credits and licences

- **MeArm V3.0** hardware design by MeArm Ltd / phenoptix ([github.com/mearm/mearm](https://github.com/mearm/mearm), [Thingiverse 3420797](https://www.thingiverse.com/thing:3420797)) is licensed **CC BY-SA 3.0**. The meshes in `src/mearm_description/meshes/` and `tools/MeArmV3.dxf` are derived from it and carry the same licence. "MeArm" is a trademark of MeArm Ltd.
- Code in this repository: MIT.

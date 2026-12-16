# FreeCAD → URDF: making the 3D model match the real arm

This guide explains how to build an accurate MeArm assembly in **FreeCAD** and plug it into the ROS model (`src/mearm_description`). The goal is for RViz and Gazebo to show the arm *exactly* as it was built.

> **Visuals vs. kinematics.** Moving or replacing meshes only changes how the arm *looks*. What the arm *does* (IK/FK) depends on the link lengths `L0 L1 L2 L3` in `src/mearm_control/config/mearm_params.yaml`. If the CAD assembly reveals different lengths, update the yaml as well (see [§6](#6-if-the-cad-shows-different-link-lengths)).

---

## 1. Why the current model differs from the real arm

The current meshes were generated automatically from the flat laser-cut file. Each plate was placed on its pivot holes, but without a 3D assembly reference. Known differences:

- the **parallel-linkage parts** (top triangle, the long rod to the gripper, the elbow drive rod) are missing;
- the **gripper servo** is drawn below the gripper. On the real arm it sits on top;
- the **turret** (servo box) and the **base plate** have a different shape and size;
- the colour: the real plexiglass is red.

The kinematic lengths L1 = L2 = 80 mm are exact. L0 and L3 are still guesses.

> Before measuring anything, make sure the servos were **centred before assembly**, or that their trims are known. See [README §7.0](../README.md#70-before-or-right-after-assembly-centre-the-servos).

---

## 2. Starting material

| File | What it is | Use it for |
|---|---|---|
| `src/mearm_description/tools/MeArmV3.dxf` | Official 2D cut file (mm) | **Best source**: import into a Sketch and Pad 3 mm to get editable, parametric parts |
| `src/mearm_description/meshes/parts/*.stl` | All 39 parts already extruded to 3 mm (mm, each centred on its own centroid, Z from −1.5 to +1.5) | Quick placement. These are meshes, so they can't be edited parametrically |
| `src/mearm_description/tools/MeArmV3.pdf`* | Official assembly manual | Order and orientation of the parts |

\* The PDF is not in the repo. Download it from [github.com/mearm/mearm](https://github.com/mearm/mearm) at `hardware/Robot Chassis/v3/MeArmV3.pdf`.

FreeCAD **1.0 or newer** is recommended, because it has the built-in *Assembly* workbench (`sudo snap install freecad` or the AppImage from freecad.org).

---

## 2a. Which part goes to which URDF link

The table maps the parts of the official assembly manual ([MeArmV3.pdf](https://github.com/mearm/mearm/blob/master/hardware/Robot%20Chassis/v3/MeArmV3.pdf), page numbers below) to the STL files in `meshes/parts/` and to the URDF link they belong to. Group the parts of one link together in FreeCAD and export them as one mesh (§4.3).

**Confidence column:**
- ✓ = confirmed by both the DXF geometry (hole spacing, slots, `#` label) and the manual picture.
- ~ = likely. Check it against the manual page before relying on it.

| URDF link | Parts (manual description → `meshes/parts/*.stl`) | Manual page | Conf. |
|---|---|---|---|
| **base_link** (fixed) | **Full base:** white rectangular plate with a large window → `base_plate_26` (#26), the black **ServoPCB** (not in the DXF, see `ServoPCB.kicad_pcb` in the MeArm repo), 4 rubber feet | 6, 19 | ✓ |
|  | **Simple base (no PCB):** solid plate with one curved edge → `base_plate_lower`. *The red arm built for this project appears to use this variant.* | 19 (left picture) | ✓ |
|  | Base servo body (horn points down/up into the turret) | 6 | ✓ |
| **turret_link** (rotates with base) | White "fin" with two hooks that sits on the base servo horn → `part_01` (#1) | 6 | ✓ |
|  | 2 × white walls with the MeArm logo → `part_02_a`, `part_02_b` (#2) | 7 | ✓ |
|  | 2 × white cross bars → `part_03_a`, `part_03_b` (#3, 52.5 mm hole spacing) | 7 | ✓ |
|  | 2 × blue side plates with the servo window → `side_plate_left`, `side_plate_right` | 8 | ✓ |
|  | Shoulder and elbow servos + their white clamp frames | 15, 16 | ~ (clamp ≈ `part_17_a/b`, #17) |
| **upper_arm_link** (shoulder) | Blue upright with rectangular slots → `upper_arm_link_a` (80.0 mm between pivots) | 9 | ✓ |
|  | 2 × white comb / spacer pieces that clip onto the upright | 9 | ~ (`part_07_servo_frame` #7, `part_08_a/b` #8) |
|  | Second upright with a long slot (driven by the shoulder horn) → `upper_arm_link_b` | 12 | ~ |
| **forearm_link** (elbow) | Long main bar, 3 holes (35 mm rear lever + 80 mm) → `forearm_main` | 10 | ✓ |
| *parallel link: elbow drive* (absolute angle θe or θs, see §7) | White horn link with a round hole → `part_11_elbow_horn_link` (#11) and white slotted piece → `part_21` (#21). Together they connect the elbow servo horn to the forearm's rear lever. | 11 | ✓ (#11), ~ (#21) |
|  | 80 mm rods of the elbow parallelogram → two of `link_80_a…d` | 10, 11 | ✓ |
| *parallel link: level-keeping* (absolute angle 0 or θe) | White triangle at the top of the upright → `part_15_wrist_triangle` (#15) | 12, 13 | ✓ |
|  | Long rod from the triangle to the gripper → remaining `link_80_*` | 13 | ✓ |
| **gripper_link** (level) | White oval servo frame(s) around the gripper servo → `part_18` (#18) | 16, 17 | ~ |
|  | White plate with the large round hole (bottom of the gripper) → `part_24_gripper_mount` (#24) | 18 | ✓ |
|  | Small blue pieces that link the gripper to the forearm and the level rod → `gripper_part_24`, `gripper_part_28` | 17, 18 | ~ |
|  | Gripper servo: **mounted on top**, horn pointing **down** to the jaws | 16, 17, 18 | ✓ |
| **finger_left_link / finger_right_link** | 2 × blue toothed jaws (geared to each other) → `gripper_jaw_left`, `gripper_jaw_right` | 18 | ✓ |
| *(hardware)* | `small_*`: washers and spacers (e.g. the round spacer on page 15) | 15 | ~ |

> The exact composition of the elbow-drive and level-keeping parallelograms (which `link_80_*` goes where) should be confirmed on the real arm. Each rod's absolute angle follows the rule in §7.

---

## 3. The conventions the URDF expects (read this first)

### 3.1 World frame

`base_link` sits on the **desk surface, directly under the base rotation axis**.
- **+X** points to the right, **+Y** forward (the direction the gripper points at base = 90°), **+Z** up.
- Units in ROS are **metres**. FreeCAD works in **mm**, which is fine: see §4.4.

### 3.2 Zero pose: export every link in this pose

The URDF defines each link in its **zero pose**. This is *not* the home pose of the servos:

| Joint | Zero pose (URDF = 0) | Servo angle in that pose |
|---|---|---|
| `base_yaw_joint` | arm points along +Y | base = 90° |
| `shoulder_joint` | upper arm **horizontal**, pointing +Y | shoulder = 0° (outside the servo range, which is fine in CAD) |
| `elbow_joint` | forearm **horizontal**, in line with the upper arm, pointing +Y | elbow = 90° |
| `wrist_joint` | gripper horizontal, jaws pointing +Y | (passive) |
| `finger_*_joint` | jaws closed, parallel to +Y | gripper = 25° |

> The easiest way: assemble the arm in CAD in its **home pose** (90/90/90, upper arm vertical), which looks natural. Then, when you export each link, **rotate that link's copy into the zero pose around its own pivot** (§4.3).

### 3.3 Link frames: where each mesh's origin must be

Each link mesh must have its **origin exactly on the axis of the joint that moves it**, with the axes oriented as below.

| Mesh file (`meshes/visual/`) | Origin of the mesh (= link frame) | Rotation axis of its joint | Which parts belong to it |
|---|---|---|---|
| `base.stl` | desk surface under the base axis | – (fixed) | base plate(s), base servo mount, everything that does **not** rotate |
| `turret.stl` | **on the shoulder pivot axis** (the URDF lifts it by L0) | Z (base yaw) | side plates, shoulder and elbow servos, everything that rotates with the base but not with the arm |
| `upper_arm.stl` | shoulder pivot | **X** | the 80 mm uprights driven by the shoulder servo |
| `forearm.stl` | elbow pivot | **X** | main forearm link incl. the 35 mm rear lever (points to −Y) |
| `gripper.stl` | wrist pivot | **X** | gripper base plate, gripper servo, wrist parts that stay level |
| `finger_left.stl` / `finger_right.stl` | **each jaw's own pivot** (gear centre) | **Z** | one jaw each |

The joint offsets in the URDF are:
- shoulder at `(0, 0, L0)` from `base_link`
- elbow at `(0, L1, 0)` from the shoulder
- wrist at `(0, L2, 0)` from the elbow
- jaw pivots at `(∓9 mm, L3 − 30 mm, 0)` from the wrist
- TCP at `(0, L3, 0)` from the wrist

If the real jaw pivots are elsewhere, change `finger_dx` and `finger_back` in the xacro.

---

## 4. Step-by-step workflow in FreeCAD

### 4.1 Create the parts
1. *File → Import* `MeArmV3.dxf`, or use the Draft workbench to import it into a Sketch.
2. For each part, select its closed outline and use **Part Design → Pad**, 3 mm.
3. Give each body a clear name (`upper_arm_a`, `forearm`, `jaw_left` …). The STL names in `meshes/parts/` are a good reference.

*(Shortcut: import the ready STLs from `meshes/parts/` instead. You can't edit them, but they are fine for assembly.)*

### 4.2 Assemble
1. Open the **Assembly** workbench and create an assembly.
2. Ground the base plate. Put the **base rotation axis on the global Z axis**, with the desk at Z = 0 and the arm facing **+Y**.
3. Add the parts following the manual (use the part table in [§2a](#2a-which-part-goes-to-which-urdf-link)). Use *Revolute* joints at every screw/pivot, and *Fixed* joints where parts are screwed together.
4. Put the arm in the **home pose** (upper arm vertical, forearm horizontal, gripper level).
5. **Measure, while you are here:**
   - **L0** = height of the shoulder pivot axis above the desk
   - **L3** = horizontal distance from the wrist pivot to the point between the jaws
   - **shoulder offset** = horizontal (Y) distance of the shoulder axis from the base axis. The current model assumes **0**.

   Cross-check these numbers with a caliper on the real arm.

### 4.3 Export one STL per link
For each row of the table in §3.3:
1. Select all bodies that belong to that link, then *Part → Create simple copy* (or *Part → Compound* the copies) so the assembly itself is not changed.
2. Select the copy and open *Edit → Placement*.
   - **Translate** it so that the link's pivot (from §3.3) is at the global origin. For `turret.stl` the shoulder pivot goes to the origin, not the desk.
   - **Rotate** it into the zero pose (§3.2), using the pivot as the centre. Example: in the home pose the upper arm points up (+Z), so rotate it by −90° about X to make it point along +Y.
3. *File → Export → STL Mesh*, saved as `src/mearm_description/meshes/visual/<name>.stl`.

**Tip:** do it for one link first (for example the forearm), check it in RViz (§5), then do the rest.

### 4.4 Units (mm → m)
FreeCAD exports STL in **mm**, and the URDF works in metres. Pick **one** option:
- **A (recommended):** in `urdf/mearm.urdf.xacro`, add a scale to every `<mesh>` that uses a FreeCAD file:
  ```xml
  <mesh filename="${mesh}/forearm.stl" scale="0.001 0.001 0.001"/>
  ```
- **B:** convert the file once:
  ```bash
  python3 -c "import trimesh,sys; m=trimesh.load(sys.argv[1]); m.apply_scale(0.001); m.export(sys.argv[1])" forearm.stl
  ```

If you forget this, the arm shows up 1000× too big in RViz.

### 4.5 Colour
To match the red plexiglass, change the materials at the top of the xacro:
```xml
<material name="acrylic"><color rgba="0.85 0.08 0.08 0.85"/></material>
<material name="acrylic_dark"><color rgba="0.70 0.05 0.05 0.90"/></material>
```

> ⚠️ `urdf/mearm.urdf.xacro` was originally **generated** by `tools/gen_xacro.py`. If you edit the xacro by hand, don't run `gen_xacro.py` again, because it would overwrite your changes. Alternatively, make the same edits in the template inside `gen_xacro.py`.

---

## 5. Check the result

```bash
colcon build && source install/setup.bash
ros2 launch mearm_description display.launch.py
```

In RViz, enable the **TF** display. Then:
1. **Pivots:** move each slider. Every part must rotate **around its own screw hole**. If a part swings around an empty point, its mesh origin is wrong (§4.3).
2. **Zero pose:** press *Center* in the slider window. The arm should be horizontal, pointing forward.
3. **Scale:** the base plate should be about 10 × 15 cm (two grid squares at 5 cm each).
4. **Full stack:**
   ```bash
   ros2 launch mearm_description bringup.launch.py
   ros2 topic pub --once /mearm/target_xyz std_msgs/msg/Float64MultiArray "{data: [60.0, 110.0, 60.0, 0.0, 2.0]}"
   ```
   The red sphere (URDF TCP) should sit between the jaws, on the yellow dot.

---

## 6. If the CAD shows different link lengths

1. Put the new **L0, L1, L2, L3** (mm) into `src/mearm_control/config/mearm_params.yaml` under `mearm_kinematics`. The launch files pass them on to the URDF automatically.
2. If the **shoulder offset** (§4.2) is not zero, the FK/IK need an extra term:
   `r = d_shoulder + L1·cos θs + L2·cos θe + L3`, and in IK `r_w = √(x²+y²) − L3 − d_shoulder`.
   This touches `kinematics_node.py`, the URDF (shoulder origin `(0, d, L0)`) and `tools/verify_fk.py`. Open an issue or ask before changing it, so all three stay consistent.
3. Re-run the self-test: `python3 src/mearm_description/tools/verify_fk.py` (needs `pip install yourdfpy`).

---

## 7. Advanced: adding the parallel-linkage parts so they move

Every extra link on the MeArm is one side of a **parallelogram**. Its *absolute* pitch angle in the arm plane is therefore always one of three values:

| The part stays parallel to … | Absolute angle (in the arm plane) |
|---|---|
| the upper arm | θs = shoulder |
| the forearm | θe = elbow − 90° |
| the desk (the wrist triangle, the gripper base) | 0 |

To add one, for example the long rod that keeps the gripper level:
1. Export its mesh like any other link (§4.3). The origin goes on **its own pivot**, in the zero pose.
2. In the xacro, add a `link` and a revolute `joint` (axis X). The joint's parent is the link it pivots on, and the joint origin is the pivot position in the parent frame, measured in CAD.
3. The joint value is **absolute angle − absolute angle of the parent**. Example: a rod pivoting on the turret that stays parallel to the forearm gets the joint value θe − 0 = θe.
4. Add the joint to `URDF_JOINTS` and to `servo_to_urdf()` in `mearm_description/servo_math.py`, so the converter publishes it.
5. In Gazebo, add it to `config/gz_controllers.yaml` and to `urdf/mearm.gazebo.xacro` like the other joints. Alternatively, keep it visual-only for RViz.

---

## 8. Inertia (only matters for Gazebo)

The inertial values in the xacro were computed from the old meshes. To recompute them for a new link mesh (mm, acrylic 1190 kg/m³):

```bash
python3 - <<'EOF'
import trimesh
m = trimesh.load('src/mearm_description/meshes/visual/forearm.stl')
m.apply_scale(0.001)          # skip if the file is already in metres
m.density = 1190.0
print('mass', m.mass, 'com', m.center_mass)
print('inertia (about COM)', m.moment_inertia)
EOF
```

Copy the numbers into that link's `<inertial>` block, and add about 9 g for every servo the link carries.

---

## 9. Checklist

- [ ] Servos centred before assembly, or trims measured ([README §7.0](../README.md#70-before-or-right-after-assembly-centre-the-servos))
- [ ] Base variant identified (full base with PCB → `base_plate_26`, simple base → `base_plate_lower`)
- [ ] Assembly built with the base axis on Z and the desk at Z = 0, facing +Y
- [ ] L0, L3 and the shoulder offset measured in CAD **and** with a caliper
- [ ] One STL per link, origin on its pivot, exported in the **zero pose**
- [ ] mm → m handled (`scale="0.001 0.001 0.001"`)
- [ ] Parts rotate around their holes in `display.launch.py`
- [ ] TCP (red sphere) sits between the jaws in `bringup.launch.py`
- [ ] New lengths in `mearm_params.yaml`, and `verify_fk.py` passes
- [ ] Commit the meshes and xacro on a branch and open a PR

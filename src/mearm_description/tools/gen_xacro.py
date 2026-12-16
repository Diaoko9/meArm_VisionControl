import json, numpy as np
I=json.load(open('tools/inertia.json'))
SERVO=0.009; SB=(0.0225,0.023,0.0122)  # 9g micro servo box (X,Y,Z) for turret servos
def box_I(m,a,b,c): return np.diag([m*(b*b+c*c)/12,m*(a*a+c*c)/12,m*(a*a+b*b)/12])
def combine(parts):
    M=sum(p[0] for p in parts); com=sum(p[0]*np.array(p[1]) for p in parts)/M
    It=np.zeros((3,3))
    for m,c,Ic in parts:
        d=np.array(c)-com; It+=np.array(Ic)+m*(np.dot(d,d)*np.eye(3)-np.outer(d,d))
    return M,com,It
def plate(k): return (I[k]['mass'],I[k]['com'],I[k]['I'])
links={
 'base_link':  combine([plate('base'),(SERVO,[0,0,0.016],box_I(SERVO,0.0122,0.023,0.0225))]),
 'turret_link':combine([plate('turret'),(SERVO,[-0.016,-0.0055,0],box_I(SERVO,*SB)),(SERVO,[0.016,-0.0055,0],box_I(SERVO,*SB))]),
 'upper_arm_link':combine([plate('upper_arm')]),
 'forearm_link':combine([plate('forearm')]),
 'gripper_link':combine([plate('gripper'),(SERVO,[0,0.012,-0.0125],box_I(SERVO,0.0122,0.023,0.0225))]),
 'finger_left_link':combine([plate('finger_left')]),
 'finger_right_link':combine([plate('finger_right')]),
}
def inertial(name, zexpr=None):
    m,c,It=links[name]; z=f"${{{zexpr} + {c[2]:.6f}}}" if zexpr else f"{c[2]:.6f}"
    return (f'    <inertial>\n      <origin xyz="{c[0]:.6f} {c[1]:.6f} {z}" rpy="0 0 0"/>\n      <mass value="{m:.5f}"/>\n'
            f'      <inertia ixx="{It[0,0]:.4e}" ixy="{It[0,1]:.4e}" ixz="{It[0,2]:.4e}" iyy="{It[1,1]:.4e}" iyz="{It[1,2]:.4e}" izz="{It[2,2]:.4e}"/>\n    </inertial>')
X=f'''<?xml version="1.0"?>
<!--
  MeArm V3.0 - URDF generated from the official laser-cut DXF (github.com/mearm/mearm, CC BY-SA 3.0).
  Plates are 3 mm acrylic extrusions of the real cut files; masses/inertias are computed from them (+9 g per servo).

  FRAME CONVENTION (matches mearm_control FK/IK and /mearm/tip_position):
    base_link: origin on the desk under the base rotation axis, X = right, Y = forward, Z = up.
  JOINT CONVENTION (servo angles in degrees -> URDF radians, see servo_to_urdf_joint_states.py):
    base_yaw_joint = base - 90           (0 = arm points +Y)
    shoulder_joint = shoulder            (angle of upper arm above horizontal)
    elbow_joint    = (elbow - 90) - shoulder   (MeArm parallel linkage: elbow servo sets forearm ABSOLUTE angle)
    wrist_joint    = -(elbow - 90)       (passive linkage keeps the gripper level)
  Kinematic link lengths are exact to the DXF for L1/L2 (80.0 mm hole spacing).
  L0 (desk->shoulder) and L3 (wrist->jaw centre) depend on your build: measure and pass them as args.
-->
<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="mearm">

  <xacro:arg name="L0" default="0.068"/>
  <xacro:arg name="L1" default="0.080"/>
  <xacro:arg name="L2" default="0.080"/>
  <xacro:arg name="L3" default="0.058"/>
  <xacro:arg name="sim_gazebo" default="false"/>
  <xacro:property name="L0" value="$(arg L0)"/>
  <xacro:property name="L1" value="$(arg L1)"/>
  <xacro:property name="L2" value="$(arg L2)"/>
  <xacro:property name="L3" value="$(arg L3)"/>
  <xacro:property name="finger_dx" value="0.009"/>
  <xacro:property name="finger_back" value="0.030"/>
  <xacro:property name="mesh" value="package://mearm_description/meshes/visual"/>
  <xacro:property name="deg" value="${{pi/180.0}}"/>

  <material name="acrylic"><color rgba="0.55 0.78 0.95 0.80"/></material>
  <material name="acrylic_dark"><color rgba="0.35 0.60 0.85 0.85"/></material>
  <material name="servo"><color rgba="0.10 0.20 0.55 1.0"/></material>
  <material name="tcp"><color rgba="1.0 0.2 0.2 1.0"/></material>

  <xacro:macro name="servo_box" params="xyz">
    <visual><origin xyz="${{xyz}}" rpy="0 0 0"/><geometry><box size="0.0225 0.023 0.0122"/></geometry><material name="servo"/></visual>
  </xacro:macro>

  <!-- ================= base ================= -->
  <link name="base_link">
    <visual><geometry><mesh filename="${{mesh}}/base.stl"/></geometry><material name="acrylic"/></visual>
    <visual><origin xyz="0 0 0.016" rpy="0 0 ${{pi/2}}"/><geometry><box size="0.023 0.0122 0.0225"/></geometry><material name="servo"/></visual>
    <collision><geometry><mesh filename="${{mesh}}/base.stl"/></geometry></collision>
{inertial('base_link')}
  </link>

  <joint name="base_yaw_joint" type="revolute">
    <parent link="base_link"/><child link="turret_link"/>
    <origin xyz="0 0 0" rpy="0 0 0"/><axis xyz="0 0 1"/>
    <limit lower="${{-90*deg}}" upper="${{90*deg}}" effort="0.18" velocity="5.2"/>
    <dynamics damping="0.002" friction="0.0"/>
  </joint>

  <!-- turret: side plates holding shoulder + elbow servos; visual frame sits on the shoulder pivot -->
  <link name="turret_link">
    <visual><origin xyz="0 0 ${{L0}}"/><geometry><mesh filename="${{mesh}}/turret.stl"/></geometry><material name="acrylic_dark"/></visual>
    <visual><origin xyz="-0.016 -0.0055 ${{L0}}"/><geometry><box size="0.0225 0.023 0.0122"/></geometry><material name="servo"/></visual>
    <visual><origin xyz="0.016 -0.0055 ${{L0}}"/><geometry><box size="0.0225 0.023 0.0122"/></geometry><material name="servo"/></visual>
    <collision><origin xyz="0 0 ${{L0}}"/><geometry><mesh filename="${{mesh}}/turret.stl"/></geometry></collision>
{inertial('turret_link','L0')}
  </link>

  <joint name="shoulder_joint" type="revolute">
    <parent link="turret_link"/><child link="upper_arm_link"/>
    <origin xyz="0 0 ${{L0}}" rpy="0 0 0"/><axis xyz="1 0 0"/>
    <limit lower="${{15*deg}}" upper="${{165*deg}}" effort="0.18" velocity="5.2"/>
  </joint>

  <link name="upper_arm_link">
    <visual><geometry><mesh filename="${{mesh}}/upper_arm.stl"/></geometry><material name="acrylic"/></visual>
    <collision><geometry><mesh filename="${{mesh}}/upper_arm.stl"/></geometry></collision>
{inertial('upper_arm_link')}
  </link>

  <joint name="elbow_joint" type="revolute">
    <parent link="upper_arm_link"/><child link="forearm_link"/>
    <origin xyz="0 ${{L1}} 0" rpy="0 0 0"/><axis xyz="1 0 0"/>
    <limit lower="${{-240*deg}}" upper="${{60*deg}}" effort="0.18" velocity="5.2"/>
  </joint>

  <link name="forearm_link">
    <visual><geometry><mesh filename="${{mesh}}/forearm.stl"/></geometry><material name="acrylic_dark"/></visual>
    <collision><geometry><mesh filename="${{mesh}}/forearm.stl"/></geometry></collision>
{inertial('forearm_link')}
  </link>

  <!-- passive in the real arm (parallelogram); driven by servo_to_urdf_joint_states -->
  <joint name="wrist_joint" type="revolute">
    <parent link="forearm_link"/><child link="gripper_link"/>
    <origin xyz="0 ${{L2}} 0" rpy="0 0 0"/><axis xyz="1 0 0"/>
    <limit lower="${{-75*deg}}" upper="${{75*deg}}" effort="0.18" velocity="5.2"/>
  </joint>

  <link name="gripper_link">
    <visual><geometry><mesh filename="${{mesh}}/gripper.stl"/></geometry><material name="acrylic"/></visual>
    <visual><origin xyz="0 0.012 -0.0125"/><geometry><box size="0.0122 0.023 0.0225"/></geometry><material name="servo"/></visual>
    <collision><geometry><mesh filename="${{mesh}}/gripper.stl"/></geometry></collision>
{inertial('gripper_link')}
  </link>

  <joint name="finger_left_joint" type="revolute">
    <parent link="gripper_link"/><child link="finger_left_link"/>
    <origin xyz="${{-finger_dx}} ${{L3 - finger_back}} 0" rpy="0 0 0"/><axis xyz="0 0 1"/>
    <limit lower="0" upper="${{30*deg}}" effort="0.18" velocity="5.2"/>
  </joint>
  <link name="finger_left_link">
    <visual><geometry><mesh filename="${{mesh}}/finger_left.stl"/></geometry><material name="acrylic_dark"/></visual>
    <collision><geometry><mesh filename="${{mesh}}/finger_left.stl"/></geometry></collision>
{inertial('finger_left_link')}
  </link>

  <joint name="finger_right_joint" type="revolute">
    <parent link="gripper_link"/><child link="finger_right_link"/>
    <origin xyz="${{finger_dx}} ${{L3 - finger_back}} 0" rpy="0 0 0"/><axis xyz="0 0 1"/>
    <limit lower="${{-30*deg}}" upper="0" effort="0.18" velocity="5.2"/>
    <xacro:unless value="$(arg sim_gazebo)"><mimic joint="finger_left_joint" multiplier="-1" offset="0"/></xacro:unless>
  </joint>
  <link name="finger_right_link">
    <visual><geometry><mesh filename="${{mesh}}/finger_right.stl"/></geometry><material name="acrylic_dark"/></visual>
    <collision><geometry><mesh filename="${{mesh}}/finger_right.stl"/></geometry></collision>
{inertial('finger_right_link')}
  </link>

  <!-- tool centre point = jaw pinch centre; must coincide with /mearm/tip_position -->
  <joint name="tcp_joint" type="fixed">
    <parent link="gripper_link"/><child link="tcp_link"/>
    <origin xyz="0 ${{L3}} 0" rpy="0 0 0"/>
  </joint>
  <link name="tcp_link">
    <visual><geometry><sphere radius="0.003"/></geometry><material name="tcp"/></visual>
  </link>

  <!-- Gazebo Harmonic + ros2_control (only when sim_gazebo:=true) -->
  <xacro:if value="$(arg sim_gazebo)">
    <xacro:include filename="$(find mearm_description)/urdf/mearm.gazebo.xacro"/>
  </xacro:if>
</robot>
'''
open('urdf/mearm.urdf.xacro','w').write(X)
print('ok')

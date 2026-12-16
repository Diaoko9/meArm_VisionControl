"""Servo space <-> URDF joint space for the MeArm parallel linkage (all angles in radians).

Servo space  : base, shoulder, elbow, gripper  (servo angles, pi/2 = centre)
URDF space   : base_yaw, shoulder, elbow, wrist, finger_left, finger_right
"""
import math

HALF_PI = math.pi / 2.0
URDF_JOINTS = ['base_yaw_joint', 'shoulder_joint', 'elbow_joint', 'wrist_joint',
               'finger_left_joint', 'finger_right_joint']
SERVO_JOINTS = ['base', 'shoulder', 'elbow', 'gripper']


def servo_to_urdf(base, shoulder, elbow, gripper, gripper_closed, finger_gain=1.0, finger_max=math.radians(30),
                  trims=(0.0, 0.0, 0.0)):
    """trims = servo zero offsets (home_*_deg - 90 of mearm_kinematics) in rad, removed here."""
    base, shoulder, elbow = base - trims[0], shoulder - trims[1], elbow - trims[2]
    th_e = elbow - HALF_PI                    # forearm absolute angle above horizontal
    finger = max(0.0, min(finger_max, (gripper_closed - gripper) * finger_gain))
    return [base - HALF_PI, shoulder, th_e - shoulder, -th_e, finger, -finger]


def urdf_to_servo(q, gripper_closed, finger_gain=1.0, trims=(0.0, 0.0, 0.0)):
    """q: dict joint_name -> position. Returns servo [base, shoulder, elbow, gripper] (trims added back)."""
    shoulder = q['shoulder_joint']
    th_e = shoulder + q['elbow_joint']
    gripper = gripper_closed - q.get('finger_left_joint', 0.0) / (finger_gain or 1.0)
    return [q['base_yaw_joint'] + HALF_PI + trims[0], shoulder + trims[1], th_e + HALF_PI + trims[2], gripper]


def trims_from_params(node):
    """Read trim_base_deg / trim_shoulder_deg / trim_elbow_deg (declared here) -> rad tuple."""
    out = []
    for j in ('base', 'shoulder', 'elbow'):
        name = f'trim_{j}_deg'
        if not node.has_parameter(name):
            node.declare_parameter(name, 0.0)
        out.append(math.radians(float(node.get_parameter(name).value)))
    return tuple(out)
